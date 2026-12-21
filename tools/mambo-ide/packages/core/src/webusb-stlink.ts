// SPDX-License-Identifier: Apache-2.0
/**
 * 纯 TypeScript WebUSB ST-Link (V2 / V2-1 / V3) 驱动
 *
 * 严格安全规范：
 * 1. 绝不在未发送命令前盲读 Bulk IN 端点（避免 WinUSB 挂起 URB 吞掉真实响应帧）。
 * 2. 绝不无条件调用端点 halt 复位（避免 ST-Link/V2 DATA0/DATA1 toggle 失步）。
 * 3. 握手严格按 `GET_CURRENT_MODE (0xF5)` -> 按需退出 DFU (`0xF3 0x07`) -> `ENTER_SWD (0xF2 0x30 0xA3)`；
 *    会话结束必发 `EXIT_DEBUG_MODE (0xF2 0x21)` 干净释放。
 * 4. 烧录流程内置 TVCC / IDCODE 防呆校验、100% 字节级回读校验、SRAM 越界硬拦截与 Cortex-M 异常诊断。
 */

import {
  ALL_STM32_SRAM_REGIONS,
  chipNameFromDevId,
  isAddressInSram,
  textDecoder,
  type BoardSpec,
  type FlashProgressEvent,
  type ProbeCheckResult,
  type SramRegion,
} from './types.ts';

export const ST_VENDOR_ID = 0x0483;
export const STLINK_PIDS = [
  0x3748, // ST-LINK/V2
  0x374b, // ST-LINK/V2-1
  0x374d, // ST-LINK/V3 loader
  0x374e, // ST-LINK/V3SET
  0x374f, // ST-LINK/V3MINI / V3PWR
  0x3752, // ST-LINK/V2-1 (no MSD)
  0x3753, // ST-LINK/V3 (composite)
  0x3754, // ST-LINK/V3E / V3MINIE
] as const;

// 顶层命令
const CMD_GET_VERSION = 0xf1;
const CMD_DEBUG = 0xf2;
const CMD_DFU = 0xf3;
const CMD_SWIM = 0xf4;
const CMD_GET_CURRENT_MODE = 0xf5;
const CMD_GET_TARGET_VOLTAGE = 0xf7;
const CMD_GET_VERSION_APIV3 = 0xfb;

// 模式枚举
const MODE_DFU = 0x00;
const MODE_DEBUG = 0x02;
const MODE_SWIM = 0x03;

// 子命令
const DFU_EXIT = 0x07;
const SWIM_EXIT = 0x01;
const DEBUG_FORCEDEBUG = 0x02;
const DEBUG_EXIT = 0x21;
const DEBUG_READMEM_32BIT = 0x07;
const DEBUG_WRITEMEM_32BIT = 0x08;
const DEBUG_APIV2_ENTER = 0x30;
const DEBUG_ENTER_SWD = 0xa3;
const DEBUG_APIV2_GETLASTRWSTATUS2 = 0x3e;
const DEBUG_APIV2_SWD_SET_FREQ = 0x43;
const DEBUG_APIV3_SET_COM_FREQ = 0x62;
const DEBUG_STATUS_OK = 0x80;
// OpenOCD stlink_khz_to_speed_map: 0=4000kHz, 1=1800kHz(默认稳健值), 3=950kHz(降频兜底)
const SWD_DIVISOR_DEFAULT_1800KHZ = 1;
const SWD_DIVISOR_FALLBACK_950KHZ = 3;

/** OpenOCD 标准 ST-Link V2 SWD 频率 (kHz) -> 分频系数映射 */
export function stlinkKhzToSwdDivisor(khz?: number): number {
  if (khz === undefined || !Number.isFinite(khz) || khz <= 0) {
    return SWD_DIVISOR_DEFAULT_1800KHZ;
  }
  if (khz >= 4000) return 0;
  if (khz >= 1800) return 1;
  if (khz >= 950) return 3;
  if (khz >= 480) return 7;
  if (khz >= 240) return 15;
  if (khz >= 125) return 31;
  return 63;
}

function formatSwdSpeedLabel(khz?: number, fallbackLabel = '1.8 MHz (Auto)'): string {
  if (khz === undefined || !Number.isFinite(khz) || khz <= 0) {
    return fallbackLabel;
  }
  if (khz >= 1000) {
    return `${Number((khz / 1000).toFixed(2))} MHz`;
  }
  return `${Math.round(khz)} kHz`;
}

function isTransientSwdErrorStatus(status: number): boolean {
  return (
    status === 0x05 || // ST-Link 偶发瞬态/模式忙错误
    status === 0x10 || // STLINK_SWD_AP_WAIT
    status === 0x11 || // STLINK_SWD_AP_FAULT
    status === 0x14 || // STLINK_SWD_DP_WAIT (目标 WFI/切时钟忙)
    status === 0x15 || // STLINK_SWD_DP_FAULT
    status === 0x16 // STLINK_SWD_DP_ERROR
  );
}

// Cortex-M 调试与异常寄存器
const DHCSR_ADDR = 0xe000edf0;
const DHCSR_DBGKEY = 0xa05f0000;
const DHCSR_C_DEBUGEN = 1 << 0;
const DHCSR_C_HALT = 1 << 1;
const DHCSR_S_HALT = 1 << 17;
const AIRCR_ADDR = 0xe000ed0c;
const AIRCR_SYSRESETREQ = 0x05fa0004;
export const CORTEX_M_FAULT_REGS = {
  CFSR: 0xe000ed28,
  HFSR: 0xe000ed2c,
  MMFAR: 0xe000ed34,
  BFAR: 0xe000ed38,
} as const;

// STM32 Flash 解锁密钥（RM0090 / RM0468 公开文档）
const FLASH_KEY1 = 0x45670123;
const FLASH_KEY2 = 0xcdef89ab;

// STM32F4 Flash 寄存器 (RM0090)
const F4_FLASH_BASE = 0x40023c00;
const F4_FLASH_KEYR = F4_FLASH_BASE + 0x04;
const F4_FLASH_SR = F4_FLASH_BASE + 0x0c;
const F4_FLASH_CR = F4_FLASH_BASE + 0x10;
const F4_SR_BSY = 1 << 16;
const F4_SR_ERRORS = (1 << 1) | (1 << 4) | (1 << 5) | (1 << 6) | (1 << 7) | (1 << 8);
const F4_SR_CLEAR_MASK = F4_SR_ERRORS | (1 << 0);
const F4_CR_PG = 1 << 0;
const F4_CR_SER = 1 << 1;
const F4_CR_PSIZE_32 = 2 << 8;
const F4_CR_STRT = 1 << 16;
const F4_CR_LOCK = 1 << 31;

// STM32H7 Flash Bank1 寄存器 (RM0468)
const H7_FLASH_BASE = 0x52002000;
const H7_FLASH_KEYR1 = H7_FLASH_BASE + 0x04;
const H7_FLASH_CR1 = H7_FLASH_BASE + 0x0c;
const H7_FLASH_SR1 = H7_FLASH_BASE + 0x10;
const H7_FLASH_CCR1 = H7_FLASH_BASE + 0x14;
const H7_CR_LOCK = 1 << 0;
const H7_CR_PG = 1 << 1;
const H7_CR_SER = 1 << 2;
const H7_CR_PSIZE_32 = 2 << 4;
const H7_CR_FW = 1 << 6;
const H7_CR_START = 1 << 7;
const H7_SR_BSY = 1 << 0;
const H7_SR_WBNE = 1 << 1;
const H7_SR_QW = 1 << 2;
const H7_SR_ERRORS = 0x07ee0000;
const H7_CCR_CLEAR_ALL = 0x0fef0000;

export type MemoryScalarType = 'u8' | 'i8' | 'u16' | 'i16' | 'u32' | 'i32' | 'f32';

export interface UsbEndpointLike {
  endpointNumber: number;
  direction: 'in' | 'out';
  type: 'bulk' | 'interrupt' | 'isochronous';
}

export interface UsbInterfaceLike {
  interfaceNumber: number;
  alternate: {
    alternateSetting: number;
    endpoints: UsbEndpointLike[];
  };
}

export interface UsbConfigurationLike {
  configurationValue: number;
  interfaces: UsbInterfaceLike[];
}

export interface UsbInTransferResultLike {
  status: 'ok' | 'stall' | 'babble';
  data?: DataView;
}

export interface UsbDeviceLike {
  vendorId: number;
  productId: number;
  productName?: string;
  manufacturerName?: string;
  serialNumber?: string;
  opened: boolean;
  configuration: UsbConfigurationLike | null;
  configurations: UsbConfigurationLike[];
  open(): Promise<void>;
  close(): Promise<void>;
  selectConfiguration(configurationValue: number): Promise<void>;
  claimInterface(interfaceNumber: number): Promise<void>;
  releaseInterface(interfaceNumber: number): Promise<void>;
  transferIn(endpointNumber: number, length: number): Promise<UsbInTransferResultLike>;
  transferOut(
    endpointNumber: number,
    data: BufferSource
  ): Promise<{ status: string; bytesWritten: number }>;
}

export interface StLinkVersionInfo {
  stlink: number;
  jtag: number;
  swim: number;
  apiV3: boolean;
}

export interface CortexMFaultReport {
  cfsr: number;
  hfsr: number;
  mmfar: number;
  bfar: number;
  hasFault: boolean;
  summary: string;
  decodedFlags: string[];
}

export interface RttSnapshotResult {
  rttAddress: number;
  durationMs: number;
  pollCount: number;
  bytes: Uint8Array;
  text: string;
}

export interface StLinkErrorClassification {
  category:
    | 'driver_missing'
    | 'device_busy'
    | 'permission_denied'
    | 'disconnected'
    | 'timeout'
    | 'sram_bounds'
    | 'chip_mismatch'
    | 'unknown';
  title: string;
  suggestion: string;
  rawMessage: string;
}

/** Windows 驱动/占用与常见 ST-Link 故障的人话排障分类器 */
export function classifyStLinkError(err: unknown): StLinkErrorClassification {
  const rawMessage = err instanceof Error ? err.message : String(err);
  const lower = rawMessage.toLowerCase();

  if (lower.includes('越界') || lower.includes('sram')) {
    return {
      category: 'sram_bounds',
      title: '内存地址越界已拦截',
      suggestion: '请确认目标符号地址来自当前 ELF 符号表且位于 STM32F4/H7 合法 SRAM 区间。',
      rawMessage,
    };
  }
  if (lower.includes('access denied') || lower.includes('securityerror') || lower.includes('unable to claim interface')) {
    return {
      category: 'device_busy',
      title: 'ST-Link 正被其他程序占用或权限受限',
      suggestion: '请关闭 OpenOCD、Keil、STM32CubeProgrammer、其他浏览器标签页后重试；Windows 上若仍占用，请重新插拔探针。',
      rawMessage,
    };
  }
  if (lower.includes('winusb') || lower.includes('driver') || lower.includes('failed to open') || lower.includes('notfounderror')) {
    return {
      category: 'driver_missing',
      title: 'Windows USB 驱动未匹配 WebUSB (WinUSB)',
      suggestion: '请使用 Zadig 将 ST-Link 的接口驱动切换为 WinUSB（切勿改键鼠/串口），或改用免驱的 CMSIS-DAP (WebHID) 探针。',
      rawMessage,
    };
  }
  if (lower.includes('permission') || lower.includes('no device selected')) {
    return {
      category: 'permission_denied',
      title: '未授权访问 USB 调试器',
      suggestion: '请在浏览器弹出的设备列表中选中 ST-Link 并点击“连接”。',
      rawMessage,
    };
  }
  if (lower.includes('disconnected') || lower.includes('networkerror') || lower.includes('transfererror')) {
    return {
      category: 'disconnected',
      title: 'USB 通信中断或探针已断开',
      suggestion: '请检查 USB 数据线接触与目标板供电，重新连接后重试。',
      rawMessage,
    };
  }
  if (lower.includes('超时') || lower.includes('timeout')) {
    return {
      category: 'timeout',
      title: 'ST-Link 响应超时',
      suggestion: '请确认 SWDIO/SWCLK 接线可靠、目标板 TVCC ≥ 1.8V，并检查是否曾被其他调试工具挂起。',
      rawMessage,
    };
  }
  if (lower.includes('不匹配') || lower.includes('dev_id')) {
    return {
      category: 'chip_mismatch',
      title: '目标芯片型号与工程不匹配',
      suggestion: '请核对 IDE 中选中的开发板型号（F407 / F427 / H723）与实际连接的硬件板卡是否一致。',
      rawMessage,
    };
  }
  return {
    category: 'unknown',
    title: 'ST-Link 操作失败',
    suggestion: '请查看原始错误信息，尝试重新插拔 ST-Link 并确保没有并发调试会话。',
    rawMessage,
  };
}

/** 解码 Cortex-M4/M7 CFSR / HFSR / MMFAR / BFAR 异常寄存器 */
export function decodeCortexMFaults(
  cfsr: number,
  hfsr: number,
  mmfar: number,
  bfar: number
): CortexMFaultReport {
  const flags: string[] = [];
  // HFSR
  if (hfsr & (1 << 30)) flags.push('HFSR.FORCED（可配置异常升级为 HardFault）');
  if (hfsr & (1 << 1)) flags.push('HFSR.VECTTBL（取中断向量表总线错误）');

  // MMFSR (CFSR bits 0..7)
  if (cfsr & (1 << 0)) flags.push('MMFSR.IACCVIOL（取指内存访问违规）');
  if (cfsr & (1 << 1)) flags.push('MMFSR.DACCVIOL（数据内存访问违规）');
  if (cfsr & (1 << 3)) flags.push('MMFSR.MUNSTKERR（异常返回出栈 MPU 错误）');
  if (cfsr & (1 << 4)) flags.push('MMFSR.MSTKERR（异常进入压栈 MPU 错误）');
  if (cfsr & (1 << 7)) flags.push(`MMFSR.MMARVALID（有效故障地址 MMFAR=0x${(mmfar >>> 0).toString(16).padStart(8, '0')}）`);

  // BFSR (CFSR bits 8..15)
  if (cfsr & (1 << 8)) flags.push('BFSR.IBUSERR（取指总线错误）');
  if (cfsr & (1 << 9)) flags.push('BFSR.PRECISERR（精确数据总线错误）');
  if (cfsr & (1 << 10)) flags.push('BFSR.IMPRECISERR（非精确数据总线错误）');
  if (cfsr & (1 << 15)) flags.push(`BFSR.BFARVALID（有效故障地址 BFAR=0x${(bfar >>> 0).toString(16).padStart(8, '0')}）`);

  // UFSR (CFSR bits 16..31)
  if (cfsr & (1 << 16)) flags.push('UFSR.UNDEFINSTR（未定义指令）');
  if (cfsr & (1 << 17)) flags.push('UFSR.INVSTATE（非法 EPSR/Thumb 状态）');
  if (cfsr & (1 << 18)) flags.push('UFSR.INVPC（非法 PC 加载）');
  if (cfsr & (1 << 19)) flags.push('UFSR.NOCP（协处理器/FPU 未使能）');
  if (cfsr & (1 << 24)) flags.push('UFSR.UNALIGNED（非对齐访问）');
  if (cfsr & (1 << 25)) flags.push('UFSR.DIVBYZERO（除零异常）');

  const hasFault = cfsr !== 0 || hfsr !== 0;
  return {
    cfsr: cfsr >>> 0,
    hfsr: hfsr >>> 0,
    mmfar: mmfar >>> 0,
    bfar: bfar >>> 0,
    hasFault,
    decodedFlags: flags,
    summary: hasFault ? `检测到 Cortex-M 异常：${flags.join('；')}` : '未检测到 CFSR/HFSR 异常标志。',
  };
}

function scalarByteSize(type: MemoryScalarType): number {
  switch (type) {
    case 'u8':
    case 'i8':
      return 1;
    case 'u16':
    case 'i16':
      return 2;
    case 'u32':
    case 'i32':
    case 'f32':
      return 4;
  }
}

function sleep(ms: number): Promise<void> {
  return new Promise((resolve) => setTimeout(resolve, ms));
}

function withTimeout<T>(promise: Promise<T>, ms: number, label: string): Promise<T> {
  return new Promise<T>((resolve, reject) => {
    const timer = setTimeout(() => reject(new Error(`${label} 超时 (${ms}ms)`)), ms);
    promise.then(
      (v) => {
        clearTimeout(timer);
        resolve(v);
      },
      (err) => {
        clearTimeout(timer);
        reject(err);
      }
    );
  });
}

function padToAlignment(src: Uint8Array, align: number): Uint8Array {
  const rem = src.byteLength % align;
  if (rem === 0) return src;
  const out = new Uint8Array(src.byteLength + (align - rem));
  out.fill(0xff);
  out.set(src, 0);
  return out;
}

interface F4SectorRange {
  snb: number;
  index: number;
  start: number;
  size: number;
}

function getF4Sectors(totalBytes: number, isDualBank2MB: boolean): F4SectorRange[] {
  const bankSizes = [
    16 * 1024, 16 * 1024, 16 * 1024, 16 * 1024,
    64 * 1024,
    128 * 1024, 128 * 1024, 128 * 1024, 128 * 1024, 128 * 1024, 128 * 1024, 128 * 1024,
  ];
  const all: F4SectorRange[] = [];
  let addr = 0x08000000;
  for (let i = 0; i < bankSizes.length; i++) {
    all.push({ snb: i, index: i, start: addr, size: bankSizes[i] });
    addr += bankSizes[i];
  }
  if (isDualBank2MB) {
    for (let i = 0; i < bankSizes.length; i++) {
      all.push({ snb: 0x10 | i, index: 12 + i, start: addr, size: bankSizes[i] });
      addr += bankSizes[i];
    }
  }
  const endAddr = 0x08000000 + totalBytes;
  return all.filter((s) => s.start < endAddr);
}

export const HW_BRIDGE_CHANNEL = 'mambo-hw-bridge';

export interface AuthorizedStLinkDeviceInfo {
  vendorId: number;
  productId: number;
  serialNumber?: string;
  productName?: string;
  manufacturerName?: string;
}

export interface UsbDeviceEnumLike {
  vendorId: number;
  productId: number;
  serialNumber?: string;
  productName?: string;
  manufacturerName?: string;
}

export interface WebUsbListLike {
  getDevices?(): Promise<readonly UsbDeviceEnumLike[]>;
}

function normalizeAuthorizedStLink(d: UsbDeviceEnumLike): AuthorizedStLinkDeviceInfo {
  const out: AuthorizedStLinkDeviceInfo = {
    vendorId: typeof d.vendorId === 'number' ? d.vendorId : 0,
    productId: typeof d.productId === 'number' ? d.productId : 0,
  };
  const sn = typeof d.serialNumber === 'string' ? d.serialNumber.trim() : '';
  const prod = typeof d.productName === 'string' ? d.productName.trim() : '';
  const mfr = typeof d.manufacturerName === 'string' ? d.manufacturerName.trim() : '';
  if (sn) out.serialNumber = sn;
  if (prod) out.productName = prod;
  if (mfr) out.manufacturerName = mfr;
  return out;
}

function mergeAuthorizedStLinkDevices(
  lists: readonly (readonly AuthorizedStLinkDeviceInfo[])[]
): AuthorizedStLinkDeviceInfo[] {
  const merged: AuthorizedStLinkDeviceInfo[] = [];
  const byKey = new Map<string, AuthorizedStLinkDeviceInfo>();
  for (const list of lists) {
    for (const item of list) {
      const key = item.serialNumber
        ? `${item.vendorId}:${item.productId}:sn:${item.serialNumber}`
        : `${item.vendorId}:${item.productId}:name:${item.productName ?? ''}:${item.manufacturerName ?? ''}`;
      const existing = byKey.get(key);
      if (existing) {
        if (!existing.productName && item.productName) existing.productName = item.productName;
        if (!existing.manufacturerName && item.manufacturerName) {
          existing.manufacturerName = item.manufacturerName;
        }
      } else {
        const copy: AuthorizedStLinkDeviceInfo = { ...item };
        byKey.set(key, copy);
        merged.push(copy);
      }
    }
  }
  return merged;
}

async function listBridgedStLinkDevices(timeoutMs = 1500): Promise<AuthorizedStLinkDeviceInfo[]> {
  if (typeof BroadcastChannel !== 'function') return [];
  const id = `usb-list-${Date.now()}-${Math.random().toString(36).slice(2, 8)}`;
  return new Promise<AuthorizedStLinkDeviceInfo[]>((resolve) => {
    let ch: BroadcastChannel | null = null;
    let settled = false;
    let timer: ReturnType<typeof setTimeout> | undefined;
    const finish = (list: AuthorizedStLinkDeviceInfo[]) => {
      if (settled) return;
      settled = true;
      if (timer !== undefined) clearTimeout(timer);
      if (ch) {
        try {
          ch.close();
        } catch {
          // 忽略关闭异常
        }
      }
      resolve(list);
    };
    try {
      ch = new BroadcastChannel(HW_BRIDGE_CHANNEL);
      timer = setTimeout(() => finish([]), timeoutMs);
      ch.onmessage = (ev: MessageEvent<Record<string, unknown>>) => {
        const msg = ev.data;
        if (!msg || msg.id !== id || msg.type !== 'usb.listed') return;
        if (!msg.ok || !Array.isArray(msg.devices)) {
          finish([]);
          return;
        }
        const out: AuthorizedStLinkDeviceInfo[] = [];
        for (const raw of msg.devices) {
          if (!raw || typeof raw !== 'object') continue;
          const item = raw as Partial<UsbDeviceEnumLike>;
          if (item.vendorId !== ST_VENDOR_ID) continue;
          out.push(
            normalizeAuthorizedStLink({
              vendorId: item.vendorId,
              productId: typeof item.productId === 'number' ? item.productId : 0,
              serialNumber: typeof item.serialNumber === 'string' ? item.serialNumber : undefined,
              productName: typeof item.productName === 'string' ? item.productName : undefined,
              manufacturerName: typeof item.manufacturerName === 'string' ? item.manufacturerName : undefined,
            })
          );
        }
        finish(out);
      };
      ch.postMessage({
        type: 'usb.list',
        id,
        filters: [{ vendorId: ST_VENDOR_ID }],
      });
    } catch {
      finish([]);
    }
  });
}

/**
 * 枚举当前环境已授权的 ST-Link USB 设备（不弹窗，安全捕获异常永不抛出）。
 * - 若显式传入 `usbImpl` 或存在 `navigator.usb.getDevices`，读取并过滤 ST-Link VID (`0x0483`)；
 * - 若处于 Worker 桥接环境且支持 `BroadcastChannel('mambo-hw-bridge')`，发送 `usb.list`（1500ms 超时）合并返回。
 */
export async function listAuthorizedStLinkDevices(
  usbImpl?: WebUsbListLike
): Promise<AuthorizedStLinkDeviceInfo[]> {
  const readFromUsb = async (usb: WebUsbListLike | undefined): Promise<AuthorizedStLinkDeviceInfo[]> => {
    if (!usb || typeof usb.getDevices !== 'function') return [];
    try {
      const devices = await usb.getDevices();
      if (!Array.isArray(devices)) return [];
      return devices
        .filter((d) => d && d.vendorId === ST_VENDOR_ID)
        .map((d) => normalizeAuthorizedStLink(d));
    } catch {
      return [];
    }
  };

  if (usbImpl) {
    return readFromUsb(usbImpl);
  }

  const nav = globalThis.navigator as {
    usb?: WebUsbListLike & { requestDevice?: unknown };
  } | undefined;

  const direct = await readFromUsb(nav?.usb);
  const isWorkerBridgeEnv = !nav?.usb || typeof nav.usb.requestDevice !== 'function';
  if (isWorkerBridgeEnv && typeof BroadcastChannel === 'function') {
    const bridged = await listBridgedStLinkDevices(1500);
    return mergeAuthorizedStLinkDevices([direct, bridged]);
  }
  return direct;
}

/** 获取或请求授权 ST-Link USB 设备（单台自动复用；多台已授权时主动弹出选择器避免刷错板卡） */
export async function requestStLinkUsbDevice(options?: {
  forceChooser?: boolean;
  preferredSerial?: string;
}): Promise<UsbDeviceLike> {
  const nav = globalThis.navigator as {
    usb?: {
      getDevices?(): Promise<UsbDeviceLike[]>;
      requestDevice?(opts: { filters: Array<{ vendorId: number; productId: number }> }): Promise<UsbDeviceLike>;
    };
  } | undefined;
  if (!nav?.usb) {
    throw new Error('当前环境不支持 WebUSB，请使用 Chromium 内核浏览器（HTTPS 或 localhost）');
  }
  const filters = STLINK_PIDS.map((productId) => ({ vendorId: ST_VENDOR_ID, productId }));
  const listAuthorized = async (): Promise<UsbDeviceLike[]> => {
    if (typeof nav.usb?.getDevices !== 'function') return [];
    const existing = await nav.usb.getDevices();
    return existing.filter(
      (d) => d.vendorId === ST_VENDOR_ID && (STLINK_PIDS as readonly number[]).includes(d.productId)
    );
  };

  // 1. 若指定了序列号则精确匹配；未指定且仅存在 1 台已授权 ST-Link 时零弹窗复用；
  //    存在 >= 2 台 ST-Link 时不盲取 devices[0]，走原生选择器防止多板误刷。
  if (!options?.forceChooser) {
    const authorized = await listAuthorized();
    if (options?.preferredSerial) {
      const exact = authorized.find((d) => d.serialNumber === options.preferredSerial);
      if (exact) return exact;
    } else if (authorized.length === 1) {
      return authorized[0];
    }
  }

  // 2. Window 环境直接弹出系统授权选择器
  if (typeof nav.usb.requestDevice === 'function') {
    return nav.usb.requestDevice({ filters });
  }

  // 3. Web Worker 环境：经 BroadcastChannel 委托顶层宿主页在用户点击手势下完成选择，再按序列号精确接管
  if (typeof BroadcastChannel === 'function') {
    const id = `usb-${Date.now()}-${Math.random().toString(36).slice(2, 8)}`;
    const chosenMeta = await new Promise<{ serialNumber?: string; productId?: number }>((resolve, reject) => {
      const ch = new BroadcastChannel(HW_BRIDGE_CHANNEL);
      const timer = setTimeout(() => {
        ch.close();
        reject(new Error('等待页面授权 ST-Link 超时，请在页面顶部授权栏点击“授权连接”后重试。'));
      }, 60000);
      ch.onmessage = (ev: MessageEvent<Record<string, unknown>>) => {
        const msg = ev.data;
        if (!msg || msg.id !== id || msg.type !== 'usb.authorized') return;
        clearTimeout(timer);
        ch.close();
        if (msg.ok) {
          resolve({
            serialNumber: typeof msg.serialNumber === 'string' && msg.serialNumber ? msg.serialNumber : undefined,
            productId: typeof msg.productId === 'number' && msg.productId > 0 ? msg.productId : undefined,
          });
        } else {
          reject(new Error(String(msg.error || '用户取消了 ST-Link USB 授权')));
        }
      };
      ch.postMessage({ type: 'usb.authorize', id, filters, label: 'ST-Link (WebUSB)' });
    });
    const authorizedAfter = await listAuthorized();
    if (chosenMeta.serialNumber) {
      const exact = authorizedAfter.find((d) => d.serialNumber === chosenMeta.serialNumber);
      if (exact) return exact;
    }
    if (chosenMeta.productId) {
      const byPid = authorizedAfter.find((d) => d.productId === chosenMeta.productId);
      if (byPid) return byPid;
    }
    if (authorizedAfter.length > 0) return authorizedAfter[0];
    throw new Error('已在页面完成授权，但当前 Worker 未检测到 ST-Link 设备，请重新插拔探针后重试。');
  }

  throw new Error('当前 Worker 环境缺少顶层页面授权桥接，请使用 Chrome / Edge 访问在线 Web IDE。');
}

export class WebUsbStLinkDriver {
  private readonly device: UsbDeviceLike;
  private interfaceNumber = 0;
  private inEp = 1;
  private outEp = 2;
  private version: StLinkVersionInfo = { stlink: 2, jtag: 0, swim: 0, apiV3: false };
  private claimed = false;
  private inDebug = false;
  private currentSwdDivisor = SWD_DIVISOR_DEFAULT_1800KHZ;
  private currentExplicitKhz?: number;

  constructor(device: UsbDeviceLike) {
    this.device = device;
  }

  public get probeName(): string {
    return this.device.productName?.trim() || `ST-LINK (0x${this.device.productId.toString(16)})`;
  }

  public get serialNumber(): string | undefined {
    const sn = this.device.serialNumber?.trim();
    return sn ? sn : undefined;
  }

  public get productName(): string | undefined {
    const name = this.device.productName?.trim();
    return name ? name : undefined;
  }

  public get isDebugMode(): boolean {
    return this.inDebug;
  }

  public async open(): Promise<void> {
    try {
      if (!this.device.opened) {
        await this.device.open();
      }
      if (!this.device.configuration) {
        const cfg = this.device.configurations[0]?.configurationValue ?? 1;
        await this.device.selectConfiguration(cfg);
      }

      const iface =
        this.device.configuration?.interfaces.find((i) => i.interfaceNumber === 0) ??
        this.device.configuration?.interfaces[0];
      if (!iface) {
        throw new Error('未找到可用的 ST-LINK USB 接口');
      }
      this.interfaceNumber = iface.interfaceNumber;

      // 仅选择第一个 Bulk IN（如 0x81，绝不误选 SWO 0x83）与第一个 Bulk OUT
      const bulkIn = iface.alternate.endpoints.find((ep) => ep.type === 'bulk' && ep.direction === 'in');
      const bulkOut = iface.alternate.endpoints.find((ep) => ep.type === 'bulk' && ep.direction === 'out');
      if (!bulkIn || !bulkOut) {
        throw new Error('ST-LINK 接口缺少 Bulk IN/OUT 端点');
      }
      this.inEp = bulkIn.endpointNumber;
      this.outEp = bulkOut.endpointNumber;

      await this.device.claimInterface(this.interfaceNumber);
      this.claimed = true;

      // 严格遵守握手顺序：先发 GET_CURRENT_MODE (0xF5)，按需退出 DFU/SWIM/Debug
      await this.syncToIdleMode();
      this.version = await this.getVersion();
    } catch (err) {
      await this.close().catch(() => {});
      throw err;
    }
  }

  public async close(): Promise<void> {
    if (this.claimed) {
      try {
        if (this.inDebug) {
          await withTimeout(this.exitDebugMode(), 300, 'ST-LINK 退出调试模式').catch(() => {});
        }
        await withTimeout(this.device.releaseInterface(this.interfaceNumber), 500, 'ST-LINK 释放 USB 接口').catch(
          () => {}
        );
      } finally {
        this.claimed = false;
        this.inDebug = false;
      }
    }
    if (this.device.opened) {
      await withTimeout(this.device.close(), 800, 'ST-LINK 关闭 USB 设备').catch(() => {});
    }
  }

  private async xfer(cmd: Uint8Array, readLen = 0, writeData?: Uint8Array, timeoutMs = 2500): Promise<Uint8Array> {
    const packet = new Uint8Array(16);
    packet.set(cmd.subarray(0, 16), 0);

    const outRes = await withTimeout(this.device.transferOut(this.outEp, packet), timeoutMs, 'ST-LINK 命令发送');
    if (outRes.status !== 'ok') {
      throw new Error(`ST-LINK 命令发送失败: status=${outRes.status}`);
    }
    if (writeData && writeData.byteLength > 0) {
      const dataRes = await withTimeout(
        this.device.transferOut(this.outEp, writeData as BufferSource),
        timeoutMs,
        'ST-LINK 数据发送'
      );
      if (dataRes.status !== 'ok') {
        throw new Error(`ST-LINK 数据发送失败: status=${dataRes.status}`);
      }
    }
    if (readLen === 0) {
      return new Uint8Array(0);
    }

    const buf = new Uint8Array(readLen);
    let offset = 0;
    while (offset < readLen) {
      const remain = readLen - offset;
      const reqSize = Math.max(64, Math.ceil(remain / 64) * 64);
      const inRes = await withTimeout(
        this.device.transferIn(this.inEp, reqSize),
        timeoutMs,
        'ST-LINK 读取响应'
      );
      if (inRes.status !== 'ok' || !inRes.data) {
        throw new Error(`ST-LINK 读取失败: status=${inRes.status}`);
      }
      const chunk = new Uint8Array(inRes.data.buffer, inRes.data.byteOffset, inRes.data.byteLength);
      if (chunk.byteLength === 0) break;
      const copyLen = Math.min(chunk.byteLength, remain);
      buf.set(chunk.subarray(0, copyLen), offset);
      offset += copyLen;
      if (chunk.byteLength < reqSize) break;
    }
    return buf;
  }

  public async getCurrentMode(): Promise<number> {
    const res = await this.xfer(new Uint8Array([CMD_GET_CURRENT_MODE]), 2);
    return res[0];
  }

  private async syncToIdleMode(): Promise<void> {
    const mode = await this.getCurrentMode();
    if (mode === MODE_DFU) {
      await this.xfer(new Uint8Array([CMD_DFU, DFU_EXIT]), 0);
    } else if (mode === MODE_SWIM) {
      await this.xfer(new Uint8Array([CMD_SWIM, SWIM_EXIT]), 0).catch(() => {});
    } else if (mode === MODE_DEBUG) {
      await this.exitDebugMode().catch(() => {});
    }
  }

  public async getVersion(): Promise<StLinkVersionInfo> {
    const v = await this.xfer(new Uint8Array([CMD_GET_VERSION]), 6);
    const word = (v[0] << 8) | v[1];
    const stlink = (word >> 12) & 0x0f;
    const jtag = (word >> 6) & 0x3f;
    const swim = word & 0x3f;
    if (stlink >= 3) {
      try {
        const v3 = await this.xfer(new Uint8Array([CMD_GET_VERSION_APIV3]), 12);
        return { stlink: v3[0], swim: v3[1], jtag: v3[2], apiV3: true };
      } catch {
        // 忽略回退
      }
    }
    return { stlink, jtag, swim, apiV3: false };
  }

  public async getTargetVoltage(): Promise<number> {
    const raw = await this.xfer(new Uint8Array([CMD_GET_TARGET_VOLTAGE]), 8);
    const dv = new DataView(raw.buffer, raw.byteOffset, raw.byteLength);
    const factor = dv.getUint32(0, true);
    const adc = dv.getUint32(4, true);
    if (factor === 0) return 0;
    return Number(((2 * adc * 1.2) / factor).toFixed(3));
  }

  public async enterSwd(
    speedDivisor = SWD_DIVISOR_DEFAULT_1800KHZ,
    explicitKhz?: number
  ): Promise<void> {
    this.currentSwdDivisor = speedDivisor;
    this.currentExplicitKhz = explicitKhz && explicitKhz > 0 ? explicitKhz : undefined;
    // ST-Link V3 支持直接按 kHz 设置 SWD 通信频率 (SET_COM_FREQ)；V2 走标准分频系数
    if (this.version.apiV3 && this.currentExplicitKhz) {
      const khz = Math.round(this.currentExplicitKhz) >>> 0;
      await this.xfer(
        new Uint8Array([
          CMD_DEBUG,
          DEBUG_APIV3_SET_COM_FREQ,
          0x01,
          0x00,
          khz & 0xff,
          (khz >> 8) & 0xff,
          (khz >> 16) & 0xff,
          (khz >> 24) & 0xff,
        ]),
        8
      ).catch(() => {});
    } else if (!this.version.apiV3 && this.version.jtag >= 22) {
      await this.xfer(
        new Uint8Array([CMD_DEBUG, DEBUG_APIV2_SWD_SET_FREQ, speedDivisor & 0xff, (speedDivisor >> 8) & 0xff]),
        2
      ).catch(() => {});
    }
    const res = await this.xfer(new Uint8Array([CMD_DEBUG, DEBUG_APIV2_ENTER, DEBUG_ENTER_SWD]), 2);
    if (res[0] !== DEBUG_STATUS_OK && res[0] !== 0x00) {
      throw new Error(`进入 SWD 模式失败，状态码: 0x${res[0].toString(16)}`);
    }
    this.inDebug = true;
  }

  public async exitDebugMode(): Promise<void> {
    await this.xfer(new Uint8Array([CMD_DEBUG, DEBUG_EXIT]), 0);
    this.inDebug = false;
  }

  private async forceDebugWake(): Promise<void> {
    // 发送 FORCEDEBUG (0xF2 0x02) 唤醒处于 Zephyr Idle WFI 休眠中的 Cortex-M 内核
    await this.xfer(new Uint8Array([CMD_DEBUG, DEBUG_FORCEDEBUG]), 2).catch(() => {});
  }

  private async recoverSwdTransient(attempt: number): Promise<void> {
    await sleep(15 * attempt);
    if (attempt >= 2) {
      await this.forceDebugWake();
    }
    if (attempt >= 3) {
      await this.exitDebugMode().catch(() => {});
      await sleep(25);
      const fallbackDivisor = Math.max(this.currentSwdDivisor, SWD_DIVISOR_FALLBACK_950KHZ);
      const fallbackKhz = this.currentExplicitKhz ? Math.min(this.currentExplicitKhz, 950) : undefined;
      await this.enterSwd(fallbackDivisor, fallbackKhz).catch(() => {});
      await this.forceDebugWake();
    }
  }

  private async getLastRwStatusCode(): Promise<number> {
    if (!this.version.apiV3 && this.version.jtag < 15) return DEBUG_STATUS_OK;
    const status = await this.xfer(new Uint8Array([CMD_DEBUG, DEBUG_APIV2_GETLASTRWSTATUS2]), 12);
    return status[0];
  }

  public async readMem32(addr: number, length: number): Promise<Uint8Array> {
    if ((addr & 3) !== 0 || (length & 3) !== 0) {
      throw new Error(`readMem32 必须 4 字节对齐: addr=0x${addr.toString(16)}, len=${length}`);
    }
    const out = new Uint8Array(length);
    let offset = 0;
    while (offset < length) {
      const curAddr = (addr + offset) >>> 0;
      const tarPageRemain = 0x400 - (curAddr & 0x3ff);
      const chunkLen = Math.min(1024, tarPageRemain, length - offset);
      const cmd = new Uint8Array(16);
      const dv = new DataView(cmd.buffer);
      dv.setUint8(0, CMD_DEBUG);
      dv.setUint8(1, DEBUG_READMEM_32BIT);
      dv.setUint32(2, curAddr, true);
      dv.setUint16(6, chunkLen, true);

      let chunk: Uint8Array | null = null;
      let lastStatus = DEBUG_STATUS_OK;
      for (let attempt = 1; attempt <= 4; attempt++) {
        chunk = await this.xfer(cmd, chunkLen);
        lastStatus = await this.getLastRwStatusCode();
        if (lastStatus === DEBUG_STATUS_OK) break;
        if (!isTransientSwdErrorStatus(lastStatus) || attempt === 4) {
          throw new Error(`SWD 内存访问错误: status=0x${lastStatus.toString(16)}`);
        }
        await this.recoverSwdTransient(attempt);
      }
      out.set(chunk!, offset);
      offset += chunkLen;
    }
    return out;
  }

  public async readU32(addr: number): Promise<number> {
    const data = await this.readMem32(addr, 4);
    return new DataView(data.buffer, data.byteOffset, 4).getUint32(0, true);
  }

  public async writeMem32(addr: number, data: Uint8Array): Promise<void> {
    if ((addr & 3) !== 0 || (data.byteLength & 3) !== 0) {
      throw new Error(`writeMem32 必须 4 字节对齐: addr=0x${addr.toString(16)}, len=${data.byteLength}`);
    }
    let offset = 0;
    while (offset < data.byteLength) {
      const curAddr = (addr + offset) >>> 0;
      const tarPageRemain = 0x400 - (curAddr & 0x3ff);
      const chunkLen = Math.min(1024, tarPageRemain, data.byteLength - offset);
      const cmd = new Uint8Array(16);
      const dv = new DataView(cmd.buffer);
      dv.setUint8(0, CMD_DEBUG);
      dv.setUint8(1, DEBUG_WRITEMEM_32BIT);
      dv.setUint32(2, curAddr, true);
      dv.setUint16(6, chunkLen, true);
      const slice = data.subarray(offset, offset + chunkLen);

      let lastStatus = DEBUG_STATUS_OK;
      for (let attempt = 1; attempt <= 4; attempt++) {
        await this.xfer(cmd, 0, slice);
        lastStatus = await this.getLastRwStatusCode();
        if (lastStatus === DEBUG_STATUS_OK) break;
        if (!isTransientSwdErrorStatus(lastStatus) || attempt === 4) {
          throw new Error(`SWD 内存访问错误: status=0x${lastStatus.toString(16)}`);
        }
        await this.recoverSwdTransient(attempt);
      }
      offset += chunkLen;
    }
  }

  public async writeU32(addr: number, value: number): Promise<void> {
    const buf = new Uint8Array(4);
    new DataView(buf.buffer).setUint32(0, value >>> 0, true);
    await this.writeMem32(addr, buf);
  }

  private assertSramAddress(addr: number, size: number, regions: readonly SramRegion[]): void {
    if (!isAddressInSram(addr, size, regions)) {
      throw new Error(
        `SRAM 地址越界拦截：0x${(addr >>> 0).toString(16).padStart(8, '0')} (len=${size}) 未落在 STM32F4/H7 合法 SRAM 区间`
      );
    }
  }

  /**
   * 读写目标板 SRAM 中的符号变量（强制校验地址落在 STM32F4/H7 合法 SRAM 区间，严禁越界触碰外设/Flash）
   */
  public async readWriteMemorySymbol(
    addr: number,
    type: MemoryScalarType,
    value?: number,
    regions: readonly SramRegion[] = ALL_STM32_SRAM_REGIONS
  ): Promise<number> {
    const size = scalarByteSize(type);
    this.assertSramAddress(addr, size, regions);

    const alignedAddr = (addr & ~3) >>> 0;
    const laneOffset = addr & 3;
    const readSpan = laneOffset + size > 4 ? 8 : 4;
    this.assertSramAddress(alignedAddr, readSpan, regions);

    const raw = await this.readMem32(alignedAddr, readSpan);
    const dv = new DataView(raw.buffer, raw.byteOffset, raw.byteLength);

    if (value !== undefined) {
      switch (type) {
        case 'u8':
          dv.setUint8(laneOffset, value);
          break;
        case 'i8':
          dv.setInt8(laneOffset, value);
          break;
        case 'u16':
          dv.setUint16(laneOffset, value, true);
          break;
        case 'i16':
          dv.setInt16(laneOffset, value, true);
          break;
        case 'u32':
          dv.setUint32(laneOffset, value >>> 0, true);
          break;
        case 'i32':
          dv.setInt32(laneOffset, value | 0, true);
          break;
        case 'f32':
          dv.setFloat32(laneOffset, value, true);
          break;
      }
      await this.writeMem32(alignedAddr, raw);
      return value;
    }

    switch (type) {
      case 'u8':
        return dv.getUint8(laneOffset);
      case 'i8':
        return dv.getInt8(laneOffset);
      case 'u16':
        return dv.getUint16(laneOffset, true);
      case 'i16':
        return dv.getInt16(laneOffset, true);
      case 'u32':
        return dv.getUint32(laneOffset, true);
      case 'i32':
        return dv.getInt32(laneOffset, true);
      case 'f32':
        return dv.getFloat32(laneOffset, true);
    }
  }

  /**
   * 4MHz SWD 非侵入式 RTT Up-Buffer 快照采集（不 Halt CPU）
   */
  public async readRttSnapshot(
    rttAddr: number,
    durationMs = 200,
    regions: readonly SramRegion[] = ALL_STM32_SRAM_REGIONS
  ): Promise<RttSnapshotResult> {
    this.assertSramAddress(rttAddr, 48, regions);
    const chunks: Uint8Array[] = [];
    const deadline = Date.now() + Math.max(0, durationMs);
    let pollCount = 0;

    do {
      pollCount++;
      // SEGGER RTT Control Block header: 16B id + maxUp(4B) + maxDown(4B) + Up0(24B)
      const cb = await this.readMem32(rttAddr, 48);
      const dv = new DataView(cb.buffer, cb.byteOffset, cb.byteLength);
      const pBuf = dv.getUint32(28, true);
      const sizeOfBuf = dv.getUint32(32, true);
      const wrOff = dv.getUint32(36, true);
      const rdOff = dv.getUint32(40, true);

      if (pBuf !== 0 && sizeOfBuf > 0 && sizeOfBuf <= 65536 && wrOff !== rdOff) {
        this.assertSramAddress(pBuf, sizeOfBuf, regions);
        const start = rdOff % sizeOfBuf;
        const end = wrOff % sizeOfBuf;
        const readRange = async (off: number, len: number) => {
          const alignedStart = (pBuf + off) & ~3;
          const lead = (pBuf + off) - alignedStart;
          const alignedLen = (lead + len + 3) & ~3;
          const block = await this.readMem32(alignedStart, alignedLen);
          return block.subarray(lead, lead + len);
        };
        if (end > start) {
          chunks.push(await readRange(start, end - start));
        } else {
          chunks.push(await readRange(start, sizeOfBuf - start));
          if (end > 0) chunks.push(await readRange(0, end));
        }
        // 更新 rdOff 消费指针
        await this.writeU32(rttAddr + 40, wrOff);
      }
      if (Date.now() < deadline) await sleep(15);
    } while (Date.now() < deadline);

    const total = chunks.reduce((s, c) => s + c.byteLength, 0);
    const bytes = new Uint8Array(total);
    let pos = 0;
    for (const c of chunks) {
      bytes.set(c, pos);
      pos += c.byteLength;
    }
    return {
      rttAddress: rttAddr,
      durationMs,
      pollCount,
      bytes,
      text: textDecoder.decode(bytes),
    };
  }

  /** 双向写入 RTT Down-Buffer (channel 0) */
  public async writeRttDownBuffer(
    rttAddr: number,
    payload: Uint8Array,
    regions: readonly SramRegion[] = ALL_STM32_SRAM_REGIONS
  ): Promise<number> {
    this.assertSramAddress(rttAddr, 72, regions);
    // Down0 紧随 Up0（当 maxUp=1 时偏移为 48，按控制块 maxUp 动态计算）
    const header = await this.readMem32(rttAddr, 24);
    const hdv = new DataView(header.buffer, header.byteOffset, header.byteLength);
    const maxUp = hdv.getUint32(16, true);
    const downOff = 24 + maxUp * 24;
    this.assertSramAddress(rttAddr + downOff, 24, regions);

    const downDesc = await this.readMem32(rttAddr + downOff, 24);
    const dv = new DataView(downDesc.buffer, downDesc.byteOffset, downDesc.byteLength);
    const pBuf = dv.getUint32(4, true);
    const sizeOfBuf = dv.getUint32(8, true);
    let wrOff = dv.getUint32(12, true);
    const rdOff = dv.getUint32(16, true);

    if (pBuf === 0 || sizeOfBuf === 0 || sizeOfBuf > 65536) {
      throw new Error('RTT Down Buffer 尚未初始化');
    }
    this.assertSramAddress(pBuf, sizeOfBuf, regions);

    const free = (rdOff + sizeOfBuf - wrOff - 1) % sizeOfBuf;
    const toWrite = Math.min(payload.byteLength, free);
    for (let i = 0; i < toWrite; i++) {
      const targetAddr = (pBuf + ((wrOff + i) % sizeOfBuf)) >>> 0;
      await this.readWriteMemorySymbol(targetAddr, 'u8', payload[i], regions);
    }
    wrOff = (wrOff + toWrite) % sizeOfBuf;
    await this.writeU32(rttAddr + downOff + 12, wrOff);
    return toWrite;
  }

  /** 读取并解码 Cortex-M4/M7 CFSR / HFSR / MMFAR / BFAR 异常寄存器 */
  public async readFaultDiagnostics(): Promise<CortexMFaultReport> {
    const cfsr = await this.readU32(CORTEX_M_FAULT_REGS.CFSR);
    const hfsr = await this.readU32(CORTEX_M_FAULT_REGS.HFSR);
    const mmfar = await this.readU32(CORTEX_M_FAULT_REGS.MMFAR);
    const bfar = await this.readU32(CORTEX_M_FAULT_REGS.BFAR);
    return decodeCortexMFaults(cfsr, hfsr, mmfar, bfar);
  }

  /** 控制目标内核：reset / halt / resume */
  public async controlTarget(action: 'reset' | 'halt' | 'resume'): Promise<void> {
    if (action === 'reset') {
      await this.resetSystem();
    } else if (action === 'halt') {
      await this.haltCore();
    } else {
      await this.writeU32(DHCSR_ADDR, DHCSR_DBGKEY | DHCSR_C_DEBUGEN);
    }
  }

  private async haltCore(): Promise<void> {
    await this.writeU32(DHCSR_ADDR, DHCSR_DBGKEY | DHCSR_C_DEBUGEN | DHCSR_C_HALT);
    for (let i = 0; i < 40; i++) {
      const dhcsr = await this.readU32(DHCSR_ADDR);
      if ((dhcsr & DHCSR_S_HALT) !== 0) return;
      await sleep(10);
    }
    throw new Error('Cortex-M 内核停机 (Halt) 超时');
  }

  private async resetSystem(): Promise<void> {
    await this.writeU32(AIRCR_ADDR, AIRCR_SYSRESETREQ);
    await sleep(50);
  }

  private async waitF4Ready(timeoutMs: number): Promise<void> {
    const deadline = Date.now() + timeoutMs;
    while (Date.now() < deadline) {
      const sr = await this.readU32(F4_FLASH_SR);
      if ((sr & F4_SR_BSY) === 0) {
        if ((sr & F4_SR_ERRORS) !== 0) {
          throw new Error(`STM32F4 Flash 错误: FLASH_SR=0x${sr.toString(16)}`);
        }
        return;
      }
      await sleep(5);
    }
    throw new Error('STM32F4 Flash 等待 BSY 清零超时');
  }

  private async waitH7Ready(timeoutMs: number): Promise<void> {
    const deadline = Date.now() + timeoutMs;
    while (Date.now() < deadline) {
      const sr = await this.readU32(H7_FLASH_SR1);
      if ((sr & (H7_SR_BSY | H7_SR_WBNE | H7_SR_QW)) === 0) {
        if ((sr & H7_SR_ERRORS) !== 0) {
          throw new Error(`STM32H7 Flash 错误: FLASH_SR1=0x${sr.toString(16)}`);
        }
        return;
      }
      await sleep(5);
    }
    throw new Error('STM32H7 Flash 等待空闲超时');
  }

  private async programF4(board: BoardSpec, bin: Uint8Array, onProgress?: (ev: FlashProgressEvent) => void): Promise<void> {
    const padded = padToAlignment(bin, 4);
    const isDualBank2MB = board.expectedDevId === 0x419 && board.flashSizeBytes >= 2 * 1024 * 1024;
    const sectors = getF4Sectors(padded.byteLength, isDualBank2MB);

    await this.writeU32(F4_FLASH_KEYR, FLASH_KEY1);
    await this.writeU32(F4_FLASH_KEYR, FLASH_KEY2);
    if ((await this.readU32(F4_FLASH_CR)) & F4_CR_LOCK) {
      throw new Error('STM32F4 Flash 解锁失败');
    }

    try {
      await this.writeU32(F4_FLASH_SR, F4_SR_CLEAR_MASK);
      for (let i = 0; i < sectors.length; i++) {
        const s = sectors[i];
        onProgress?.({
          phase: 'erasing',
          percent: Math.round(((i + 0.5) / sectors.length) * 30),
          message: `正在擦除 Sector ${s.index} (${s.size / 1024}KB)...`,
        });
        await this.writeU32(F4_FLASH_CR, F4_CR_SER | F4_CR_PSIZE_32 | (s.snb << 3));
        await this.writeU32(F4_FLASH_CR, F4_CR_SER | F4_CR_PSIZE_32 | (s.snb << 3) | F4_CR_STRT);
        await this.waitF4Ready(5000);
      }

      await this.writeU32(F4_FLASH_CR, F4_CR_PG | F4_CR_PSIZE_32);
      for (let offset = 0; offset < padded.byteLength; offset += 256) {
        const end = Math.min(offset + 256, padded.byteLength);
        await this.writeMem32(board.flashBase + offset, padded.subarray(offset, end));
        await this.waitF4Ready(1000);
        onProgress?.({
          phase: 'programming',
          percent: 30 + Math.round((end / padded.byteLength) * 50),
          message: `正在写入 Flash: ${end} / ${padded.byteLength} 字节`,
        });
      }
      await this.writeU32(F4_FLASH_CR, 0);
    } finally {
      await this.writeU32(F4_FLASH_CR, F4_CR_LOCK).catch(() => {});
    }
  }

  private async programH7(board: BoardSpec, bin: Uint8Array, onProgress?: (ev: FlashProgressEvent) => void): Promise<void> {
    const padded = padToAlignment(bin, 32);
    const sectorCount = Math.ceil(padded.byteLength / (128 * 1024));

    await this.writeU32(H7_FLASH_KEYR1, FLASH_KEY1);
    await this.writeU32(H7_FLASH_KEYR1, FLASH_KEY2);
    if ((await this.readU32(H7_FLASH_CR1)) & H7_CR_LOCK) {
      throw new Error('STM32H7 Flash Bank1 解锁失败');
    }

    try {
      await this.writeU32(H7_FLASH_CCR1, H7_CCR_CLEAR_ALL);
      for (let sn = 0; sn < sectorCount; sn++) {
        onProgress?.({
          phase: 'erasing',
          percent: Math.round(((sn + 0.5) / sectorCount) * 30),
          message: `正在擦除 H7 Sector ${sn} (128KB)...`,
        });
        const cr = H7_CR_SER | H7_CR_PSIZE_32 | ((sn & 0x07) << 8);
        await this.writeU32(H7_FLASH_CR1, cr);
        await this.writeU32(H7_FLASH_CR1, cr | H7_CR_START);
        await this.waitH7Ready(6000);
      }

      await this.writeU32(H7_FLASH_CR1, H7_CR_PG | H7_CR_PSIZE_32);
      for (let offset = 0; offset < padded.byteLength; offset += 32) {
        await this.writeMem32(board.flashBase + offset, padded.subarray(offset, offset + 32));
        await this.waitH7Ready(1000);
        const done = Math.min(offset + 32, padded.byteLength);
        onProgress?.({
          phase: 'programming',
          percent: 30 + Math.round((done / padded.byteLength) * 50),
          message: `正在写入 H7 Flash: ${done} / ${padded.byteLength} 字节`,
        });
      }
      await this.writeU32(H7_FLASH_CR1, H7_CR_PG | H7_CR_PSIZE_32 | H7_CR_FW);
      await this.waitH7Ready(1000);
      await this.writeU32(H7_FLASH_CR1, 0);
    } finally {
      await this.writeU32(H7_FLASH_CR1, H7_CR_LOCK).catch(() => {});
    }
  }

  private async verifyFlashBytes(
    board: BoardSpec,
    bin: Uint8Array,
    onProgress?: (ev: FlashProgressEvent) => void
  ): Promise<void> {
    const readLen = (bin.byteLength + 3) & ~3;
    for (let offset = 0; offset < readLen; offset += 1024) {
      const len = Math.min(1024, readLen - offset);
      const actual = await this.readMem32(board.flashBase + offset, len);
      const cmpLen = Math.min(len, bin.byteLength - offset);
      for (let i = 0; i < cmpLen; i++) {
        if (actual[i] !== bin[offset + i]) {
          const badAddr = board.flashBase + offset + i;
          throw new Error(
            `Flash 字节级校验失败 @ 0x${badAddr.toString(16)}: 期望 0x${bin[offset + i].toString(16).padStart(2, '0')}，读回 0x${actual[i].toString(16).padStart(2, '0')}`
          );
        }
      }
      const done = Math.min(offset + len, readLen);
      onProgress?.({
        phase: 'verifying',
        percent: 80 + Math.round((done / readLen) * 15),
        message: `100% 回读校验: ${Math.min(done, bin.byteLength)} / ${bin.byteLength} 字节`,
      });
    }
  }

  /** 只读探测目标芯片，结束后必发 EXIT_DEBUG_MODE 干净释放 */
  public async probeIdentify(expectedBoard: BoardSpec): Promise<ProbeCheckResult> {
    await this.open();
    try {
      const tvcc = await this.getTargetVoltage();
      if (tvcc < 1.8) {
        return {
          connected: true,
          transport: 'webusb-stlink',
          probeName: this.probeName,
          tvcc,
          matchedBoard: false,
          message: `已连接 ${this.probeName}，但 TVCC=${tvcc.toFixed(2)}V (<1.8V)，请检查目标板供电`,
        };
      }
      await this.enterSwd();
      try {
        const idcodeRaw = await this.readU32(expectedBoard.dbgmcuIdcodeAddr);
        const devId = idcodeRaw & 0x0fff;
        const matched = devId === expectedBoard.expectedDevId;
        const detectedChipName = chipNameFromDevId(devId);
        return {
          connected: true,
          transport: 'webusb-stlink',
          probeName: this.probeName,
          idcodeRaw,
          devId,
          tvcc,
          matchedBoard: matched,
          detectedChipName,
          message: matched
            ? `已识别 ${detectedChipName} (IDCODE=0x${idcodeRaw.toString(16)}, TVCC=${tvcc.toFixed(2)}V)`
            : `芯片不匹配：实测 ${detectedChipName} (0x${devId.toString(16)})，期望 ${expectedBoard.mcu} (0x${expectedBoard.expectedDevId.toString(16)})`,
        };
      } finally {
        await this.exitDebugMode().catch(() => {});
      }
    } finally {
      await this.close();
    }
  }

  /** 完整烧录：TVCC & IDCODE 校验 -> Halt -> 擦除 -> 写入 -> 按需 100% 字节级回读校验 -> 按需复位 -> 退出 Debug */
  public async flashBinary(
    board: BoardSpec,
    bin: Uint8Array,
    onProgress?: (ev: FlashProgressEvent) => void,
    options?: { swdSpeedKhz?: number; verify?: boolean; reset?: boolean }
  ): Promise<void> {
    if (bin.byteLength === 0) throw new Error('待烧录固件镜像为空');
    if (bin.byteLength > board.flashSizeBytes) {
      throw new Error(`固件大小 (${bin.byteLength}B) 超出 ${board.mcu} Flash 容量 (${board.flashSizeBytes}B)`);
    }

    const explicitKhz =
      options?.swdSpeedKhz !== undefined && Number.isFinite(options.swdSpeedKhz) && options.swdSpeedKhz > 0
        ? options.swdSpeedKhz
        : undefined;
    const swdDivisor = stlinkKhzToSwdDivisor(explicitKhz);
    const verify = options?.verify !== false;
    const reset = options?.reset !== false;
    const speedLabel = formatSwdSpeedLabel(explicitKhz, '1.8 MHz');

    onProgress?.({ phase: 'connecting', percent: 0, message: `正在连接 ${this.probeName} (SWD ${speedLabel})...` });
    await this.open();
    try {
      onProgress?.({ phase: 'checking_id', percent: 5, message: `校验 TVCC 与 DBGMCU_IDCODE (SWD ${speedLabel})...` });
      const tvcc = await this.getTargetVoltage();
      if (tvcc < 1.8) {
        throw new Error(`目标板供电异常 (TVCC=${tvcc.toFixed(2)}V < 1.8V)`);
      }
      await this.enterSwd(swdDivisor, explicitKhz);
      let idcodeRaw = await this.readU32(board.dbgmcuIdcodeAddr);
      let devId = idcodeRaw & 0x0fff;
      if (devId !== board.expectedDevId) {
        // 偶发首包错位或目标刚复位/处于 WFI 时，降频至 950kHz 并唤醒内核复测一次
        await this.recoverSwdTransient(3);
        idcodeRaw = await this.readU32(board.dbgmcuIdcodeAddr);
        devId = idcodeRaw & 0x0fff;
      }
      if (devId !== board.expectedDevId) {
        throw new Error(
          `芯片不匹配：实测 ${chipNameFromDevId(devId)} (0x${devId.toString(16)})，期望 ${board.mcu} (0x${board.expectedDevId.toString(16)})`
        );
      }

      onProgress?.({ phase: 'halting', percent: 8, message: '正在暂停 Cortex-M 内核...' });
      await this.haltCore();

      if (board.family === 'stm32f4') {
        await this.programF4(board, bin, onProgress);
      } else {
        await this.programH7(board, bin, onProgress);
      }

      if (verify) {
        await this.verifyFlashBytes(board, bin, onProgress);
      } else {
        onProgress?.({ phase: 'verifying', percent: 95, message: '已跳过回读校验 (--no-verify)' });
      }

      if (reset) {
        onProgress?.({
          phase: 'resetting',
          percent: 96,
          message: verify ? '校验通过，正在复位运行新固件...' : '写入完成，正在复位运行新固件...',
        });
        await this.resetSystem();
      } else {
        onProgress?.({ phase: 'resetting', percent: 96, message: '已保持停核未复位 (--no-reset)' });
      }

      await this.exitDebugMode().catch(() => {});
      const doneSuffix = [
        verify ? '100% 校验' : '已跳过校验',
        reset ? '已复位运行' : '保持停核',
      ].join(' / ');
      onProgress?.({ phase: 'done', percent: 100, message: `烧录完成 (${bin.byteLength} 字节，${doneSuffix})` });
    } finally {
      await this.close();
    }
  }
}
