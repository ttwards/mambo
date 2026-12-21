// SPDX-License-Identifier: Apache-2.0
/**
 * 纯 TypeScript CMSIS-DAP WebHID 驱动
 *
 * 通过 SWD `MEM-AP` 直接读写 ST 官方参考手册公开的 Flash 控制器寄存器：
 * - STM32F4: RM0090 (`FLASH_KEYR / FLASH_CR / FLASH_SR`)
 * - STM32H7: RM0468 (`FLASH_KEYR1 / FLASH_CR1 / FLASH_SR1 / FLASH_CCR1`)
 * 零第三方闭源烧录算法二进制依赖，零原生驱动依赖（Windows / macOS / Linux 免驱）。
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
import {
  CORTEX_M_FAULT_REGS,
  HW_BRIDGE_CHANNEL,
  decodeCortexMFaults,
  type CortexMFaultReport,
  type MemoryScalarType,
} from './webusb-stlink.ts';

// CMSIS-DAP v1 命令字
const CMD_DAP_INFO = 0x00;
const DAP_CONNECT = 0x02;
const DAP_DISCONNECT = 0x03;
const DAP_TRANSFER_CONFIGURE = 0x04;
const DAP_TRANSFER = 0x05;
const DAP_TRANSFER_BLOCK = 0x06;
const DAP_SWJ_CLOCK = 0x11;
const DAP_SWJ_SEQUENCE = 0x12;

// DAP_Info 信息项 ID（ARM CMSIS-DAP 标准规范）
export const DAP_INFO_ID_PRODUCT = 0x02;
export const DAP_INFO_ID_SERIAL = 0x03;
export const DAP_INFO_ID_FW_VER = 0x04;

const DAP_PORT_SWD = 1;
const DAP_OK = 0x00;
const DAP_TRANSFER_WAIT = 0x02;
const DAP_TRANSFER_OK = 0x01;

// DP/AP 寄存器请求字
const REQ_DP_READ = 0x02;
const REQ_DP_WRITE = 0x00;
const REQ_AP_ACCESS = 0x01;

const DP_IDCODE_CTRL = 0x00; // Read IDCODE / Write ABORT
const DP_CTRL_STAT = 0x04;
const DP_SELECT = 0x08;
const DP_RDBUFF = 0x0c;

const AP_CSW = 0x00;
const AP_TAR = 0x04;
const AP_DRW = 0x0c;
const CSW_32BIT_AUTOINC = 0x23000012;

// Cortex-M CoreSight 寄存器
const DHCSR_ADDR = 0xe000edf0;
const DHCSR_DBGKEY = 0xa05f0000;
const DHCSR_C_DEBUGEN = 1 << 0;
const DHCSR_C_HALT = 1 << 1;
const DHCSR_S_HALT = 1 << 17;
const AIRCR_ADDR = 0xe000ed0c;
const AIRCR_SYSRESETREQ = 0x05fa0004;

// RM0090 / RM0468 公开 Flash 密钥与寄存器
const FLASH_KEY1 = 0x45670123;
const FLASH_KEY2 = 0xcdef89ab;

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

const CMSIS_DAP_USAGE_PAGE = 0xff00;
const HID_PACKET_SIZE = 64;

export interface HidInputReportEventLike {
  data: DataView;
  reportId: number;
}

export interface HidDeviceLike {
  vendorId: number;
  productId: number;
  productName?: string;
  opened: boolean;
  open(): Promise<void>;
  close(): Promise<void>;
  sendReport(reportId: number, data: BufferSource): Promise<void>;
  addEventListener(type: 'inputreport', listener: (event: HidInputReportEventLike) => void): void;
  removeEventListener(type: 'inputreport', listener: (event: HidInputReportEventLike) => void): void;
}

export interface AuthorizedCmsisDapDeviceInfo {
  index: number;
  vendorId: number;
  productId: number;
  productName?: string;
  opened?: boolean;
}

export interface HidDeviceEnumLike {
  vendorId: number;
  productId: number;
  productName?: string;
  opened?: boolean;
}

export interface WebHidListLike {
  getDevices?(): Promise<readonly HidDeviceEnumLike[]>;
}

export interface RequestCmsisDapHidDeviceOptions {
  forceChooser?: boolean;
  preferredSerial?: string;
  preferredIndex?: number;
  preferredProductName?: string;
}

function normalizeAuthorizedCmsisDap(
  d: { index?: number; vendorId?: number; productId?: number; productName?: string; opened?: boolean },
  fallbackIndex: number
): AuthorizedCmsisDapDeviceInfo {
  const out: AuthorizedCmsisDapDeviceInfo = {
    index: typeof d.index === 'number' && Number.isInteger(d.index) && d.index >= 0 ? d.index : fallbackIndex,
    vendorId: typeof d.vendorId === 'number' ? d.vendorId : 0,
    productId: typeof d.productId === 'number' ? d.productId : 0,
  };
  const name = typeof d.productName === 'string' ? d.productName.trim() : '';
  if (name) out.productName = name;
  if (typeof d.opened === 'boolean') out.opened = d.opened;
  return out;
}

async function listBridgedCmsisDapDevices(timeoutMs = 1500): Promise<AuthorizedCmsisDapDeviceInfo[]> {
  if (typeof BroadcastChannel !== 'function') return [];
  const id = `hid-list-${Date.now()}-${Math.random().toString(36).slice(2, 8)}`;
  return new Promise<AuthorizedCmsisDapDeviceInfo[]>((resolve) => {
    let ch: BroadcastChannel | null = null;
    let settled = false;
    let timer: ReturnType<typeof setTimeout> | undefined;
    const finish = (list: AuthorizedCmsisDapDeviceInfo[]) => {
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
        if (!msg || msg.id !== id || msg.type !== 'hid.listed') return;
        if (!msg.ok || !Array.isArray(msg.devices)) {
          finish([]);
          return;
        }
        const out: AuthorizedCmsisDapDeviceInfo[] = [];
        for (let i = 0; i < msg.devices.length; i++) {
          const raw = msg.devices[i];
          if (!raw || typeof raw !== 'object') continue;
          const item = raw as {
            index?: unknown;
            vendorId?: unknown;
            productId?: unknown;
            productName?: unknown;
            opened?: unknown;
          };
          out.push(
            normalizeAuthorizedCmsisDap(
              {
                index: typeof item.index === 'number' ? item.index : i,
                vendorId: typeof item.vendorId === 'number' ? item.vendorId : 0,
                productId: typeof item.productId === 'number' ? item.productId : 0,
                productName: typeof item.productName === 'string' ? item.productName : undefined,
                opened: typeof item.opened === 'boolean' ? item.opened : undefined,
              },
              i
            )
          );
        }
        finish(out);
      };
      ch.postMessage({ type: 'hid.list', id });
    } catch {
      finish([]);
    }
  });
}

/**
 * 枚举当前环境已授权的 CMSIS-DAP WebHID 设备（不弹窗，安全捕获异常永不抛出）。
 * 支持主线程 `navigator.hid.getDevices()` 与 Worker 桥接 `mambo-hw-bridge` `hid.list`。
 */
export async function listAuthorizedCmsisDapDevices(
  hidImpl?: WebHidListLike
): Promise<AuthorizedCmsisDapDeviceInfo[]> {
  const readFromHid = async (hid: WebHidListLike | undefined): Promise<AuthorizedCmsisDapDeviceInfo[]> => {
    if (!hid || typeof hid.getDevices !== 'function') return [];
    try {
      const devices = await hid.getDevices();
      if (!Array.isArray(devices)) return [];
      return devices.map((d, index) => normalizeAuthorizedCmsisDap(d, index));
    } catch {
      return [];
    }
  };

  if (hidImpl) {
    return readFromHid(hidImpl);
  }

  const nav = globalThis.navigator as {
    hid?: WebHidListLike;
  } | undefined;

  if (nav?.hid && typeof nav.hid.getDevices === 'function') {
    return readFromHid(nav.hid);
  }

  if (typeof BroadcastChannel === 'function') {
    return listBridgedCmsisDapDevices(1500);
  }
  return [];
}

/**
 * Web Worker 内无 `navigator.hid` 时，通过 BroadcastChannel 委托顶层宿主页收发 64B HID 帧。
 */
class BridgedHidDevice implements HidDeviceLike {
  vendorId = 0x0d28;
  productId = 0x0204;
  productName = 'CMSIS-DAP (Bridged)';
  opened = false;
  private readonly sessionId = `hid-${Date.now()}-${Math.random().toString(36).slice(2, 8)}`;
  private readonly channel = new BroadcastChannel(HW_BRIDGE_CHANNEL);
  private readonly listeners = new Set<(event: HidInputReportEventLike) => void>();
  private readonly openOptions?: RequestCmsisDapHidDeviceOptions;

  constructor(options?: RequestCmsisDapHidDeviceOptions) {
    this.openOptions = options;
    this.channel.onmessage = (ev: MessageEvent<Record<string, unknown>>) => {
      const msg = ev.data;
      if (!msg || msg.sessionId !== this.sessionId || msg.type !== 'hid.input') return;
      const bytes =
        msg.data instanceof Uint8Array
          ? msg.data
          : msg.data instanceof ArrayBuffer
            ? new Uint8Array(msg.data)
            : null;
      if (!bytes) return;
      const event: HidInputReportEventLike = {
        reportId: Number(msg.reportId ?? 0),
        data: new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength),
      };
      for (const fn of this.listeners) fn(event);
    };
  }

  async open(): Promise<void> {
    if (this.opened) return;
    const id = `hid-open-${Date.now()}-${Math.random().toString(36).slice(2, 6)}`;
    await new Promise<void>((resolve, reject) => {
      const timer = setTimeout(() => {
        this.channel.removeEventListener('message', onMsg);
        reject(new Error('等待页面授权 CMSIS-DAP 超时，请在页面顶部授权栏点击“授权连接”后重试。'));
      }, 60000);
      const onMsg = (ev: MessageEvent<Record<string, unknown>>) => {
        const msg = ev.data;
        if (!msg || msg.id !== id || msg.type !== 'hid.opened') return;
        clearTimeout(timer);
        this.channel.removeEventListener('message', onMsg);
        if (msg.ok) {
          this.opened = true;
          if (typeof msg.productName === 'string' && msg.productName) {
            this.productName = msg.productName;
          }
          if (typeof msg.vendorId === 'number') this.vendorId = msg.vendorId;
          if (typeof msg.productId === 'number') this.productId = msg.productId;
          resolve();
        } else {
          reject(new Error(String(msg.error || '用户取消了 CMSIS-DAP WebHID 授权')));
        }
      };
      this.channel.addEventListener('message', onMsg);
      const openPayload: Record<string, unknown> = {
        type: 'hid.open',
        id,
        sessionId: this.sessionId,
        filters: [{ usagePage: CMSIS_DAP_USAGE_PAGE }],
        label: 'CMSIS-DAP (WebHID)',
      };
      if (this.openOptions?.forceChooser) {
        openPayload.forceChooser = true;
      }
      if (
        typeof this.openOptions?.preferredIndex === 'number' &&
        Number.isInteger(this.openOptions.preferredIndex) &&
        this.openOptions.preferredIndex >= 0
      ) {
        openPayload.preferredIndex = this.openOptions.preferredIndex;
      }
      if (
        typeof this.openOptions?.preferredProductName === 'string' &&
        this.openOptions.preferredProductName.trim().length > 0
      ) {
        openPayload.preferredProductName = this.openOptions.preferredProductName.trim();
      }
      if (
        typeof this.openOptions?.preferredSerial === 'string' &&
        this.openOptions.preferredSerial.trim().length > 0
      ) {
        openPayload.preferredSerial = this.openOptions.preferredSerial.trim();
      }
      this.channel.postMessage(openPayload);
    });
  }

  async close(): Promise<void> {
    if (this.opened) {
      this.opened = false;
      const id = `hid-close-${Date.now()}-${Math.random().toString(36).slice(2, 6)}`;
      await new Promise<void>((resolve) => {
        let settled = false;
        const finish = () => {
          if (settled) return;
          settled = true;
          clearTimeout(timer);
          this.channel.removeEventListener('message', onMsg);
          resolve();
        };
        const timer = setTimeout(finish, 1000);
        const onMsg = (ev: MessageEvent<Record<string, unknown>>) => {
          const msg = ev.data;
          if (!msg || msg.id !== id || msg.type !== 'hid.closed') return;
          finish();
        };
        this.channel.addEventListener('message', onMsg);
        try {
          this.channel.postMessage({ type: 'hid.close', id, sessionId: this.sessionId });
        } catch {
          finish();
        }
      });
    }
    try {
      this.channel.close();
    } catch {
      // ignore
    }
  }

  async sendReport(reportId: number, data: BufferSource): Promise<void> {
    const view =
      data instanceof ArrayBuffer
        ? new Uint8Array(data.slice(0))
        : new Uint8Array(data.buffer.slice(data.byteOffset, data.byteOffset + data.byteLength));
    this.channel.postMessage({
      type: 'hid.send',
      sessionId: this.sessionId,
      reportId,
      data: view,
    });
  }

  addEventListener(type: 'inputreport', listener: (event: HidInputReportEventLike) => void): void {
    if (type === 'inputreport') this.listeners.add(listener);
  }

  removeEventListener(type: 'inputreport', listener: (event: HidInputReportEventLike) => void): void {
    if (type === 'inputreport') this.listeners.delete(listener);
  }
}

export async function requestCmsisDapHidDevice(
  options?: RequestCmsisDapHidDeviceOptions
): Promise<HidDeviceLike> {
  const nav = globalThis.navigator as {
    hid?: {
      getDevices?(): Promise<HidDeviceLike[]>;
      requestDevice?(opts: { filters: Array<{ usagePage: number }> }): Promise<HidDeviceLike[]>;
    };
  } | undefined;

  const forceChooser = Boolean(options?.forceChooser);
  const preferredIndex =
    typeof options?.preferredIndex === 'number' &&
    Number.isInteger(options.preferredIndex) &&
    options.preferredIndex >= 0
      ? options.preferredIndex
      : undefined;
  const preferredProductName =
    typeof options?.preferredProductName === 'string' && options.preferredProductName.trim().length > 0
      ? options.preferredProductName.trim()
      : undefined;

  if (nav?.hid) {
    if (!forceChooser && typeof nav.hid.getDevices === 'function') {
      const existing = await nav.hid.getDevices();
      if (preferredIndex !== undefined && preferredIndex < existing.length) {
        return existing[preferredIndex];
      }
      if (preferredProductName) {
        const upper = preferredProductName.toUpperCase();
        const byName =
          existing.find((d) => (d.productName ?? '') === preferredProductName) ??
          existing.find((d) => (d.productName ?? '').toUpperCase().includes(upper));
        if (byName) return byName;
      } else {
        const dapCandidates = existing.filter((d) =>
          (d.productName ?? '').toUpperCase().includes('CMSIS-DAP')
        );
        if (dapCandidates.length === 1) {
          return dapCandidates[0];
        }
        if (dapCandidates.length === 0 && existing.length === 1) {
          return existing[0];
        }
        if (typeof nav.hid.requestDevice !== 'function' && existing.length > 0) {
          return dapCandidates[0] ?? existing[0];
        }
      }
    }
    if (typeof nav.hid.requestDevice === 'function') {
      const devices = await nav.hid.requestDevice({ filters: [{ usagePage: CMSIS_DAP_USAGE_PAGE }] });
      if (devices.length === 0) {
        throw new Error('未选择任何 CMSIS-DAP WebHID 设备');
      }
      if (preferredProductName) {
        const upper = preferredProductName.toUpperCase();
        const byName =
          devices.find((d) => (d.productName ?? '') === preferredProductName) ??
          devices.find((d) => (d.productName ?? '').toUpperCase().includes(upper));
        if (byName) return byName;
      }
      return devices.find((d) => (d.productName ?? '').toUpperCase().includes('CMSIS-DAP')) ?? devices[0];
    }
  }
  if (typeof BroadcastChannel === 'function') {
    return new BridgedHidDevice(options);
  }
  throw new Error('当前环境不支持 WebHID，请使用 Chromium 内核浏览器（HTTPS 或 localhost）');
}

function sleep(ms: number): Promise<void> {
  return new Promise((resolve) => setTimeout(resolve, ms));
}

function padToAlignment(src: Uint8Array, align: number): Uint8Array {
  const rem = src.byteLength % align;
  if (rem === 0) return src;
  const out = new Uint8Array(src.byteLength + (align - rem));
  out.fill(0xff);
  out.set(src, 0);
  return out;
}

function getF4Sectors(totalBytes: number, isDualBank2MB: boolean): Array<{ snb: number; index: number; size: number }> {
  const bankSizes = [
    16 * 1024, 16 * 1024, 16 * 1024, 16 * 1024,
    64 * 1024,
    128 * 1024, 128 * 1024, 128 * 1024, 128 * 1024, 128 * 1024, 128 * 1024, 128 * 1024,
  ];
  const all: Array<{ snb: number; index: number; start: number; size: number }> = [];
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
  const end = 0x08000000 + totalBytes;
  return all.filter((s) => s.start < end);
}

/**
 * 纯 TS CMSIS-DAP WebHID 驱动（直接通过 SWD MEM-AP 操纵 RM0090 / RM0468 Flash 寄存器）
 */
export class WebHidCmsisDapDriver {
  private readonly device: HidDeviceLike;
  private readonly rxQueue: DataView[] = [];
  private readonly waiters: Array<{ resolve: (v: DataView) => void; reject: (e: Error) => void }> = [];
  private readonly onInputReport: (ev: HidInputReportEventLike) => void;
  private connected = false;
  private closed = false;
  private _serialNumber?: string;

  constructor(device: HidDeviceLike) {
    this.device = device;
    this.onInputReport = (event: HidInputReportEventLike) => {
      const copy = new Uint8Array(event.data.byteLength);
      copy.set(new Uint8Array(event.data.buffer, event.data.byteOffset, event.data.byteLength));
      const view = new DataView(copy.buffer);
      const waiter = this.waiters.shift();
      if (waiter) waiter.resolve(view);
      else this.rxQueue.push(view);
    };
  }

  public get probeName(): string {
    return (
      this.device.productName?.trim() ||
      `CMSIS-DAP HID (0x${this.device.vendorId.toString(16)}:0x${this.device.productId.toString(16)})`
    );
  }

  public get serialNumber(): string | undefined {
    return this._serialNumber;
  }

  public get productName(): string | undefined {
    const name = this.device.productName?.trim();
    return name ? name : undefined;
  }

  public get isConnected(): boolean {
    return this.connected;
  }

  public async open(): Promise<void> {
    this.closed = false;
    try {
      if (!this.device.opened) {
        await this.device.open();
      }
      this.device.addEventListener('inputreport', this.onInputReport);
    } catch (err) {
      await this.close().catch(() => {});
      throw err;
    }
  }

  public async close(): Promise<void> {
    if (this.connected) {
      await this.dapCommand(new Uint8Array([DAP_DISCONNECT]), 300).catch(() => {});
      this.connected = false;
    }
    this.closed = true;
    this.device.removeEventListener('inputreport', this.onInputReport);
    while (this.waiters.length > 0) {
      this.waiters.shift()?.reject(new Error('WebHID 连接已关闭'));
    }
    this.rxQueue.length = 0;
    if (this.device.opened) {
      await Promise.race([
        this.device.close().catch(() => {}),
        sleep(800),
      ]);
    }
  }

  private async readReport(timeoutMs = 3000): Promise<DataView> {
    const queued = this.rxQueue.shift();
    if (queued) return queued;
    if (this.closed) throw new Error('WebHID 连接已关闭');
    return new Promise<DataView>((resolve, reject) => {
      const timer = setTimeout(() => {
        const idx = this.waiters.findIndex((w) => w.resolve === wrappedResolve);
        if (idx >= 0) this.waiters.splice(idx, 1);
        reject(new Error(`CMSIS-DAP WebHID 响应超时 (${timeoutMs}ms)`));
      }, timeoutMs);
      const wrappedResolve = (v: DataView) => {
        clearTimeout(timer);
        resolve(v);
      };
      const wrappedReject = (e: Error) => {
        clearTimeout(timer);
        reject(e);
      };
      this.waiters.push({ resolve: wrappedResolve, reject: wrappedReject });
    });
  }

  private async dapCommand(payload: Uint8Array, timeoutMs = 3000): Promise<Uint8Array> {
    const packet = new Uint8Array(HID_PACKET_SIZE);
    packet.set(payload.subarray(0, HID_PACKET_SIZE), 0);
    await this.device.sendReport(0, packet);
    const view = await this.readReport(timeoutMs);
    return new Uint8Array(view.buffer, view.byteOffset, view.byteLength);
  }

  /**
   * 发送标准 CMSIS-DAP `DAP_Info (0x00)` 命令并解码字符串响应。
   * 常用 infoId：`0x02` Product Name、`0x03` Serial Number、`0x04` Firmware Version。
   */
  public async readDapInfoString(infoId: number, timeoutMs = 1500): Promise<string> {
    const resp = await this.dapCommand(new Uint8Array([CMD_DAP_INFO, infoId & 0xff]), timeoutMs);
    if (resp.byteLength < 2 || resp[0] !== CMD_DAP_INFO) {
      return '';
    }
    const len = resp[1];
    if (len === 0) {
      return '';
    }
    const raw = resp.subarray(2, Math.min(2 + len, resp.byteLength));
    const nulIdx = raw.indexOf(0);
    const effective = nulIdx >= 0 ? raw.subarray(0, nulIdx) : raw;
    return textDecoder.decode(effective).trim();
  }

  /**
   * 读取并缓存 CMSIS-DAP 序列号（`DAP_Info(0x00, 0x03)`），失败或不支持时返回 `undefined` 且不抛错。
   */
  public async readSerialNumber(): Promise<string | undefined> {
    try {
      const sn = await this.readDapInfoString(DAP_INFO_ID_SERIAL, 800);
      if (sn) {
        this._serialNumber = sn;
        return sn;
      }
      return undefined;
    } catch {
      return undefined;
    }
  }

  public async connectSwd(clockHz = 4_000_000): Promise<void> {
    const conn = await this.dapCommand(new Uint8Array([DAP_CONNECT, DAP_PORT_SWD]));
    if (conn[0] !== DAP_CONNECT || conn[1] !== DAP_PORT_SWD) {
      throw new Error(`DAP_Connect(SWD) 失败: resp=[0x${conn[0]?.toString(16)}, 0x${conn[1]?.toString(16)}]`);
    }
    this.connected = true;

    // 设置 SWJ 时钟
    const clkCmd = new Uint8Array(5);
    clkCmd[0] = DAP_SWJ_CLOCK;
    new DataView(clkCmd.buffer).setUint32(1, clockHz, true);
    const clkResp = await this.dapCommand(clkCmd);
    if (clkResp[1] !== DAP_OK) {
      throw new Error(`DAP_SWJ_Clock(${clockHz}Hz) 失败`);
    }

    // 配置 Transfer 重试次数与空闲周期
    await this.dapCommand(new Uint8Array([DAP_TRANSFER_CONFIGURE, 0, 100, 0, 0, 0]));

    // 发送标准 JTAG-to-SWD 切换序列 (51x1 + 0xE79E + 51x1 + 16x0)
    const seq = new Uint8Array([
      DAP_SWJ_SEQUENCE,
      136,
      0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
      0x9e, 0xe7,
      0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
      0x00, 0x00,
    ]);
    await this.dapCommand(seq);

    // 清除粘性错误并上电调试域 (CDBGPWRUPREQ | CSYSPWRUPREQ)
    await this.dpWrite(DP_IDCODE_CTRL, 0x1e);
    await this.dpWrite(DP_SELECT, 0x00);
    await this.dpWrite(DP_CTRL_STAT, 0x50000000);
    for (let i = 0; i < 20; i++) {
      const stat = await this.dpRead(DP_CTRL_STAT);
      if (((stat & 0xa0000000) >>> 0) === 0xa0000000) {
        if (!this._serialNumber) {
          await this.readSerialNumber().catch(() => undefined);
        }
        return;
      }
      await sleep(5);
    }
    throw new Error('SWD 调试电源域上电超时 (CTRL/STAT 未置位 CDBGPWRUPACK/CSYSPWRUPACK)');
  }

  private async transferSingle(req: number, writeVal?: number): Promise<number> {
    const isRead = (req & REQ_DP_READ) !== 0;
    const cmd = new Uint8Array(isRead ? 4 : 8);
    cmd[0] = DAP_TRANSFER;
    cmd[1] = 0x00; // DAP index
    cmd[2] = 0x01; // 1 transfer
    cmd[3] = req;
    if (!isRead) {
      new DataView(cmd.buffer).setUint32(4, (writeVal ?? 0) >>> 0, true);
    }

    for (let attempt = 0; attempt < 10; attempt++) {
      const resp = await this.dapCommand(cmd);
      const status = resp[2];
      if (status === DAP_TRANSFER_OK) {
        if (!isRead) return 0;
        return new DataView(resp.buffer, resp.byteOffset, resp.byteLength).getUint32(3, true);
      }
      if (status === DAP_TRANSFER_WAIT) {
        await sleep(2);
        continue;
      }
      throw new Error(`CMSIS-DAP SWD 传输失败: req=0x${req.toString(16)}, status=0x${status?.toString(16)}`);
    }
    throw new Error('CMSIS-DAP SWD 传输持续返回 WAIT');
  }

  private dpRead(addr: number): Promise<number> {
    return this.transferSingle(REQ_DP_READ | (addr & 0x0c));
  }

  private dpWrite(addr: number, value: number): Promise<void> {
    return this.transferSingle(REQ_DP_WRITE | (addr & 0x0c), value).then(() => undefined);
  }

  private async apRead(addr: number): Promise<number> {
    await this.transferSingle(REQ_AP_ACCESS | REQ_DP_READ | (addr & 0x0c));
    return this.dpRead(DP_RDBUFF);
  }

  private apWrite(addr: number, value: number): Promise<void> {
    return this.transferSingle(REQ_AP_ACCESS | REQ_DP_WRITE | (addr & 0x0c), value).then(() => undefined);
  }

  private blockSupported = true;

  // Read only ordinary RAM here. Replaying a partial WAIT against an MMIO
  // register could consume data twice. CMSIS-DAP drains posted AP reads itself.
  private async readSram(addr: number, length: number): Promise<Uint8Array> {
    const out = new Uint8Array(length);
    const read = REQ_AP_ACCESS | REQ_DP_READ | AP_DRW;
    let continuation = false;
    let waits = 0;
    for (let offset = 0; offset < length;) {
      const at = addr + offset;
      // Both response formats fit 15 words. TAR may wrap every 1 KiB.
      const bytes = Math.min(length - offset, 0x400 - (at & 1023), HID_PACKET_SIZE - 4);
      const words = bytes / 4;
      const block = continuation && this.blockSupported && (at & 1023) !== 0;
      let cmd: Uint8Array;
      if (block) {
        cmd = Uint8Array.of(DAP_TRANSFER_BLOCK, 0, words, 0, read);
      } else {
        // Set CSW and TAR in the same report as the first DRW reads.
        cmd = new Uint8Array(13 + words);
        const view = new DataView(cmd.buffer);
        cmd[0] = DAP_TRANSFER;
        cmd[2] = words + 2;
        cmd[3] = REQ_AP_ACCESS | AP_CSW;
        view.setUint32(4, CSW_32BIT_AUTOINC, true);
        cmd[8] = REQ_AP_ACCESS | AP_TAR;
        view.setUint32(9, at, true);
        cmd.fill(read, 13);
      }
      const resp = await this.dapCommand(cmd);
      if (block && resp[0] === 0xff) {
        this.blockSupported = false;
        continue;
      }
      const header = block ? 4 : 3;
      if (resp[0] !== cmd[0] || resp.length < header) throw new Error('Invalid CMSIS-DAP SRAM response');
      const status = resp[header - 1];
      if (status === DAP_TRANSFER_WAIT && ++waits < 10) {
        continuation = false;
        await sleep(2);
        continue;
      }
      const count = block ? resp[1] | (resp[2] << 8) : resp[1];
      if (status !== DAP_TRANSFER_OK || count !== words + (block ? 0 : 2) || resp.length < header + bytes) {
        throw new Error('CMSIS-DAP SRAM read failed @0x' + at.toString(16) + ' status=' + status + ' count=' + count);
      }
      out.set(resp.subarray(header, header + bytes), offset);
      offset += bytes;
      waits = 0;
      continuation = true;
    }
    return out;
  }

  public async readMemU32(addr: number): Promise<number> {
    if (!(addr & 3) && isAddressInSram(addr, 4)) {
      return new DataView((await this.readSram(addr, 4)).buffer).getUint32(0, true);
    }
    await this.apWrite(AP_CSW, CSW_32BIT_AUTOINC);
    await this.apWrite(AP_TAR, addr >>> 0);
    return this.apRead(AP_DRW);
  }

  public async writeMemU32(addr: number, value: number): Promise<void> {
    await this.apWrite(AP_CSW, CSW_32BIT_AUTOINC);
    await this.apWrite(AP_TAR, addr >>> 0);
    await this.apWrite(AP_DRW, value >>> 0);
  }

  public async readMem32Block(addr: number, length: number): Promise<Uint8Array> {
    if ((addr & 3) !== 0 || (length & 3) !== 0) {
      throw new Error('readMem32Block 必须 4 字节对齐');
    }
    if (isAddressInSram(addr, length)) return this.readSram(addr, length);
    const out = new Uint8Array(length);
    const dv = new DataView(out.buffer);
    await this.apWrite(AP_CSW, CSW_32BIT_AUTOINC);
    let offset = 0;
    while (offset < length) {
      const curAddr = (addr + offset) >>> 0;
      const pageRemain = 0x400 - (curAddr & 0x3ff);
      const span = Math.min(pageRemain, length - offset);
      await this.apWrite(AP_TAR, curAddr);
      for (let i = 0; i < span; i += 4) {
        const word = await this.apRead(AP_DRW);
        dv.setUint32(offset + i, word, true);
      }
      offset += span;
    }
    return out;
  }

  public async writeMem32Block(addr: number, data: Uint8Array): Promise<void> {
    if ((addr & 3) !== 0 || (data.byteLength & 3) !== 0) {
      throw new Error('writeMem32Block 必须 4 字节对齐');
    }
    const dv = new DataView(data.buffer, data.byteOffset, data.byteLength);
    await this.apWrite(AP_CSW, CSW_32BIT_AUTOINC);
    let offset = 0;
    while (offset < data.byteLength) {
      const curAddr = (addr + offset) >>> 0;
      const pageRemain = 0x400 - (curAddr & 0x3ff);
      const span = Math.min(pageRemain, data.byteLength - offset);
      await this.apWrite(AP_TAR, curAddr);
      for (let i = 0; i < span; i += 4) {
        await this.apWrite(AP_DRW, dv.getUint32(offset + i, true));
      }
      offset += span;
    }
  }

  private async haltCore(): Promise<void> {
    await this.writeMemU32(DHCSR_ADDR, DHCSR_DBGKEY | DHCSR_C_DEBUGEN | DHCSR_C_HALT);
    for (let i = 0; i < 40; i++) {
      if ((await this.readMemU32(DHCSR_ADDR)) & DHCSR_S_HALT) return;
      await sleep(10);
    }
    throw new Error('Cortex-M 内核停机超时');
  }

  private async waitF4Ready(timeoutMs = 5000): Promise<void> {
    const deadline = Date.now() + timeoutMs;
    while (Date.now() < deadline) {
      const sr = await this.readMemU32(F4_FLASH_SR);
      if ((sr & F4_SR_BSY) === 0) {
        if ((sr & F4_SR_ERRORS) !== 0) {
          throw new Error(`STM32F4 Flash 错误 (RM0090 FLASH_SR=0x${sr.toString(16)})`);
        }
        return;
      }
      await sleep(5);
    }
    throw new Error('STM32F4 Flash 操作超时');
  }

  private async waitH7Ready(timeoutMs = 6000): Promise<void> {
    const deadline = Date.now() + timeoutMs;
    while (Date.now() < deadline) {
      const sr = await this.readMemU32(H7_FLASH_SR1);
      if ((sr & (H7_SR_BSY | H7_SR_WBNE | H7_SR_QW)) === 0) {
        if ((sr & H7_SR_ERRORS) !== 0) {
          throw new Error(`STM32H7 Flash 错误 (RM0468 FLASH_SR1=0x${sr.toString(16)})`);
        }
        return;
      }
      await sleep(5);
    }
    throw new Error('STM32H7 Flash 操作超时');
  }

  private async programF4(board: BoardSpec, bin: Uint8Array, onProgress?: (ev: FlashProgressEvent) => void): Promise<void> {
    const padded = padToAlignment(bin, 4);
    const isDualBank = board.expectedDevId === 0x419 && board.flashSizeBytes >= 2 * 1024 * 1024;
    const sectors = getF4Sectors(padded.byteLength, isDualBank);

    await this.writeMemU32(F4_FLASH_KEYR, FLASH_KEY1);
    await this.writeMemU32(F4_FLASH_KEYR, FLASH_KEY2);
    if ((await this.readMemU32(F4_FLASH_CR)) & F4_CR_LOCK) {
      throw new Error('RM0090 FLASH_CR 解锁失败');
    }

    try {
      await this.writeMemU32(F4_FLASH_SR, F4_SR_CLEAR_MASK);
      for (let i = 0; i < sectors.length; i++) {
        const s = sectors[i];
        onProgress?.({
          phase: 'erasing',
          percent: Math.round(((i + 0.5) / sectors.length) * 30),
          message: `擦除 F4 Sector ${s.index} (${s.size / 1024}KB)...`,
        });
        await this.writeMemU32(F4_FLASH_CR, F4_CR_SER | F4_CR_PSIZE_32 | (s.snb << 3));
        await this.writeMemU32(F4_FLASH_CR, F4_CR_SER | F4_CR_PSIZE_32 | (s.snb << 3) | F4_CR_STRT);
        await this.waitF4Ready();
      }

      await this.writeMemU32(F4_FLASH_CR, F4_CR_PG | F4_CR_PSIZE_32);
      const dv = new DataView(padded.buffer, padded.byteOffset, padded.byteLength);
      for (let offset = 0; offset < padded.byteLength; offset += 4) {
        await this.writeMemU32(board.flashBase + offset, dv.getUint32(offset, true));
        await this.waitF4Ready(1000);
        if (offset % 256 === 0 || offset + 4 >= padded.byteLength) {
          const done = Math.min(offset + 4, padded.byteLength);
          onProgress?.({
            phase: 'programming',
            percent: 30 + Math.round((done / padded.byteLength) * 50),
            message: `写入 F4 Flash: ${done} / ${padded.byteLength} 字节`,
          });
        }
      }
      await this.writeMemU32(F4_FLASH_CR, 0);
    } finally {
      await this.writeMemU32(F4_FLASH_CR, F4_CR_LOCK).catch(() => {});
    }
  }

  private async programH7(board: BoardSpec, bin: Uint8Array, onProgress?: (ev: FlashProgressEvent) => void): Promise<void> {
    const padded = padToAlignment(bin, 32);
    const sectorCount = Math.ceil(padded.byteLength / (128 * 1024));

    await this.writeMemU32(H7_FLASH_KEYR1, FLASH_KEY1);
    await this.writeMemU32(H7_FLASH_KEYR1, FLASH_KEY2);
    if ((await this.readMemU32(H7_FLASH_CR1)) & H7_CR_LOCK) {
      throw new Error('RM0468 FLASH_CR1 解锁失败');
    }

    try {
      await this.writeMemU32(H7_FLASH_CCR1, H7_CCR_CLEAR_ALL);
      for (let sn = 0; sn < sectorCount; sn++) {
        onProgress?.({
          phase: 'erasing',
          percent: Math.round(((sn + 0.5) / sectorCount) * 30),
          message: `擦除 H7 Sector ${sn} (128KB)...`,
        });
        const cr = H7_CR_SER | H7_CR_PSIZE_32 | ((sn & 0x07) << 8);
        await this.writeMemU32(H7_FLASH_CR1, cr);
        await this.writeMemU32(H7_FLASH_CR1, cr | H7_CR_START);
        await this.waitH7Ready();
      }

      await this.writeMemU32(H7_FLASH_CR1, H7_CR_PG | H7_CR_PSIZE_32);
      for (let offset = 0; offset < padded.byteLength; offset += 32) {
        await this.writeMem32Block(board.flashBase + offset, padded.subarray(offset, offset + 32));
        await this.waitH7Ready(1000);
        const done = Math.min(offset + 32, padded.byteLength);
        if (offset % 1024 === 0 || done >= padded.byteLength) {
          onProgress?.({
            phase: 'programming',
            percent: 30 + Math.round((done / padded.byteLength) * 50),
            message: `写入 H7 Flash: ${done} / ${padded.byteLength} 字节`,
          });
        }
      }
      await this.writeMemU32(H7_FLASH_CR1, H7_CR_PG | H7_CR_PSIZE_32 | H7_CR_FW);
      await this.waitH7Ready(1000);
      await this.writeMemU32(H7_FLASH_CR1, 0);
    } finally {
      await this.writeMemU32(H7_FLASH_CR1, H7_CR_LOCK).catch(() => {});
    }
  }

  public async probeIdentify(expectedBoard: BoardSpec): Promise<ProbeCheckResult> {
    await this.open();
    try {
      await this.connectSwd();
      const idcodeRaw = await this.readMemU32(expectedBoard.dbgmcuIdcodeAddr);
      const devId = idcodeRaw & 0x0fff;
      const matched = devId === expectedBoard.expectedDevId;
      const detectedChipName = chipNameFromDevId(devId);
      return {
        connected: true,
        transport: 'webhid-cmsis-dap',
        probeName: this.probeName,
        idcodeRaw,
        devId,
        matchedBoard: matched,
        detectedChipName,
        message: matched
          ? `CMSIS-DAP 已识别 ${detectedChipName} (IDCODE=0x${idcodeRaw.toString(16)})`
          : `芯片不匹配：实测 ${detectedChipName} (0x${devId.toString(16)})，期望 ${expectedBoard.mcu}`,
      };
    } finally {
      await this.close();
    }
  }

  /**
   * 通过 SWD MEM-AP 直接操纵 RM0090 / RM0468 公开寄存器擦写并按需 100% 校验与复位
   */
  public async flashBinary(
    board: BoardSpec,
    bin: Uint8Array,
    onProgress?: (ev: FlashProgressEvent) => void,
    options?: { swdSpeedKhz?: number; verify?: boolean; reset?: boolean; expectedSerial?: string }
  ): Promise<void> {
    if (bin.byteLength === 0) throw new Error('待烧录固件镜像为空');
    if (bin.byteLength > board.flashSizeBytes) {
      throw new Error(`固件大小 (${bin.byteLength}B) 超出 ${board.mcu} Flash 容量 (${board.flashSizeBytes}B)`);
    }

    const explicitKhz =
      options?.swdSpeedKhz !== undefined && Number.isFinite(options.swdSpeedKhz) && options.swdSpeedKhz > 0
        ? options.swdSpeedKhz
        : undefined;
    const clockHz = explicitKhz ? Math.round(explicitKhz * 1000) : 4_000_000;
    const verify = options?.verify !== false;
    const reset = options?.reset !== false;
    const speedLabel = explicitKhz
      ? explicitKhz >= 1000
        ? `${Number((explicitKhz / 1000).toFixed(2))} MHz`
        : `${Math.round(explicitKhz)} kHz`
      : '4 MHz';

    onProgress?.({ phase: 'connecting', percent: 0, message: `连接 ${this.probeName} (SWD ${speedLabel})...` });
    await this.open();
    try {
      await this.connectSwd(clockHz);
      if (options?.expectedSerial && this.serialNumber !== options.expectedSerial) {
        throw new Error('CMSIS-DAP 序列号发生变化，已取消烧录');
      }
      onProgress?.({ phase: 'checking_id', percent: 5, message: `校验 DBGMCU_IDCODE (SWD ${speedLabel})...` });
      const idcodeRaw = await this.readMemU32(board.dbgmcuIdcodeAddr);
      const devId = idcodeRaw & 0x0fff;
      if (devId !== board.expectedDevId) {
        throw new Error(`芯片不匹配：实测 0x${devId.toString(16)}，期望 0x${board.expectedDevId.toString(16)}`);
      }

      onProgress?.({ phase: 'halting', percent: 8, message: '暂停内核...' });
      await this.haltCore();

      if (board.family === 'stm32f4') {
        await this.programF4(board, bin, onProgress);
      } else {
        await this.programH7(board, bin, onProgress);
      }

      if (verify) {
        const verifyLen = (bin.byteLength + 3) & ~3;
        const readBack = await this.readMem32Block(board.flashBase, verifyLen);
        for (let i = 0; i < bin.byteLength; i++) {
          if (readBack[i] !== bin[i]) {
            throw new Error(`CMSIS-DAP 回读校验失败 @ 0x${(board.flashBase + i).toString(16)}`);
          }
        }
        onProgress?.({ phase: 'verifying', percent: 95, message: `100% 回读校验通过 (${bin.byteLength}B)` });
      } else {
        onProgress?.({ phase: 'verifying', percent: 95, message: '已跳过回读校验 (--no-verify)' });
      }

      if (reset) {
        onProgress?.({ phase: 'resetting', percent: 97, message: '软复位目标板...' });
        await this.writeMemU32(AIRCR_ADDR, AIRCR_SYSRESETREQ);
      } else {
        onProgress?.({ phase: 'resetting', percent: 97, message: '已保持停核未复位 (--no-reset)' });
      }

      const doneSuffix = [
        verify ? '100% 校验' : '已跳过校验',
        reset ? '已复位运行' : '保持停核',
      ].join(' / ');
      onProgress?.({ phase: 'done', percent: 100, message: `烧录成功 (${bin.byteLength} 字节，${doneSuffix})` });
    } finally {
      await this.close();
    }
  }

  /** 读取并解码 Cortex-M4/M7 CFSR / HFSR / MMFAR / BFAR 异常寄存器 */
  public async readFaultDiagnostics(swdSpeedKhz?: number): Promise<CortexMFaultReport> {
    const clockHz =
      swdSpeedKhz !== undefined && Number.isFinite(swdSpeedKhz) && swdSpeedKhz > 0
        ? Math.round(swdSpeedKhz * 1000)
        : 4_000_000;
    await this.open();
    try {
      await this.connectSwd(clockHz);
      const cfsr = await this.readMemU32(CORTEX_M_FAULT_REGS.CFSR);
      const hfsr = await this.readMemU32(CORTEX_M_FAULT_REGS.HFSR);
      const mmfar = await this.readMemU32(CORTEX_M_FAULT_REGS.MMFAR);
      const bfar = await this.readMemU32(CORTEX_M_FAULT_REGS.BFAR);
      return decodeCortexMFaults(cfsr, hfsr, mmfar, bfar);
    } finally {
      await this.close();
    }
  }

  /** 读写目标板 SRAM 标量符号（强制校验 STM32F4/H7 合法 SRAM 区间） */
  public async readWriteMemorySymbol(
    addr: number,
    type: MemoryScalarType,
    value?: number,
    regions: readonly SramRegion[] = ALL_STM32_SRAM_REGIONS
  ): Promise<number> {
    const size = type === 'u8' || type === 'i8' ? 1 : type === 'u16' || type === 'i16' ? 2 : 4;
    if (!isAddressInSram(addr, size, regions)) {
      throw new Error(
        `SRAM 地址越界拦截：0x${(addr >>> 0).toString(16).padStart(8, '0')} (len=${size}) 未落在 STM32F4/H7 合法 SRAM 区间`
      );
    }
    const alignedAddr = (addr & ~3) >>> 0;
    const laneOffset = addr & 3;
    const readSpan = laneOffset + size > 4 ? 8 : 4;
    if (!isAddressInSram(alignedAddr, readSpan, regions)) {
      throw new Error(
        `SRAM 对齐读写越界拦截：0x${alignedAddr.toString(16).padStart(8, '0')} (len=${readSpan})`
      );
    }
    await this.open();
    try {
      await this.connectSwd();
      const raw = await this.readMem32Block(alignedAddr, readSpan);
      const dv = new DataView(raw.buffer, raw.byteOffset, raw.byteLength);
      if (value !== undefined) {
        switch (type) {
          case 'u8': dv.setUint8(laneOffset, value); break;
          case 'i8': dv.setInt8(laneOffset, value); break;
          case 'u16': dv.setUint16(laneOffset, value, true); break;
          case 'i16': dv.setInt16(laneOffset, value, true); break;
          case 'u32': dv.setUint32(laneOffset, value >>> 0, true); break;
          case 'i32': dv.setInt32(laneOffset, value | 0, true); break;
          case 'f32': dv.setFloat32(laneOffset, value, true); break;
        }
        await this.writeMem32Block(alignedAddr, raw);
        return value;
      }
      switch (type) {
        case 'u8': return dv.getUint8(laneOffset);
        case 'i8': return dv.getInt8(laneOffset);
        case 'u16': return dv.getUint16(laneOffset, true);
        case 'i16': return dv.getInt16(laneOffset, true);
        case 'u32': return dv.getUint32(laneOffset, true);
        case 'i32': return dv.getInt32(laneOffset, true);
        case 'f32': return dv.getFloat32(laneOffset, true);
      }
    } finally {
      await this.close();
    }
  }

  /** 控制目标内核：reset / halt / resume */
  public async controlTarget(action: 'reset' | 'halt' | 'resume'): Promise<void> {
    await this.open();
    try {
      await this.connectSwd();
      if (action === 'reset') {
        await this.writeMemU32(AIRCR_ADDR, AIRCR_SYSRESETREQ);
      } else if (action === 'halt') {
        await this.haltCore();
      } else {
        await this.writeMemU32(DHCSR_ADDR, DHCSR_DBGKEY | DHCSR_C_DEBUGEN);
      }
    } finally {
      await this.close();
    }
  }
}
