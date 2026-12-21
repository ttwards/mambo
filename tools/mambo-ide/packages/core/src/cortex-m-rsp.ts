// SPDX-License-Identifier: Apache-2.0
/**
 * 纯 TypeScript ARMv7-M (Cortex-M4 / Cortex-M7) 硬件调试核心与 GDB RSP 服务端
 *
 * 通过统一抽象 `CortexMSwdTransport` 透明驱动：
 * - WebUSB ST-Link (`WebUsbStLinkDriver`)
 * - WebHID CMSIS-DAP (`WebHidCmsisDapDriver`)
 *
 * 完整支持：
 * - DHCSR / DEMCR / DCRSR / DCRDR 核心停机、屏蔽中断单步、复位停机与寄存器读写
 * - DBGMCU 自动冻结 TIM / WWDG / IWDG（机器人防飞车保护）
 * - FPB v1 (Cortex-M4) 与 FPB v2 (Cortex-M7) 硬件断点管理
 * - DWT 硬件读/写/访问观察点管理
 * - GDB Remote Serial Protocol (RSP) 完整状态机、target.xml、memory-map.xml、monitor 命令
 * - 共享 SWD 串行互斥锁，供 SVD 外设视图安全并发读取外设寄存器
 */

import {
  decodeZephyrThreadState,
  resolveZephyrKernelLayout,
  type ZephyrKernelLayout,
} from './swd-profiler.ts';
import { BOARD_SPECS, textDecoder, textEncoder, type BoardSpec, type SupportedBoardId } from './types.ts';
import type { WebHidCmsisDapDriver } from './webhid-cmsis-dap.ts';
import {
  CORTEX_M_FAULT_REGS,
  decodeCortexMFaults,
  stlinkKhzToSwdDivisor,
  type CortexMFaultReport,
  type WebUsbStLinkDriver,
} from './webusb-stlink.ts';

// ==================== ARMv7-M CoreSight 调试寄存器常量 ====================

export const CORTEX_M_DEBUG_REGS = {
  // Core Debug (SCS)
  DHCSR: 0xe000edf0,
  DCRSR: 0xe000edf4,
  DCRDR: 0xe000edf8,
  DEMCR: 0xe000edfc,
  AIRCR: 0xe000ed0c,
  DFSR: 0xe000ed30,
  // Flash Patch and Breakpoint Unit (FPB)
  FP_CTRL: 0xe0002000,
  FP_REMAP: 0xe0002004,
  FP_COMP0: 0xe0002008,
  // Data Watchpoint and Trace Unit (DWT)
  DWT_CTRL: 0xe0001000,
  DWT_COMP0: 0xe0001020,
  DWT_MASK0: 0xe0001024,
  DWT_FUNCTION0: 0xe0001028,
  // STM32F4 DBGMCU 冻结定时器/看门狗 (RM0090)
  DBGMCU_F4_APB1_FZ: 0xe0042008,
  DBGMCU_F4_APB2_FZ: 0xe004200c,
  // STM32H7 DBGMCU 冻结定时器/看门狗 (RM0468)
  DBGMCU_H7_APB3FZ1: 0x5c001034,
  DBGMCU_H7_APB1LFZ1: 0x5c00103c,
  DBGMCU_H7_APB2FZ1: 0x5c00104c,
  DBGMCU_H7_APB4FZ1: 0x5c001054,
} as const;

// DHCSR 位域
export const DHCSR_DBGKEY = 0xa05f0000;
export const DHCSR_C_DEBUGEN = 1 << 0;
export const DHCSR_C_HALT = 1 << 1;
export const DHCSR_C_STEP = 1 << 2;
export const DHCSR_C_MASKINTS = 1 << 3;
export const DHCSR_S_REGRDY = 1 << 16;
export const DHCSR_S_HALT = 1 << 17;
export const DHCSR_S_SLEEP = 1 << 18;
export const DHCSR_S_LOCKUP = 1 << 19;

// DCRSR 位域
const DCRSR_REGWnR = 1 << 16;

// DEMCR 位域
export const DEMCR_VC_CORERESET = 1 << 0;
export const DEMCR_TRCENA = 1 << 24;

// AIRCR 软复位命令字
export const AIRCR_SYSRESETREQ = 0x05fa0004;

// DFSR 位域
export const DFSR_HALTED = 1 << 0;
export const DFSR_BKPT = 1 << 1;
export const DFSR_DWTTRAP = 1 << 2;
export const DFSR_VCATCH = 1 << 3;
export const DFSR_EXTERNAL = 1 << 4;
const DFSR_CLEAR_ALL = DFSR_HALTED | DFSR_BKPT | DFSR_DWTTRAP | DFSR_VCATCH | DFSR_EXTERNAL;

// FPB 位域
const FP_CTRL_ENABLE_KEY = 0x00000003; // KEY (bit1) | ENABLE (bit0)
const FP_COMP_ENABLE = 0x00000001;
const FP_COMP_REPLACE_LOWER = 0x40000000; // FPB v1: 断点在低半字 (addr & 2) === 0
const FP_COMP_REPLACE_UPPER = 0x80000000; // FPB v1: 断点在高半字 (addr & 2) !== 0

// DWT 位域 (ARMv7-M DWT_FUNCTION[3:0])
const DWT_FUNC_DISABLED = 0x0;
const DWT_FUNC_DATA_RO = 0x5; // 读观察点 (Z3)
const DWT_FUNC_DATA_WO = 0x6; // 写观察点 (Z2)
const DWT_FUNC_DATA_RW = 0x7; // 读写观察点 (Z4)
const DWT_FUNC_MATCHED = 1 << 24;

// STM32 DBGMCU 冻结位掩码（冻结全部 TIM + WWDG + IWDG，防止停核后电机失控或看门狗复位）
// F4 APB1: TIM2..TIM7 (0..5), TIM12..TIM14 (6..8), RTC (10), WWDG (11), IWDG (12)
const F4_APB1_FREEZE_MASK = 0x00001dff;
// F4 APB2: TIM1 (0), TIM8 (1), TIM9 (16), TIM10 (17), TIM11 (18)
const F4_APB2_FREEZE_MASK = 0x00070003;
// H7 APB3FZ1: WWDG1 (6)
const H7_APB3_FREEZE_MASK = 1 << 6;
// H7 APB1LFZ1: TIM2..TIM7 (0..5), TIM12..TIM14 (6..8), LPTIM1 (9)
const H7_APB1L_FREEZE_MASK = 0x000003ff;
// H7 APB2FZ1: TIM1 (0), TIM8 (1), TIM15 (16), TIM16 (17), TIM17 (18)
const H7_APB2_FREEZE_MASK = 0x00070003;
// H7 APB4FZ1: LPTIM2..5 (9..12), RTC (16), IWDG1 (18)
const H7_APB4_FREEZE_MASK = 0x00051e00;

// ARMv7-M 核心寄存器 DCRSR 选择编号
export const CORTEX_M_REG_NAMES = [
  'r0', 'r1', 'r2', 'r3', 'r4', 'r5', 'r6', 'r7',
  'r8', 'r9', 'r10', 'r11', 'r12', 'sp', 'lr', 'pc', 'xpsr',
] as const;

export const CORTEX_M_EXTRA_REG_SEL = {
  MSP: 17,
  PSP: 18,
  SPECIAL: 20, // [7:0]=PRIMASK, [15:8]=BASEPRI, [23:16]=FAULTMASK, [31:24]=CONTROL
} as const;

const VALID_SINGLE_REG_SELS = new Set<number>([
  0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 20,
]);

// ==================== 统一 SWD 传输抽象与探针适配器 ====================

export interface CortexMSwdTransport {
  readonly probeName: string;
  readU32(addr: number): Promise<number>;
  writeU32(addr: number, value: number): Promise<void>;
  readMem32(addr: number, length: number): Promise<Uint8Array>;
  writeMem32(addr: number, data: Uint8Array): Promise<void>;
  close?(): Promise<void>;
}

/** 将 WebUSB ST-Link 驱动适配为统一 SWD 调试传输层（支持按需透传 SWD 频率） */
export function createStLinkDebugTransport(
  driver: WebUsbStLinkDriver,
  swdSpeedKhz?: number
): CortexMSwdTransport {
  let swdReady = swdSpeedKhz === undefined;
  const ensureSwd = async (): Promise<void> => {
    if (swdReady) return;
    swdReady = true;
    if (!driver.isDebugMode && typeof driver.enterSwd === 'function') {
      const explicitKhz = swdSpeedKhz && swdSpeedKhz > 0 ? swdSpeedKhz : undefined;
      await driver.enterSwd(stlinkKhzToSwdDivisor(explicitKhz), explicitKhz);
    }
  };
  return {
    get probeName(): string {
      return driver.probeName;
    },
    async readU32(addr: number): Promise<number> {
      await ensureSwd();
      return driver.readU32(addr >>> 0);
    },
    async writeU32(addr: number, value: number): Promise<void> {
      await ensureSwd();
      return driver.writeU32(addr >>> 0, value >>> 0);
    },
    async readMem32(addr: number, length: number): Promise<Uint8Array> {
      await ensureSwd();
      return driver.readMem32(addr >>> 0, length);
    },
    async writeMem32(addr: number, data: Uint8Array): Promise<void> {
      await ensureSwd();
      return driver.writeMem32(addr >>> 0, data);
    },
    close(): Promise<void> {
      return driver.close();
    },
  };
}

/** 将 WebHID CMSIS-DAP 驱动适配为统一 SWD 调试传输层（支持按需透传 SWD 频率） */
export function createCmsisDapDebugTransport(
  driver: WebHidCmsisDapDriver,
  swdSpeedKhz?: number
): CortexMSwdTransport {
  let swdReady = swdSpeedKhz === undefined;
  const ensureSwd = async (): Promise<void> => {
    if (swdReady) return;
    swdReady = true;
    if (!driver.isConnected && typeof driver.connectSwd === 'function') {
      const clockHz = swdSpeedKhz && swdSpeedKhz > 0 ? Math.round(swdSpeedKhz * 1000) : 4_000_000;
      await driver.connectSwd(clockHz);
    }
  };
  return {
    get probeName(): string {
      return driver.probeName;
    },
    async readU32(addr: number): Promise<number> {
      await ensureSwd();
      return driver.readMemU32(addr >>> 0);
    },
    async writeU32(addr: number, value: number): Promise<void> {
      await ensureSwd();
      return driver.writeMemU32(addr >>> 0, value >>> 0);
    },
    async readMem32(addr: number, length: number): Promise<Uint8Array> {
      await ensureSwd();
      return driver.readMem32Block(addr >>> 0, length);
    },
    async writeMem32(addr: number, data: Uint8Array): Promise<void> {
      await ensureSwd();
      return driver.writeMem32Block(addr >>> 0, data);
    },
    close(): Promise<void> {
      return driver.close();
    },
  };
}

// ==================== 公共数据结构 ====================

export type WatchpointType = 'write' | 'read' | 'access';

export interface WatchpointSlot {
  readonly index: number;
  readonly type: WatchpointType;
  readonly addr: number;
  readonly kind: number;
}

export interface CortexMAttachInfo {
  readonly board: BoardSpec;
  readonly probeName: string;
  readonly fpbRev: number;
  readonly fpbNumCode: number;
  readonly dwtNumComp: number;
  readonly halted: boolean;
}

export type CortexMHaltReason = 'hwbreak' | 'watchpoint' | 'step' | 'interrupt' | 'halt';

export interface CortexMHaltEvent {
  readonly signal: number;
  readonly reason: CortexMHaltReason;
  readonly pc: number;
  readonly xpsr: number;
  readonly watchType?: WatchpointType;
  readonly watchAddr?: number;
}

export interface ZephyrRtosSymbol {
  name: string;
  address: number;
  size: number;
  type?: string;
}

export interface ZephyrRtosOptions {
  symbols: ReadonlyArray<ZephyrRtosSymbol>;
  dotConfig?: string;
  offsetsH?: string;
}

export interface ZephyrRtosThreadInfo {
  readonly tid: number;
  readonly addr: number;
  readonly name: string;
  readonly state: string;
  readonly priority: number;
  readonly isCurrent: boolean;
  readonly stackStart: number;
  readonly stackSize: number;
  readonly stackUsed: number;
  /** 历史最高栈占用（基于 0xAA 水印扫描；未开启 CONFIG_INIT_STACKS 时为 undefined） */
  readonly stackPeakUsed?: number;
  /** 当前栈指针 SP */
  readonly sp?: number;
  /** 当前程序计数器 PC */
  readonly pc?: number;
  /** 线程入口函数符号名 */
  readonly entrySymbol?: string;
}

export interface CortexMRspServerOptions {
  transport: CortexMSwdTransport;
  board: SupportedBoardId | BoardSpec;
  onReply: (bytes: Uint8Array) => void;
  onHalted?: (event: CortexMHaltEvent) => void;
  onLog?: (message: string) => void;
  /** 运行中轮询 DHCSR.S_HALT 的间隔毫秒数（默认 40ms） */
  pollIntervalMs?: number;
  /** 可选 Zephyr RTOS 多线程感知元数据（传入 ELF 符号与 offsets.h/.config 后自动启用） */
  zephyrRtos?: ZephyrRtosOptions;
}

// ==================== 内部编解码辅助函数 ====================

function sleep(ms: number): Promise<void> {
  return new Promise((resolve) => setTimeout(resolve, ms));
}

function resolveBoardSpec(board: SupportedBoardId | BoardSpec): BoardSpec {
  if (typeof board === 'string') {
    const spec = BOARD_SPECS[board];
    if (!spec) {
      throw new Error(`不支持的开发板型号: ${board}`);
    }
    return spec;
  }
  return board;
}

function u32ToLeHex(value: number): string {
  const v = value >>> 0;
  const b0 = (v & 0xff).toString(16).padStart(2, '0');
  const b1 = ((v >>> 8) & 0xff).toString(16).padStart(2, '0');
  const b2 = ((v >>> 16) & 0xff).toString(16).padStart(2, '0');
  const b3 = ((v >>> 24) & 0xff).toString(16).padStart(2, '0');
  return b0 + b1 + b2 + b3;
}

function leHexToU32(hex8: string): number {
  const b0 = Number.parseInt(hex8.slice(0, 2), 16);
  const b1 = Number.parseInt(hex8.slice(2, 4), 16);
  const b2 = Number.parseInt(hex8.slice(4, 6), 16);
  const b3 = Number.parseInt(hex8.slice(6, 8), 16);
  return ((b0 | (b1 << 8) | (b2 << 16) | (b3 << 24)) >>> 0);
}

function bytesToHex(bytes: Uint8Array): string {
  let out = '';
  for (let i = 0; i < bytes.byteLength; i++) {
    out += bytes[i].toString(16).padStart(2, '0');
  }
  return out;
}

function hexToBytes(hex: string): Uint8Array {
  if ((hex.length & 1) !== 0) {
    throw new Error(`无效的十六进制字节串长度: ${hex.length}`);
  }
  const out = new Uint8Array(hex.length / 2);
  for (let i = 0; i < out.byteLength; i++) {
    const byte = Number.parseInt(hex.slice(i * 2, i * 2 + 2), 16);
    if (Number.isNaN(byte)) {
      throw new Error(`无效的十六进制字符: ${hex.slice(i * 2, i * 2 + 2)}`);
    }
    out[i] = byte;
  }
  return out;
}

function stringToHex(text: string): string {
  return bytesToHex(textEncoder.encode(text));
}

function hexToString(hex: string): string {
  return textDecoder.decode(hexToBytes(hex));
}

function formatHex32(value: number): string {
  return `0x${(value >>> 0).toString(16).padStart(8, '0')}`;
}

function u32ToBytes(value: number): Uint8Array {
  const out = new Uint8Array(4);
  new DataView(out.buffer).setUint32(0, value >>> 0, true);
  return out;
}

// ==================== RSP 帧编码、校验和与转义工具 ====================

/** 计算 GDB RSP 载荷校验和 (sum mod 256) */
export function rspChecksum(bytes: Uint8Array): number {
  let sum = 0;
  for (let i = 0; i < bytes.byteLength; i++) {
    sum = (sum + bytes[i]) & 0xff;
  }
  return sum;
}

/** 对 RSP 输出二进制载荷中的特殊字符 (`$`, `#`, `}`, `*`) 进行转义 */
export function escapeRspBinary(bytes: Uint8Array): Uint8Array {
  let extra = 0;
  for (let i = 0; i < bytes.byteLength; i++) {
    const b = bytes[i];
    if (b === 0x24 || b === 0x23 || b === 0x7d || b === 0x2a) extra++;
  }
  if (extra === 0) return bytes;
  const out = new Uint8Array(bytes.byteLength + extra);
  let pos = 0;
  for (let i = 0; i < bytes.byteLength; i++) {
    const b = bytes[i];
    if (b === 0x24 || b === 0x23 || b === 0x7d || b === 0x2a) {
      out[pos++] = 0x7d;
      out[pos++] = b ^ 0x20;
    } else {
      out[pos++] = b;
    }
  }
  return out;
}

/** 对 RSP `X` 命令二进制载荷执行反转义 (`}` 后字节异或 0x20) */
export function unescapeRspBinary(bytes: Uint8Array): Uint8Array {
  const out = new Uint8Array(bytes.byteLength);
  let pos = 0;
  for (let i = 0; i < bytes.byteLength; i++) {
    const b = bytes[i];
    if (b === 0x7d && i + 1 < bytes.byteLength) {
      out[pos++] = bytes[++i] ^ 0x20;
    } else {
      out[pos++] = b;
    }
  }
  return out.subarray(0, pos);
}

/** 构造完整 GDB RSP 数据包 `$<payload>#<cc>` */
export function encodeRspPacket(payload: string | Uint8Array): Uint8Array {
  const raw = typeof payload === 'string' ? textEncoder.encode(payload) : payload;
  const escaped = escapeRspBinary(raw);
  const csum = rspChecksum(escaped).toString(16).padStart(2, '0');
  const packet = new Uint8Array(escaped.byteLength + 4);
  packet[0] = 0x24; // '$'
  packet.set(escaped, 1);
  packet[escaped.byteLength + 1] = 0x23; // '#'
  packet[escaped.byteLength + 2] = csum.charCodeAt(0);
  packet[escaped.byteLength + 3] = csum.charCodeAt(1);
  return packet;
}

// ==================== Target XML 与 Memory Map XML ====================

/**
 * 构建 ARMv7-M `org.gnu.gdb.arm.m-profile` 目标描述 XML。
 * 精确描述 17 个核心寄存器 (r0..r12, sp, lr, pc, xpsr)，避免 GDB 报 `Truncated register 16`。
 */
export function buildArmMProfileTargetXml(): string {
  return [
    '<?xml version="1.0"?>',
    '<!DOCTYPE target SYSTEM "gdb-target.dtd">',
    '<target version="1.0">',
    '  <architecture>arm</architecture>',
    '  <feature name="org.gnu.gdb.arm.m-profile">',
    '    <reg name="r0" bitsize="32" regnum="0" type="uint32"/>',
    '    <reg name="r1" bitsize="32" regnum="1" type="uint32"/>',
    '    <reg name="r2" bitsize="32" regnum="2" type="uint32"/>',
    '    <reg name="r3" bitsize="32" regnum="3" type="uint32"/>',
    '    <reg name="r4" bitsize="32" regnum="4" type="uint32"/>',
    '    <reg name="r5" bitsize="32" regnum="5" type="uint32"/>',
    '    <reg name="r6" bitsize="32" regnum="6" type="uint32"/>',
    '    <reg name="r7" bitsize="32" regnum="7" type="uint32"/>',
    '    <reg name="r8" bitsize="32" regnum="8" type="uint32"/>',
    '    <reg name="r9" bitsize="32" regnum="9" type="uint32"/>',
    '    <reg name="r10" bitsize="32" regnum="10" type="uint32"/>',
    '    <reg name="r11" bitsize="32" regnum="11" type="uint32"/>',
    '    <reg name="r12" bitsize="32" regnum="12" type="uint32"/>',
    '    <reg name="sp" bitsize="32" regnum="13" type="data_ptr"/>',
    '    <reg name="lr" bitsize="32" regnum="14" type="uint32"/>',
    '    <reg name="pc" bitsize="32" regnum="15" type="code_ptr"/>',
    '    <reg name="xpsr" bitsize="32" regnum="16" type="uint32"/>',
    '  </feature>',
    '</target>',
    '',
  ].join('\n');
}

/**
 * 按当前开发板规格动态生成 GDB memory-map XML：
 * - Flash 区间标记为 `type="flash"`，使 GDB 对 Flash 地址自动发送 `Z1` 硬件断点；
 * - RAM / CCM / DTCM / AXI SRAM 与外设/CoreSight 空间标记为 `type="ram"`，允许内存和外设自由查看。
 */
export function buildBoardMemoryMapXml(board: BoardSpec): string {
  const blockSize = board.family === 'stm32h7' ? 0x20000 : 0x20000;
  const lines: string[] = [
    '<?xml version="1.0"?>',
    '<!DOCTYPE memory-map PUBLIC "+//IDN gnu.org//DTD GDB Memory Map V1.0//EN" "http://sourceware.org/gdb/gdb-memory-map.dtd">',
    '<memory-map>',
    `  <memory type="flash" start="0x${board.flashBase.toString(16)}" length="0x${board.flashSizeBytes.toString(16)}">`,
    `    <property name="blocksize">0x${blockSize.toString(16)}</property>`,
    '  </memory>',
  ];
  for (const region of board.validSramRegions) {
    lines.push(
      `  <memory type="ram" start="0x${region.base.toString(16)}" length="0x${region.sizeBytes.toString(16)}"/>`
    );
  }
  // 开放外设与 CoreSight 系统空间，避免 GDB mem inaccessible-by-default 拦截外设/SCB 内存查看
  lines.push('  <memory type="ram" start="0x40000000" length="0x20000000"/>');
  lines.push('  <memory type="ram" start="0xe0000000" length="0x10000000"/>');
  lines.push('</memory-map>');
  lines.push('');
  return lines.join('\n');
}

// ==================== CortexMHardwareDebug 硬件调试控制器 ====================

export class CortexMHardwareDebug {
  public readonly transport: CortexMSwdTransport;
  public readonly board: BoardSpec;

  private lockTail: Promise<void> = Promise.resolve();
  private fpbInitialized = false;
  private fpbRev = 0;
  private fpbNumCode = 0;
  private fpbSlots: Array<number | null> = [];

  private dwtInitialized = false;
  private dwtNumComp = 0;
  private dwtSlots: Array<WatchpointSlot | null> = [];

  constructor(transport: CortexMSwdTransport, board: SupportedBoardId | BoardSpec = 'robomaster_board_c') {
    this.transport = transport;
    this.board = resolveBoardSpec(board);
  }

  /** 串行化 SWD 通道访问，保证 GDB RSP、后台轮询与 SVD 外设读取不发生并发冲突 */
  public async withLock<T>(task: () => Promise<T>): Promise<T> {
    const prev = this.lockTail;
    let release!: () => void;
    this.lockTail = new Promise<void>((resolve) => {
      release = resolve;
    });
    await prev;
    try {
      return await task();
    } finally {
      release();
    }
  }

  public getFpbInfo(): { initialized: boolean; rev: number; numCode: number; activeBreakpoints: number[] } {
    return {
      initialized: this.fpbInitialized,
      rev: this.fpbRev,
      numCode: this.fpbNumCode,
      activeBreakpoints: this.fpbSlots.filter((addr): addr is number => addr !== null),
    };
  }

  public getDwtInfo(): { initialized: boolean; numComp: number; activeWatchpoints: WatchpointSlot[] } {
    return {
      initialized: this.dwtInitialized,
      numComp: this.dwtNumComp,
      activeWatchpoints: this.dwtSlots.filter((slot): slot is WatchpointSlot => slot !== null),
    };
  }

  /** 使能核心调试与跟踪模块（DEMCR.TRCENA = 1<<24） */
  public async enableDebugBlocks(): Promise<void> {
    const demcr = await this.transport.readU32(CORTEX_M_DEBUG_REGS.DEMCR);
    if ((demcr & DEMCR_TRCENA) === 0) {
      await this.transport.writeU32(CORTEX_M_DEBUG_REGS.DEMCR, (demcr | DEMCR_TRCENA) >>> 0);
    }
  }

  /**
   * 机器人防飞车保护：停核时冻结 STM32 全部定时器与看门狗 (TIM / WWDG / IWDG)。
   * 写入失败时宽容忽略，绝不中断调试会话。
   */
  public async freezeTimersOnHalt(): Promise<void> {
    const writes: ReadonlyArray<readonly [number, number]> =
      this.board.family === 'stm32f4'
        ? [
            [CORTEX_M_DEBUG_REGS.DBGMCU_F4_APB1_FZ, F4_APB1_FREEZE_MASK],
            [CORTEX_M_DEBUG_REGS.DBGMCU_F4_APB2_FZ, F4_APB2_FREEZE_MASK],
          ]
        : [
            [CORTEX_M_DEBUG_REGS.DBGMCU_H7_APB3FZ1, H7_APB3_FREEZE_MASK],
            [CORTEX_M_DEBUG_REGS.DBGMCU_H7_APB1LFZ1, H7_APB1L_FREEZE_MASK],
            [CORTEX_M_DEBUG_REGS.DBGMCU_H7_APB2FZ1, H7_APB2_FREEZE_MASK],
            [CORTEX_M_DEBUG_REGS.DBGMCU_H7_APB4FZ1, H7_APB4_FREEZE_MASK],
          ];
    for (const [addr, mask] of writes) {
      try {
        await this.transport.writeU32(addr, mask >>> 0);
      } catch {
        // 某些板卡/仿真或调试域未开启时宽容忽略
      }
    }
  }

  public async isHalted(): Promise<boolean> {
    const dhcsr = await this.transport.readU32(CORTEX_M_DEBUG_REGS.DHCSR);
    return (dhcsr & DHCSR_S_HALT) !== 0;
  }

  /** 停机 Cortex-M 内核并自动冻结 TIM / WWDG / IWDG */
  public async haltCore(timeoutMs = 1000): Promise<void> {
    await this.transport.writeU32(
      CORTEX_M_DEBUG_REGS.DHCSR,
      (DHCSR_DBGKEY | DHCSR_C_DEBUGEN | DHCSR_C_HALT) >>> 0
    );
    const deadline = Date.now() + timeoutMs;
    while (true) {
      const dhcsr = await this.transport.readU32(CORTEX_M_DEBUG_REGS.DHCSR);
      if ((dhcsr & DHCSR_S_HALT) !== 0) {
        await this.freezeTimersOnHalt();
        return;
      }
      if (Date.now() >= deadline) {
        throw new Error(`Cortex-M 停核超时 (${timeoutMs}ms), DHCSR=${formatHex32(dhcsr)}`);
      }
      await sleep(5);
    }
  }

  /** 恢复 Cortex-M 内核运行 */
  public async resumeCore(): Promise<void> {
    try {
      await this.transport.writeU32(CORTEX_M_DEBUG_REGS.DFSR, DFSR_CLEAR_ALL);
    } catch {
      // 忽略 DFSR 清理异常
    }
    await this.transport.writeU32(
      CORTEX_M_DEBUG_REGS.DHCSR,
      (DHCSR_DBGKEY | DHCSR_C_DEBUGEN) >>> 0
    );
  }

  /**
   * 屏蔽中断单步执行一条指令：
   * 1. 先置 C_DEBUGEN | C_HALT | C_MASKINTS（必须在停机态修改 C_MASKINTS）
   * 2. 再发 C_DEBUGEN | C_STEP | C_MASKINTS（防止 10kHz SysTick 拉进 ISR）
   * 3. 轮询等待 S_HALT
   * 4. 恢复 C_DEBUGEN | C_HALT（清除 C_MASKINTS）
   */
  public async stepCore(timeoutMs = 1000): Promise<void> {
    if (!(await this.isHalted())) {
      await this.haltCore(timeoutMs);
    }
    try {
      await this.transport.writeU32(CORTEX_M_DEBUG_REGS.DFSR, DFSR_CLEAR_ALL);
    } catch {
      // 忽略
    }
    // 1. 保持停机态下置位 C_MASKINTS
    await this.transport.writeU32(
      CORTEX_M_DEBUG_REGS.DHCSR,
      (DHCSR_DBGKEY | DHCSR_C_DEBUGEN | DHCSR_C_HALT | DHCSR_C_MASKINTS) >>> 0
    );
    try {
      // 2. 执行单步并继续屏蔽中断
      await this.transport.writeU32(
        CORTEX_M_DEBUG_REGS.DHCSR,
        (DHCSR_DBGKEY | DHCSR_C_DEBUGEN | DHCSR_C_STEP | DHCSR_C_MASKINTS) >>> 0
      );
      // 3. 等待 S_HALT
      const deadline = Date.now() + timeoutMs;
      while (true) {
        const dhcsr = await this.transport.readU32(CORTEX_M_DEBUG_REGS.DHCSR);
        if ((dhcsr & DHCSR_S_HALT) !== 0) break;
        if (Date.now() >= deadline) {
          throw new Error(`Cortex-M 单步执行超时 (${timeoutMs}ms), DHCSR=${formatHex32(dhcsr)}`);
        }
        await sleep(2);
      }
    } finally {
      // 4. 清除 C_MASKINTS，恢复普通停机态
      await this.transport
        .writeU32(
          CORTEX_M_DEBUG_REGS.DHCSR,
          (DHCSR_DBGKEY | DHCSR_C_DEBUGEN | DHCSR_C_HALT) >>> 0
        )
        .catch(() => {});
    }
  }

  /**
   * 复位并停在 Reset_Handler 入口：
   * DEMCR.VC_CORERESET = 1 -> AIRCR = 0x05FA0004 -> 轮询 S_HALT -> 清除 VC_CORERESET
   */
  public async resetHalt(timeoutMs = 1500): Promise<void> {
    const demcrOrig = await this.transport.readU32(CORTEX_M_DEBUG_REGS.DEMCR);
    const demcrCatch = (demcrOrig | DEMCR_TRCENA | DEMCR_VC_CORERESET) >>> 0;
    await this.transport.writeU32(CORTEX_M_DEBUG_REGS.DEMCR, demcrCatch);
    await this.transport.writeU32(
      CORTEX_M_DEBUG_REGS.DHCSR,
      (DHCSR_DBGKEY | DHCSR_C_DEBUGEN) >>> 0
    );
    try {
      await this.transport.writeU32(CORTEX_M_DEBUG_REGS.AIRCR, AIRCR_SYSRESETREQ);
    } catch {
      // 复位瞬间探针可能返回瞬态错误，后续轮询 S_HALT 确认
    }

    const deadline = Date.now() + timeoutMs;
    let halted = false;
    while (Date.now() < deadline) {
      try {
        const dhcsr = await this.transport.readU32(CORTEX_M_DEBUG_REGS.DHCSR);
        if ((dhcsr & DHCSR_S_HALT) !== 0) {
          halted = true;
          break;
        }
      } catch {
        // 复位期间总线短暂不可达，等待重试
      }
      await sleep(10);
    }

    // 清除 VC_CORERESET，保留 TRCENA
    const demcrCleared = ((demcrOrig | DEMCR_TRCENA) & ~DEMCR_VC_CORERESET) >>> 0;
    await this.transport.writeU32(CORTEX_M_DEBUG_REGS.DEMCR, demcrCleared).catch(() => {});

    if (!halted) {
      throw new Error(`Cortex-M reset halt 超时 (${timeoutMs}ms)`);
    }
    await this.freezeTimersOnHalt();
  }

  /** 复位并直接运行 */
  public async resetRun(): Promise<void> {
    const demcr = await this.transport.readU32(CORTEX_M_DEBUG_REGS.DEMCR);
    await this.transport.writeU32(
      CORTEX_M_DEBUG_REGS.DEMCR,
      ((demcr | DEMCR_TRCENA) & ~DEMCR_VC_CORERESET) >>> 0
    );
    await this.transport.writeU32(
      CORTEX_M_DEBUG_REGS.DHCSR,
      (DHCSR_DBGKEY | DHCSR_C_DEBUGEN) >>> 0
    );
    await this.transport.writeU32(CORTEX_M_DEBUG_REGS.AIRCR, AIRCR_SYSRESETREQ);
  }

  /** 附着目标内核：开启调试跟踪、停核、冻结定时器、初始化 FPB 与 DWT */
  public async attach(): Promise<CortexMAttachInfo> {
    await this.enableDebugBlocks();
    await this.haltCore();
    await this.initFpb();
    await this.initDwt();
    return {
      board: this.board,
      probeName: this.transport.probeName,
      fpbRev: this.fpbRev,
      fpbNumCode: this.fpbNumCode,
      dwtNumComp: this.dwtNumComp,
      halted: true,
    };
  }

  // -------------------- 核心寄存器读写 (DCRSR / DCRDR) --------------------

  private async waitRegReady(timeoutMs = 500): Promise<void> {
    const deadline = Date.now() + timeoutMs;
    while (true) {
      const dhcsr = await this.transport.readU32(CORTEX_M_DEBUG_REGS.DHCSR);
      if ((dhcsr & DHCSR_S_REGRDY) !== 0) return;
      if (Date.now() >= deadline) {
        throw new Error(`等待 DHCSR.S_REGRDY 超时 (${timeoutMs}ms)`);
      }
      await sleep(1);
    }
  }

  /** 通过 DCRSR / DCRDR 读取单个 Cortex-M 核心寄存器 (0..18, 20) */
  public async readCoreRegister(regSel: number): Promise<number> {
    await this.transport.writeU32(CORTEX_M_DEBUG_REGS.DCRSR, regSel & 0x7f);
    await this.waitRegReady();
    return (await this.transport.readU32(CORTEX_M_DEBUG_REGS.DCRDR)) >>> 0;
  }

  /** 通过 DCRDR / DCRSR 写入单个 Cortex-M 核心寄存器 (0..18, 20) */
  public async writeCoreRegister(regSel: number, value: number): Promise<void> {
    await this.transport.writeU32(CORTEX_M_DEBUG_REGS.DCRDR, value >>> 0);
    await this.transport.writeU32(CORTEX_M_DEBUG_REGS.DCRSR, ((regSel & 0x7f) | DCRSR_REGWnR) >>> 0);
    await this.waitRegReady();
  }

  /** 读取 GDB `g` 包所需的 17 个核心寄存器 (r0..r12, sp, lr, pc, xpsr) */
  public async readCoreRegisters17(): Promise<Uint32Array> {
    const regs = new Uint32Array(17);
    for (let i = 0; i < 17; i++) {
      regs[i] = await this.readCoreRegister(i);
    }
    return regs;
  }

  /** 写入 GDB `G` 包的 17 个核心寄存器 */
  public async writeCoreRegisters17(regs: ArrayLike<number>): Promise<void> {
    const count = Math.min(17, regs.length);
    for (let i = 0; i < count; i++) {
      await this.writeCoreRegister(i, regs[i] >>> 0);
    }
  }

  // -------------------- 任意对齐内存读写 --------------------

  /** 支持任意非 4 字节对齐起始地址与任意长度的内存读取 */
  public async readMemory(addr: number, length: number): Promise<Uint8Array> {
    if (length <= 0) return new Uint8Array(0);
    const start = addr >>> 0;
    const alignedStart = (start & ~3) >>> 0;
    const end = (start + length) >>> 0;
    const alignedEnd = ((end + 3) & ~3) >>> 0;
    const span = (alignedEnd - alignedStart) >>> 0;

    const raw =
      span === 4
        ? u32ToBytes(await this.transport.readU32(alignedStart))
        : await this.transport.readMem32(alignedStart, span);
    const offset = start - alignedStart;
    return raw.slice(offset, offset + length);
  }

  /** 支持任意非 4 字节对齐起始地址与任意长度的内存写入（首尾自动 RMW 保留邻近字节） */
  public async writeMemory(addr: number, data: Uint8Array): Promise<void> {
    if (data.byteLength === 0) return;
    const start = addr >>> 0;
    if ((start & 3) === 0 && (data.byteLength & 3) === 0) {
      if (data.byteLength === 4) {
        const word = new DataView(data.buffer, data.byteOffset, 4).getUint32(0, true);
        await this.transport.writeU32(start, word);
      } else {
        await this.transport.writeMem32(start, data);
      }
      return;
    }

    const alignedStart = (start & ~3) >>> 0;
    const end = (start + data.byteLength) >>> 0;
    const alignedEnd = ((end + 3) & ~3) >>> 0;
    const span = (alignedEnd - alignedStart) >>> 0;
    const leadOffset = start - alignedStart;
    const tailEnd = leadOffset + data.byteLength;

    const buf = new Uint8Array(span);
    if (leadOffset !== 0 || span === 4) {
      const head = u32ToBytes(await this.transport.readU32(alignedStart));
      buf.set(head, 0);
    }
    if (span > 4 && tailEnd < span) {
      const tail = u32ToBytes(await this.transport.readU32((alignedEnd - 4) >>> 0));
      buf.set(tail, span - 4);
    }
    buf.set(data, leadOffset);

    if (span === 4) {
      const word = new DataView(buf.buffer).getUint32(0, true);
      await this.transport.writeU32(alignedStart, word);
    } else {
      await this.transport.writeMem32(alignedStart, buf);
    }
  }

  // -------------------- FPB Flash 硬件断点 (FPB v1 / v2) --------------------

  /** 读取 FP_CTRL 解析版本与代码比较器数量，开启 FPB 并清空所有比较器 */
  public async initFpb(): Promise<{ rev: number; numCode: number }> {
    const ctrl = await this.transport.readU32(CORTEX_M_DEBUG_REGS.FP_CTRL);
    this.fpbRev = (ctrl >>> 28) & 0x0f;
    this.fpbNumCode = ((ctrl >>> 4) & 0x0f) | (((ctrl >>> 12) & 0x07) << 4);
    this.fpbSlots = Array<number | null>(this.fpbNumCode).fill(null);
    await this.transport.writeU32(CORTEX_M_DEBUG_REGS.FP_CTRL, FP_CTRL_ENABLE_KEY);
    for (let i = 0; i < this.fpbNumCode; i++) {
      await this.transport.writeU32(CORTEX_M_DEBUG_REGS.FP_COMP0 + i * 4, 0);
    }
    this.fpbInitialized = true;
    return { rev: this.fpbRev, numCode: this.fpbNumCode };
  }

  /** 插入 FPB 硬件断点（自动适配 FPB v1 REPLACE 位与 FPB v2 全地址编码），返回槽位号或 -1（槽位已满） */
  public async addHardwareBreakpoint(addr: number): Promise<number> {
    if (!this.fpbInitialized) {
      await this.initFpb();
    }
    const aligned = (addr & ~1) >>> 0;
    const existing = this.fpbSlots.indexOf(aligned);
    if (existing >= 0) return existing;

    const slot = this.fpbSlots.indexOf(null);
    if (slot < 0) return -1;

    let compVal: number;
    if (this.fpbRev === 0) {
      // FPB v1 仅支持 Code 区域 (< 0x20000000)
      if (aligned >= 0x20000000) {
        throw new Error(`FPB v1 硬件断点不支持 0x20000000 以上地址: ${formatHex32(aligned)}`);
      }
      const replace = (aligned & 2) === 0 ? FP_COMP_REPLACE_LOWER : FP_COMP_REPLACE_UPPER;
      compVal = (replace | (aligned & 0x1ffffffc) | FP_COMP_ENABLE) >>> 0;
    } else {
      // FPB v2 支持全 32-bit 偶地址断点
      compVal = (aligned | FP_COMP_ENABLE) >>> 0;
    }

    await this.transport.writeU32(CORTEX_M_DEBUG_REGS.FP_COMP0 + slot * 4, compVal);
    this.fpbSlots[slot] = aligned;
    return slot;
  }

  /** 删除指定地址的 FPB 硬件断点 */
  public async removeHardwareBreakpoint(addr: number): Promise<boolean> {
    if (!this.fpbInitialized) return false;
    const aligned = (addr & ~1) >>> 0;
    const slot = this.fpbSlots.indexOf(aligned);
    if (slot < 0) return false;
    await this.transport.writeU32(CORTEX_M_DEBUG_REGS.FP_COMP0 + slot * 4, 0);
    this.fpbSlots[slot] = null;
    return true;
  }

  /** 清理全部 FPB 硬件断点 */
  public async clearAllBreakpoints(): Promise<void> {
    if (!this.fpbInitialized) return;
    for (let i = 0; i < this.fpbNumCode; i++) {
      await this.transport.writeU32(CORTEX_M_DEBUG_REGS.FP_COMP0 + i * 4, 0).catch(() => {});
      this.fpbSlots[i] = null;
    }
  }

  // -------------------- DWT 硬件观察点 --------------------

  /** 读取 DWT_CTRL 解析比较器数量并清空全部观察点 */
  public async initDwt(): Promise<{ numComp: number }> {
    await this.enableDebugBlocks();
    const ctrl = await this.transport.readU32(CORTEX_M_DEBUG_REGS.DWT_CTRL);
    this.dwtNumComp = (ctrl >>> 28) & 0x0f;
    this.dwtSlots = Array<WatchpointSlot | null>(this.dwtNumComp).fill(null);
    for (let i = 0; i < this.dwtNumComp; i++) {
      await this.transport.writeU32(CORTEX_M_DEBUG_REGS.DWT_FUNCTION0 + i * 16, DWT_FUNC_DISABLED);
    }
    this.dwtInitialized = true;
    return { numComp: this.dwtNumComp };
  }

  /** 插入 DWT 硬件观察点 (write / read / access)，返回槽位号或 -1 */
  public async addWatchpoint(type: WatchpointType, addr: number, kind: number): Promise<number> {
    if (!this.dwtInitialized) {
      await this.initDwt();
    }
    const targetAddr = addr >>> 0;
    const size = Math.max(1, kind | 0);
    const existing = this.dwtSlots.findIndex(
      (s) => s !== null && s.type === type && s.addr === targetAddr && s.kind === size
    );
    if (existing >= 0) return existing;

    const slot = this.dwtSlots.indexOf(null);
    if (slot < 0) return -1;

    const mask = size <= 1 ? 0 : Math.min(15, Math.ceil(Math.log2(size)));
    const func =
      type === 'read'
        ? DWT_FUNC_DATA_RO
        : type === 'write'
          ? DWT_FUNC_DATA_WO
          : DWT_FUNC_DATA_RW;

    const base = slot * 16;
    await this.transport.writeU32(CORTEX_M_DEBUG_REGS.DWT_FUNCTION0 + base, DWT_FUNC_DISABLED);
    await this.transport.writeU32(CORTEX_M_DEBUG_REGS.DWT_COMP0 + base, targetAddr);
    await this.transport.writeU32(CORTEX_M_DEBUG_REGS.DWT_MASK0 + base, mask);
    await this.transport.writeU32(CORTEX_M_DEBUG_REGS.DWT_FUNCTION0 + base, func);

    this.dwtSlots[slot] = { index: slot, type, addr: targetAddr, kind: size };
    return slot;
  }

  /** 删除 DWT 硬件观察点 */
  public async removeWatchpoint(type: WatchpointType, addr: number, kind: number): Promise<boolean> {
    if (!this.dwtInitialized) return false;
    const targetAddr = addr >>> 0;
    const size = Math.max(1, kind | 0);
    let slot = this.dwtSlots.findIndex(
      (s) => s !== null && s.type === type && s.addr === targetAddr && s.kind === size
    );
    if (slot < 0) {
      slot = this.dwtSlots.findIndex((s) => s !== null && s.type === type && s.addr === targetAddr);
    }
    if (slot < 0) return false;

    await this.transport.writeU32(CORTEX_M_DEBUG_REGS.DWT_FUNCTION0 + slot * 16, DWT_FUNC_DISABLED);
    this.dwtSlots[slot] = null;
    return true;
  }

  /** 清理全部 DWT 硬件观察点 */
  public async clearAllWatchpoints(): Promise<void> {
    if (!this.dwtInitialized) return;
    for (let i = 0; i < this.dwtNumComp; i++) {
      await this.transport
        .writeU32(CORTEX_M_DEBUG_REGS.DWT_FUNCTION0 + i * 16, DWT_FUNC_DISABLED)
        .catch(() => {});
      this.dwtSlots[i] = null;
    }
  }

  /** 读取 Cortex-M 异常诊断报告 (CFSR / HFSR / MMFAR / BFAR) */
  public async readFaultReport(): Promise<CortexMFaultReport> {
    const cfsr = await this.transport.readU32(CORTEX_M_FAULT_REGS.CFSR);
    const hfsr = await this.transport.readU32(CORTEX_M_FAULT_REGS.HFSR);
    const mmfar = await this.transport.readU32(CORTEX_M_FAULT_REGS.MMFAR);
    const bfar = await this.transport.readU32(CORTEX_M_FAULT_REGS.BFAR);
    return decodeCortexMFaults(cfsr, hfsr, mmfar, bfar);
  }

  /** 读取并分析当前停机原因（硬件断点 / 观察点 / 普通停机） */
  public async inspectHaltState(): Promise<CortexMHaltEvent> {
    let dfsr = 0;
    try {
      dfsr = await this.transport.readU32(CORTEX_M_DEBUG_REGS.DFSR);
      if (dfsr !== 0) {
        await this.transport.writeU32(CORTEX_M_DEBUG_REGS.DFSR, dfsr).catch(() => {});
      }
    } catch {
      // 忽略
    }
    const pc = await this.readCoreRegister(15);
    const xpsr = await this.readCoreRegister(16);

    if ((dfsr & DFSR_DWTTRAP) !== 0 && this.dwtInitialized) {
      for (const slot of this.dwtSlots) {
        if (!slot) continue;
        const fnVal = await this.transport
          .readU32(CORTEX_M_DEBUG_REGS.DWT_FUNCTION0 + slot.index * 16)
          .catch(() => 0);
        if ((fnVal & DWT_FUNC_MATCHED) !== 0) {
          return {
            signal: 5,
            reason: 'watchpoint',
            pc,
            xpsr,
            watchType: slot.type,
            watchAddr: slot.addr,
          };
        }
      }
    }

    const alignedPc = (pc & ~1) >>> 0;
    if ((dfsr & DFSR_BKPT) !== 0 || this.fpbSlots.includes(alignedPc)) {
      return { signal: 5, reason: 'hwbreak', pc, xpsr };
    }

    return { signal: 5, reason: 'halt', pc, xpsr };
  }
}

// ==================== CortexMRspServer GDB RSP 状态机 ====================

type RspQueueItem =
  | { readonly kind: 'interrupt' }
  | { readonly kind: 'packet'; readonly rawPayload: Uint8Array; readonly checksumValid: boolean }
  | { readonly kind: 'nack' };

interface CachedZephyrThread {
  tid: number;
  addr: number;
  name: string;
  state: string;
  priority: number;
  isCurrent: boolean;
  stackStart: number;
  stackSize: number;
  stackUsed: number;
  stackPeakUsed?: number;
  sp?: number;
  pc?: number;
  entrySymbol?: string;
  regs?: Uint32Array;
}

function escapeXmlAttr(value: string): string {
  return value
    .replace(/&/g, '&amp;')
    .replace(/</g, '&lt;')
    .replace(/>/g, '&gt;')
    .replace(/"/g, '&quot;')
    .replace(/'/g, '&apos;');
}

function formatRspThreadId(tid: number): string {
  return Math.max(1, tid).toString(16).padStart(2, '0');
}

function parseRspThreadId(raw: string): number {
  const trimmed = raw.trim();
  if (trimmed === '-1' || trimmed === '0' || trimmed.length === 0) return 0;
  // 兼容 multiprocess 形式 `p<pid>.<tid>`
  const dotIdx = trimmed.indexOf('.');
  const tidHex = dotIdx >= 0 ? trimmed.slice(dotIdx + 1) : trimmed;
  if (tidHex === '-1' || tidHex === '0') return 0;
  const parsed = Number.parseInt(tidHex, 16);
  return Number.isFinite(parsed) && parsed > 0 ? parsed : 0;
}

export class CortexMRspServer {
  public readonly hw: CortexMHardwareDebug;
  private readonly onReply: (bytes: Uint8Array) => void;
  private readonly onHalted?: (event: CortexMHaltEvent) => void;
  private readonly onLog?: (message: string) => void;
  private readonly pollIntervalMs: number;
  private readonly targetXmlBytes: Uint8Array;
  private readonly memoryMapXmlBytes: Uint8Array;

  // Zephyr RTOS 多线程感知状态
  private readonly rtosKernelAddr: number | null;
  private readonly rtosLayout: ZephyrKernelLayout | null;
  private readonly rtosFnSymbols: Array<{ name: string; start: number; end: number }>;
  private readonly rtosTidByAddr = new Map<number, number>();
  private rtosNextTid = 1;
  private rtosCalibratedThreadsOffset: number | null = null;
  private rtosThreads: CachedZephyrThread[] = [];
  private rtosThreadsValid = false;
  private rtosCurrentTid = 1;
  private selectedGenTid = 0; // 0 表示当前硬件活动线程

  private noAckMode = false;
  private lastSentPacket: Uint8Array | null = null;
  private running = false;
  private pollTimer: ReturnType<typeof setInterval> | null = null;
  private pollInFlight = false;

  // RSP 字节流解析器状态
  private parseState: 'idle' | 'body' | 'csum1' | 'csum2' = 'idle';
  private bodyBuf: number[] = [];
  private csumHex = '';

  // 串行命令队列
  private readonly commandQueue: RspQueueItem[] = [];
  private processingQueue = false;
  private flushWaiters: Array<() => void> = [];

  constructor(options: CortexMRspServerOptions) {
    this.hw = new CortexMHardwareDebug(options.transport, options.board);
    this.onReply = options.onReply;
    this.onHalted = options.onHalted;
    this.onLog = options.onLog;
    this.pollIntervalMs = options.pollIntervalMs ?? 40;
    this.targetXmlBytes = textEncoder.encode(buildArmMProfileTargetXml());
    this.memoryMapXmlBytes = textEncoder.encode(buildBoardMemoryMapXml(this.hw.board));

    const kernelSym = options.zephyrRtos?.symbols.find((s) => s.name === '_kernel');
    if (options.zephyrRtos && kernelSym && kernelSym.address > 0) {
      this.rtosKernelAddr = kernelSym.address >>> 0;
      this.rtosLayout = resolveZephyrKernelLayout({
        dotConfig: options.zephyrRtos.dotConfig,
        offsetsH: options.zephyrRtos.offsetsH,
      });
      this.rtosFnSymbols = options.zephyrRtos.symbols
        .filter((s) => s.address > 0 && (!s.type || s.type === 'function'))
        .map((s) => {
          const start = (s.address & ~1) >>> 0;
          const end = (start + Math.max(2, s.size >>> 0)) >>> 0;
          return { name: s.name, start, end };
        })
        .sort((a, b) => a.start - b.start);
    } else {
      this.rtosKernelAddr = null;
      this.rtosLayout = null;
      this.rtosFnSymbols = [];
    }
  }

  /** 是否已协商开启 QStartNoAckMode */
  public get isNoAckMode(): boolean {
    return this.noAckMode;
  }

  /** 目标内核当前是否处于运行态（轮询中） */
  public get isRunning(): boolean {
    return this.running;
  }

  /** 附着并初始化目标板调试模块 */
  public attach(): Promise<CortexMAttachInfo> {
    return this.hw.withLock(() => this.hw.attach());
  }

  /** 供 SVD 外设视图复用的线程安全内存读取（复用同一 SWD 串行锁） */
  public readTargetMemory(addr: number, length: number): Promise<Uint8Array> {
    return this.hw.withLock(() => this.hw.readMemory(addr, length));
  }

  /** 供 SVD 外设视图复用的 32 位寄存器读取 */
  public readTargetU32(addr: number): Promise<number> {
    return this.hw.withLock(() => this.hw.transport.readU32(addr >>> 0));
  }

  /** 供 SVD 外设视图复用的 32 位寄存器写入 */
  public writeTargetU32(addr: number, value: number): Promise<void> {
    return this.hw.withLock(() => this.hw.transport.writeU32(addr >>> 0, value >>> 0));
  }

  /** 等待所有已送入 feedBytes 的 RSP 包处理完毕 */
  public flush(): Promise<void> {
    if (!this.processingQueue && this.commandQueue.length === 0) {
      return Promise.resolve();
    }
    return new Promise<void>((resolve) => {
      this.flushWaiters.push(resolve);
    });
  }

  /** 停止运行中 S_HALT 后台轮询 */
  public stopPolling(): void {
    this.running = false;
    if (this.pollTimer !== null) {
      clearInterval(this.pollTimer);
      this.pollTimer = null;
    }
  }

  /** 清理轮询与全部硬件断点/观察点 */
  public async dispose(): Promise<void> {
    this.stopPolling();
    await this.hw.withLock(async () => {
      await this.hw.clearAllBreakpoints();
      await this.hw.clearAllWatchpoints();
    });
  }

  /** 喂入来自 GDB `/dev/remote` 的原始字节流 */
  public feedBytes(bytes: Uint8Array): void {
    for (let i = 0; i < bytes.byteLength; i++) {
      const b = bytes[i];
      if (this.parseState === 'idle') {
        if (b === 0x24 /* '$' */) {
          this.bodyBuf = [];
          this.csumHex = '';
          this.parseState = 'body';
        } else if (b === 0x03 /* Ctrl-C */) {
          this.enqueue({ kind: 'interrupt' });
        } else if (b === 0x2d /* '-' */) {
          this.enqueue({ kind: 'nack' });
        }
        // '+' (0x2b) 及空白字符忽略
      } else if (this.parseState === 'body') {
        if (b === 0x23 /* '#' */) {
          this.parseState = 'csum1';
        } else if (b === 0x24 /* '$' 重新同步 */) {
          this.bodyBuf = [];
        } else {
          this.bodyBuf.push(b);
        }
      } else if (this.parseState === 'csum1') {
        this.csumHex = String.fromCharCode(b);
        this.parseState = 'csum2';
      } else if (this.parseState === 'csum2') {
        this.csumHex += String.fromCharCode(b);
        const rawPayload = Uint8Array.from(this.bodyBuf);
        const expected = Number.parseInt(this.csumHex, 16);
        const actual = rspChecksum(rawPayload);
        const checksumValid = !Number.isNaN(expected) && expected === actual;
        this.parseState = 'idle';
        this.bodyBuf = [];
        this.csumHex = '';
        this.enqueue({ kind: 'packet', rawPayload, checksumValid });
      }
    }
  }

  private enqueue(item: RspQueueItem): void {
    this.commandQueue.push(item);
    if (!this.processingQueue) {
      void this.drainQueue();
    }
  }

  private async drainQueue(): Promise<void> {
    this.processingQueue = true;
    try {
      while (this.commandQueue.length > 0) {
        const item = this.commandQueue.shift()!;
        try {
          if (item.kind === 'nack') {
            if (!this.noAckMode && this.lastSentPacket) {
              this.onReply(this.lastSentPacket);
            }
          } else if (item.kind === 'interrupt') {
            await this.handleInterrupt();
          } else {
            await this.handleFramedPacket(item.rawPayload, item.checksumValid);
          }
        } catch (err) {
          const msg = err instanceof Error ? err.message : String(err);
          this.onLog?.(`[RSP error] ${msg}`);
          this.sendPacket('E01');
        }
      }
    } finally {
      this.processingQueue = false;
      const waiters = this.flushWaiters;
      this.flushWaiters = [];
      for (const resolve of waiters) resolve();
    }
  }

  private sendRaw(bytes: Uint8Array): void {
    this.onReply(bytes);
  }

  private sendPacket(payload: string | Uint8Array): void {
    const encoded = encodeRspPacket(payload);
    this.lastSentPacket = encoded;
    this.onReply(encoded);
  }

  private async handleInterrupt(): Promise<void> {
    this.stopPolling();
    this.invalidateRtosCache();
    const haltInfo = await this.hw.withLock(async () => {
      await this.hw.haltCore();
      const pc = await this.hw.readCoreRegister(15);
      const xpsr = await this.hw.readCoreRegister(16);
      return { signal: 2, reason: 'interrupt' as const, pc, xpsr };
    });
    await this.ensureRtosThreadsLoaded();
    if (this.rtosThreads.length > 0) {
      this.sendPacket(`T02thread:${formatRspThreadId(this.rtosCurrentTid)};`);
    } else {
      this.sendPacket('S02');
    }
    this.onHalted?.(haltInfo);
  }

  private async handleFramedPacket(rawPayload: Uint8Array, checksumValid: boolean): Promise<void> {
    if (!checksumValid) {
      if (!this.noAckMode) {
        this.sendRaw(new Uint8Array([0x2d])); // '-'
      }
      return;
    }
    if (!this.noAckMode) {
      this.sendRaw(new Uint8Array([0x2b])); // '+'
    }

    // X 命令包含二进制数据，不可直接全量 UTF-8 解码，优先按字节前缀分派
    if (rawPayload.byteLength > 0 && rawPayload[0] === 0x58 /* 'X' */) {
      const reply = await this.handleBinaryMemoryWrite(rawPayload);
      this.sendPacket(reply);
      return;
    }

    const cmd = textDecoder.decode(rawPayload);
    const reply = await this.dispatchCommand(cmd);
    if (reply !== null) {
      this.sendPacket(reply);
    }
  }

  private startRunPoller(): void {
    this.stopPolling();
    this.running = true;
    this.pollTimer = setInterval(() => {
      if (!this.running || this.pollInFlight) return;
      this.pollInFlight = true;
      void this.pollHaltedOnce().finally(() => {
        this.pollInFlight = false;
      });
    }, this.pollIntervalMs);
  }

  private async pollHaltedOnce(): Promise<void> {
    if (!this.running) return;
    let haltEvent: CortexMHaltEvent | null = null;
    try {
      haltEvent = await this.hw.withLock(async () => {
        if (!this.running) return null;
        if (!(await this.hw.isHalted())) return null;
        await this.hw.freezeTimersOnHalt();
        return this.hw.inspectHaltState();
      });
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err);
      this.onLog?.(`[RSP poll error] ${msg}`);
      return;
    }

    if (!haltEvent || !this.running) return;
    this.stopPolling();
    this.invalidateRtosCache();
    await this.ensureRtosThreadsLoaded();
    const tidHex = formatRspThreadId(this.rtosCurrentTid);

    if (haltEvent.reason === 'watchpoint' && haltEvent.watchAddr !== undefined) {
      const tag =
        haltEvent.watchType === 'read'
          ? 'rwatch'
          : haltEvent.watchType === 'access'
            ? 'awatch'
            : 'watch';
      this.sendPacket(`T05${tag}:${haltEvent.watchAddr.toString(16)};thread:${tidHex};`);
    } else if (haltEvent.reason === 'hwbreak') {
      this.sendPacket(`T05hwbreak:;thread:${tidHex};`);
    } else {
      this.sendPacket(`T05thread:${tidHex};`);
    }
    this.onHalted?.(haltEvent);
  }

  private invalidateRtosCache(): void {
    this.rtosThreadsValid = false;
    this.selectedGenTid = 0;
  }

  private isValidBoardSramAddr(addr: number, minSpan = 4): boolean {
    const a = addr >>> 0;
    if (a === 0 || (a & 3) !== 0) return false;
    for (const r of this.hw.board.validSramRegions) {
      if (a >= r.base && a + minSpan <= r.base + r.sizeBytes) return true;
    }
    return false;
  }

  private resolveSymbolName(addr: number): string | null {
    const clean = (addr & ~1) >>> 0;
    if (clean === 0 || this.rtosFnSymbols.length === 0) return null;
    let lo = 0;
    let hi = this.rtosFnSymbols.length - 1;
    while (lo <= hi) {
      const mid = (lo + hi) >>> 1;
      const sym = this.rtosFnSymbols[mid];
      if (clean < sym.start) {
        hi = mid - 1;
      } else if (clean >= sym.end) {
        lo = mid + 1;
      } else {
        return sym.name;
      }
    }
    return null;
  }

  private allocateRtosTid(addr: number): number {
    const existing = this.rtosTidByAddr.get(addr);
    if (existing !== undefined) return existing;
    const tid = this.rtosNextTid++;
    this.rtosTidByAddr.set(addr, tid);
    return tid;
  }

  private formatThreadExtraSummary(th: CachedZephyrThread): string {
    const parts: string[] = [th.state, `prio=${th.priority}`];
    if (th.stackSize > 0) {
      const pct = Math.min(100, Math.round((th.stackUsed / th.stackSize) * 100));
      parts.push(`stack=${th.stackUsed}/${th.stackSize}B (${pct}%)`);
    }
    return parts.join(', ');
  }

  private buildThreadsXmlBytes(): Uint8Array {
    const lines = ['<?xml version="1.0"?>', '<threads>'];
    if (this.rtosThreads.length > 0) {
      for (const th of this.rtosThreads) {
        const idHex = formatRspThreadId(th.tid);
        const summary = this.formatThreadExtraSummary(th);
        lines.push(
          `  <thread id="${idHex}" name="${escapeXmlAttr(th.name)}">${escapeXmlAttr(summary)}</thread>`
        );
      }
    } else {
      lines.push('  <thread id="1" name="Cortex-M Main">RUNNING</thread>');
    }
    lines.push('</threads>');
    return textEncoder.encode(lines.join('\n'));
  }

  /**
   * 停核后按需扫描 Zephyr `_kernel.threads` 链表与 `_kernel.cpus[0].current`，刷新线程视图快照。
   * 未传入 `zephyrRtos` 或目标尚未初始化内核链表时静默回退到单线程，确保零回归。
   */
  public async ensureRtosThreadsLoaded(): Promise<readonly ZephyrRtosThreadInfo[]> {
    if (this.rtosThreadsValid) {
      return this.rtosThreads;
    }
    this.rtosThreadsValid = true;
    this.rtosThreads = [];
    this.rtosCurrentTid = 1;

    if (this.rtosKernelAddr === null || this.rtosLayout === null) {
      return this.rtosThreads;
    }

    const kernelAddr = this.rtosKernelAddr;
    const layout = this.rtosLayout;

    try {
      await this.hw.withLock(async () => {
        const curAddr = (await this.hw.transport.readU32((kernelAddr + layout.cpuCurrentOffset) >>> 0)) >>> 0;
        const idleAddr = (await this.hw.transport.readU32((kernelAddr + layout.cpuIdleThreadOffset) >>> 0)) >>> 0;
        if (!this.isValidBoardSramAddr(curAddr, 0x40)) {
          return;
        }

        const walkList = async (headOffset: number): Promise<number[]> => {
          const list: number[] = [];
          const seen = new Set<number>();
          let ptr = (await this.hw.transport.readU32((kernelAddr + headOffset) >>> 0)) >>> 0;
          while (this.isValidBoardSramAddr(ptr, 0x40) && !seen.has(ptr) && list.length < 48) {
            seen.add(ptr);
            list.push(ptr);
            ptr = (await this.hw.transport.readU32((ptr + layout.threadNextOffset) >>> 0)) >>> 0;
          }
          return list;
        };

        let threadAddrs: number[] = [];
        if (this.rtosCalibratedThreadsOffset !== null) {
          threadAddrs = await walkList(this.rtosCalibratedThreadsOffset);
        } else {
          // 始终扫描 _kernel 偏移候选区间并选择包含 curAddr 且节点数最多的链表，
          // 防止提前命中仅含 1~2 个就绪节点的 ready_q.cache 而遗漏休眠/等待线程。
          let bestOffset = layout.kernelThreadsOffset;
          let bestList = await walkList(layout.kernelThreadsOffset);
          let bestHasCur = bestList.includes(curAddr);

          for (let off = 0x18; off <= 0x60; off += 4) {
            if (off === layout.kernelThreadsOffset) continue;
            const cand = await walkList(off);
            const hasCur = cand.includes(curAddr);
            if (!hasCur) continue;
            if (!bestHasCur || cand.length > bestList.length) {
              bestOffset = off;
              bestList = cand;
              bestHasCur = true;
            }
          }
          threadAddrs = bestList;
          if (bestHasCur) {
            this.rtosCalibratedThreadsOffset = bestOffset;
          }
        }

        if (!threadAddrs.includes(curAddr)) {
          threadAddrs.unshift(curAddr);
        }

        let currentHardwareSp = 0;
        let currentHardwarePc = 0;
        try {
          currentHardwareSp = await this.hw.readCoreRegister(13);
        } catch {
          currentHardwareSp = 0;
        }
        try {
          currentHardwarePc = await this.hw.readCoreRegister(15);
        } catch {
          currentHardwarePc = 0;
        }

        const readSpan = Math.min(
          0x160,
          Math.max(
            layout.threadCalleeSavedOffset + 0x24,
            layout.threadEntryOffset + 8,
            layout.threadNextOffset + 4,
            layout.threadNameOffset !== null ? layout.threadNameOffset + layout.threadNameMaxLen : 0,
            layout.threadStackInfoOffset !== null ? layout.threadStackInfoOffset + 12 : 0,
            layout.threadArchModeExcReturnOffset !== null ? layout.threadArchModeExcReturnOffset + 4 : 0
          )
        );
        const alignedSpan = Math.ceil(readSpan / 4) * 4;

        const snapshots: CachedZephyrThread[] = [];
        for (const addr of threadAddrs) {
          let raw: Uint8Array;
          try {
            raw = await this.hw.readMemory(addr, alignedSpan);
          } catch {
            continue;
          }
          const dv = new DataView(raw.buffer, raw.byteOffset, raw.byteLength);
          const isCurrent = addr === curAddr;
          const prio = layout.threadPrioOffset < raw.byteLength ? dv.getInt8(layout.threadPrioOffset) : 0;
          const stateRaw =
            layout.threadStateOffset < raw.byteLength ? raw[layout.threadStateOffset] : 0;
          const state = decodeZephyrThreadState(stateRaw, isCurrent);

          let name = '';
          if (layout.threadNameOffset !== null && layout.threadNameOffset < raw.byteLength) {
            const maxLen = Math.min(layout.threadNameMaxLen, raw.byteLength - layout.threadNameOffset);
            let end = 0;
            while (end < maxLen && raw[layout.threadNameOffset + end] !== 0) {
              const ch = raw[layout.threadNameOffset + end];
              if (ch < 0x20 || ch > 0x7e) {
                end = 0;
                break;
              }
              end++;
            }
            if (end > 0) {
              name = textDecoder.decode(
                raw.subarray(layout.threadNameOffset, layout.threadNameOffset + end)
              ).trim();
            }
          }
          if (!name && addr === idleAddr) {
            name = 'idle';
          }
          let entrySymbol: string | undefined;
          if (layout.threadEntryOffset + 4 <= raw.byteLength) {
            const entryPtr = dv.getUint32(layout.threadEntryOffset, true);
            const symName = this.resolveSymbolName(entryPtr);
            if (symName) {
              entrySymbol = symName;
              if (!name) {
                name = symName === 'bg_thread_main' ? 'main' : symName;
              }
            }
          }
          if (!name) {
            name = `thread_${addr.toString(16)}`;
          }

          let stackStart = 0;
          let stackSize = 0;
          let stackUsed = 0;
          const threadSp = isCurrent
            ? currentHardwareSp
            : layout.threadCalleeSavedOffset + 0x24 <= raw.byteLength
              ? dv.getUint32(layout.threadCalleeSavedOffset + 0x20, true)
              : 0;
          let threadPc = isCurrent ? currentHardwarePc : 0;
          if (!isCurrent && this.isValidBoardSramAddr(threadSp, 32)) {
            try {
              threadPc = (await this.hw.transport.readU32((threadSp + 24) >>> 0)) >>> 0;
            } catch {
              threadPc = 0;
            }
          }
          if (layout.threadStackInfoOffset !== null && layout.threadStackInfoOffset + 8 <= raw.byteLength) {
            const stStart = dv.getUint32(layout.threadStackInfoOffset, true);
            const stSize = dv.getUint32(layout.threadStackInfoOffset + 4, true);
            if (this.isValidBoardSramAddr(stStart, 4) && stSize >= 64 && stSize <= 256 * 1024) {
              stackStart = stStart;
              stackSize = stSize;
              const stackTop = (stStart + stSize) >>> 0;
              if (threadSp >= stStart && threadSp <= stackTop) {
                stackUsed = (stackTop - threadSp) >>> 0;
              }
            }
          }

          const tid = this.allocateRtosTid(addr);
          if (isCurrent) {
            this.rtosCurrentTid = tid;
          }
          snapshots.push({
            tid,
            addr,
            name,
            state,
            priority: prio,
            isCurrent,
            stackStart,
            stackSize,
            stackUsed,
            ...(threadSp ? { sp: threadSp } : {}),
            ...(threadPc ? { pc: threadPc } : {}),
            ...(entrySymbol ? { entrySymbol } : {}),
          });
        }

        // 将当前运行线程排在列表首位，其余按优先级升序（数值越小越优先）排列，提升 CALL STACK 可读性
        snapshots.sort((a, b) => {
          if (a.isCurrent !== b.isCurrent) return a.isCurrent ? -1 : 1;
          if (a.priority !== b.priority) return a.priority - b.priority;
          return a.tid - b.tid;
        });
        this.rtosThreads = snapshots;
      });
    } catch (err) {
      this.onLog?.(
        `[Zephyr RTOS] 线程扫描降级单线程: ${err instanceof Error ? err.message : String(err)}`
      );
      this.rtosThreads = [];
      this.rtosCurrentTid = 1;
    }

    return this.rtosThreads;
  }

  /**
   * 扫描 Zephyr 全部线程并按需探测每个线程栈底的 `0xAA` 历史最高水位（CONFIG_INIT_STACKS），
   * 供下边栏 RTOS Threads 视图展示完整栈占用与峰值告警。
   */
  public async listRtosThreadsWithWatermarks(
    forceRefresh = false
  ): Promise<readonly ZephyrRtosThreadInfo[]> {
    if (forceRefresh) {
      this.rtosThreadsValid = false;
    }
    await this.ensureRtosThreadsLoaded();
    if (this.rtosThreads.length === 0) {
      return [];
    }

    const MAX_WATERMARK_SCAN_BYTES = 16384;
    await this.hw.withLock(async () => {
      for (const th of this.rtosThreads) {
        if (th.stackPeakUsed !== undefined && !forceRefresh) continue;
        if (!th.stackStart || !th.stackSize || !this.isValidBoardSramAddr(th.stackStart, 4)) {
          continue;
        }
        const scanLen = Math.min(th.stackSize, MAX_WATERMARK_SCAN_BYTES);
        try {
          const stackBuf = await this.hw.readMemory(th.stackStart, scanLen);
          // 仅当栈底至少连续 4 字节为 0xAA（Zephyr CONFIG_INIT_STACKS 填充标志）时才计入水印峰值，
          // 避免未开启 INIT_STACKS 的固件误报 100% 栈占用。
          if (
            stackBuf.byteLength >= 4 &&
            stackBuf[0] === 0xaa &&
            stackBuf[1] === 0xaa &&
            stackBuf[2] === 0xaa &&
            stackBuf[3] === 0xaa
          ) {
            let unused = 0;
            while (unused < stackBuf.byteLength && stackBuf[unused] === 0xaa) {
              unused++;
            }
            th.stackPeakUsed = Math.min(th.stackSize, Math.max(th.stackUsed, th.stackSize - unused));
          }
        } catch {
          // 单线程栈读取失败不影响其余线程展示
        }
      }
    });

    return this.rtosThreads.map((th) => ({
      tid: th.tid,
      addr: th.addr,
      name: th.name,
      state: th.state,
      priority: th.priority,
      isCurrent: th.isCurrent,
      stackStart: th.stackStart,
      stackSize: th.stackSize,
      stackUsed: th.stackUsed,
      ...(th.stackPeakUsed !== undefined ? { stackPeakUsed: th.stackPeakUsed } : {}),
      ...(th.sp !== undefined ? { sp: th.sp } : {}),
      ...(th.pc !== undefined ? { pc: th.pc } : {}),
      ...(th.entrySymbol !== undefined ? { entrySymbol: th.entrySymbol } : {}),
    }));
  }

  /**
   * 从 Zephyr 挂起/就绪线程的 `k_thread.callee_saved` (r4..r11, psp) 与 `psp` 指向的
   * ARMv7-M 硬件异常栈帧 (r0..r3, r12, lr, pc, xpsr) 还原完整 17 个核心寄存器。
   */
  private async readSuspendedThreadRegs17(thread: CachedZephyrThread): Promise<Uint32Array> {
    if (thread.regs) return thread.regs;
    const layout = this.rtosLayout;
    if (!layout) {
      return this.hw.withLock(() => this.hw.readCoreRegisters17());
    }

    const regs = new Uint32Array(17);
    await this.hw.withLock(async () => {
      const csBytes = await this.hw.readMemory(
        (thread.addr + layout.threadCalleeSavedOffset) >>> 0,
        36
      );
      const csDv = new DataView(csBytes.buffer, csBytes.byteOffset, csBytes.byteLength);
      // struct _callee_saved: v1..v8 (r4..r11), psp
      for (let i = 0; i < 8; i++) {
        regs[4 + i] = csDv.getUint32(i * 4, true);
      }
      const psp = csDv.getUint32(32, true);
      if (!this.isValidBoardSramAddr(psp, 32)) {
        regs[13] = psp;
        return;
      }

      // ARMv7-M 硬件压栈顺序：r0, r1, r2, r3, r12, lr, pc, xpsr
      const esfBytes = await this.hw.readMemory(psp, 32);
      const esfDv = new DataView(esfBytes.buffer, esfBytes.byteOffset, esfBytes.byteLength);
      regs[0] = esfDv.getUint32(0, true);
      regs[1] = esfDv.getUint32(4, true);
      regs[2] = esfDv.getUint32(8, true);
      regs[3] = esfDv.getUint32(12, true);
      regs[12] = esfDv.getUint32(16, true);
      regs[14] = esfDv.getUint32(20, true); // LR
      regs[15] = esfDv.getUint32(24, true); // PC
      regs[16] = esfDv.getUint32(28, true); // xPSR

      let esfSize = 0x20;
      if (layout.threadArchModeExcReturnOffset !== null) {
        try {
          const excByte = await this.hw.readMemory(
            (thread.addr + layout.threadArchModeExcReturnOffset) >>> 0,
            1
          );
          // EXC_RETURN bit 4 == 0 表示存在扩展 FPU 栈帧 (+72B => 总计 0x68 字节)
          if ((excByte[0] & 0x10) === 0) {
            esfSize = 0x68;
          }
        } catch {
          // 忽略，保留基础 32B ESF
        }
      }
      const alignPad = (regs[16] & 0x200) !== 0 ? 4 : 0;
      regs[13] = (psp + esfSize + alignPad) >>> 0;
    });

    thread.regs = regs;
    return regs;
  }

  private getSelectedNonCurrentThread(): CachedZephyrThread | null {
    if (this.rtosThreads.length === 0) return null;
    if (this.selectedGenTid === 0 || this.selectedGenTid === this.rtosCurrentTid) return null;
    return this.rtosThreads.find((t) => t.tid === this.selectedGenTid && !t.isCurrent) ?? null;
  }

  private async dispatchCommand(cmd: string): Promise<string | Uint8Array | null> {
    if (cmd.length === 0) return '';

    // 1. NoAck 协商
    if (cmd === 'QStartNoAckMode') {
      this.noAckMode = true;
      return 'OK';
    }

    // 2. 能力探测
    if (cmd.startsWith('qSupported')) {
      const threadsFeature = this.rtosKernelAddr !== null ? ';qXfer:threads:read+' : '';
      return `PacketSize=1000;hwbreak+;swbreak+;QStartNoAckMode+;qXfer:features:read+;qXfer:memory-map:read+${threadsFeature};vContSupported+`;
    }

    // 3. qXfer XML 读取
    if (cmd.startsWith('qXfer:features:read:')) {
      return this.handleQXferRead(cmd.slice('qXfer:features:read:'.length), 'target.xml', this.targetXmlBytes);
    }
    if (cmd.startsWith('qXfer:memory-map:read:')) {
      return this.handleQXferRead(cmd.slice('qXfer:memory-map:read:'.length), '', this.memoryMapXmlBytes);
    }
    if (cmd.startsWith('qXfer:threads:read:')) {
      await this.ensureRtosThreadsLoaded();
      return this.handleQXferRead(cmd.slice('qXfer:threads:read:'.length), '', this.buildThreadsXmlBytes());
    }

    // 4. 停止原因与线程查询（支持 Zephyr RTOS 多线程视图）
    if (cmd === '?') {
      await this.ensureRtosThreadsLoaded();
      return `T05thread:${formatRspThreadId(this.rtosCurrentTid)};`;
    }
    if (cmd === 'qAttached' || cmd.startsWith('qAttached:')) {
      return '1';
    }
    if (cmd === 'qC') {
      await this.ensureRtosThreadsLoaded();
      return `QC${formatRspThreadId(this.rtosCurrentTid)}`;
    }
    if (cmd === 'qfThreadInfo') {
      await this.ensureRtosThreadsLoaded();
      if (this.rtosThreads.length > 0) {
        return `m${this.rtosThreads.map((t) => formatRspThreadId(t.tid)).join(',')}`;
      }
      return 'm01';
    }
    if (cmd === 'qsThreadInfo') {
      return 'l';
    }
    if (cmd.startsWith('qThreadExtraInfo,')) {
      await this.ensureRtosThreadsLoaded();
      const tid = parseRspThreadId(cmd.slice('qThreadExtraInfo,'.length));
      const found = this.rtosThreads.find((t) => t.tid === tid);
      if (found) {
        return stringToHex(`${found.name} [${this.formatThreadExtraSummary(found)}]`);
      }
      return '';
    }
    if (cmd.startsWith('T') && cmd.length > 1) {
      await this.ensureRtosThreadsLoaded();
      const tid = parseRspThreadId(cmd.slice(1));
      if (this.rtosThreads.length === 0) {
        return tid === 1 ? 'OK' : 'E01';
      }
      return this.rtosThreads.some((t) => t.tid === tid) ? 'OK' : 'E01';
    }
    if (cmd.startsWith('Hg')) {
      this.selectedGenTid = parseRspThreadId(cmd.slice(2));
      return 'OK';
    }
    if (cmd.startsWith('Hc')) {
      return 'OK';
    }
    if (cmd === 'vMustReplyEmpty' || cmd === 'qTStatus' || cmd === 'qOffsets') {
      return '';
    }
    if (cmd.startsWith('qSymbol:')) {
      return 'OK';
    }
    if (cmd === 'vCont?') {
      return 'vCont;c;C;s;S;t';
    }

    // 5. 寄存器批量与单个读写（非当前挂起线程透明还原 Zephyr 上下文）
    if (cmd === 'g') {
      await this.ensureRtosThreadsLoaded();
      const suspended = this.getSelectedNonCurrentThread();
      const regs = suspended
        ? await this.readSuspendedThreadRegs17(suspended)
        : await this.hw.withLock(() => this.hw.readCoreRegisters17());
      let hex = '';
      for (let i = 0; i < 17; i++) {
        hex += u32ToLeHex(regs[i]);
      }
      return hex;
    }
    if (cmd.startsWith('G')) {
      await this.ensureRtosThreadsLoaded();
      if (this.getSelectedNonCurrentThread()) {
        return 'E01';
      }
      const body = cmd.slice(1);
      if (body.length < 8 || body.length % 8 !== 0) return 'E01';
      const count = Math.min(17, body.length / 8);
      const values = new Uint32Array(count);
      for (let i = 0; i < count; i++) {
        values[i] = leHexToU32(body.slice(i * 8, i * 8 + 8));
      }
      await this.hw.withLock(() => this.hw.writeCoreRegisters17(values));
      return 'OK';
    }
    if (cmd.startsWith('p')) {
      const regNum = Number.parseInt(cmd.slice(1), 16);
      if (!VALID_SINGLE_REG_SELS.has(regNum)) return '';
      await this.ensureRtosThreadsLoaded();
      const suspended = this.getSelectedNonCurrentThread();
      if (suspended) {
        const regs = await this.readSuspendedThreadRegs17(suspended);
        if (regNum >= 0 && regNum < 17) {
          return u32ToLeHex(regs[regNum]);
        }
        return u32ToLeHex(0);
      }
      const val = await this.hw.withLock(() => this.hw.readCoreRegister(regNum));
      return u32ToLeHex(val);
    }
    if (cmd.startsWith('P')) {
      await this.ensureRtosThreadsLoaded();
      if (this.getSelectedNonCurrentThread()) {
        return 'E01';
      }
      const eq = cmd.indexOf('=');
      if (eq < 2) return 'E01';
      const regNum = Number.parseInt(cmd.slice(1, eq), 16);
      if (!VALID_SINGLE_REG_SELS.has(regNum)) return '';
      const valHex = cmd.slice(eq + 1);
      if (valHex.length !== 8) return 'E01';
      await this.hw.withLock(() => this.hw.writeCoreRegister(regNum, leHexToU32(valHex)));
      return 'OK';
    }

    // 6. 内存读写 (支持任意非 4 字节对齐)
    if (cmd.startsWith('m')) {
      const comma = cmd.indexOf(',');
      if (comma < 2) return 'E01';
      const addr = Number.parseInt(cmd.slice(1, comma), 16) >>> 0;
      const len = Number.parseInt(cmd.slice(comma + 1), 16);
      if (!Number.isFinite(len) || len < 0) return 'E01';
      try {
        const bytes = await this.hw.withLock(() => this.hw.readMemory(addr, len));
        return bytesToHex(bytes);
      } catch {
        return 'E01';
      }
    }
    if (cmd.startsWith('M')) {
      const comma = cmd.indexOf(',');
      const colon = cmd.indexOf(':');
      if (comma < 2 || colon < comma + 2) return 'E01';
      const addr = Number.parseInt(cmd.slice(1, comma), 16) >>> 0;
      const len = Number.parseInt(cmd.slice(comma + 1, colon), 16);
      const dataHex = cmd.slice(colon + 1);
      if (!Number.isFinite(len) || len < 0 || dataHex.length !== len * 2) return 'E01';
      try {
        const bytes = hexToBytes(dataHex);
        await this.hw.withLock(() => this.hw.writeMemory(addr, bytes));
        return 'OK';
      } catch {
        return 'E01';
      }
    }

    // 7. 硬件断点与观察点 (Z0/Z1 统一映射到 FPB 硬件断点；Z2/Z3/Z4 映射到 DWT 观察点)
    if (cmd.startsWith('Z') || cmd.startsWith('z')) {
      return this.handleBreakpointCommand(cmd);
    }

    // 8. 执行控制：Continue / Step / vCont
    if (cmd === 'c' || /^c[0-9a-fA-F]+$/.test(cmd)) {
      const targetAddr = cmd.length > 1 ? Number.parseInt(cmd.slice(1), 16) >>> 0 : undefined;
      await this.continueTarget(targetAddr);
      return null;
    }
    if (cmd === 's' || /^s[0-9a-fA-F]+$/.test(cmd)) {
      const targetAddr = cmd.length > 1 ? Number.parseInt(cmd.slice(1), 16) >>> 0 : undefined;
      return this.stepTarget(targetAddr);
    }
    if (cmd.startsWith('vCont;')) {
      const action = cmd.slice('vCont;'.length).split(';')[0];
      const op = action.split(':')[0];
      if (op === 'c' || op.startsWith('C')) {
        await this.continueTarget(undefined);
        return null;
      }
      if (op === 's' || op.startsWith('S')) {
        return this.stepTarget(undefined);
      }
      if (op === 't') {
        this.stopPolling();
        this.invalidateRtosCache();
        await this.hw.withLock(() => this.hw.haltCore());
        await this.ensureRtosThreadsLoaded();
        return `T05thread:${formatRspThreadId(this.rtosCurrentTid)};`;
      }
      return '';
    }

    // 9. Monitor 扩展命令 (qRcmd)
    if (cmd.startsWith('qRcmd,')) {
      return this.handleMonitorCommand(cmd.slice('qRcmd,'.length));
    }

    // 10. Detach 与 Kill（清理全部硬件断点与观察点）
    if (cmd === 'D' || cmd.startsWith('D;')) {
      this.stopPolling();
      await this.hw.withLock(async () => {
        await this.hw.clearAllBreakpoints();
        await this.hw.clearAllWatchpoints();
        await this.hw.resumeCore().catch(() => {});
      });
      return 'OK';
    }
    if (cmd === 'k') {
      this.stopPolling();
      await this.hw.withLock(async () => {
        await this.hw.clearAllBreakpoints();
        await this.hw.clearAllWatchpoints();
      });
      return null;
    }

    return '';
  }

  private handleQXferRead(rest: string, expectedAnnex: string, doc: Uint8Array): string | Uint8Array {
    const colonIdx = rest.indexOf(':');
    if (colonIdx < 0) return 'E00';
    const annex = rest.slice(0, colonIdx);
    if (expectedAnnex && annex !== expectedAnnex) return 'E00';
    const range = rest.slice(colonIdx + 1);
    const commaIdx = range.indexOf(',');
    if (commaIdx < 0) return 'E00';
    const offset = Number.parseInt(range.slice(0, commaIdx), 16);
    const length = Number.parseInt(range.slice(commaIdx + 1), 16);
    if (!Number.isFinite(offset) || !Number.isFinite(length) || offset < 0 || length < 0) {
      return 'E00';
    }
    if (offset >= doc.byteLength) {
      return 'l';
    }
    const end = Math.min(doc.byteLength, offset + length);
    const slice = doc.subarray(offset, end);
    const prefix = end >= doc.byteLength ? 0x6c /* 'l' */ : 0x6d /* 'm' */;
    const out = new Uint8Array(1 + slice.byteLength);
    out[0] = prefix;
    out.set(slice, 1);
    return out;
  }

  private async handleBinaryMemoryWrite(rawPayload: Uint8Array): Promise<string> {
    const colonIdx = rawPayload.indexOf(0x3a /* ':' */);
    if (colonIdx < 0) return 'E01';
    const header = textDecoder.decode(rawPayload.subarray(1, colonIdx));
    const commaIdx = header.indexOf(',');
    if (commaIdx < 1) return 'E01';
    const addr = Number.parseInt(header.slice(0, commaIdx), 16) >>> 0;
    const len = Number.parseInt(header.slice(commaIdx + 1), 16);
    if (!Number.isFinite(len) || len < 0) return 'E01';
    const binary = unescapeRspBinary(rawPayload.subarray(colonIdx + 1));
    if (binary.byteLength !== len) return 'E01';
    try {
      await this.hw.withLock(() => this.hw.writeMemory(addr, binary));
      return 'OK';
    } catch {
      return 'E01';
    }
  }

  private async handleBreakpointCommand(cmd: string): Promise<string> {
    const isInsert = cmd[0] === 'Z';
    // 格式: Z<type>,<addr>,<kind>[;...]
    const mainPart = cmd.slice(1).split(';')[0];
    const parts = mainPart.split(',');
    if (parts.length < 3) return 'E01';
    const bpType = parts[0];
    const addr = Number.parseInt(parts[1], 16) >>> 0;
    const kind = Number.parseInt(parts[2], 16);
    if (!Number.isFinite(kind)) return 'E01';

    try {
      // Z0 (软件断点) 在 Cortex-M Flash 上自动降级为 FPB 硬件断点；Z1 原生硬件断点
      if (bpType === '0' || bpType === '1') {
        if (isInsert) {
          const slot = await this.hw.withLock(() => this.hw.addHardwareBreakpoint(addr));
          return slot >= 0 ? 'OK' : 'E01';
        }
        await this.hw.withLock(() => this.hw.removeHardwareBreakpoint(addr));
        return 'OK';
      }

      // Z2=write, Z3=read, Z4=access 观察点
      const watchMap: Record<string, WatchpointType> = {
        '2': 'write',
        '3': 'read',
        '4': 'access',
      };
      const watchType = watchMap[bpType];
      if (!watchType) return '';

      if (isInsert) {
        const slot = await this.hw.withLock(() => this.hw.addWatchpoint(watchType, addr, kind));
        return slot >= 0 ? 'OK' : 'E01';
      }
      await this.hw.withLock(() => this.hw.removeWatchpoint(watchType, addr, kind));
      return 'OK';
    } catch {
      return 'E01';
    }
  }

  private async continueTarget(addr?: number): Promise<void> {
    this.invalidateRtosCache();
    await this.hw.withLock(async () => {
      if (addr !== undefined) {
        await this.hw.writeCoreRegister(15, addr);
      }
      await this.hw.resumeCore();
    });
    this.startRunPoller();
  }

  private async stepTarget(addr?: number): Promise<string> {
    this.stopPolling();
    this.invalidateRtosCache();
    const haltEvent = await this.hw.withLock(async () => {
      if (addr !== undefined) {
        await this.hw.writeCoreRegister(15, addr);
      }
      await this.hw.stepCore();
      const pc = await this.hw.readCoreRegister(15);
      const xpsr = await this.hw.readCoreRegister(16);
      return { signal: 5, reason: 'step' as const, pc, xpsr };
    });
    await this.ensureRtosThreadsLoaded();
    this.onHalted?.(haltEvent);
    return `T05thread:${formatRspThreadId(this.rtosCurrentTid)};`;
  }

  private async handleMonitorCommand(hexCmd: string): Promise<string> {
    let textCmd: string;
    try {
      textCmd = hexToString(hexCmd).trim();
    } catch {
      return 'E01';
    }
    const normalized = textCmd.toLowerCase().replace(/\s+/g, ' ');
    let output: string;

    if (normalized === 'reset halt' || normalized === 'reset_halt') {
      this.stopPolling();
      this.invalidateRtosCache();
      await this.hw.withLock(() => this.hw.resetHalt());
      output = `Target ${this.hw.board.mcu} reset and halted.\n`;
    } else if (normalized === 'reset' || normalized === 'reset run') {
      this.stopPolling();
      this.invalidateRtosCache();
      await this.hw.withLock(() => this.hw.resetRun());
      output = `Target ${this.hw.board.mcu} reset.\n`;
    } else if (normalized === 'halt') {
      this.stopPolling();
      this.invalidateRtosCache();
      await this.hw.withLock(() => this.hw.haltCore());
      output = `Target ${this.hw.board.mcu} halted.\n`;
    } else if (normalized === 'threads') {
      this.invalidateRtosCache();
      await this.ensureRtosThreadsLoaded();
      if (this.rtosThreads.length === 0) {
        output = 'No Zephyr RTOS threads detected (bare-metal or kernel not initialized).\n';
      } else {
        const lines = ['TID  NAME                  STATE       PRIO  STACK             TCB'];
        for (const th of this.rtosThreads) {
          const mark = th.isCurrent ? '*' : ' ';
          const stackStr =
            th.stackSize > 0
              ? `${th.stackUsed}/${th.stackSize}B (${Math.min(100, Math.round((th.stackUsed / th.stackSize) * 100))}%)`
              : '-';
          lines.push(
            `${mark}${String(th.tid).padEnd(3)} ${th.name.slice(0, 20).padEnd(21)} ${th.state.padEnd(11)} ${String(th.priority).padStart(4)}  ${stackStr.padEnd(17)} ${formatHex32(th.addr)}`
          );
        }
        output = lines.join('\n') + '\n';
      }
    } else if (normalized === 'fault') {
      const report = await this.hw.withLock(() => this.hw.readFaultReport());
      output = [
        `CFSR = ${formatHex32(report.cfsr)}  HFSR = ${formatHex32(report.hfsr)}`,
        `MMFAR = ${formatHex32(report.mmfar)}  BFAR = ${formatHex32(report.bfar)}`,
        report.summary,
        '',
      ].join('\n');
    } else if (normalized === 'regs') {
      const snap = await this.hw.withLock(async () => {
        const core = await this.hw.readCoreRegisters17();
        const msp = await this.hw.readCoreRegister(CORTEX_M_EXTRA_REG_SEL.MSP);
        const psp = await this.hw.readCoreRegister(CORTEX_M_EXTRA_REG_SEL.PSP);
        const special = await this.hw.readCoreRegister(CORTEX_M_EXTRA_REG_SEL.SPECIAL);
        return { core, msp, psp, special };
      });
      const lines: string[] = [];
      for (let i = 0; i < 16; i += 4) {
        const row = [0, 1, 2, 3]
          .map((j) => `${CORTEX_M_REG_NAMES[i + j].padEnd(4)} = ${formatHex32(snap.core[i + j])}`)
          .join('  ');
        lines.push(row);
      }
      const primask = snap.special & 0xff;
      const basepri = (snap.special >>> 8) & 0xff;
      const faultmask = (snap.special >>> 16) & 0xff;
      const control = (snap.special >>> 24) & 0xff;
      lines.push(
        `xpsr = ${formatHex32(snap.core[16])}  msp  = ${formatHex32(snap.msp)}  psp  = ${formatHex32(snap.psp)}`
      );
      lines.push(
        `primask=0x${primask.toString(16).padStart(2, '0')} basepri=0x${basepri.toString(16).padStart(2, '0')} faultmask=0x${faultmask.toString(16).padStart(2, '0')} control=0x${control.toString(16).padStart(2, '0')}`
      );
      output = lines.join('\n') + '\n';
    } else {
      output = `Unknown monitor command: ${textCmd}\nSupported: reset halt | reset | halt | threads | fault | regs\n`;
    }

    // GDB qRcmd 标准响应：先发一条 O<hex> 控制台输出，再返回 OK
    this.sendPacket(`O${stringToHex(output)}`);
    return 'OK';
  }
}
