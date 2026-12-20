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

export interface CortexMRspServerOptions {
  transport: CortexMSwdTransport;
  board: SupportedBoardId | BoardSpec;
  onReply: (bytes: Uint8Array) => void;
  onHalted?: (event: CortexMHaltEvent) => void;
  onLog?: (message: string) => void;
  /** 运行中轮询 DHCSR.S_HALT 的间隔毫秒数（默认 40ms） */
  pollIntervalMs?: number;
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

export class CortexMRspServer {
  public readonly hw: CortexMHardwareDebug;
  private readonly onReply: (bytes: Uint8Array) => void;
  private readonly onHalted?: (event: CortexMHaltEvent) => void;
  private readonly onLog?: (message: string) => void;
  private readonly pollIntervalMs: number;
  private readonly targetXmlBytes: Uint8Array;
  private readonly memoryMapXmlBytes: Uint8Array;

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
    const haltInfo = await this.hw.withLock(async () => {
      await this.hw.haltCore();
      const pc = await this.hw.readCoreRegister(15);
      const xpsr = await this.hw.readCoreRegister(16);
      return { signal: 2, reason: 'interrupt' as const, pc, xpsr };
    });
    this.sendPacket('S02');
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

    if (haltEvent.reason === 'watchpoint' && haltEvent.watchAddr !== undefined) {
      const tag =
        haltEvent.watchType === 'read'
          ? 'rwatch'
          : haltEvent.watchType === 'access'
            ? 'awatch'
            : 'watch';
      this.sendPacket(`T05${tag}:${haltEvent.watchAddr.toString(16)};thread:01;`);
    } else if (haltEvent.reason === 'hwbreak') {
      this.sendPacket('T05hwbreak:;thread:01;');
    } else {
      this.sendPacket('T05thread:01;');
    }
    this.onHalted?.(haltEvent);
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
      return 'PacketSize=1000;hwbreak+;swbreak+;QStartNoAckMode+;qXfer:features:read+;qXfer:memory-map:read+;vContSupported+';
    }

    // 3. qXfer XML 读取
    if (cmd.startsWith('qXfer:features:read:')) {
      return this.handleQXferRead(cmd.slice('qXfer:features:read:'.length), 'target.xml', this.targetXmlBytes);
    }
    if (cmd.startsWith('qXfer:memory-map:read:')) {
      return this.handleQXferRead(cmd.slice('qXfer:memory-map:read:'.length), '', this.memoryMapXmlBytes);
    }

    // 4. 停止原因与线程查询
    if (cmd === '?') {
      return 'T05thread:01;';
    }
    if (cmd === 'qAttached' || cmd.startsWith('qAttached:')) {
      return '1';
    }
    if (cmd === 'qC') {
      return 'QC01';
    }
    if (cmd === 'qfThreadInfo') {
      return 'm01';
    }
    if (cmd === 'qsThreadInfo') {
      return 'l';
    }
    if (cmd.startsWith('Hg') || cmd.startsWith('Hc')) {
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

    // 5. 寄存器批量与单个读写
    if (cmd === 'g') {
      const regs = await this.hw.withLock(() => this.hw.readCoreRegisters17());
      let hex = '';
      for (let i = 0; i < 17; i++) {
        hex += u32ToLeHex(regs[i]);
      }
      return hex;
    }
    if (cmd.startsWith('G')) {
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
      const val = await this.hw.withLock(() => this.hw.readCoreRegister(regNum));
      return u32ToLeHex(val);
    }
    if (cmd.startsWith('P')) {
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
        await this.hw.withLock(() => this.hw.haltCore());
        return 'T05thread:01;';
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
    const haltEvent = await this.hw.withLock(async () => {
      if (addr !== undefined) {
        await this.hw.writeCoreRegister(15, addr);
      }
      await this.hw.stepCore();
      const pc = await this.hw.readCoreRegister(15);
      const xpsr = await this.hw.readCoreRegister(16);
      return { signal: 5, reason: 'step' as const, pc, xpsr };
    });
    this.onHalted?.(haltEvent);
    return 'T05thread:01;';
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
      await this.hw.withLock(() => this.hw.resetHalt());
      output = `Target ${this.hw.board.mcu} reset and halted.\n`;
    } else if (normalized === 'reset' || normalized === 'reset run') {
      this.stopPolling();
      await this.hw.withLock(() => this.hw.resetRun());
      output = `Target ${this.hw.board.mcu} reset.\n`;
    } else if (normalized === 'halt') {
      this.stopPolling();
      await this.hw.withLock(() => this.hw.haltCore());
      output = `Target ${this.hw.board.mcu} halted.\n`;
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
      output = `Unknown monitor command: ${textCmd}\nSupported: reset halt | reset | halt | fault | regs\n`;
    }

    // GDB qRcmd 标准响应：先发一条 O<hex> 控制台输出，再返回 OK
    this.sendPacket(`O${stringToHex(output)}`);
    return 'OK';
  }
}
