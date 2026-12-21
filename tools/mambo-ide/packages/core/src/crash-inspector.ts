// SPDX-License-Identifier: Apache-2.0
/**
 * Mambo Web IDE Cortex-M4 / M7 崩溃异常深度诊断与调用栈反解引擎
 *
 * 零外部依赖，纯 TypeScript 实现：
 * 1. 支持在线 SWD (`SwdTraceTransport` + 可选停核 `readCoreReg`) 与离线 `.mambo-repro.json` 快照双模式
 * 2. 完整解码 SCB 故障寄存器：CFSR (MMFSR/BFSR/UFSR)、HFSR、DFSR、MMFAR、BFAR、AFSR、SHCSR、ICSR
 * 3. 按 ARMv7-M 硬件压栈规约解码异常栈帧（EXC_RETURN bit2 判 MSP/PSP、bit4 判 18 字 FPU 扩展帧、xPSR[9] 判 8 字节对齐）
 * 4. 结合 ELF32 `.symtab` 与 Thumb-2 `BL`/`BLX` 指令验证重建多帧可点击调用栈
 * 5. 生成面向嵌入式开发者的详尽中文根因诊断与排查建议（涵盖空指针、栈溢出、中断优先级误配置等）
 */

import {
  parseElf32,
  readElf32VirtualBytes,
  resolveBoardMemoryRegions,
  type MemoryRegionSpec,
  type ParsedElf32,
} from './build-analyzer.ts';
import type { SwdElfSymbol, SwdTraceTransport } from './swd-profiler.ts';
import type { SupportedBoardId } from './types.ts';
import { decodeCortexMFaults, type CortexMFaultReport } from './webusb-stlink.ts';

// ==================== ARMv7-M SCB 寄存器地址 ====================

export const CORTEX_M_CRASH_REGS = {
  ICSR: 0xe000ed04,
  SHCSR: 0xe000ed24,
  CFSR: 0xe000ed28,
  HFSR: 0xe000ed2c,
  DFSR: 0xe000ed30,
  MMFAR: 0xe000ed34,
  BFAR: 0xe000ed38,
  AFSR: 0xe000ed3c,
} as const;

// ==================== 公共类型定义 ====================

export interface CortexMCoreRegisters {
  r0?: number;
  r1?: number;
  r2?: number;
  r3?: number;
  r4?: number;
  r5?: number;
  r6?: number;
  r7?: number;
  r8?: number;
  r9?: number;
  r10?: number;
  r11?: number;
  r12?: number;
  sp?: number;
  lr?: number;
  pc?: number;
  xpsr?: number;
  msp?: number;
  psp?: number;
  primask?: number;
  basepri?: number;
  faultmask?: number;
  control?: number;
}

export interface MemorySegmentSnapshot {
  base: number;
  bytes: Uint8Array;
}

export interface CrashRegisterSnapshot {
  cfsr: number;
  hfsr: number;
  dfsr?: number;
  mmfar?: number;
  bfar?: number;
  afsr?: number;
  shcsr?: number;
  icsr?: number;
  coreRegs?: CortexMCoreRegisters;
  /** 异常压栈起始地址（离线模式中可显式指定，未指定时优先按 EXC_RETURN 选择 PSP/MSP/SP） */
  stackAddress?: number;
  /** 从 stackAddress 开始的连续栈原始字节 */
  stackBytes?: Uint8Array;
  /** 可选附加内存段（可用于离线读取代码段或额外栈数据） */
  memorySegments?: readonly MemorySegmentSnapshot[];
}

export interface CrashInspectInput {
  board?: SupportedBoardId | string;
  customRegions?: readonly MemoryRegionSpec[];
  /** 在线 SWD 传输（非停核/停核均支持读 SCB 与 SRAM） */
  transport?: SwdTraceTransport;
  /** 可选停核核心寄存器读取器（regIndex: 0..15=R0..PC, 16=xPSR, 17=MSP, 18=PSP, 20=SPECIAL） */
  readCoreReg?: (regIndex: number) => Promise<number>;
  /** 离线崩溃快照（用于单测与 .mambo-repro.json 复现） */
  snapshot?: CrashRegisterSnapshot;
  /** 可选手动指定当前 SP / EXC_RETURN LR */
  sp?: number;
  lr?: number;
  /** 可选 ELF32 固件二进制（用于符号反解与 Thumb BL/BLX 调用点指令验证） */
  elfBytes?: Uint8Array;
  /** 可选已解析符号表（若未提供 elfBytes） */
  symbols?: readonly SwdElfSymbol[];
  /** 栈向上扫描最大字节数（默认 512 字节） */
  stackScanBytes?: number;
  /** 调用栈最大帧数（默认 16 帧） */
  maxBacktraceFrames?: number;
}

export interface OfflineCrashInspectInput {
  board?: SupportedBoardId | string;
  customRegions?: readonly MemoryRegionSpec[];
  snapshot: CrashRegisterSnapshot;
  sp?: number;
  lr?: number;
  elfBytes?: Uint8Array;
  symbols?: readonly SwdElfSymbol[];
  stackScanBytes?: number;
  maxBacktraceFrames?: number;
}

export interface DecodedExceptionFrame {
  stackType: 'MSP' | 'PSP' | 'UNKNOWN';
  returnMode: 'Thread' | 'Handler' | 'UNKNOWN';
  excReturn?: number;
  excReturnHex?: string;
  frameAddress: number;
  frameAddressHex: string;
  hasFpuFrame: boolean;
  /** xPSR[9] 为 1 表示硬件压栈前插入了 4 字节 8 字节对齐填充 */
  stackAligned8Byte: boolean;
  frameTotalBytes: number;
  callerSp: number;
  callerSpHex: string;
  r0: number;
  r1: number;
  r2: number;
  r3: number;
  r12: number;
  lr: number;
  pc: number;
  xpsr: number;
  fpuRegs?: {
    s: number[];
    fpscr: number;
  };
}

export interface DecodedIcsrInfo {
  raw: number;
  vectActive: number;
  activeExceptionName: string;
  vectPending: number;
  pendingExceptionName: string;
  retToBase: boolean;
}

export interface DecodedShcsrInfo {
  raw: number;
  activeHandlers: string[];
  pendingHandlers: string[];
  enabledFaultHandlers: string[];
}

export interface DecodedDfsrInfo {
  raw: number;
  flags: string[];
}

export interface CrashBacktraceFrame {
  frameIndex: number;
  address: number;
  addressHex: string;
  symbol: string;
  offset: number;
  section: string;
  sourceHint?: string;
  confidence: 'exact' | 'lr' | 'stack-bl-verified' | 'stack-heuristic';
}

export interface CrashDiagnosisItem {
  code: string;
  category: 'MemManage' | 'BusFault' | 'UsageFault' | 'HardFault' | 'Stack' | 'NullPointer' | 'Interrupt';
  severity: 'critical' | 'error' | 'warning';
  title: string;
  explanation: string;
  suggestions: string[];
}

export interface CrashFaultRegisters {
  cfsr: number;
  hfsr: number;
  dfsr: number;
  mmfar: number;
  bfar: number;
  afsr: number;
  shcsr: number;
  icsr: number;
}

export interface CrashInspectionReport {
  mode: 'live-swd' | 'offline-snapshot';
  board: string;
  hasFault: boolean;
  faultTitle: string;
  registers: CrashFaultRegisters;
  baseFaultReport: CortexMFaultReport;
  icsr: DecodedIcsrInfo;
  shcsr: DecodedShcsrInfo;
  dfsr: DecodedDfsrInfo;
  coreRegs?: CortexMCoreRegisters;
  exceptionFrame?: DecodedExceptionFrame;
  backtrace: CrashBacktraceFrame[];
  diagnoses: CrashDiagnosisItem[];
  summary: string;
  /** 可直接导出为 `.mambo-repro.json` 的可复现快照数据 */
  reproSnapshot: {
    board: string;
    registers: CrashFaultRegisters;
    coreRegs?: CortexMCoreRegisters;
    stackAddress?: number;
    stackBase64?: string;
  };
  warnings: string[];
}

// ==================== 工具函数 ====================

function formatHex32(val: number): string {
  return `0x${(val >>> 0).toString(16).padStart(8, '0')}`;
}

function readU32LE(buf: Uint8Array, offset: number): number {
  return (
    (buf[offset] |
      (buf[offset + 1] << 8) |
      (buf[offset + 2] << 16) |
      (buf[offset + 3] << 24)) >>>
    0
  );
}

function readU16LE(buf: Uint8Array, offset: number): number {
  return (buf[offset] | (buf[offset + 1] << 8)) & 0xffff;
}

function bytesToBase64(bytes: Uint8Array): string {
  let bin = '';
  for (let i = 0; i < bytes.byteLength; i++) {
    bin += String.fromCharCode(bytes[i]);
  }
  if (typeof globalThis.btoa === 'function') {
    return globalThis.btoa(bin);
  }
  // 零依赖纯 JS Base64 编码兜底
  const alphabet = 'ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/';
  let out = '';
  for (let i = 0; i < bytes.length; i += 3) {
    const b0 = bytes[i];
    const b1 = i + 1 < bytes.length ? bytes[i + 1] : 0;
    const b2 = i + 2 < bytes.length ? bytes[i + 2] : 0;
    const triple = (b0 << 16) | (b1 << 8) | b2;
    out += alphabet[(triple >> 18) & 0x3f];
    out += alphabet[(triple >> 12) & 0x3f];
    out += i + 1 < bytes.length ? alphabet[(triple >> 6) & 0x3f] : '=';
    out += i + 2 < bytes.length ? alphabet[triple & 0x3f] : '=';
  }
  return out;
}

function exceptionNumberToName(excNum: number): string {
  switch (excNum) {
    case 0:
      return 'Thread Mode (无活动异常)';
    case 2:
      return 'NMI';
    case 3:
      return 'HardFault';
    case 4:
      return 'MemManage';
    case 5:
      return 'BusFault';
    case 6:
      return 'UsageFault';
    case 11:
      return 'SVCall';
    case 12:
      return 'DebugMonitor';
    case 14:
      return 'PendSV';
    case 15:
      return 'SysTick';
    default:
      if (excNum >= 16) return `External IRQ#${excNum - 16}`;
      return `Reserved Exception #${excNum}`;
  }
}

function decodeIcsr(icsr: number): DecodedIcsrInfo {
  const raw = icsr >>> 0;
  const vectActive = raw & 0x1ff;
  const vectPending = (raw >>> 12) & 0x1ff;
  return {
    raw,
    vectActive,
    activeExceptionName: exceptionNumberToName(vectActive),
    vectPending,
    pendingExceptionName: exceptionNumberToName(vectPending),
    retToBase: ((raw >>> 11) & 1) !== 0,
  };
}

function decodeShcsr(shcsr: number): DecodedShcsrInfo {
  const raw = shcsr >>> 0;
  const activeHandlers: string[] = [];
  const pendingHandlers: string[] = [];
  const enabledFaultHandlers: string[] = [];

  if (raw & (1 << 0)) activeHandlers.push('MemManage');
  if (raw & (1 << 1)) activeHandlers.push('BusFault');
  if (raw & (1 << 3)) activeHandlers.push('UsageFault');
  if (raw & (1 << 7)) activeHandlers.push('SVCall');
  if (raw & (1 << 8)) activeHandlers.push('DebugMonitor');
  if (raw & (1 << 10)) activeHandlers.push('PendSV');
  if (raw & (1 << 11)) activeHandlers.push('SysTick');

  if (raw & (1 << 12)) pendingHandlers.push('UsageFault');
  if (raw & (1 << 13)) pendingHandlers.push('MemManage');
  if (raw & (1 << 14)) pendingHandlers.push('BusFault');
  if (raw & (1 << 15)) pendingHandlers.push('SVCall');

  if (raw & (1 << 16)) enabledFaultHandlers.push('MemManage');
  if (raw & (1 << 17)) enabledFaultHandlers.push('BusFault');
  if (raw & (1 << 18)) enabledFaultHandlers.push('UsageFault');

  return { raw, activeHandlers, pendingHandlers, enabledFaultHandlers };
}

function decodeDfsr(dfsr: number): DecodedDfsrInfo {
  const raw = dfsr >>> 0;
  const flags: string[] = [];
  if (raw & (1 << 0)) flags.push('DFSR.HALTED（调试停机请求）');
  if (raw & (1 << 1)) flags.push('DFSR.BKPT（断点指令/FPB 命中）');
  if (raw & (1 << 2)) flags.push('DFSR.DWTTRAP（DWT 观察点触发）');
  if (raw & (1 << 3)) flags.push('DFSR.VCATCH（向量捕获命中）');
  if (raw & (1 << 4)) flags.push('DFSR.EXTERNAL（外部调试请求）');
  return { raw, flags };
}

function isExcReturn(val: number | undefined): boolean {
  if (val === undefined) return false;
  return (((val >>> 0) & 0xf0000000) >>> 0) === 0xf0000000;
}

// ==================== 符号索引与指令检验 ====================

interface IndexedFunc {
  name: string;
  start: number;
  end: number;
  section: string;
}

class CrashSymbolResolver {
  private readonly funcs: IndexedFunc[] = [];
  private readonly codeRanges: Array<{ start: number; end: number; section: string }> = [];

  constructor(parsedElf: ParsedElf32 | null, extraSymbols?: readonly SwdElfSymbol[], regions?: readonly MemoryRegionSpec[]) {
    const raw: Array<{ name: string; start: number; size: number; section: string }> = [];

    if (parsedElf) {
      for (const sec of parsedElf.sections) {
        if (sec.isAlloc && sec.isExec && sec.size > 0) {
          this.codeRanges.push({
            start: sec.addr >>> 0,
            end: (sec.addr + sec.size) >>> 0,
            section: sec.name,
          });
        }
      }
      for (const sym of parsedElf.symbols) {
        if (sym.type === 'function' || (sym.type === 'other' && this.isInCodeRange(sym.address))) {
          raw.push({
            name: sym.name,
            start: (sym.address & ~1) >>> 0,
            size: sym.size >>> 0,
            section: sym.sectionName || '.text',
          });
        }
      }
    }

    if (extraSymbols) {
      for (const sym of extraSymbols) {
        if (!sym.name) continue;
        if (sym.type === 'function' || sym.type === undefined) {
          raw.push({
            name: sym.name,
            start: (sym.address & ~1) >>> 0,
            size: sym.size >>> 0,
            section: '.text',
          });
        }
      }
    }

    if (this.codeRanges.length === 0 && regions) {
      for (const r of regions) {
        if (r.kind === 'flash' || r.name === 'ITCM') {
          this.codeRanges.push({
            start: r.base >>> 0,
            end: (r.base + r.sizeBytes) >>> 0,
            section: r.name,
          });
        }
      }
    }

    raw.sort((a, b) => a.start - b.start || b.size - a.size);
    // 去重同起始地址
    for (let i = 0; i < raw.length; i++) {
      const cur = raw[i];
      if (this.funcs.length > 0 && this.funcs[this.funcs.length - 1].start === cur.start) {
        continue;
      }
      let end = cur.size > 0 ? (cur.start + cur.size) >>> 0 : (cur.start + 2) >>> 0;
      if (cur.size === 0 && i + 1 < raw.length) {
        const nextStart = raw[i + 1].start;
        if (nextStart > cur.start && nextStart - cur.start <= 0x2000) {
          end = nextStart;
        }
      }
      this.funcs.push({ name: cur.name, start: cur.start, end, section: cur.section });
    }
  }

  public isInCodeRange(addr: number): boolean {
    const a = (addr & ~1) >>> 0;
    if (a === 0) return false;
    return this.codeRanges.some((r) => a >= r.start && a < r.end);
  }

  public resolve(addr: number): { symbol: string; offset: number; section: string; matched: boolean } {
    const clean = (addr & ~1) >>> 0;
    let lo = 0;
    let hi = this.funcs.length - 1;
    while (lo <= hi) {
      const mid = (lo + hi) >>> 1;
      const fn = this.funcs[mid];
      if (clean < fn.start) {
        hi = mid - 1;
      } else if (clean >= fn.end) {
        lo = mid + 1;
      } else {
        return {
          symbol: fn.name,
          offset: (clean - fn.start) >>> 0,
          section: fn.section,
          matched: true,
        };
      }
    }
    const sec = this.codeRanges.find((r) => clean >= r.start && clean < r.end)?.section ?? 'unknown';
    return {
      symbol: `<unknown@${formatHex32(clean)}>`,
      offset: 0,
      section: sec,
      matched: false,
    };
  }
}

/** 校验返回地址 retAddr（已清 Thumb bit0）之前是否为 ARM Thumb-2 `BL`/`BLX` 调用指令 */
function verifyPrecedingThumbCall(
  retAddr: number,
  readCodeBytes: (addr: number, len: number) => Uint8Array | null
): { verified: boolean; callSite: number; kind?: 'BL32' | 'BLX16' } {
  const cleanRet = (retAddr & ~1) >>> 0;
  if (cleanRet < 4) return { verified: false, callSite: cleanRet };

  // 1. 先检查前 4 字节是否为 32 位 Thumb-2 BL / BLX(imm)
  //    BL     : hw1 = 11110 S imm10 (0xF000..0xF7FF), hw2 = 11 J1 1 J2 imm11 ((hw2 & 0xD000) === 0xD000)
  //    BLX imm: hw1 = 11110 S imm10 (0xF000..0xF7FF), hw2 = 11 J1 0 J2 imm10 0 ((hw2 & 0xD001) === 0xC000)
  const prev4 = readCodeBytes((cleanRet - 4) >>> 0, 4);
  if (prev4 && prev4.byteLength === 4) {
    const hw1 = readU16LE(prev4, 0);
    const hw2 = readU16LE(prev4, 2);
    if ((hw1 & 0xf800) === 0xf000) {
      if ((hw2 & 0xd000) === 0xd000 || (hw2 & 0xd001) === 0xc000) {
        return { verified: true, callSite: (cleanRet - 4) >>> 0, kind: 'BL32' };
      }
    }
  }

  // 2. 检查前 2 字节是否为 16 位 Thumb BLX Rm：0100 0111 1 Rm 000 ((hw & 0xFF87) === 0x4780)
  const prev2 = prev4 ? prev4.subarray(2, 4) : readCodeBytes((cleanRet - 2) >>> 0, 2);
  if (prev2 && prev2.byteLength === 2) {
    const hw = readU16LE(prev2, 0);
    if ((hw & 0xff87) === 0x4780) {
      return { verified: true, callSite: (cleanRet - 2) >>> 0, kind: 'BLX16' };
    }
  }

  return { verified: false, callSite: cleanRet };
}

// ==================== 异常栈帧解码与调用栈重建 ====================

function decodeExceptionFrameFromBytes(
  stackAddr: number,
  stackBytes: Uint8Array,
  excReturn?: number
): DecodedExceptionFrame | undefined {
  if (stackBytes.byteLength < 32) return undefined;

  const validExc = isExcReturn(excReturn);
  const stackType: DecodedExceptionFrame['stackType'] = validExc
    ? ((excReturn! & 0x04) !== 0 ? 'PSP' : 'MSP')
    : 'UNKNOWN';
  const returnMode: DecodedExceptionFrame['returnMode'] = validExc
    ? ((excReturn! & 0x08) !== 0 ? 'Thread' : 'Handler')
    : 'UNKNOWN';
  const hasFpuFrame = validExc ? (excReturn! & 0x10) === 0 : false;

  const r0 = readU32LE(stackBytes, 0);
  const r1 = readU32LE(stackBytes, 4);
  const r2 = readU32LE(stackBytes, 8);
  const r3 = readU32LE(stackBytes, 12);
  const r12 = readU32LE(stackBytes, 16);
  const lr = readU32LE(stackBytes, 20);
  const pc = readU32LE(stackBytes, 24);
  const xpsr = readU32LE(stackBytes, 28);

  const stackAligned8Byte = ((xpsr >>> 9) & 1) !== 0;
  const baseWordsBytes = hasFpuFrame ? 104 : 32; // 8基本字(32B) + 18 FPU字(72B) = 104B
  const frameTotalBytes = baseWordsBytes + (stackAligned8Byte ? 4 : 0);
  const callerSp = (stackAddr + frameTotalBytes) >>> 0;

  let fpuRegs: DecodedExceptionFrame['fpuRegs'];
  if (hasFpuFrame && stackBytes.byteLength >= 104) {
    const s: number[] = [];
    for (let i = 0; i < 16; i++) {
      s.push(readU32LE(stackBytes, 32 + i * 4));
    }
    const fpscr = readU32LE(stackBytes, 32 + 16 * 4);
    fpuRegs = { s, fpscr };
  }

  return {
    stackType,
    returnMode,
    excReturn: validExc ? excReturn! >>> 0 : undefined,
    excReturnHex: validExc ? formatHex32(excReturn!) : undefined,
    frameAddress: stackAddr >>> 0,
    frameAddressHex: formatHex32(stackAddr),
    hasFpuFrame,
    stackAligned8Byte,
    frameTotalBytes,
    callerSp,
    callerSpHex: formatHex32(callerSp),
    r0,
    r1,
    r2,
    r3,
    r12,
    lr,
    pc,
    xpsr,
    fpuRegs,
  };
}

function buildBacktrace(
  exceptionFrame: DecodedExceptionFrame | undefined,
  coreRegs: CortexMCoreRegisters | undefined,
  stackAddr: number | undefined,
  stackBytes: Uint8Array | undefined,
  resolver: CrashSymbolResolver,
  readCodeBytes: ((addr: number, len: number) => Uint8Array | null) | null,
  maxFrames: number
): CrashBacktraceFrame[] {
  const frames: CrashBacktraceFrame[] = [];
  const pushFrame = (
    address: number,
    confidence: CrashBacktraceFrame['confidence'],
    sourceHint?: string
  ): void => {
    if (frames.length >= maxFrames) return;
    const cleanAddr = (address & ~1) >>> 0;
    if (cleanAddr === 0) return;
    // 跳过相邻完全重复的地址
    if (frames.length > 0 && frames[frames.length - 1].address === cleanAddr) return;
    const res = resolver.resolve(cleanAddr);
    frames.push({
      frameIndex: frames.length,
      address: cleanAddr,
      addressHex: formatHex32(cleanAddr),
      symbol: res.symbol,
      offset: res.offset,
      section: res.section,
      sourceHint,
      confidence,
    });
  };

  // Frame 0: 异常现场 PC（优先异常压栈帧 PC，其次核心寄存器 PC）
  const faultPc = exceptionFrame?.pc ?? coreRegs?.pc;
  if (faultPc !== undefined && faultPc !== 0 && faultPc !== 0xffffffff) {
    pushFrame(faultPc, 'exact', exceptionFrame ? '异常压栈帧 PC' : '当前核心寄存器 PC');
  }

  // Frame 1: 异常现场 LR
  const faultLr = exceptionFrame?.lr ?? coreRegs?.lr;
  if (
    faultLr !== undefined &&
    faultLr !== 0 &&
    faultLr !== 0xffffffff &&
    !isExcReturn(faultLr)
  ) {
    const cleanLr = (faultLr & ~1) >>> 0;
    let callAddr = cleanLr;
    let hint = '异常压栈帧 LR';
    if (readCodeBytes) {
      const check = verifyPrecedingThumbCall(cleanLr, readCodeBytes);
      if (check.verified) {
        callAddr = check.callSite;
        hint = `异常压栈帧 LR (已验证 ${check.kind} 调用点)`;
      }
    }
    if (resolver.isInCodeRange(callAddr) || resolver.resolve(callAddr).matched) {
      pushFrame(callAddr, 'lr', hint);
    }
  }

  // Frame 2..N: 从 callerSp 向上扫描栈中的候选 Thumb 返回地址
  if (stackAddr !== undefined && stackBytes && stackBytes.byteLength >= 4) {
    const startOffset = exceptionFrame ? exceptionFrame.callerSp - stackAddr : 0;
    const alignedStart = Math.max(0, (startOffset + 3) & ~3);

    for (let off = alignedStart; off + 4 <= stackBytes.byteLength && frames.length < maxFrames; off += 4) {
      const word = readU32LE(stackBytes, off);
      // Cortex-M Thumb 返回地址 bit0 必须为 1，排除 EXC_RETURN 与全 1 哨兵值
      if ((word & 1) === 0 || word === 0xffffffff || isExcReturn(word)) continue;
      const cleanRet = (word & ~1) >>> 0;
      if (!resolver.isInCodeRange(cleanRet)) continue;

      if (readCodeBytes) {
        const check = verifyPrecedingThumbCall(cleanRet, readCodeBytes);
        if (check.verified) {
          pushFrame(
            check.callSite,
            'stack-bl-verified',
            `栈偏移 +0x${off.toString(16)} (${check.kind} 返回地址 ${formatHex32(word)})`
          );
        }
      } else {
        const symRes = resolver.resolve(cleanRet);
        if (symRes.matched) {
          pushFrame(
            cleanRet,
            'stack-heuristic',
            `栈偏移 +0x${off.toString(16)} (候选返回地址 ${formatHex32(word)})`
          );
        }
      }
    }
  }

  return frames;
}

// ==================== 全面中文根因诊断与排查建议 ====================

function isAddressInsideRam(addr: number, regions: readonly MemoryRegionSpec[]): boolean {
  const a = addr >>> 0;
  return regions.some((r) => r.kind === 'ram' && a >= r.base && a <= r.base + r.sizeBytes);
}

function isNearRamLowerBound(addr: number, regions: readonly MemoryRegionSpec[]): boolean {
  const a = addr >>> 0;
  return regions.some((r) => r.kind === 'ram' && a >= r.base && a < r.base + 64);
}

function buildChineseDiagnoses(
  regs: CrashFaultRegisters,
  icsr: DecodedIcsrInfo,
  coreRegs: CortexMCoreRegisters | undefined,
  exceptionFrame: DecodedExceptionFrame | undefined,
  regions: readonly MemoryRegionSpec[]
): CrashDiagnosisItem[] {
  const items: CrashDiagnosisItem[] = [];
  const cfsr = regs.cfsr >>> 0;
  const hfsr = regs.hfsr >>> 0;
  const mmfar = regs.mmfar >>> 0;
  const bfar = regs.bfar >>> 0;

  const mmarValid = (cfsr & (1 << 7)) !== 0;
  const bfarValid = (cfsr & (1 << 15)) !== 0;

  // --- 专项检测 1：空指针 / 低地址解引用 ---
  if (mmarValid && mmfar < 0x1000) {
    items.push({
      code: 'NULL_POINTER_MMFAR',
      category: 'NullPointer',
      severity: 'critical',
      title: `疑似空指针解引用（MMFAR = ${formatHex32(mmfar)} < 0x1000）`,
      explanation: `处理器尝试访问零页低地址 ${formatHex32(mmfar)}，通常源于对 NULL 指针或其结构体成员（偏移 +0x${mmfar.toString(16)}）执行了读写操作。`,
      suggestions: [
        '优先检查崩溃 PC 处指针解引用前是否漏判 NULL（例如 `DEVICE_DT_GET()`、`device_is_ready()`、`k_malloc()` 或回调指针）。',
        '若偏移地址非 0（如 0x00000018），可在结构体内按该字节偏移定位具体访问的成员字段。',
        '开启 `CONFIG_NULL_POINTER_EXCEPTION_DETECTION_DWT` 或 `CONFIG_MPU_ALLOW_FLASH_WRITE=n` 帮助尽早捕获。',
      ],
    });
  } else if (bfarValid && bfar < 0x1000) {
    items.push({
      code: 'NULL_POINTER_BFAR',
      category: 'NullPointer',
      severity: 'critical',
      title: `疑似空指针总线访问（BFAR = ${formatHex32(bfar)} < 0x1000）`,
      explanation: `数据总线访问了极低地址 ${formatHex32(bfar)}，典型诱因为空结构体指针按偏移访问成员或未初始化的函数/设备指针。`,
      suggestions: [
        '检查崩溃函数内所有指针参数、设备句柄 `const struct device *` 与 DMA 描述符指针是否为 NULL。',
        '核对传感器/电机驱动初始化顺序，确认在 `SYS_INIT` 完成前未提前调用驱动接口。',
      ],
    });
  }

  // --- 专项检测 2：栈溢出越界 ---
  const activeSp =
    exceptionFrame?.frameAddress ??
    coreRegs?.sp ??
    coreRegs?.psp ??
    coreRegs?.msp;
  const spOutOfSram = activeSp !== undefined && activeSp !== 0 && !isAddressInsideRam(activeSp, regions);
  const spNearBottom = activeSp !== undefined && isNearRamLowerBound(activeSp, regions);
  const hasStackingFault = (cfsr & ((1 << 4) | (1 << 12))) !== 0; // MSTKERR | STKERR

  if (hasStackingFault || spOutOfSram || spNearBottom) {
    items.push({
      code: 'STACK_OVERFLOW',
      category: 'Stack',
      severity: 'critical',
      title: `检测到栈溢出或栈指针越界（SP = ${activeSp !== undefined ? formatHex32(activeSp) : '未知'}）`,
      explanation: spOutOfSram
        ? `当前栈指针 ${formatHex32(activeSp!)} 已越出目标板合法 SRAM 区间，导致异常压栈失败或踩踏保护区。`
        : '异常进入阶段硬件压栈触发内存/总线错误，或栈指针逼近 SRAM 下界，这是线程栈/中断栈溢出的典型特征。',
      suggestions: [
        '增大对应线程的 `K_THREAD_STACK_DEFINE`、`CONFIG_MAIN_STACK_SIZE` 或中断栈 `CONFIG_ISR_STACK_SIZE`。',
        '检查函数内是否定义了大型局部数组（如 `float buf[512]`）或深度递归，优先改用 `static` 或全局缓冲区。',
        '在 `prj.conf` 中启用 `CONFIG_MPU_STACK_GUARD=y` 与 `CONFIG_THREAD_ANALYZER=y`，并在 Build Analyzer 中检查 `.su` 栈帧和 `0xAA` 栈水位。',
      ],
    });
  }

  // --- MMFSR (CFSR bits 0..7) ---
  if (cfsr & (1 << 0)) {
    items.push({
      code: 'IACCVIOL',
      category: 'MemManage',
      severity: 'error',
      title: 'MMFSR.IACCVIOL：取指内存访问违规',
      explanation: '处理器尝试从不可执行区域（XN，如外设寄存器区、未授权 SRAM 或空地址 0x00000000）取指执行。',
      suggestions: [
        '检查函数指针回调是否未初始化、被越界写破坏或为 NULL。',
        '检查栈溢出是否篡改了栈上保存的返回地址 LR，导致函数返回跳转到非法地址。',
      ],
    });
  }
  if (cfsr & (1 << 1)) {
    items.push({
      code: 'DACCVIOL',
      category: 'MemManage',
      severity: 'error',
      title: `MMFSR.DACCVIOL：数据内存访问违规${mmarValid ? ` @ ${formatHex32(mmfar)}` : ''}`,
      explanation: '数据加载或存储指令违反了 MPU 保护规则（如写只读 Flash、触碰 MPU Stack Guard 页或访问空指针保护页）。',
      suggestions: [
        mmarValid
          ? `重点定位访问目标地址 ${formatHex32(mmfar)} 的代码语句，核对该地址是否落在只读段或 MPU 哨兵页内。`
          : '检查崩溃 PC 处涉及指针写入、数组下标越界或结构体强制类型转换的代码。',
        '若在 STM32H7 启用了 MPU + D-Cache，确认 DMA 缓冲区位于配置了 Non-Cacheable 属性的 SRAM 区域。',
      ],
    });
  }
  if (cfsr & (1 << 3)) {
    items.push({
      code: 'MUNSTKERR',
      category: 'MemManage',
      severity: 'error',
      title: 'MMFSR.MUNSTKERR：异常返回出栈 MPU 错误',
      explanation: '异常退出硬件自动出栈恢复 R0-R3/R12/LR/PC/xPSR 时触发 MPU 访问违规。',
      suggestions: [
        '检查异常处理函数或上下文切换代码是否意外修改了 PSP/MSP 指针。',
        '排查线程栈是否已被破坏导致出栈跨越了 MPU 保护边界。',
      ],
    });
  }
  if (cfsr & (1 << 4)) {
    items.push({
      code: 'MSTKERR',
      category: 'MemManage',
      severity: 'critical',
      title: 'MMFSR.MSTKERR：异常进入压栈 MPU 错误',
      explanation: '进入中断或异常时，硬件向当前栈压入上下文帧触碰了 MPU 禁止写区域（常见于 Zephyr MPU Stack Guard 捕获栈溢出）。',
      suggestions: [
        '几乎可以确定触发了线程栈溢出并命中 `CONFIG_MPU_STACK_GUARD` 保护页，请立即调大对应线程栈容量。',
        '检查中断嵌套期间 `CONFIG_ISR_STACK_SIZE` 是否充足。',
      ],
    });
  }
  if (cfsr & (1 << 5)) {
    items.push({
      code: 'MLSPERR',
      category: 'MemManage',
      severity: 'error',
      title: 'MMFSR.MLSPERR：浮点惰性状态保存（Lazy Stacking）MPU 错误',
      explanation: 'Cortex-M4F/M7 在中断中首次使用 FPU 触发硬件惰性压栈（S0-S15/FPSCR）时，栈空间不足并撞上 MPU 保护页。',
      suggestions: [
        '浮点线程或中断会额外消耗 72~104 字节压栈空间，请为使用浮点运算（如 PID/EKF/姿态解算）的线程增加至少 256B 栈余量。',
        '确认已正确配置 `CONFIG_FPU=y` 与 `CONFIG_FPU_SHARING=y`。',
      ],
    });
  }

  // --- BFSR (CFSR bits 8..15) ---
  if (cfsr & (1 << 8)) {
    items.push({
      code: 'IBUSERR',
      category: 'BusFault',
      severity: 'error',
      title: 'BFSR.IBUSERR：取指总线错误',
      explanation: '预取指令阶段收到总线错误响应（例如跳转到未映射内存地址、无效函数指针或已断电外部存储区）。',
      suggestions: [
        '检查崩溃栈帧中的 PC 与 LR 是否落在合法 Flash 范围（`0x08000000` 起）。',
        '排查虚表/回调结构体指针是否越界或未初始化，以及中断向量表 `VTOR` 是否指向正确基址。',
      ],
    });
  }
  if (cfsr & (1 << 9)) {
    items.push({
      code: 'PRECISERR',
      category: 'BusFault',
      severity: 'error',
      title: `BFSR.PRECISERR：精确数据总线错误${bfarValid ? ` @ ${formatHex32(bfar)}` : ''}`,
      explanation: `数据总线访问收到错误响应，压栈 PC 精确指向触发故障的访存指令${bfarValid ? `，故障访问地址 BFAR = ${formatHex32(bfar)}` : ''}。`,
      suggestions: [
        bfarValid
          ? `检查地址 ${formatHex32(bfar)} 是否位于合法 SRAM/外设空间；若为外设寄存器地址，核对该外设 RCC 时钟是否已使能。`
          : '检查崩溃 PC 处指针读写地址合法性及外设时钟使能状态。',
        '排查数组越界访问到未实现内存洞（Reserved Address Space）的情况。',
      ],
    });
  }
  if (cfsr & (1 << 10)) {
    items.push({
      code: 'IMPRECISERR',
      category: 'BusFault',
      severity: 'error',
      title: 'BFSR.IMPRECISERR：非精确数据总线错误（写缓冲异步报错）',
      explanation: '因 Cortex-M 写缓冲（Write Buffer）异步提交，总线错误在指令执行数拍后才上报，压栈 PC 往往晚于真实出错指令若干条。',
      suggestions: [
        '排查压栈 PC 之前 5~15 条指令内的所有指针写操作、外设寄存器写入或 DMA 缓冲写越界。',
        '调试阶段可临时设置 `SCnSCB->ACTLR |= SCnSCB_ACTLR_DISDEFWBUF_Msk` 禁用写缓冲，将非精确错误转为 `PRECISERR` 精准定位指令与 BFAR。',
      ],
    });
  }
  if (cfsr & (1 << 11)) {
    items.push({
      code: 'UNSTKERR',
      category: 'BusFault',
      severity: 'error',
      title: 'BFSR.UNSTKERR：异常返回出栈总线错误',
      explanation: '异常返回期间硬件从栈恢复寄存器时发生总线错误，通常意味着当前栈指针指向非法内存区间。',
      suggestions: [
        '检查异常退出前 SP/PSP/MSP 是否被误改写或清零。',
        '确认目标 SRAM 区域（如 STM32H7 SRAM1/SRAM2/DTCM）电源和时钟域已启用。',
      ],
    });
  }
  if (cfsr & (1 << 12)) {
    items.push({
      code: 'STKERR',
      category: 'BusFault',
      severity: 'critical',
      title: 'BFSR.STKERR：异常进入压栈总线错误',
      explanation: '进入中断/异常时硬件压栈遭遇总线错误，最常见原因是栈溢出越出 SRAM 下界进入未映射地址区。',
      suggestions: [
        '检查初始 MSP（向量表首字）与线程栈顶指针是否位于合法 SRAM 区间。',
        '调大主线程栈、工作队列栈及 ISR 中断栈大小，并消除大尺寸栈局部数组。',
      ],
    });
  }
  if (cfsr & (1 << 13)) {
    items.push({
      code: 'LSPERR',
      category: 'BusFault',
      severity: 'error',
      title: 'BFSR.LSPERR：浮点惰性保存总线错误',
      explanation: 'FPU 惰性压栈写入浮点上下文时触发总线错误，通常因栈指针越界。',
      suggestions: [
        '检查线程栈空间是否足够容纳 FPU 扩展压栈帧（+72B）及中断嵌套开销。',
      ],
    });
  }

  // --- UFSR (CFSR bits 16..31) ---
  if (cfsr & (1 << 16)) {
    items.push({
      code: 'UNDEFINSTR',
      category: 'UsageFault',
      severity: 'error',
      title: 'UFSR.UNDEFINSTR：未定义指令异常',
      explanation: '处理器译码遇到非法指令编码，常因函数指针跑飞跳入数据段、Flash 未擦写区域（0xFFFF）或编译目标 CPU 架构不匹配。',
      suggestions: [
        '核对编译参数 `-mcpu=cortex-m4` / `-mcpu=cortex-m7` 与实际芯片是否一致。',
        '检查崩溃 PC 处指令字节，确认未因数组越界破坏返回地址或函数指针表。',
      ],
    });
  }
  if (cfsr & (1 << 17)) {
    items.push({
      code: 'INVSTATE',
      category: 'UsageFault',
      severity: 'error',
      title: 'UFSR.INVSTATE：非法处理器状态（EPSR.T=0）',
      explanation: 'Cortex-M 仅支持 Thumb 指令集（T 位必须为 1）；尝试跳转到最低位 bit0=0 的地址（ARM 模式）会立即触发 INVSTATE。',
      suggestions: [
        '检查手工构造的函数指针、跳转表、Bootloader 跳转地址或中断向量表项是否遗漏设置 Thumb 位（`addr | 1`）。',
        '检查栈破坏是否导致从栈弹出的 xPSR 的 T 位（bit 24）被清零。',
      ],
    });
  }
  if (cfsr & (1 << 18)) {
    items.push({
      code: 'INVPC',
      category: 'UsageFault',
      severity: 'error',
      title: 'UFSR.INVPC：非法 PC / EXC_RETURN 加载',
      explanation: '异常返回时加载了非法的 `EXC_RETURN` 值，或中断/上下文切换代码破坏了栈帧中的 LR。',
      suggestions: [
        '检查汇编上下文切换、中断服务函数是否错误修改了 LR 寄存器或未配对压栈/出栈。',
        '排查是否误将普通 C 函数指针当作异常返回码，或在错误的特权级/中断优先级下执行了上下文切换。',
      ],
    });
  }
  if (cfsr & (1 << 19)) {
    items.push({
      code: 'NOCP',
      category: 'UsageFault',
      severity: 'error',
      title: 'UFSR.NOCP：协处理器（FPU）未使能',
      explanation: '代码执行了硬件浮点指令（VFP/FPU），但 `SCB->CPACR` 尚未使能 CP10/CP11，或线程未声明 `K_FP_REGS` 选项。',
      suggestions: [
        '确认 `prj.conf` 已开启 `CONFIG_FPU=y`（多线程浮点需同时开启 `CONFIG_FPU_SHARING=y`）。',
        '核对链接的静态库与编译参数 `-mfloat-abi=hard -mfpu=fpv4-sp-d16/fpv5-d16` 是否统一。',
      ],
    });
  }
  if (cfsr & (1 << 24)) {
    items.push({
      code: 'UNALIGNED',
      category: 'UsageFault',
      severity: 'error',
      title: 'UFSR.UNALIGNED：非对齐内存访问',
      explanation: '对未按 4 字节/8 字节对齐的地址执行了 `LDM`/`STM`/`LDRD`/`STRD`（如访问 64 位整数或双精度浮点）或开启了 `CCR.UNALIGN_TRP`。',
      suggestions: [
        '检查对 `uint8_t[]` 串口/CAN 报文缓冲区强转为结构体或 `uint32_t*`/`double*` 的代码，改用 `memcpy()` 或 Zephyr `sys_get_le32()` 安全解包。',
        '对必须按对齐访问的通信结构体添加 `__aligned(4)` 修饰或移除不当的 `__packed` 强转。',
      ],
    });
  }
  if (cfsr & (1 << 25)) {
    items.push({
      code: 'DIVBYZERO',
      category: 'UsageFault',
      severity: 'error',
      title: 'UFSR.DIVBYZERO：整数除零异常',
      explanation: '在开启 `SCB->CCR.DIV_0_TRP` 的前提下，执行了除数为 0 的 `SDIV`/`UDIV` 整数除法指令。',
      suggestions: [
        '定位崩溃 PC 处的 `/` 或 `%` 整数运算，增加除数非零保护（常见于采样周期 `dt == 0`、编码器分母或波特率分频计算）。',
      ],
    });
  }

  // --- HFSR ---
  if (hfsr & (1 << 1)) {
    items.push({
      code: 'VECTTBL',
      category: 'HardFault',
      severity: 'critical',
      title: 'HFSR.VECTTBL：读取中断向量表总线错误',
      explanation: '响应异常/中断时，处理器从 `SCB->VTOR` 指向的向量表读取入口地址遭遇总线错误。',
      suggestions: [
        '检查 `SCB->VTOR` 寄存器值是否对齐（至少 128/256/512 字节对齐）且落在合法 Flash/SRAM 区间。',
        '确认链接脚本中 `.isr_vector` / `rom_start` 位于正确的起始偏移，Bootloader 跳转前已更新 VTOR。',
      ],
    });
  }
  if (hfsr & (1 << 30)) {
    items.push({
      code: 'FORCED',
      category: 'HardFault',
      severity: 'critical',
      title: 'HFSR.FORCED：可配置异常升级为 HardFault',
      explanation: '原始 MemManage / BusFault / UsageFault / SVCall 因对应 Handler 未使能、被当前中断优先级屏蔽，或已在异常处理中再次出错而被强制升级为 HardFault。',
      suggestions: [
        '结合上方解码出的 CFSR 具体子标志定位第一现场；若 CFSR 全为 0，重点排查是否在关中断（PRIMASK=1）或高优先级 ISR 中执行了 `SVC` / `k_yield()` / 阻塞内核 API。',
        '核对所有 `IRQ_CONNECT` 优先级是否合法：确保未超出 `CONFIG_NUM_IRQ_PRIO_BITS` 且未与 Zephyr 零延迟中断（`IRQ_ZERO_LATENCY`）混用内核调度 API。',
      ],
    });
  }

  // --- 专项检测 3：中断优先级误配置 / ISR 上下文违规 ---
  const inInterruptOrEscalated =
    ((hfsr & (1 << 30)) !== 0 && cfsr === 0) ||
    (icsr.vectActive >= 16 && (cfsr !== 0 || hfsr !== 0)) ||
    (coreRegs?.basepri !== undefined && coreRegs.basepri !== 0 && (hfsr & (1 << 30)) !== 0) ||
    (coreRegs?.primask !== undefined && (coreRegs.primask & 1) !== 0 && (hfsr & (1 << 30)) !== 0 && cfsr === 0);

  if (inInterruptOrEscalated) {
    items.push({
      code: 'IRQ_PRIORITY_MISCONFIG',
      category: 'Interrupt',
      severity: 'warning',
      title: '疑似中断优先级误配置或在中断上下文调用非法内核 API',
      explanation:
        cfsr === 0 && (hfsr & (1 << 30)) !== 0
          ? '检测到 `HFSR.FORCED` 但 CFSR 全部清零，最常见原因是在 `PRIMASK=1` / 高优先级 ISR 中触发了 `SVC` 指令（如误调用阻塞/调度接口），或中断优先级抢占配置冲突导致故障升级。'
          : `故障发生在中断上下文（${icsr.activeExceptionName}）或屏蔽优先级（BASEPRI=0x${(coreRegs?.basepri ?? 0).toString(16)}）生效期间。`,
      suggestions: [
        '严禁在 ISR 中调用 `k_sleep()`、`k_mutex_lock()` 或带非零超时的 `k_sem_take()`，仅可使用 `K_NO_WAIT` 或投递至 `k_work_submit()`。',
        '检查 STM32 `IRQ_CONNECT(irq, prio, ...)` 优先级数值：数值越小优先级越高，不要随意设为 0 抢占 Zephyr 内核 `BASEPRI` 临界区（除非明确声明 `IRQ_ZERO_LATENCY` 且完全不调内核 API）。',
      ],
    });
  }

  return items;
}

// ==================== 核心离线分析流程 ====================

function runCrashAnalysisCore(
  mode: CrashInspectionReport['mode'],
  board: string,
  regs: CrashFaultRegisters,
  coreRegs: CortexMCoreRegisters | undefined,
  stackAddr: number | undefined,
  stackBytes: Uint8Array | undefined,
  memorySegments: readonly MemorySegmentSnapshot[],
  elfBytes: Uint8Array | undefined,
  extraSymbols: readonly SwdElfSymbol[] | undefined,
  customRegions: readonly MemoryRegionSpec[] | undefined,
  maxFrames: number,
  explicitLr: number | undefined,
  warnings: string[]
): CrashInspectionReport {
  const regions = resolveBoardMemoryRegions(board, customRegions);

  let parsedElf: ParsedElf32 | null = null;
  if (elfBytes && elfBytes.byteLength > 0) {
    try {
      parsedElf = parseElf32(elfBytes);
    } catch (err) {
      warnings.push(`ELF32 解析失败（调用栈将降级为纯地址展示）：${err instanceof Error ? err.message : String(err)}`);
    }
  }

  const baseFaultReport = decodeCortexMFaults(regs.cfsr, regs.hfsr, regs.mmfar, regs.bfar);
  const icsr = decodeIcsr(regs.icsr);
  const shcsr = decodeShcsr(regs.shcsr);
  const dfsr = decodeDfsr(regs.dfsr);

  const excReturnCandidate = explicitLr ?? coreRegs?.lr;
  const exceptionFrame =
    stackAddr !== undefined && stackBytes && stackBytes.byteLength >= 32
      ? decodeExceptionFrameFromBytes(stackAddr, stackBytes, excReturnCandidate)
      : undefined;

  const resolver = new CrashSymbolResolver(parsedElf, extraSymbols, regions);

  // 组装代码字节读取器（优先 ELF32，其次离线内存段）
  const hasCodeSource = Boolean(parsedElf && elfBytes) || memorySegments.length > 0;
  const readCodeBytes = hasCodeSource
    ? (addr: number, len: number): Uint8Array | null => {
        if (parsedElf && elfBytes) {
          const fromElf = readElf32VirtualBytes(elfBytes, parsedElf, addr, len);
          if (fromElf) return fromElf;
        }
        for (const seg of memorySegments) {
          const segStart = seg.base >>> 0;
          const segEnd = (segStart + seg.bytes.byteLength) >>> 0;
          if (addr >= segStart && addr + len <= segEnd) {
            const off = addr - segStart;
            return seg.bytes.subarray(off, off + len);
          }
        }
        return null;
      }
    : null;

  const backtrace = buildBacktrace(
    exceptionFrame,
    coreRegs,
    stackAddr,
    stackBytes,
    resolver,
    readCodeBytes,
    maxFrames
  );

  const diagnoses = buildChineseDiagnoses(regs, icsr, coreRegs, exceptionFrame, regions);
  const hasFault = baseFaultReport.hasFault || diagnoses.length > 0 || (icsr.vectActive >= 3 && icsr.vectActive <= 6);

  let faultTitle = '系统正常（未检测到异常故障标志）';
  if (hasFault) {
    if (diagnoses.length > 0) {
      faultTitle = diagnoses[0].title;
    } else if (icsr.vectActive >= 3 && icsr.vectActive <= 6) {
      faultTitle = `处于 ${icsr.activeExceptionName} 异常处理中`;
    } else {
      faultTitle = baseFaultReport.summary;
    }
  }

  const summaryParts: string[] = [];
  summaryParts.push(faultTitle);
  if (backtrace.length > 0) {
    const top = backtrace[0];
    summaryParts.push(`崩溃位置：${top.symbol}+0x${top.offset.toString(16)} (${top.addressHex})`);
  }
  if (exceptionFrame) {
    summaryParts.push(
      `栈帧：${exceptionFrame.stackType} @ ${exceptionFrame.frameAddressHex}${exceptionFrame.hasFpuFrame ? ' (含 FPU 扩展帧)' : ''}${exceptionFrame.stackAligned8Byte ? ' [8B对齐填充]' : ''}`
    );
  }

  return {
    mode,
    board,
    hasFault,
    faultTitle,
    registers: regs,
    baseFaultReport,
    icsr,
    shcsr,
    dfsr,
    coreRegs,
    exceptionFrame,
    backtrace,
    diagnoses,
    summary: summaryParts.join(' | '),
    reproSnapshot: {
      board,
      registers: regs,
      coreRegs,
      stackAddress: stackAddr,
      stackBase64: stackBytes ? bytesToBase64(stackBytes) : undefined,
    },
    warnings,
  };
}

// ==================== 公共入口 ====================

/**
 * 同步离线崩溃诊断（直接基于寄存器与栈内存快照，供单元测试与 `.mambo-repro.json` 现场分享包复现）
 */
export function inspectCortexMCrashOffline(input: OfflineCrashInspectInput): CrashInspectionReport {
  const warnings: string[] = [];
  const snap = input.snapshot;
  const regs: CrashFaultRegisters = {
    cfsr: (snap.cfsr ?? 0) >>> 0,
    hfsr: (snap.hfsr ?? 0) >>> 0,
    dfsr: (snap.dfsr ?? 0) >>> 0,
    mmfar: (snap.mmfar ?? 0) >>> 0,
    bfar: (snap.bfar ?? 0) >>> 0,
    afsr: (snap.afsr ?? 0) >>> 0,
    shcsr: (snap.shcsr ?? 0) >>> 0,
    icsr: (snap.icsr ?? 0) >>> 0,
  };

  const coreRegs: CortexMCoreRegisters | undefined = snap.coreRegs
    ? { ...snap.coreRegs }
    : (input.sp !== undefined || input.lr !== undefined ? {} : undefined);
  if (coreRegs) {
    if (input.sp !== undefined) coreRegs.sp = input.sp >>> 0;
    if (input.lr !== undefined) coreRegs.lr = input.lr >>> 0;
  }

  const excLr = input.lr ?? coreRegs?.lr;
  let stackAddr = snap.stackAddress;
  if (stackAddr === undefined) {
    if (isExcReturn(excLr)) {
      const usePsp = (excLr! & 0x04) !== 0;
      stackAddr = usePsp
        ? (coreRegs?.psp ?? coreRegs?.sp ?? input.sp)
        : (coreRegs?.msp ?? coreRegs?.sp ?? input.sp);
    } else {
      stackAddr = input.sp ?? coreRegs?.sp ?? coreRegs?.psp ?? coreRegs?.msp;
    }
  }

  // 若未提供 stackBytes 但 memorySegments 中包含 stackAddr，自动切片提取
  let stackBytes = snap.stackBytes;
  if (!stackBytes && stackAddr !== undefined && snap.memorySegments) {
    const maxScan = Math.max(32, input.stackScanBytes ?? 512);
    for (const seg of snap.memorySegments) {
      const sStart = seg.base >>> 0;
      const sEnd = (sStart + seg.bytes.byteLength) >>> 0;
      if (stackAddr >= sStart && stackAddr < sEnd) {
        const off = stackAddr - sStart;
        stackBytes = seg.bytes.subarray(off, Math.min(seg.bytes.byteLength, off + maxScan));
        break;
      }
    }
  }

  return runCrashAnalysisCore(
    'offline-snapshot',
    input.board ?? 'robomaster_board_c',
    regs,
    coreRegs,
    stackAddr,
    stackBytes,
    snap.memorySegments ?? [],
    input.elfBytes,
    input.symbols,
    input.customRegions,
    Math.max(1, input.maxBacktraceFrames ?? 16),
    excLr,
    warnings
  );
}

/**
 * 统一 Cortex-M 崩溃诊断入口：
 * - 若传入 `snapshot` 且未传 `transport`：走离线快照模式；
 * - 若传入 `transport`：自动读取 SCB 异常寄存器（CFSR/HFSR/DFSR/MMFAR/BFAR/AFSR/SHCSR/ICSR）、可选核心寄存器与异常栈帧内存，解码并重建调用栈。
 */
export async function inspectCortexMCrash(input: CrashInspectInput): Promise<CrashInspectionReport> {
  if (input.snapshot && !input.transport) {
    return inspectCortexMCrashOffline({
      board: input.board,
      customRegions: input.customRegions,
      snapshot: input.snapshot,
      sp: input.sp,
      lr: input.lr,
      elfBytes: input.elfBytes,
      symbols: input.symbols,
      stackScanBytes: input.stackScanBytes,
      maxBacktraceFrames: input.maxBacktraceFrames,
    });
  }

  if (!input.transport) {
    throw new Error('inspectCortexMCrash 需要提供在线 SWD transport 或离线 snapshot');
  }

  const warnings: string[] = [];
  const board = input.board ?? 'robomaster_board_c';
  const regions = resolveBoardMemoryRegions(board, input.customRegions);
  const transport = input.transport;

  const safeReadU32 = async (addr: number, label: string): Promise<number> => {
    try {
      return (await transport.readMem32(addr)) >>> 0;
    } catch (err) {
      warnings.push(`读取 ${label} (${formatHex32(addr)}) 失败：${err instanceof Error ? err.message : String(err)}`);
      return 0;
    }
  };

  // 1. 读取 SCB 异常寄存器组
  const regs: CrashFaultRegisters = {
    cfsr: await safeReadU32(CORTEX_M_CRASH_REGS.CFSR, 'CFSR'),
    hfsr: await safeReadU32(CORTEX_M_CRASH_REGS.HFSR, 'HFSR'),
    dfsr: await safeReadU32(CORTEX_M_CRASH_REGS.DFSR, 'DFSR'),
    mmfar: await safeReadU32(CORTEX_M_CRASH_REGS.MMFAR, 'MMFAR'),
    bfar: await safeReadU32(CORTEX_M_CRASH_REGS.BFAR, 'BFAR'),
    afsr: await safeReadU32(CORTEX_M_CRASH_REGS.AFSR, 'AFSR'),
    shcsr: await safeReadU32(CORTEX_M_CRASH_REGS.SHCSR, 'SHCSR'),
    icsr: await safeReadU32(CORTEX_M_CRASH_REGS.ICSR, 'ICSR'),
  };

  // 2. 若提供停核核心寄存器读取器，读取 R0..R15, xPSR, MSP, PSP, SPECIAL
  let coreRegs: CortexMCoreRegisters | undefined;
  if (input.readCoreReg) {
    const readReg = async (idx: number): Promise<number | undefined> => {
      try {
        return (await input.readCoreReg!(idx)) >>> 0;
      } catch {
        return undefined;
      }
    };
    const special = await readReg(20);
    coreRegs = {
      r0: await readReg(0),
      r1: await readReg(1),
      r2: await readReg(2),
      r3: await readReg(3),
      r4: await readReg(4),
      r5: await readReg(5),
      r6: await readReg(6),
      r7: await readReg(7),
      r8: await readReg(8),
      r9: await readReg(9),
      r10: await readReg(10),
      r11: await readReg(11),
      r12: await readReg(12),
      sp: await readReg(13),
      lr: await readReg(14),
      pc: await readReg(15),
      xpsr: await readReg(16),
      msp: await readReg(17),
      psp: await readReg(18),
      primask: special !== undefined ? special & 0xff : undefined,
      basepri: special !== undefined ? (special >>> 8) & 0xff : undefined,
      faultmask: special !== undefined ? (special >>> 16) & 0xff : undefined,
      control: special !== undefined ? (special >>> 24) & 0xff : undefined,
    };
  } else if (input.sp !== undefined || input.lr !== undefined) {
    coreRegs = {};
  }

  if (coreRegs) {
    if (input.sp !== undefined) coreRegs.sp = input.sp >>> 0;
    if (input.lr !== undefined) coreRegs.lr = input.lr >>> 0;
  }

  // 3. 确定异常栈地址并读取 SRAM 中的栈帧及后续扫描区
  const excLr = input.lr ?? coreRegs?.lr;
  let stackAddr: number | undefined;
  if (isExcReturn(excLr)) {
    const usePsp = (excLr! & 0x04) !== 0;
    stackAddr = usePsp
      ? (coreRegs?.psp ?? input.sp ?? coreRegs?.sp)
      : (coreRegs?.msp ?? input.sp ?? coreRegs?.sp);
  } else {
    stackAddr = input.sp ?? coreRegs?.sp ?? coreRegs?.psp ?? coreRegs?.msp;
  }

  let stackBytes: Uint8Array | undefined;
  if (stackAddr !== undefined && stackAddr !== 0) {
    const ramRegion = regions.find(
      (r) => r.kind === 'ram' && stackAddr! >= r.base && stackAddr! < r.base + r.sizeBytes
    );
    if (ramRegion) {
      const maxReadable = ramRegion.base + ramRegion.sizeBytes - stackAddr;
      const desiredLen = Math.min(maxReadable, Math.max(128, input.stackScanBytes ?? 512));
      const alignedLen = desiredLen & ~3;
      if (alignedLen >= 32) {
        try {
          stackBytes = await transport.readMemory(stackAddr >>> 0, alignedLen);
        } catch (err) {
          warnings.push(
            `读取异常栈内存 @ ${formatHex32(stackAddr)} (${alignedLen}B) 失败：${err instanceof Error ? err.message : String(err)}`
          );
        }
      }
    } else {
      warnings.push(`栈指针 ${formatHex32(stackAddr)} 不在合法 SRAM 区间内，跳过硬件压栈帧读取`);
    }
  }

  return runCrashAnalysisCore(
    'live-swd',
    board,
    regs,
    coreRegs,
    stackAddr,
    stackBytes,
    [],
    input.elfBytes,
    input.symbols,
    input.customRegions,
    Math.max(1, input.maxBacktraceFrames ?? 16),
    excLr,
    warnings
  );
}
