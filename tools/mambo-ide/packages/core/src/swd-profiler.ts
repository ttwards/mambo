// SPDX-License-Identifier: Apache-2.0
/**
 * Mambo 统一三模 SWD 非停核实时追踪采集引擎
 *
 * 全程仅通过 AHB-AP 进行非停核内存读写（绝不 halt CPU），支持三种采集模式：
 * 1. `swd-kernel`  : 零改动 Zephyr 内核剖析（线程切换、0xAA 栈水位、ICSR 中断、DWT_PCSR 热点、同轴 Watch 变量）
 * 2. `mambo-ring`  : 读取固件 `include/ares/trace/mambo_trace.h` 环形缓冲（纳秒级 DWT->CYCCNT 火焰图与计数器）
 * 3. `sysview-rtt` : 非停核读取 `_SEGGER_RTT` 上行环形字节流，经 `SystemViewStreamDecoder` 转为 Perfetto `.pftrace`
 */

import {
  encodePerfettoTrace,
  type PerfettoCounterSample,
  type PerfettoCounterSpec,
  type PerfettoProcessSpec,
  type PerfettoSchedSwitchEvent,
  type PerfettoSliceEvent,
  type PerfettoThreadSpec,
  type PerfettoTraceModel,
  type PerfettoTrackSpec,
} from './perfetto-encoder.ts';
import { SystemViewStreamDecoder } from './sysview-decoder.ts';
import { BOARD_SPECS, type SupportedBoardId } from './types.ts';

export const MAMBO_TRACE_MAGIC = 0x4d425452;

export type TraceCaptureMode = 'swd-kernel' | 'mambo-ring' | 'sysview-rtt';

export interface SwdTraceTransport {
  readonly serialNumber?: string;
  readonly probeName: string;
  readMemory(addr: number, length: number): Promise<Uint8Array>;
  readMem32(addr: number): Promise<number>;
  writeMem32?(addr: number, value: number): Promise<void>;
  close(): Promise<void>;
}

export interface SwdElfSymbol {
  name: string;
  address: number;
  size: number;
  type?: 'function' | 'object' | 'other';
}

export interface ZephyrKernelLayout {
  cpuCurrentOffset: number;
  cpuNestedOffset: number;
  cpuIdleThreadOffset: number;
  kernelThreadsOffset: number;
  threadPrioOffset: number;
  threadStateOffset: number;
  threadCalleeSavedOffset: number;
  threadArchModeExcReturnOffset: number | null;
  hasFpuSharing: boolean;
  threadEntryOffset: number;
  threadNextOffset: number;
  threadNameOffset: number | null;
  threadNameMaxLen: number;
  threadStackInfoOffset: number | null;
  threadUsageTotalOffset: number | null;
  cpuFreqHz: number;
}

export interface SwdWatchSymbolSpec {
  name: string;
  address: number;
  type?: 'f32' | 'i32' | 'u32' | 'i16' | 'u16';
}

export interface TraceThreadSummary {
  addressHex: string;
  name: string;
  priority: number;
  state: string;
  cpuPercent: number;
  stackSize: number;
  stackUsedBytes: number;
  stackPeakPercent: number;
}

export interface TraceHotspotSummary {
  symbol: string;
  samples: number;
  percent: number;
}

export interface TraceIrqSummary {
  irqNum: number;
  name: string;
  samples: number;
}

export interface TraceCaptureProgress {
  mode: TraceCaptureMode;
  elapsedMs: number;
  sampleCount: number;
  eventCount: number;
  droppedCount: number;
  sampleRateHz: number;
  threadCount: number;
}

export interface TraceCaptureResult {
  mode: TraceCaptureMode;
  title: string;
  durationMs: number;
  sampleCount: number;
  eventCount: number;
  droppedCount: number;
  sampleRateHz: number;
  pftrace: Uint8Array;
  threads: TraceThreadSummary[];
  hotspots: TraceHotspotSummary[];
  irqs: TraceIrqSummary[];
  notes: string[];
}

export interface TraceCaptureOptions {
  mode: TraceCaptureMode;
  transport: SwdTraceTransport;
  board: string;
  title?: string;
  durationMs?: number;
  cpuFreqHz?: number;
  symbols?: SwdElfSymbol[];
  dotConfig?: string;
  offsetsH?: string;
  isrNameMap?: Record<number, string>;
  sramRanges?: Array<{ start: number; end: number }>;
  watchSymbols?: SwdWatchSymbolSpec[];
  signal?: AbortSignal;
  onProgress?: (p: TraceCaptureProgress) => void;
}

// ==================== Cortex-M 调试与系统寄存器地址（只读/无停核使能） ====================

const SCB_ICSR_ADDR = 0xe000ed04;
const DEMCR_ADDR = 0xe000edfc;
const DEMCR_TRCENA = 1 << 24;
const DWT_CTRL_ADDR = 0xe0001000;
const DWT_CTRL_CYCCNTENA = 1 << 0;
const DWT_CTRL_PCSAMPLEENA = 1 << 12;
const DWT_PCSR_ADDR = 0xe000101c;
const DWT_LAR_ADDR = 0xe0001fb0;
const DWT_LAR_UNLOCK_KEY = 0xc5acce55;

// Mambo Ring 固定头布局偏移（与 include/ares/trace/mambo_trace.h 保持字节级一致）
const RING_HDR_SIZE = 0x28;
const RING_OFF_MAGIC = 0x00;
const RING_OFF_VERSION = 0x04;
const RING_OFF_CPU_HZ = 0x08;
const RING_OFF_CAPACITY = 0x0c;
const RING_OFF_MAX_STRINGS = 0x10;
const RING_OFF_STR_LEN = 0x14;
const RING_OFF_WRITE_IDX = 0x18;
const RING_OFF_READ_IDX = 0x1c;
const RING_OFF_DROPPED = 0x20;
const RING_OFF_STR_COUNT = 0x24;
const RING_EVENT_SIZE = 16;

const MAMBO_EV_BEGIN = 1;
const MAMBO_EV_END = 2;
const MAMBO_EV_INSTANT = 3;
const MAMBO_EV_COUNTER_I32 = 4;
const MAMBO_EV_COUNTER_F32 = 5;

// SEGGER RTT 控制块魔数："SEGGER RTT\0\0\0\0\0\0" (16 字节)
const SEGGER_RTT_MAGIC = new Uint8Array([
  0x53, 0x45, 0x47, 0x47, 0x45, 0x52, 0x20, 0x52, 0x54, 0x54, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
]);
const SEGGER_RTT_HDR_SIZE = 24;
const SEGGER_RTT_DESC_SIZE = 24;

// 容错与节流常量
const MAX_CONSECUTIVE_SWD_ERRORS = 12;
const SRAM_SCAN_CHUNK_BYTES = 4096;
const STACK_SCAN_CHUNK_BYTES = 4096;
const STACK_SCAN_INTERVAL_MS = 500;
const CPU_COUNTER_INTERVAL_MS = 200;
const PROGRESS_INTERVAL_MS = 100;
const MAX_THREAD_WALK_STEPS = 64;

// ==================== 通用辅助工具 ====================

interface SramRange {
  start: number;
  end: number;
}

function alignUp4(value: number): number {
  return (value + 3) & ~3;
}

function formatHex32(addr: number): string {
  return `0x${(addr >>> 0).toString(16).padStart(8, '0')}`;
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

function readI8(buf: Uint8Array, offset: number): number {
  const v = buf[offset];
  return v >= 0x80 ? v - 0x100 : v;
}

function readF32FromU32(bits: number): number {
  const tmp = new ArrayBuffer(4);
  const dv = new DataView(tmp);
  dv.setUint32(0, bits >>> 0, true);
  return dv.getFloat32(0, true);
}

function decodeCString(buf: Uint8Array, offset: number, maxLen: number): string {
  const endLimit = Math.min(buf.length, offset + maxLen);
  let end = offset;
  while (end < endLimit && buf[end] !== 0) {
    end++;
  }
  let out = '';
  for (let i = offset; i < end; i++) {
    out += String.fromCharCode(buf[i]);
  }
  return out;
}

function isPrintableAscii(text: string): boolean {
  if (text.length === 0) return false;
  for (let i = 0; i < text.length; i++) {
    const code = text.charCodeAt(i);
    if (code < 0x20 || code > 0x7e) return false;
  }
  return true;
}

function defaultCpuFreqForBoard(board: string): number {
  const lower = board.toLowerCase();
  if (lower.includes('mc02') || lower.includes('h7')) {
    return 550_000_000;
  }
  if (lower.includes('board_a') || lower.includes('f427')) {
    return 180_000_000;
  }
  return 168_000_000;
}

function resolveSramRanges(board: string, override?: Array<{ start: number; end: number }>): SramRange[] {
  if (override && override.length > 0) {
    return override
      .filter((r) => r.end > r.start)
      .map((r) => ({ start: r.start >>> 0, end: r.end >>> 0 }));
  }
  const spec = BOARD_SPECS[board as SupportedBoardId];
  if (spec) {
    return spec.validSramRegions.map((r) => ({
      start: r.base >>> 0,
      end: (r.base + r.sizeBytes) >>> 0,
    }));
  }
  const lower = board.toLowerCase();
  if (lower.includes('mc02') || lower.includes('h7')) {
    return [
      { start: 0x20000000, end: 0x20020000 },
      { start: 0x24000000, end: 0x24050000 },
      { start: 0x30000000, end: 0x30008000 },
    ];
  }
  return [
    { start: 0x20000000, end: 0x20020000 },
    { start: 0x10000000, end: 0x10010000 },
  ];
}

function isValidSramPointer(addr: number, ranges: readonly SramRange[], minSize = 4): boolean {
  const a = addr >>> 0;
  if (a === 0 || (a & 3) !== 0) return false;
  const end = a + minSize;
  if (end < a) return false;
  return ranges.some((r) => a >= r.start && end <= r.end);
}

function resolveIrqName(irqNum: number, isrNameMap?: Record<number, string>): string {
  switch (irqNum) {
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
      if (irqNum >= 16) {
        const extIrq = irqNum - 16;
        return isrNameMap?.[extIrq] ?? `IRQ${extIrq}`;
      }
      return `EXC#${irqNum}`;
  }
}

export function decodeZephyrThreadState(stateByte: number, isCurrent: boolean): string {
  if (isCurrent) return 'RUNNING';
  if ((stateByte & 0x08) !== 0) return 'DEAD';
  if ((stateByte & 0x20) !== 0) return 'ABORTING';
  if ((stateByte & 0x10) !== 0) return 'SUSPENDED';
  if ((stateByte & 0x02) !== 0) return 'PENDING';
  if ((stateByte & 0x04) !== 0) return 'SLEEPING';
  if ((stateByte & 0x01) !== 0) return 'DUMMY';
  if ((stateByte & 0x80) !== 0) return 'READY';
  return 'READY';
}

function yieldMacroTask(): Promise<void> {
  return new Promise((resolve) => setTimeout(resolve, 1));
}

// ==================== ELF 符号索引器 ====================

interface NormalizedFunctionSym {
  name: string;
  start: number;
  end: number;
}

class SymbolIndex {
  private readonly byName = new Map<string, SwdElfSymbol>();
  private readonly byExactAddr = new Map<number, SwdElfSymbol>();
  private readonly functions: NormalizedFunctionSym[] = [];

  constructor(symbols: readonly SwdElfSymbol[] = []) {
    const rawFuncs: Array<{ name: string; start: number; size: number }> = [];
    for (const sym of symbols) {
      if (!sym.name) continue;
      if (!this.byName.has(sym.name)) {
        this.byName.set(sym.name, sym);
      }
      const addr = sym.address >>> 0;
      if (sym.type !== 'function' && addr !== 0 && !this.byExactAddr.has(addr)) {
        this.byExactAddr.set(addr, sym);
      }
      if (sym.type === 'function' || (sym.type === undefined && addr >= 0x08000000 && addr < 0x10000000)) {
        rawFuncs.push({
          name: sym.name,
          start: (addr & ~1) >>> 0,
          size: sym.size >>> 0,
        });
      }
    }
    rawFuncs.sort((a, b) => a.start - b.start);
    for (let i = 0; i < rawFuncs.length; i++) {
      const cur = rawFuncs[i];
      let end = cur.size > 0 ? cur.start + cur.size : cur.start + 2;
      if (cur.size === 0 && i + 1 < rawFuncs.length) {
        const nextStart = rawFuncs[i + 1].start;
        if (nextStart > cur.start && nextStart - cur.start <= 0x1000) {
          end = nextStart;
        }
      }
      this.functions.push({ name: cur.name, start: cur.start, end });
    }
  }

  findByName(name: string): SwdElfSymbol | undefined {
    return this.byName.get(name);
  }

  findObjectAt(addr: number): SwdElfSymbol | undefined {
    return this.byExactAddr.get(addr >>> 0);
  }

  resolveFunction(pc: number): string | undefined {
    const addr = (pc & ~1) >>> 0;
    let lo = 0;
    let hi = this.functions.length - 1;
    while (lo <= hi) {
      const mid = (lo + hi) >>> 1;
      const fn = this.functions[mid];
      if (addr < fn.start) {
        hi = mid - 1;
      } else if (addr >= fn.end) {
        lo = mid + 1;
      } else {
        return fn.name;
      }
    }
    return undefined;
  }
}

// ==================== Zephyr 内核偏移量解析 ====================

function parseOffsetsHeader(offsetsH?: string): Map<string, number> {
  const map = new Map<string, number>();
  if (!offsetsH) return map;
  const re = /^\s*#define\s+([A-Za-z0-9_]+)\s+(0x[0-9a-fA-F]+|\d+)/gm;
  let match: RegExpExecArray | null;
  while ((match = re.exec(offsetsH)) !== null) {
    const val = match[2].startsWith('0x') || match[2].startsWith('0X')
      ? Number.parseInt(match[2], 16)
      : Number.parseInt(match[2], 10);
    if (Number.isFinite(val)) {
      map.set(match[1], val);
    }
  }
  return map;
}

function parseDotConfig(dotConfig?: string): Map<string, string> {
  const map = new Map<string, string>();
  if (!dotConfig) return map;
  for (const rawLine of dotConfig.split(/\r?\n/)) {
    const line = rawLine.trim();
    if (!line) continue;
    if (line.startsWith('# CONFIG_') && line.endsWith(' is not set')) {
      const key = line.slice(2, line.length - ' is not set'.length);
      map.set(key, 'n');
      continue;
    }
    if (line.startsWith('#')) continue;
    const eqIdx = line.indexOf('=');
    if (eqIdx <= 0) continue;
    const key = line.slice(0, eqIdx).trim();
    let val = line.slice(eqIdx + 1).trim();
    if (val.startsWith('"') && val.endsWith('"')) {
      val = val.slice(1, -1);
    }
    map.set(key, val);
  }
  return map;
}

/**
 * 解析 Zephyr 4.x 内核结构体偏移量（兼容实测 robomaster_board_c 默认 SDK 布局，并支持 offsets.h + .config 精确覆盖）
 */
export function resolveZephyrKernelLayout(opts: {
  dotConfig?: string;
  offsetsH?: string;
  defaultCpuFreqHz?: number;
}): ZephyrKernelLayout {
  const offsets = parseOffsetsHeader(opts.offsetsH);
  const cfg = parseDotConfig(opts.dotConfig);

  const cpusBase = offsets.get('___kernel_t_cpus_OFFSET') ?? 0x0;
  const cpuNestedOffset = cpusBase + (offsets.get('___cpu_t_nested_OFFSET') ?? 0x0);
  const cpuCurrentOffset = cpusBase + (offsets.get('___cpu_t_current_OFFSET') ?? 0x8);
  const cpuIdleThreadOffset =
    cpusBase + (offsets.get('___cpu_t_idle_thread_OFFSET') ?? (offsets.get('___cpu_t_current_OFFSET') ?? 0x8) + 4);

  const readyQOffset = offsets.get('___kernel_t_ready_q_OFFSET') ?? 0x20;
  const schedScalable = cfg.get('CONFIG_SCHED_SCALABLE') === 'y';
  const kernelThreadsOffset =
    offsets.get('___kernel_t_threads_OFFSET') ?? (readyQOffset + (schedScalable ? 0x0c : 0x08));

  const threadBaseOffset = offsets.get('___thread_t_base_OFFSET') ?? 0x0;
  const userOptionsOffset = offsets.get('___thread_base_t_user_options_OFFSET') ?? 0x0c;

  const threadPrioOffset =
    threadBaseOffset + (offsets.get('___thread_base_t_prio_OFFSET') ?? userOptionsOffset + 2);
  const threadStateOffset =
    threadBaseOffset +
    (offsets.get('___thread_base_t_thread_state_OFFSET') ?? (schedScalable ? 0x14 : 0x10));

  const threadCalleeSavedOffset = offsets.get('___thread_t_callee_saved_OFFSET') ?? 0x40;
  const threadArchOff = offsets.get('___thread_t_arch_OFFSET');
  const modeExcRetOff = offsets.get('___thread_arch_t_mode_exc_return_OFFSET');
  const threadArchModeExcReturnOffset =
    threadArchOff !== undefined && modeExcRetOff !== undefined
      ? threadArchOff + modeExcRetOff
      : null;
  const hasFpuSharing = cfg.get('CONFIG_FPU_SHARING') === 'y';

  const threadEntryOffset = offsets.get('___thread_t_entry_OFFSET') ?? 0x78;

  const parsedNameMaxLen = Number.parseInt(cfg.get('CONFIG_THREAD_MAX_NAME_LEN') ?? '', 10);
  const threadNameMaxLen =
    Number.isFinite(parsedNameMaxLen) && parsedNameMaxLen > 0 ? parsedNameMaxLen : 32;

  const explicitNameOff = offsets.get('___thread_t_name_OFFSET');
  const hasThreadName = cfg.get('CONFIG_THREAD_NAME') === 'y' || explicitNameOff !== undefined;

  const explicitStackInfoOff = offsets.get('___thread_t_stack_info_OFFSET');
  const explicitNextOff = offsets.get('___thread_t_next_thread_OFFSET');
  const stackInfoDisabled =
    cfg.get('CONFIG_THREAD_STACK_INFO') === 'n' && explicitStackInfoOff === undefined;

  let threadNextOffset: number;
  if (explicitNextOff !== undefined) {
    threadNextOffset = explicitNextOff;
  } else if (explicitNameOff !== undefined) {
    threadNextOffset = explicitNameOff - 4;
  } else if (explicitStackInfoOff !== undefined) {
    threadNextOffset = hasThreadName
      ? explicitStackInfoOff - alignUp4(threadNameMaxLen) - 4
      : explicitStackInfoOff - 4;
  } else {
    threadNextOffset = 0x88;
  }

  const threadNameOffset = hasThreadName ? (explicitNameOff ?? threadNextOffset + 4) : null;

  let threadStackInfoOffset: number | null;
  if (stackInfoDisabled) {
    threadStackInfoOffset = null;
  } else if (explicitStackInfoOff !== undefined) {
    threadStackInfoOffset = explicitStackInfoOff;
  } else if (threadNameOffset !== null) {
    threadStackInfoOffset = threadNameOffset + alignUp4(threadNameMaxLen);
  } else {
    threadStackInfoOffset = threadNextOffset + 4;
  }

  const explicitUsageOff =
    offsets.get('___thread_base_t_usage_OFFSET') ?? offsets.get('___thread_t_usage_OFFSET');
  const threadUsageTotalOffset = explicitUsageOff !== undefined ? threadBaseOffset + explicitUsageOff : null;

  const cfgFreq = Number.parseInt(cfg.get('CONFIG_SYS_CLOCK_HW_CYCLES_PER_SEC') ?? '', 10);
  const cpuFreqHz =
    Number.isFinite(cfgFreq) && cfgFreq > 0 ? cfgFreq : (opts.defaultCpuFreqHz ?? 168_000_000);

  return {
    cpuCurrentOffset,
    cpuNestedOffset,
    cpuIdleThreadOffset,
    kernelThreadsOffset,
    threadPrioOffset,
    threadStateOffset,
    threadCalleeSavedOffset,
    threadArchModeExcReturnOffset,
    hasFpuSharing,
    threadEntryOffset,
    threadNextOffset,
    threadNameOffset,
    threadNameMaxLen,
    threadStackInfoOffset,
    threadUsageTotalOffset,
    cpuFreqHz,
  };
}

// ==================== Watch 变量同轴读取 ====================

async function readWatchValue(
  transport: SwdTraceTransport,
  spec: SwdWatchSymbolSpec
): Promise<number> {
  const kind = spec.type ?? 'f32';
  const addr = spec.address >>> 0;
  if ((addr & 3) === 0 && (kind === 'f32' || kind === 'i32' || kind === 'u32')) {
    const raw = (await transport.readMem32(addr)) >>> 0;
    if (kind === 'f32') return readF32FromU32(raw);
    if (kind === 'i32') return raw | 0;
    return raw;
  }
  const byteLen = kind === 'i16' || kind === 'u16' ? 2 : 4;
  const buf = await transport.readMemory(addr, byteLen);
  const dv = new DataView(buf.buffer, buf.byteOffset, buf.byteLength);
  switch (kind) {
    case 'f32':
      return dv.getFloat32(0, true);
    case 'i32':
      return dv.getInt32(0, true);
    case 'u32':
      return dv.getUint32(0, true);
    case 'i16':
      return dv.getInt16(0, true);
    case 'u16':
      return dv.getUint16(0, true);
  }
}

// ==================== 分块内存安全读与魔数扫描 ====================

async function readMemoryChunked(
  transport: SwdTraceTransport,
  addr: number,
  length: number,
  chunkSize = STACK_SCAN_CHUNK_BYTES
): Promise<Uint8Array> {
  if (length <= chunkSize) {
    return transport.readMemory(addr >>> 0, length);
  }
  const out = new Uint8Array(length);
  let offset = 0;
  while (offset < length) {
    const partLen = Math.min(chunkSize, length - offset);
    const chunk = await transport.readMemory((addr + offset) >>> 0, partLen);
    out.set(chunk.subarray(0, partLen), offset);
    offset += partLen;
  }
  return out;
}

async function scanSramForMagicBytes(
  transport: SwdTraceTransport,
  ranges: readonly SramRange[],
  magic: Uint8Array,
  alignStep: number,
  validator?: (candidateAddr: number, transport: SwdTraceTransport) => Promise<boolean>
): Promise<number | null> {
  const mLen = magic.length;
  for (const range of ranges) {
    let cursor = range.start >>> 0;
    const end = range.end >>> 0;
    while (cursor < end) {
      const readLen = Math.min(SRAM_SCAN_CHUNK_BYTES + mLen, end - cursor);
      let chunk: Uint8Array;
      try {
        chunk = await transport.readMemory(cursor, readLen);
      } catch {
        cursor += SRAM_SCAN_CHUNK_BYTES;
        continue;
      }
      const scanLimit = Math.min(chunk.length - mLen, SRAM_SCAN_CHUNK_BYTES - 1);
      for (let off = 0; off <= scanLimit; off += alignStep) {
        let matched = true;
        for (let k = 0; k < mLen; k++) {
          if (chunk[off + k] !== magic[k]) {
            matched = false;
            break;
          }
        }
        if (!matched) continue;
        const candAddr = (cursor + off) >>> 0;
        if (!validator || (await validator(candAddr, transport))) {
          return candAddr;
        }
      }
      cursor += SRAM_SCAN_CHUNK_BYTES;
    }
  }
  return null;
}

// ==================== Mode A: 零改动 Zephyr 内核 SWD 实时剖析 ====================

interface KernelThreadState {
  address: number;
  addressHex: string;
  tid: number;
  name: string;
  priority: number;
  stateRaw: number;
  state: string;
  stackStart: number;
  stackSize: number;
  stackUsedBytes: number;
  stackPeakPercent: number;
  totalSamples: number;
  windowSamples: number;
  trackUuid: number;
  cpuCounterUuid: number;
  stackCounterUuid: number;
}

async function tryEnableDwtPcSampling(
  transport: SwdTraceTransport,
  notes: string[]
): Promise<void> {
  if (!transport.writeMem32) {
    notes.push('当前 SWD 传输为只读模式，跳过自动开启 DEMCR/DWT_PCSR（依赖目标已使能 DWT）');
    return;
  }
  try {
    const demcr = await transport.readMem32(DEMCR_ADDR);
    if ((demcr & DEMCR_TRCENA) === 0) {
      await transport.writeMem32(DEMCR_ADDR, (demcr | DEMCR_TRCENA) >>> 0);
    }
    try {
      await transport.writeMem32(DWT_LAR_ADDR, DWT_LAR_UNLOCK_KEY);
    } catch {
      // Cortex-M4 无 LAR 锁存器，写失败属正常行为
    }
    const ctrl = await transport.readMem32(DWT_CTRL_ADDR);
    const desired = (ctrl | DWT_CTRL_CYCCNTENA | DWT_CTRL_PCSAMPLEENA) >>> 0;
    if (desired !== ctrl) {
      await transport.writeMem32(DWT_CTRL_ADDR, desired);
    }
  } catch (err) {
    notes.push(
      `自动使能 DWT_PCSR 未成功（不影响内核线程采样）: ${err instanceof Error ? err.message : String(err)}`
    );
  }
}

async function runModeASwdKernel(opts: TraceCaptureOptions): Promise<TraceCaptureResult> {
  const startMs = performance.now();
  const durationMs = Math.max(10, opts.durationMs ?? 5000);
  const title = opts.title ?? `${opts.board} (swd-kernel)`;
  const notes: string[] = [];
  const sramRanges = resolveSramRanges(opts.board, opts.sramRanges);
  const symIndex = new SymbolIndex(opts.symbols);

  const layout = resolveZephyrKernelLayout({
    dotConfig: opts.dotConfig,
    offsetsH: opts.offsetsH,
    defaultCpuFreqHz: opts.cpuFreqHz ?? defaultCpuFreqForBoard(opts.board),
  });
  if (opts.cpuFreqHz && opts.cpuFreqHz > 0) {
    layout.cpuFreqHz = opts.cpuFreqHz;
  }

  const kernelSym = symIndex.findByName('_kernel');
  if (!kernelSym) {
    throw new Error(
      'swd-kernel 模式需要 ELF 符号表中的 `_kernel` 符号地址；请先编译加载 zephyr.elf，或改用 mambo-ring / sysview-rtt 模式'
    );
  }
  const kernelAddr = kernelSym.address >>> 0;

  await tryEnableDwtPcSampling(opts.transport, notes);

  // 读取初始 current 与 idle 线程指针
  const initialCurrent = (await opts.transport.readMem32((kernelAddr + layout.cpuCurrentOffset) >>> 0)) >>> 0;
  const idleThreadAddr = (await opts.transport.readMem32((kernelAddr + layout.cpuIdleThreadOffset) >>> 0)) >>> 0;

  // 遍历线程链表的通用函数
  async function walkThreadList(headAddr: number): Promise<number[]> {
    const list: number[] = [];
    const visited = new Set<number>();
    let cur = headAddr >>> 0;
    while (cur !== 0 && list.length < MAX_THREAD_WALK_STEPS) {
      if (!isValidSramPointer(cur, sramRanges, 0x40) || visited.has(cur)) {
        return [];
      }
      visited.add(cur);
      list.push(cur);
      let nextPtr: number;
      try {
        nextPtr = (await opts.transport.readMem32((cur + layout.threadNextOffset) >>> 0)) >>> 0;
      } catch {
        return [];
      }
      cur = nextPtr;
    }
    return list;
  }

  function isThreadListConsistent(list: readonly number[]): boolean {
    if (list.length === 0) return false;
    if (initialCurrent !== 0 && list.includes(initialCurrent)) return true;
    if (idleThreadAddr !== 0 && list.includes(idleThreadAddr)) return true;
    return initialCurrent === 0 && idleThreadAddr === 0;
  }

  // 运行时自校准 _kernel.threads 偏移
  let discoveredThreadAddrs: number[] = [];
  let hasThreadMonitorList = false;
  try {
    const defaultHead = (await opts.transport.readMem32((kernelAddr + layout.kernelThreadsOffset) >>> 0)) >>> 0;
    const defaultWalk = await walkThreadList(defaultHead);
    if (isThreadListConsistent(defaultWalk)) {
      discoveredThreadAddrs = defaultWalk;
      hasThreadMonitorList = true;
    }
  } catch {
    // 交给下方探针自校准
  }

  if (!hasThreadMonitorList) {
    try {
      const probeBase = (kernelAddr + 0x20) >>> 0;
      const probeBuf = await opts.transport.readMemory(probeBase, 0x74);
      for (let rel = 0; rel <= 0x70; rel += 4) {
        const candHead = readU32LE(probeBuf, rel);
        if (!isValidSramPointer(candHead, sramRanges, 0x40)) continue;
        const walk = await walkThreadList(candHead);
        if (isThreadListConsistent(walk)) {
          const calibratedOffset = 0x20 + rel;
          if (calibratedOffset !== layout.kernelThreadsOffset) {
            notes.push(
              `运行时自校准 _kernel.threads 偏移: 0x${layout.kernelThreadsOffset.toString(16)} -> 0x${calibratedOffset.toString(16)}`
            );
            layout.kernelThreadsOffset = calibratedOffset;
          }
          discoveredThreadAddrs = walk;
          hasThreadMonitorList = true;
          break;
        }
      }
    } catch {
      // 忽略探针失败，回退至动态 current 线程发现
    }
  }

  if (!hasThreadMonitorList) {
    notes.push('未检测到 CONFIG_THREAD_MONITOR 全局线程链表，仅追踪运行中切换到的线程');
    if (isValidSramPointer(initialCurrent, sramRanges, 0x40)) {
      discoveredThreadAddrs.push(initialCurrent);
    }
    if (
      isValidSramPointer(idleThreadAddr, sramRanges, 0x40) &&
      !discoveredThreadAddrs.includes(idleThreadAddr)
    ) {
      discoveredThreadAddrs.push(idleThreadAddr);
    }
  }

  // Track UUID 分配器（从 100 起，避免冲突）
  let nextTrackUuid = 100;
  const allocUuid = () => nextTrackUuid++;
  let nextTid = 1;

  const irqTrackUuid = allocUuid();
  const pcSampleTrackUuid = allocUuid();

  const threadsMap = new Map<number, KernelThreadState>();
  const slices: PerfettoSliceEvent[] = [];
  const counterSamples: PerfettoCounterSample[] = [];
  const schedSwitches: PerfettoSchedSwitchEvent[] = [];
  const irqCounts = new Map<number, number>();
  const hotspotCounts = new Map<string, number>();

  const watchSpecs = opts.watchSymbols ?? [];
  const watchTrackUuids = watchSpecs.map(() => allocUuid());

  const threadReadSize = alignUp4(
    Math.max(
      layout.threadPrioOffset + 4,
      layout.threadStateOffset + 4,
      layout.threadEntryOffset + 4,
      layout.threadNextOffset + 4,
      layout.threadNameOffset !== null ? layout.threadNameOffset + layout.threadNameMaxLen : 0,
      layout.threadStackInfoOffset !== null ? layout.threadStackInfoOffset + 12 : 0
    )
  );

  async function inspectThread(addr: number, isCurrent: boolean): Promise<KernelThreadState> {
    const existing = threadsMap.get(addr);
    let buf: Uint8Array | null = null;
    try {
      buf = await opts.transport.readMemory(addr, threadReadSize);
    } catch {
      // 若本次读失败且已有记录，直接复用
      if (existing) return existing;
    }

    let prio = existing?.priority ?? 0;
    let stateRaw = existing?.stateRaw ?? 0;
    let entryAddr = 0;
    let kThreadName = '';
    let stackStart = existing?.stackStart ?? 0;
    let stackSize = existing?.stackSize ?? 0;

    if (buf && buf.length >= threadReadSize) {
      prio = readI8(buf, layout.threadPrioOffset);
      stateRaw = buf[layout.threadStateOffset];
      entryAddr = readU32LE(buf, layout.threadEntryOffset);

      if (layout.threadNameOffset !== null) {
        const candidate = decodeCString(buf, layout.threadNameOffset, layout.threadNameMaxLen).trim();
        if (isPrintableAscii(candidate)) {
          kThreadName = candidate;
        }
      }

      if (layout.threadStackInfoOffset !== null) {
        const candStart = readU32LE(buf, layout.threadStackInfoOffset);
        const candSize = readU32LE(buf, layout.threadStackInfoOffset + 4);
        if (
          candSize >= 64 &&
          candSize <= 256 * 1024 &&
          isValidSramPointer(candStart, sramRanges, candSize)
        ) {
          stackStart = candStart;
          stackSize = candSize;
        }
      }
    }

    // 线程命名优先级：1) k_thread.name[] -> 2) ELF 线程对象符号 -> 3) entry.pEntry 函数符号 -> 4) thread@0x...
    let resolvedName = kThreadName;
    if (!resolvedName) {
      const objSym = symIndex.findObjectAt(addr);
      if (objSym) resolvedName = objSym.name;
    }
    if (!resolvedName && entryAddr !== 0) {
      const fnName = symIndex.resolveFunction(entryAddr);
      if (fnName) resolvedName = fnName;
    }
    if (!resolvedName) {
      resolvedName = addr === idleThreadAddr ? 'idle' : `thread@${formatHex32(addr)}`;
    }

    if (existing) {
      existing.priority = prio;
      existing.stateRaw = stateRaw;
      existing.state = decodeZephyrThreadState(stateRaw, isCurrent);
      if (!existing.name.startsWith('thread@') || !resolvedName.startsWith('thread@')) {
        if (kThreadName) existing.name = kThreadName;
      }
      if (stackSize > 0) {
        existing.stackStart = stackStart;
        existing.stackSize = stackSize;
      }
      return existing;
    }

    const isIdle = addr === idleThreadAddr;
    const tid = isIdle ? 0 : nextTid++;
    const created: KernelThreadState = {
      address: addr,
      addressHex: formatHex32(addr),
      tid,
      name: resolvedName,
      priority: prio,
      stateRaw,
      state: decodeZephyrThreadState(stateRaw, isCurrent),
      stackStart,
      stackSize,
      stackUsedBytes: 0,
      stackPeakPercent: 0,
      totalSamples: 0,
      windowSamples: 0,
      trackUuid: allocUuid(),
      cpuCounterUuid: allocUuid(),
      stackCounterUuid: allocUuid(),
    };
    threadsMap.set(addr, created);
    return created;
  }

  for (const addr of discoveredThreadAddrs) {
    await inspectThread(addr, addr === initialCurrent);
  }

  async function scanStacks(tsNs: number): Promise<void> {
    if (hasThreadMonitorList) {
      try {
        const curHead = (await opts.transport.readMem32((kernelAddr + layout.kernelThreadsOffset) >>> 0)) >>> 0;
        const addrs = await walkThreadList(curHead);
        for (const a of addrs) {
          if (!threadsMap.has(a)) {
            await inspectThread(a, false);
          }
        }
      } catch {
        // 忽略偶发刷新异常
      }
    }

    for (const th of threadsMap.values()) {
      if (th.stackStart === 0 || th.stackSize === 0) continue;
      try {
        const stackBuf = await readMemoryChunked(opts.transport, th.stackStart, th.stackSize);
        let unusedBytes = 0;
        while (unusedBytes < stackBuf.length && stackBuf[unusedBytes] === 0xaa) {
          unusedBytes++;
        }
        const usedBytes = Math.max(0, th.stackSize - unusedBytes);
        if (usedBytes > th.stackUsedBytes) {
          th.stackUsedBytes = usedBytes;
          th.stackPeakPercent = Number(((usedBytes / th.stackSize) * 100).toFixed(1));
        }
        counterSamples.push({
          trackUuid: th.stackCounterUuid,
          tsNs,
          value: usedBytes,
        });
      } catch {
        // 某条线程栈读取偶发失败不影响主采集
      }
    }
  }

  // 初始栈水位快照
  await scanStacks(0);

  let sampleCount = 0;
  let totalPcSamples = 0;
  let droppedCount = 0;
  let consecutiveErrors = 0;
  let transientErrors = 0;

  let activeThread: KernelThreadState | null = null;
  let activeThreadStartNs = 0;
  let activeIrq = 0;
  let activeIrqStartNs = 0;
  let lastTsNs = 0;

  let lastStackScanMs = startMs;
  let lastCpuEmitMs = startMs;
  let lastProgressMs = startMs;
  let windowTotalSamples = 0;
  let fastIterations = 0;

  const getMonoTsNs = (nowMs: number): number => {
    const raw = Math.max(0, Math.round((nowMs - startMs) * 1_000_000));
    if (raw <= lastTsNs) {
      lastTsNs += 1000; // 1us 单调步进，防止零间隔乱序
      return lastTsNs;
    }
    lastTsNs = raw;
    return raw;
  };

  while (!opts.signal?.aborted) {
    const loopStartMs = performance.now();
    const elapsedMs = loopStartMs - startMs;
    if (elapsedMs >= durationMs) break;

    try {
      const curAddr = (await opts.transport.readMem32((kernelAddr + layout.cpuCurrentOffset) >>> 0)) >>> 0;
      const icsr = (await opts.transport.readMem32(SCB_ICSR_ADDR)) >>> 0;
      let pcsr = 0;
      try {
        pcsr = (await opts.transport.readMem32(DWT_PCSR_ADDR)) >>> 0;
      } catch {
        pcsr = 0;
      }

      consecutiveErrors = 0;
      const nowMs = performance.now();
      const tsNs = getMonoTsNs(nowMs);
      sampleCount++;

      // 1) 线程切换与运行样本统计
      if (isValidSramPointer(curAddr, sramRanges, 0x40)) {
        const thread = threadsMap.get(curAddr) ?? (await inspectThread(curAddr, true));
        thread.totalSamples++;
        thread.windowSamples++;
        windowTotalSamples++;

        if (activeThread === null) {
          activeThread = thread;
          activeThreadStartNs = tsNs;
          thread.state = 'RUNNING';
        } else if (activeThread.address !== thread.address) {
          slices.push({
            trackUuid: activeThread.trackUuid,
            tsNs: activeThreadStartNs,
            durNs: Math.max(1, tsNs - activeThreadStartNs),
            name: activeThread.name,
            category: 'thread',
            phase: 'complete',
          });
          schedSwitches.push({
            tsNs,
            cpu: 0,
            prevPid: activeThread.tid,
            prevComm: activeThread.name,
            prevPrio: activeThread.priority,
            prevState: activeThread.stateRaw,
            nextPid: thread.tid,
            nextComm: thread.name,
            nextPrio: thread.priority,
          });
          activeThread.state = decodeZephyrThreadState(activeThread.stateRaw, false);
          thread.state = 'RUNNING';
          activeThread = thread;
          activeThreadStartNs = tsNs;
        }
      }

      // 2) 中断活跃状态 (SCB->ICSR & 0x1FF)
      const vectActive = icsr & 0x1ff;
      if (vectActive > 0) {
        irqCounts.set(vectActive, (irqCounts.get(vectActive) ?? 0) + 1);
      }
      if (vectActive !== activeIrq) {
        if (activeIrq > 0) {
          slices.push({
            trackUuid: irqTrackUuid,
            tsNs: activeIrqStartNs,
            durNs: Math.max(1, tsNs - activeIrqStartNs),
            name: resolveIrqName(activeIrq, opts.isrNameMap),
            category: 'irq',
            phase: 'complete',
            args: { irqNum: activeIrq },
          });
        }
        activeIrq = vectActive;
        activeIrqStartNs = tsNs;
      }

      // 3) DWT_PCSR PC 热点采样
      if (pcsr !== 0 && pcsr !== 0xffffffff) {
        const symName = symIndex.resolveFunction(pcsr) ?? formatHex32(pcsr & ~1);
        hotspotCounts.set(symName, (hotspotCounts.get(symName) ?? 0) + 1);
        totalPcSamples++;
        slices.push({
          trackUuid: pcSampleTrackUuid,
          tsNs,
          name: symName,
          category: 'pc-sample',
          phase: 'instant',
          args: { pc: formatHex32(pcsr) },
        });
      }

      // 4) 同轴 Watch 变量采集
      for (let i = 0; i < watchSpecs.length; i++) {
        try {
          const val = await readWatchValue(opts.transport, watchSpecs[i]);
          if (Number.isFinite(val)) {
            counterSamples.push({
              trackUuid: watchTrackUuids[i],
              tsNs,
              value: val,
            });
          }
        } catch {
          // 单个 Watch 符号读取失败不影响主循环
        }
      }

      // 5) 周期输出 CPU% Counter
      if (nowMs - lastCpuEmitMs >= CPU_COUNTER_INTERVAL_MS && windowTotalSamples > 0) {
        for (const th of threadsMap.values()) {
          const pct = Number(((th.windowSamples / windowTotalSamples) * 100).toFixed(1));
          counterSamples.push({
            trackUuid: th.cpuCounterUuid,
            tsNs,
            value: pct,
          });
          th.windowSamples = 0;
        }
        windowTotalSamples = 0;
        lastCpuEmitMs = nowMs;
      }

      // 6) 周期栈水位扫描
      if (nowMs - lastStackScanMs >= STACK_SCAN_INTERVAL_MS) {
        await scanStacks(tsNs);
        lastStackScanMs = performance.now();
      }

      // 7) 进度通知
      if (opts.onProgress && nowMs - lastProgressMs >= PROGRESS_INTERVAL_MS) {
        const el = Math.max(1, nowMs - startMs);
        opts.onProgress({
          mode: 'swd-kernel',
          elapsedMs: el,
          sampleCount,
          eventCount: slices.length + counterSamples.length + schedSwitches.length,
          droppedCount,
          sampleRateHz: Math.round((sampleCount * 1000) / el),
          threadCount: threadsMap.size,
        });
        lastProgressMs = nowMs;
      }

      // 防止纯内存同步 Mock 传输把单毫秒事件循环跑死（真实硬件每轮耗时 >0.2ms 不会触发）
      if (performance.now() - loopStartMs < 0.05) {
        fastIterations++;
        if (fastIterations >= 4) {
          fastIterations = 0;
          await yieldMacroTask();
        }
      } else {
        fastIterations = 0;
      }
    } catch (err) {
      transientErrors++;
      consecutiveErrors++;
      droppedCount++;
      if (consecutiveErrors >= MAX_CONSECUTIVE_SWD_ERRORS) {
        notes.push(
          `连续 ${consecutiveErrors} 次 SWD 通信失败，已提前终止采集并保留已获取数据: ${err instanceof Error ? err.message : String(err)}`
        );
        break;
      }
      await yieldMacroTask();
    }
  }

  // 收尾：闭合最后一条活跃线程与 IRQ Slice，再做一次终态栈扫描
  const finalTsNs = getMonoTsNs(performance.now());
  if (activeThread !== null) {
    slices.push({
      trackUuid: activeThread.trackUuid,
      tsNs: activeThreadStartNs,
      durNs: Math.max(1, finalTsNs - activeThreadStartNs),
      name: activeThread.name,
      category: 'thread',
      phase: 'complete',
    });
  }
  if (activeIrq > 0) {
    slices.push({
      trackUuid: irqTrackUuid,
      tsNs: activeIrqStartNs,
      durNs: Math.max(1, finalTsNs - activeIrqStartNs),
      name: resolveIrqName(activeIrq, opts.isrNameMap),
      category: 'irq',
      phase: 'complete',
      args: { irqNum: activeIrq },
    });
  }

  if (consecutiveErrors < MAX_CONSECUTIVE_SWD_ERRORS) {
    await scanStacks(finalTsNs);
  }

  if (transientErrors > 0) {
    notes.push(`采集期间发生 ${transientErrors} 次瞬态 SWD 读取异常，已自动容错恢复`);
  }

  // 生成最终窗口 CPU%（若采集时间较短未满一个周期）
  const totalThreadSamples = Array.from(threadsMap.values()).reduce(
    (acc, t) => acc + t.totalSamples,
    0
  );
  if (windowTotalSamples > 0) {
    for (const th of threadsMap.values()) {
      const pct = Number(((th.windowSamples / windowTotalSamples) * 100).toFixed(1));
      counterSamples.push({
        trackUuid: th.cpuCounterUuid,
        tsNs: finalTsNs,
        value: pct,
      });
    }
  }

  if (consecutiveErrors < MAX_CONSECUTIVE_SWD_ERRORS && irqCounts.size > 0) {
    const resolvedIrqs = await resolveZephyrSwIsrNames(
      opts,
      Array.from(irqCounts.keys()),
      symIndex
    );
    if (Object.keys(resolvedIrqs).length > 0) {
      for (const s of slices) {
        if (s.category === 'irq' && typeof s.args?.irqNum === 'number') {
          const id = s.args.irqNum;
          if (!opts.isrNameMap?.[id] && resolvedIrqs[id]) {
            s.name = resolvedIrqs[id];
          }
        }
      }
      opts = {
        ...opts,
        isrNameMap: { ...resolvedIrqs, ...(opts.isrNameMap ?? {}) },
      };
    }
  }

  const processes: PerfettoProcessSpec[] = [{ pid: 1, name: opts.board || 'Zephyr RTOS' }];
  const perfettoThreads: PerfettoThreadSpec[] = [];
  const tracks: PerfettoTrackSpec[] = [
    { uuid: irqTrackUuid, name: 'Hardware IRQs', pid: 1 },
    { uuid: pcSampleTrackUuid, name: 'PC Sampling (DWT_PCSR)', pid: 1 },
  ];
  const counters: PerfettoCounterSpec[] = [];

  for (const th of threadsMap.values()) {
    perfettoThreads.push({
      pid: 1,
      tid: th.tid,
      name: th.name,
      priority: th.priority,
    });
    tracks.push({
      uuid: th.trackUuid,
      name: th.name,
      pid: 1,
      tid: th.tid,
    });
    counters.push({
      trackUuid: th.cpuCounterUuid,
      name: `CPU: ${th.name} (%)`,
      unit: '%',
    });
    if (th.stackSize > 0) {
      counters.push({
        trackUuid: th.stackCounterUuid,
        name: `Stack: ${th.name} (Bytes)`,
        unit: 'B',
      });
    }
  }

  for (let i = 0; i < watchSpecs.length; i++) {
    counters.push({
      trackUuid: watchTrackUuids[i],
      name: `Watch: ${watchSpecs[i].name}`,
    });
  }

  const model: PerfettoTraceModel = {
    title,
    processes,
    threads: perfettoThreads,
    tracks,
    counters,
    slices,
    counterSamples,
    schedSwitches,
  };
  const pftrace = encodePerfettoTrace(model);

  const totalElapsedMs = Math.max(1, performance.now() - startMs);
  const eventCount = slices.length + counterSamples.length + schedSwitches.length;
  const sampleRateHz = Math.round((sampleCount * 1000) / totalElapsedMs);

  const threadSummaries: TraceThreadSummary[] = Array.from(threadsMap.values())
    .map((th) => ({
      addressHex: th.addressHex,
      name: th.name,
      priority: th.priority,
      state: th.state,
      cpuPercent:
        totalThreadSamples > 0
          ? Number(((th.totalSamples / totalThreadSamples) * 100).toFixed(1))
          : 0,
      stackSize: th.stackSize,
      stackUsedBytes: th.stackUsedBytes,
      stackPeakPercent: th.stackPeakPercent,
    }))
    .sort((a, b) => b.cpuPercent - a.cpuPercent);

  const hotspots: TraceHotspotSummary[] = Array.from(hotspotCounts.entries())
    .map(([symbol, samples]) => ({
      symbol,
      samples,
      percent: totalPcSamples > 0 ? Number(((samples / totalPcSamples) * 100).toFixed(1)) : 0,
    }))
    .sort((a, b) => b.samples - a.samples)
    .slice(0, 32);

  const irqs: TraceIrqSummary[] = Array.from(irqCounts.entries())
    .map(([irqNum, samples]) => ({
      irqNum,
      name: resolveIrqName(irqNum, opts.isrNameMap),
      samples,
    }))
    .sort((a, b) => b.samples - a.samples);

  opts.onProgress?.({
    mode: 'swd-kernel',
    elapsedMs: totalElapsedMs,
    sampleCount,
    eventCount,
    droppedCount,
    sampleRateHz,
    threadCount: threadSummaries.length,
  });

  return {
    mode: 'swd-kernel',
    title,
    durationMs: totalElapsedMs,
    sampleCount,
    eventCount,
    droppedCount,
    sampleRateHz,
    pftrace,
    threads: threadSummaries,
    hotspots,
    irqs,
    notes,
  };
}

// ==================== Mode B: Mambo Ring 纳秒级硬件埋点采集 ====================

interface RingHeaderInfo {
  addr: number;
  version: number;
  cpuHz: number;
  capacity: number;
  maxStrings: number;
  strLen: number;
  writeIdx: number;
  readIdx: number;
  dropped: number;
  strCount: number;
  stringsAddr: number;
  eventsAddr: number;
}

function parseRingHeader(addr: number, buf: Uint8Array): RingHeaderInfo | null {
  if (buf.length < RING_HDR_SIZE) return null;
  const magic = readU32LE(buf, RING_OFF_MAGIC);
  const version = readU32LE(buf, RING_OFF_VERSION);
  const cpuHz = readU32LE(buf, RING_OFF_CPU_HZ);
  const capacity = readU32LE(buf, RING_OFF_CAPACITY);
  const maxStrings = readU32LE(buf, RING_OFF_MAX_STRINGS);
  const strLen = readU32LE(buf, RING_OFF_STR_LEN);
  const writeIdx = readU32LE(buf, RING_OFF_WRITE_IDX);
  const readIdx = readU32LE(buf, RING_OFF_READ_IDX);
  const dropped = readU32LE(buf, RING_OFF_DROPPED);
  const strCount = readU32LE(buf, RING_OFF_STR_COUNT);

  if (magic !== MAMBO_TRACE_MAGIC || version !== 1) return null;
  if (capacity < 2 || (capacity & (capacity - 1)) !== 0 || capacity > 65536) return null;
  if (maxStrings < 1 || maxStrings > 4096) return null;
  if (strLen < 4 || strLen > 256 || (strLen & 3) !== 0) return null;

  const stringsAddr = (addr + RING_HDR_SIZE) >>> 0;
  const eventsAddr = (stringsAddr + alignUp4(maxStrings * strLen)) >>> 0;

  return {
    addr: addr >>> 0,
    version,
    cpuHz,
    capacity,
    maxStrings,
    strLen,
    writeIdx,
    readIdx,
    dropped,
    strCount,
    stringsAddr,
    eventsAddr,
  };
}

async function locateMamboRing(
  opts: TraceCaptureOptions,
  sramRanges: readonly SramRange[],
  notes: string[]
): Promise<RingHeaderInfo> {
  const symIndex = new SymbolIndex(opts.symbols);
  const sym = symIndex.findByName('__mambo_trace_ring');
  if (sym) {
    const hdrBuf = await opts.transport.readMemory(sym.address >>> 0, RING_HDR_SIZE);
    const parsed = parseRingHeader(sym.address >>> 0, hdrBuf);
    if (parsed) {
      notes.push(`通过 ELF 符号定位 __mambo_trace_ring @ ${formatHex32(parsed.addr)}`);
      return parsed;
    }
    notes.push(
      `ELF 符号 __mambo_trace_ring @ ${formatHex32(sym.address)} 尚未写入魔数，回退 SRAM 全区间扫描`
    );
  }

  const magicBytes = new Uint8Array([
    MAMBO_TRACE_MAGIC & 0xff,
    (MAMBO_TRACE_MAGIC >>> 8) & 0xff,
    (MAMBO_TRACE_MAGIC >>> 16) & 0xff,
    (MAMBO_TRACE_MAGIC >>> 24) & 0xff,
  ]);

  let foundHeader: RingHeaderInfo | null = null;
  await scanSramForMagicBytes(opts.transport, sramRanges, magicBytes, 4, async (candAddr, tr) => {
    try {
      const hdrBuf = await tr.readMemory(candAddr, RING_HDR_SIZE);
      const parsed = parseRingHeader(candAddr, hdrBuf);
      if (parsed) {
        foundHeader = parsed;
        return true;
      }
    } catch {
      return false;
    }
    return false;
  });

  if (!foundHeader) {
    throw new Error(
      '未在目标 SRAM 中找到 Mambo Trace 环形缓冲魔数 (0x4D425452)；请确认固件已包含 <ares/trace/mambo_trace.h> 并调用 MAMBO_TRACE_INIT(cpu_hz)'
    );
  }
  const resolved: RingHeaderInfo = foundHeader;
  notes.push(`通过 SRAM 魔数扫描定位 mambo_trace_ring @ ${formatHex32(resolved.addr)}`);
  return resolved;
}

async function runModeBMamboRing(opts: TraceCaptureOptions): Promise<TraceCaptureResult> {
  const startMs = performance.now();
  const durationMs = Math.max(10, opts.durationMs ?? 5000);
  const title = opts.title ?? `${opts.board} (mambo-ring)`;
  const notes: string[] = [];
  const sramRanges = resolveSramRanges(opts.board, opts.sramRanges);

  const header = await locateMamboRing(opts, sramRanges, notes);
  const cpuHz =
    header.cpuHz > 0 ? header.cpuHz : (opts.cpuFreqHz ?? defaultCpuFreqForBoard(opts.board));
  const cpuHzBig = BigInt(cpuHz);

  // 字符串表增量缓存
  const stringTable: string[] = [];
  async function syncStrings(targetCount: number): Promise<void> {
    const capped = Math.min(targetCount, header.maxStrings);
    if (capped <= stringTable.length) return;
    const startIdx = stringTable.length;
    const countToRead = capped - startIdx;
    const raw = await readMemoryChunked(
      opts.transport,
      (header.stringsAddr + startIdx * header.strLen) >>> 0,
      countToRead * header.strLen
    );
    for (let i = 0; i < countToRead; i++) {
      const s = decodeCString(raw, i * header.strLen, header.strLen);
      stringTable.push(s || `str#${startIdx + i}`);
    }
  }

  await syncStrings(header.strCount);

  // Track 与 Counter 管理
  let nextTrackUuid = 1000;
  const allocUuid = () => nextTrackUuid++;
  const mainThreadTrackUuid = allocUuid();

  const tracks: PerfettoTrackSpec[] = [
    { uuid: mainThreadTrackUuid, name: 'Mambo Trace (Thread)', pid: 1, tid: 1 },
  ];
  const irqTrackMap = new Map<number, number>();
  const counterTrackMap = new Map<string, number>();
  const counters: PerfettoCounterSpec[] = [];

  function getSliceTrackUuid(irqNum: number): number {
    if (irqNum === 0) return mainThreadTrackUuid;
    let uuid = irqTrackMap.get(irqNum);
    if (uuid === undefined) {
      uuid = allocUuid();
      irqTrackMap.set(irqNum, uuid);
      tracks.push({
        uuid,
        name: `Mambo Trace (IRQ: ${resolveIrqName(irqNum, opts.isrNameMap)})`,
        pid: 1,
      });
    }
    return uuid;
  }

  function getCounterTrackUuid(name: string): number {
    let uuid = counterTrackMap.get(name);
    if (uuid === undefined) {
      uuid = allocUuid();
      counterTrackMap.set(name, uuid);
      counters.push({
        trackUuid: uuid,
        name: `Counter: ${name}`,
      });
    }
    return uuid;
  }

  const watchSpecs = opts.watchSymbols ?? [];
  const watchTrackUuids = watchSpecs.map((spec) => {
    const uuid = allocUuid();
    counters.push({ trackUuid: uuid, name: `Watch: ${spec.name}` });
    return uuid;
  });

  // 32 位 CYCCNT 展开为 64 位单调纳秒时间戳
  let prevCyc: number | null = null;
  let totalCycles = 0n;
  let lastEventTsNs = 0;

  function cycToNs(cyccnt: number): number {
    const u32 = cyccnt >>> 0;
    if (prevCyc === null) {
      prevCyc = u32;
      lastEventTsNs = 0;
      return 0;
    }
    const diff = (u32 - prevCyc) >>> 0;
    // 若跨度超过 0xF0000000 视为轻微乱序回退，钳位至当前时间不误判整圈回绕
    if (diff <= 0xf0000000) {
      totalCycles += BigInt(diff);
      prevCyc = u32;
    }
    const ns = Number((totalCycles * 1_000_000_000n) / cpuHzBig);
    if (ns > lastEventTsNs) {
      lastEventTsNs = ns;
    }
    return lastEventTsNs;
  }

  const slices: PerfettoSliceEvent[] = [];
  const counterSamples: PerfettoCounterSample[] = [];
  const openStacks = new Map<number, Array<{ strId: number; name: string }>>();
  const hotspotCounts = new Map<string, number>();
  const irqCounts = new Map<number, number>();
  let totalSliceBegins = 0;

  function closeAllOpenStacks(tsNs: number): void {
    for (const [trackUuid, stack] of openStacks.entries()) {
      const cat = trackUuid === mainThreadTrackUuid ? 'trace' : 'irq-trace';
      while (stack.length > 0) {
        const popped = stack.pop()!;
        slices.push({
          trackUuid,
          tsNs,
          name: popped.name,
          category: cat,
          phase: 'end',
        });
      }
    }
  }

  // 启动时记录初始指针与固件历史丢包基线：
  // - 若录制前缓冲已经回绕/溢出（如 MCU 上电运行几十秒后才点录制），直接从当前 write_idx 重新开始，
  //   并将目标 read_idx 同步追平，绝不把录制前的历史事件算进本次丢包或混入半截旧帧；
  // - 若缓冲尚未回绕且未丢包（如冷启动首帧或离线静态快照），保留未消费的干净初始事件。
  const initialWriteIdx = header.writeIdx >>> 0;
  const initialReadIdx = header.readIdx >>> 0;
  let baselineDropped = header.dropped >>> 0;
  const initialPending = (initialWriteIdx - initialReadIdx) >>> 0;
  const preCaptureOverflowed =
    baselineDropped > 0 || initialPending > header.capacity || initialWriteIdx > header.capacity;

  let hostReadIdx = preCaptureOverflowed ? initialWriteIdx : initialReadIdx;
  if (preCaptureOverflowed && opts.transport.writeMem32) {
    try {
      await opts.transport.writeMem32((header.addr + RING_OFF_READ_IDX) >>> 0, hostReadIdx);
      const refreshedMeta = await opts.transport.readMemory((header.addr + RING_OFF_WRITE_IDX) >>> 0, 16);
      baselineDropped = readU32LE(refreshedMeta, 8);
    } catch {
      // 同步初始 read_idx 失败时容错忽略，仍保留初始 baselineDropped
    }
  }

  let windowFwDropped = 0;
  let windowRingOverruns = 0;
  const getDroppedCount = () => windowFwDropped + windowRingOverruns;
  let sampleCount = 0;
  let consecutiveErrors = 0;
  let transientErrors = 0;
  let lastProgressMs = startMs;
  let fastIterations = 0;

  function processEventBytes(buf: Uint8Array): void {
    const count = Math.floor(buf.length / RING_EVENT_SIZE);
    for (let i = 0; i < count; i++) {
      const base = i * RING_EVENT_SIZE;
      const cyccnt = readU32LE(buf, base);
      const evType = readU16LE(buf, base + 4);
      const strId = readU16LE(buf, base + 6);
      const valueU32 = readU32LE(buf, base + 8);
      if (evType === 0) continue;

      const tsNs = cycToNs(cyccnt);
      const name = stringTable[strId] ?? `str#${strId}`;

      if (evType === MAMBO_EV_BEGIN || evType === MAMBO_EV_END || evType === MAMBO_EV_INSTANT) {
        const irqNum = valueU32 & 0x1ff;
        if (irqNum > 0) {
          irqCounts.set(irqNum, (irqCounts.get(irqNum) ?? 0) + 1);
        }
        const trackUuid = getSliceTrackUuid(irqNum);

        if (evType === MAMBO_EV_BEGIN) {
          let stack = openStacks.get(trackUuid);
          if (!stack) {
            stack = [];
            openStacks.set(trackUuid, stack);
          }
          stack.push({ strId, name });
          slices.push({
            trackUuid,
            tsNs,
            name,
            category: irqNum > 0 ? 'irq-trace' : 'trace',
            phase: 'begin',
          });
          hotspotCounts.set(name, (hotspotCounts.get(name) ?? 0) + 1);
          totalSliceBegins++;
        } else if (evType === MAMBO_EV_END) {
          const stack = openStacks.get(trackUuid);
          if (stack && stack.length > 0) {
            // 优先匹配栈顶；若栈内有匹配项则依次闭合到该项，保持火焰图严格栈平衡
            let matchIdx = -1;
            for (let k = stack.length - 1; k >= 0; k--) {
              if (stack[k].strId === strId) {
                matchIdx = k;
                break;
              }
            }
            const targetIdx = matchIdx >= 0 ? matchIdx : stack.length - 1;
            while (stack.length > targetIdx) {
              const popped = stack.pop()!;
              slices.push({
                trackUuid,
                tsNs,
                name: popped.name,
                category: irqNum > 0 ? 'irq-trace' : 'trace',
                phase: 'end',
              });
            }
          }
        } else {
          slices.push({
            trackUuid,
            tsNs,
            name,
            category: irqNum > 0 ? 'irq-trace' : 'trace',
            phase: 'instant',
          });
        }
      } else if (evType === MAMBO_EV_COUNTER_I32) {
        const trackUuid = getCounterTrackUuid(name);
        counterSamples.push({
          trackUuid,
          tsNs,
          value: valueU32 | 0,
        });
      } else if (evType === MAMBO_EV_COUNTER_F32) {
        const val = readF32FromU32(valueU32);
        if (Number.isFinite(val)) {
          const trackUuid = getCounterTrackUuid(name);
          counterSamples.push({
            trackUuid,
            tsNs,
            value: val,
          });
        }
      }
      sampleCount++;
    }
  }

  while (!opts.signal?.aborted) {
    const loopStartMs = performance.now();
    const elapsedMs = loopStartMs - startMs;
    if (elapsedMs >= durationMs) break;

    try {
      // 一次读出 write_idx / read_idx / dropped / str_count (16B)
      const metaBuf = await opts.transport.readMemory((header.addr + RING_OFF_WRITE_IDX) >>> 0, 16);
      const curWriteIdx = readU32LE(metaBuf, 0);
      const fwDropped = readU32LE(metaBuf, 8);
      const curStrCount = readU32LE(metaBuf, 12);
      if (fwDropped >= baselineDropped) {
        const fwDelta = (fwDropped - baselineDropped) >>> 0;
        if (fwDelta > windowFwDropped) {
          windowFwDropped = fwDelta;
        }
      }
      if (curStrCount > stringTable.length) {
        await syncStrings(curStrCount);
      }

      let delta = (curWriteIdx - hostReadIdx) >>> 0;
      if (delta > header.capacity) {
        // 发生环形缓冲溢出跳跃：先自动闭合当前所有打开栈中的未闭合 BEGIN slice，防止火焰图层次错乱
        closeAllOpenStacks(lastEventTsNs);
        windowRingOverruns += delta - header.capacity;
        hostReadIdx = (curWriteIdx - header.capacity) >>> 0;
        delta = header.capacity;
      }

      if (delta > 0) {
        const mask = header.capacity - 1;
        const startSlot = hostReadIdx & mask;
        const firstCount = Math.min(delta, header.capacity - startSlot);
        const part1 = await readMemoryChunked(
          opts.transport,
          (header.eventsAddr + startSlot * RING_EVENT_SIZE) >>> 0,
          firstCount * RING_EVENT_SIZE
        );
        processEventBytes(part1);

        const remain = delta - firstCount;
        if (remain > 0) {
          const part2 = await readMemoryChunked(
            opts.transport,
            header.eventsAddr,
            remain * RING_EVENT_SIZE
          );
          processEventBytes(part2);
        }

        hostReadIdx = curWriteIdx;
        if (opts.transport.writeMem32) {
          try {
            await opts.transport.writeMem32((header.addr + RING_OFF_READ_IDX) >>> 0, hostReadIdx);
          } catch {
            // 回写 read_idx 为可选增强，失败静默忽略
          }
        }
      }

      // 同轴读取 Watch 符号
      if (watchSpecs.length > 0) {
        const watchTsNs =
          prevCyc !== null
            ? lastEventTsNs
            : Math.max(0, Math.round((performance.now() - startMs) * 1_000_000));
        for (let i = 0; i < watchSpecs.length; i++) {
          try {
            const val = await readWatchValue(opts.transport, watchSpecs[i]);
            if (Number.isFinite(val)) {
              counterSamples.push({
                trackUuid: watchTrackUuids[i],
                tsNs: watchTsNs,
                value: val,
              });
            }
          } catch {
            // 忽略单变量偶发错误
          }
        }
      }

      consecutiveErrors = 0;
      const nowMs = performance.now();
      if (opts.onProgress && nowMs - lastProgressMs >= PROGRESS_INTERVAL_MS) {
        const el = Math.max(1, nowMs - startMs);
        opts.onProgress({
          mode: 'mambo-ring',
          elapsedMs: el,
          sampleCount,
          eventCount: slices.length + counterSamples.length,
          droppedCount: getDroppedCount(),
          sampleRateHz: Math.round((sampleCount * 1000) / el),
          threadCount: tracks.length,
        });
        lastProgressMs = nowMs;
      }

      if (delta === 0 || performance.now() - loopStartMs < 0.05) {
        fastIterations++;
        if (fastIterations >= 4) {
          fastIterations = 0;
          await yieldMacroTask();
        }
      } else {
        fastIterations = 0;
      }
    } catch (err) {
      transientErrors++;
      consecutiveErrors++;
      if (consecutiveErrors >= MAX_CONSECUTIVE_SWD_ERRORS) {
        notes.push(
          `连续 ${consecutiveErrors} 次 SWD 通信失败，已保留已搬运的环形缓冲事件: ${err instanceof Error ? err.message : String(err)}`
        );
        break;
      }
      await yieldMacroTask();
    }
  }

  // 自动闭合录制结束时仍未弹出栈的 BEGIN 事件，保证火焰图完整
  closeAllOpenStacks(lastEventTsNs);
  const droppedCount = getDroppedCount();

  if (transientErrors > 0) {
    notes.push(`采集期间发生 ${transientErrors} 次瞬态 SWD 读取异常，已自动容错恢复`);
  }

  const model: PerfettoTraceModel = {
    title,
    processes: [{ pid: 1, name: opts.board || 'Mambo Target' }],
    threads: [{ pid: 1, tid: 1, name: 'Mambo Trace (Thread)' }],
    tracks,
    counters,
    slices,
    counterSamples,
  };
  const pftrace = encodePerfettoTrace(model);

  const totalElapsedMs = Math.max(1, performance.now() - startMs);
  const eventCount = slices.length + counterSamples.length;
  const sampleRateHz = Math.round((sampleCount * 1000) / totalElapsedMs);

  const hotspots: TraceHotspotSummary[] = Array.from(hotspotCounts.entries())
    .map(([symbol, samples]) => ({
      symbol,
      samples,
      percent: totalSliceBegins > 0 ? Number(((samples / totalSliceBegins) * 100).toFixed(1)) : 0,
    }))
    .sort((a, b) => b.samples - a.samples)
    .slice(0, 32);

  const irqs: TraceIrqSummary[] = Array.from(irqCounts.entries())
    .map(([irqNum, samples]) => ({
      irqNum,
      name: resolveIrqName(irqNum, opts.isrNameMap),
      samples,
    }))
    .sort((a, b) => b.samples - a.samples);

  opts.onProgress?.({
    mode: 'mambo-ring',
    elapsedMs: totalElapsedMs,
    sampleCount,
    eventCount,
    droppedCount,
    sampleRateHz,
    threadCount: tracks.length,
  });

  return {
    mode: 'mambo-ring',
    title,
    durationMs: totalElapsedMs,
    sampleCount,
    eventCount,
    droppedCount,
    sampleRateHz,
    pftrace,
    threads: [],
    hotspots,
    irqs,
    notes,
  };
}

// ==================== Mode C: SEGGER RTT SystemView 实时采集 ====================

interface RttUpChannelInfo {
  channelIndex: number;
  descAddr: number;
  name: string;
  pBuffer: number;
  sizeOfBuffer: number;
  wrOff: number;
  rdOff: number;
}

interface RttChannelPair {
  up: RttUpChannelInfo;
  down?: RttUpChannelInfo;
}

const SYSVIEW_HOST_CMD_START = 0x01;
const SYSVIEW_HOST_CMD_STOP = 0x02;
const SYSVIEW_HOST_CMD_GET_TASKLIST = 0x04;
const SYSVIEW_HOST_CMD_GET_SYSDESC = 0x05;

async function writeRttDownBytes(
  transport: SwdTraceTransport,
  down: RttUpChannelInfo,
  payload: readonly number[]
): Promise<boolean> {
  if (!transport.writeMem32 || down.sizeOfBuffer < 8 || payload.length === 0) {
    return false;
  }
  try {
    const wrOffAddr = (down.descAddr + 12) >>> 0;
    const rdOffAddr = (down.descAddr + 16) >>> 0;
    let wrOff = (await transport.readMem32(wrOffAddr)) >>> 0;
    const rdOff = (await transport.readMem32(rdOffAddr)) >>> 0;
    if (wrOff >= down.sizeOfBuffer || rdOff >= down.sizeOfBuffer) return false;

    const used = wrOff >= rdOff ? wrOff - rdOff : down.sizeOfBuffer - rdOff + wrOff;
    const free = down.sizeOfBuffer - 1 - used;
    if (free < payload.length) return false;

    for (const byte of payload) {
      const byteAddr = (down.pBuffer + wrOff) >>> 0;
      const alignedAddr = (byteAddr & ~3) >>> 0;
      const shift = (byteAddr & 3) * 8;
      const curWord = (await transport.readMem32(alignedAddr)) >>> 0;
      const nextWord = ((curWord & ~(0xff << shift)) | ((byte & 0xff) << shift)) >>> 0;
      await transport.writeMem32(alignedAddr, nextWord);
      wrOff = (wrOff + 1) % down.sizeOfBuffer;
    }
    await transport.writeMem32(wrOffAddr, wrOff);
    return true;
  } catch {
    return false;
  }
}

/**
 * 利用 Zephyr `_sw_isr_table` + ELF 符号表自动反解 Cortex-M NVIC 外部中断的真实驱动 ISR 名称。
 * 无需为每颗 MCU 维护硬编码中断表，跨 STM32F4/H7 等任意 Cortex-M 通用。
 */
async function resolveZephyrSwIsrNames(
  opts: TraceCaptureOptions,
  irqIds: readonly number[],
  symIndex: SymbolIndex
): Promise<Record<number, string>> {
  const resolved: Record<number, string> = {};
  const isrTableSym = symIndex.findByName('_sw_isr_table');
  if (!isrTableSym) return resolved;

  const maxEntries =
    isrTableSym.size >= 8 ? Math.floor(isrTableSym.size / 8) : 256;

  for (const irqId of irqIds) {
    if (irqId < 16) continue;
    const nvicIrq = irqId - 16;
    if (nvicIrq >= maxEntries) continue;
    try {
      // struct _isr_table_entry { const void *arg; void (*isr)(const void *); } (每项 8 字节)
      const isrPtr = (await opts.transport.readMem32((isrTableSym.address + nvicIrq * 8 + 4) >>> 0)) >>> 0;
      if (isrPtr === 0 || isrPtr === 0xffffffff) continue;
      const fnName = symIndex.resolveFunction(isrPtr);
      if (fnName && fnName !== 'z_irq_spurious' && !fnName.startsWith('z_irq_spurious')) {
        resolved[irqId] = `IRQ#${irqId} (${fnName})`;
      }
    } catch {
      // 单个中断表项不可读时跳过
    }
  }
  return resolved;
}

async function locateSeggerRttChannel(
  opts: TraceCaptureOptions,
  sramRanges: readonly SramRange[],
  notes: string[]
): Promise<RttChannelPair> {
  const symIndex = new SymbolIndex(opts.symbols);
  let rttAddr: number | null = null;

  const sym = symIndex.findByName('_SEGGER_RTT');
  if (sym) {
    try {
      const hdr = await opts.transport.readMemory(sym.address >>> 0, SEGGER_RTT_HDR_SIZE);
      let ok = true;
      for (let i = 0; i < SEGGER_RTT_MAGIC.length; i++) {
        if (hdr[i] !== SEGGER_RTT_MAGIC[i]) {
          ok = false;
          break;
        }
      }
      if (ok) {
        rttAddr = sym.address >>> 0;
        notes.push(`通过 ELF 符号定位 _SEGGER_RTT @ ${formatHex32(rttAddr)}`);
      }
    } catch {
      // 回退到扫描
    }
  }

  if (rttAddr === null) {
    rttAddr = await scanSramForMagicBytes(
      opts.transport,
      sramRanges,
      SEGGER_RTT_MAGIC,
      4,
      async (candAddr, tr) => {
        try {
          const hdr = await tr.readMemory(candAddr, SEGGER_RTT_HDR_SIZE);
          const maxUp = readU32LE(hdr, 16);
          const maxDown = readU32LE(hdr, 20);
          return maxUp >= 1 && maxUp <= 32 && maxDown <= 32;
        } catch {
          return false;
        }
      }
    );
    if (rttAddr !== null) {
      notes.push(`通过 SRAM 魔数扫描定位 _SEGGER_RTT @ ${formatHex32(rttAddr)}`);
    }
  }

  if (rttAddr === null) {
    throw new Error(
      '未在目标 SRAM 中找到 _SEGGER_RTT 控制块；请确认固件已启用 CONFIG_USE_SEGGER_RTT 与 CONFIG_SEGGER_SYSTEMVIEW'
    );
  }

  const hdrBuf = await opts.transport.readMemory(rttAddr, SEGGER_RTT_HDR_SIZE);
  const maxUp = readU32LE(hdrBuf, 16);
  const maxDown = readU32LE(hdrBuf, 20);
  if (maxUp < 1 || maxUp > 32) {
    throw new Error(`_SEGGER_RTT 控制块异常: MaxNumUpBuffers=${maxUp}`);
  }

  const upTableAddr = (rttAddr + SEGGER_RTT_HDR_SIZE) >>> 0;
  const upBuf = await opts.transport.readMemory(upTableAddr, maxUp * SEGGER_RTT_DESC_SIZE);

  const channels: RttUpChannelInfo[] = [];
  for (let i = 0; i < maxUp; i++) {
    const off = i * SEGGER_RTT_DESC_SIZE;
    const sNamePtr = readU32LE(upBuf, off);
    const pBuffer = readU32LE(upBuf, off + 4);
    const sizeOfBuffer = readU32LE(upBuf, off + 8);
    const wrOff = readU32LE(upBuf, off + 12);
    const rdOff = readU32LE(upBuf, off + 16);

    if (pBuffer === 0 || sizeOfBuffer < 16 || sizeOfBuffer > 1024 * 1024) continue;

    let name = `Up#${i}`;
    if (sNamePtr !== 0) {
      try {
        const nameBuf = await opts.transport.readMemory(sNamePtr, 32);
        const decoded = decodeCString(nameBuf, 0, 32).trim();
        if (isPrintableAscii(decoded)) {
          name = decoded;
        }
      } catch {
        // 名称字符串在只读区或不可读时保留默认名称
      }
    }

    channels.push({
      channelIndex: i,
      descAddr: (upTableAddr + off) >>> 0,
      name,
      pBuffer,
      sizeOfBuffer,
      wrOff,
      rdOff,
    });
  }

  if (channels.length === 0) {
    throw new Error('_SEGGER_RTT 控制块中未发现任何已初始化的上行环形通道');
  }

  // 优先匹配名称包含 "sysview"，否则回退到 Up#1，再否则首个有效上行通道
  const selected =
    channels.find((ch) => ch.name.toLowerCase().includes('sysview')) ??
    channels.find((ch) => ch.channelIndex === 1) ??
    channels[0];

  notes.push(
    `选中 RTT 上行通道 #${selected.channelIndex} ("${selected.name}"), buf=${formatHex32(selected.pBuffer)}, size=${selected.sizeOfBuffer}B`
  );

  // 同步探测对应下行通道（用于发送 SystemView START/GET_SYSDESC/GET_TASKLIST 主机握手命令）
  let down: RttUpChannelInfo | undefined;
  if (maxDown >= 1 && maxDown <= 32) {
    try {
      const downTableAddr = (upTableAddr + maxUp * SEGGER_RTT_DESC_SIZE) >>> 0;
      const downBuf = await opts.transport.readMemory(downTableAddr, maxDown * SEGGER_RTT_DESC_SIZE);
      const downChannels: RttUpChannelInfo[] = [];
      for (let i = 0; i < maxDown; i++) {
        const off = i * SEGGER_RTT_DESC_SIZE;
        const sNamePtr = readU32LE(downBuf, off);
        const pBuffer = readU32LE(downBuf, off + 4);
        const sizeOfBuffer = readU32LE(downBuf, off + 8);
        const wrOff = readU32LE(downBuf, off + 12);
        const rdOff = readU32LE(downBuf, off + 16);
        if (pBuffer === 0 || sizeOfBuffer < 8 || sizeOfBuffer > 1024 * 1024) continue;
        let name = `Down#${i}`;
        if (sNamePtr !== 0) {
          try {
            const nameBuf = await opts.transport.readMemory(sNamePtr, 32);
            const decoded = decodeCString(nameBuf, 0, 32).trim();
            if (isPrintableAscii(decoded)) name = decoded;
          } catch {
            // 忽略只读区名称不可读
          }
        }
        downChannels.push({
          channelIndex: i,
          descAddr: (downTableAddr + off) >>> 0,
          name,
          pBuffer,
          sizeOfBuffer,
          wrOff,
          rdOff,
        });
      }
      down =
        downChannels.find((ch) => ch.name.toLowerCase().includes('sysview')) ??
        downChannels.find((ch) => ch.channelIndex === selected.channelIndex);
    } catch {
      // 下行通道探测失败不影响只读上行采集
    }
  }

  return { up: selected, down };
}

async function runModeCSysviewRtt(opts: TraceCaptureOptions): Promise<TraceCaptureResult> {
  const startMs = performance.now();
  const durationMs = Math.max(10, opts.durationMs ?? 5000);
  const title = opts.title ?? `${opts.board} (sysview-rtt)`;
  const notes: string[] = [];
  const sramRanges = resolveSramRanges(opts.board, opts.sramRanges);
  const cpuFreqHz = opts.cpuFreqHz ?? defaultCpuFreqForBoard(opts.board);
  const symIndex = new SymbolIndex(opts.symbols);

  const { up: channel, down: downChannel } = await locateSeggerRttChannel(opts, sramRanges, notes);

  // 通过 SystemView RTT Down Channel 发送 STOP -> START -> GET_SYSDESC -> GET_TASKLIST 握手，
  // 确保无论固件是否开机自启，均完整获取 INIT 频率、SYSDESC 与全部线程元数据。
  let handshakeSent = false;
  if (downChannel) {
    handshakeSent = await writeRttDownBytes(opts.transport, downChannel, [
      SYSVIEW_HOST_CMD_STOP,
      SYSVIEW_HOST_CMD_START,
      SYSVIEW_HOST_CMD_GET_SYSDESC,
      SYSVIEW_HOST_CMD_GET_TASKLIST,
    ]);
    if (handshakeSent) {
      notes.push(
        `已通过 RTT 下行通道 #${downChannel.channelIndex} ("${downChannel.name}") 发送 SystemView START + SYSDESC + TASKLIST 握手`
      );
    }
  }

  const decoder = new SystemViewStreamDecoder({
    cpuFreqHz,
    timestampFreqHz: cpuFreqHz,
    isrNameMap: opts.isrNameMap,
  });

  const wrOffAddr = (channel.descAddr + 12) >>> 0;
  const rdOffAddr = (channel.descAddr + 16) >>> 0;
  let rdOff = channel.rdOff < channel.sizeOfBuffer ? channel.rdOff : 0;

  let sampleCount = 0;
  let totalBytesRead = 0;
  let consecutiveErrors = 0;
  let transientErrors = 0;
  let lastProgressMs = startMs;
  let fastIterations = 0;

  while (!opts.signal?.aborted) {
    const loopStartMs = performance.now();
    const elapsedMs = loopStartMs - startMs;
    if (elapsedMs >= durationMs) break;

    try {
      const wrOff = (await opts.transport.readMem32(wrOffAddr)) >>> 0;
      if (wrOff < channel.sizeOfBuffer && wrOff !== rdOff) {
        let chunk: Uint8Array;
        if (wrOff > rdOff) {
          chunk = await readMemoryChunked(
            opts.transport,
            (channel.pBuffer + rdOff) >>> 0,
            wrOff - rdOff
          );
        } else {
          const tailLen = channel.sizeOfBuffer - rdOff;
          const tail = await readMemoryChunked(
            opts.transport,
            (channel.pBuffer + rdOff) >>> 0,
            tailLen
          );
          if (wrOff > 0) {
            const head = await readMemoryChunked(opts.transport, channel.pBuffer, wrOff);
            chunk = new Uint8Array(tailLen + wrOff);
            chunk.set(tail, 0);
            chunk.set(head, tailLen);
          } else {
            chunk = tail;
          }
        }

        if (chunk.length > 0) {
          decoder.feed(chunk);
          totalBytesRead += chunk.length;
          sampleCount++;
          rdOff = wrOff;

          if (opts.transport.writeMem32) {
            try {
              await opts.transport.writeMem32(rdOffAddr, rdOff);
            } catch {
              // 仅作防溢出回写，失败静默容错
            }
          }
        }
      }

      consecutiveErrors = 0;
      const nowMs = performance.now();
      if (opts.onProgress && nowMs - lastProgressMs >= PROGRESS_INTERVAL_MS) {
        const el = Math.max(1, nowMs - startMs);
        const evCount = decoder.getEventCount();
        opts.onProgress({
          mode: 'sysview-rtt',
          elapsedMs: el,
          sampleCount,
          eventCount: evCount,
          droppedCount: 0,
          sampleRateHz: Math.round((evCount * 1000) / el),
          threadCount: 0,
        });
        lastProgressMs = nowMs;
      }

      if (wrOff === rdOff || performance.now() - loopStartMs < 0.05) {
        fastIterations++;
        if (fastIterations >= 4) {
          fastIterations = 0;
          await yieldMacroTask();
        }
      } else {
        fastIterations = 0;
      }
    } catch (err) {
      transientErrors++;
      consecutiveErrors++;
      if (consecutiveErrors >= MAX_CONSECUTIVE_SWD_ERRORS) {
        notes.push(
          `连续 ${consecutiveErrors} 次 RTT 读取失败，已提前结束并编码已解码事件: ${err instanceof Error ? err.message : String(err)}`
        );
        break;
      }
      await yieldMacroTask();
    }
  }

  if (handshakeSent && downChannel) {
    await writeRttDownBytes(opts.transport, downChannel, [SYSVIEW_HOST_CMD_STOP]);
  }

  // 自动从 Zephyr `_sw_isr_table` 反解实际触发过的硬件外设中断 ISR 驱动函数名
  const observedIrqIds = decoder.getObservedIrqIds();
  if (observedIrqIds.length > 0 && consecutiveErrors < MAX_CONSECUTIVE_SWD_ERRORS) {
    const resolvedIrqs = await resolveZephyrSwIsrNames(opts, observedIrqIds, symIndex);
    if (Object.keys(resolvedIrqs).length > 0) {
      decoder.applyFallbackIsrNames(resolvedIrqs);
      notes.push(
        `已通过 Zephyr _sw_isr_table 解析 ${Object.keys(resolvedIrqs).length} 个硬件中断驱动名`
      );
    }
  }

  if (transientErrors > 0) {
    notes.push(`采集期间发生 ${transientErrors} 次瞬态 SWD 读取异常，已自动容错恢复`);
  }
  notes.push(`RTT 通道共读取 ${totalBytesRead} 字节 SystemView 流数据`);

  const decoded = decoder.finalize(title);
  const pftrace = encodePerfettoTrace(decoded.model);
  const totalElapsedMs = Math.max(1, performance.now() - startMs);
  const eventCount = decoded.eventCount;
  const droppedCount = decoded.droppedEvents;
  const sampleRateHz = Math.round((eventCount * 1000) / totalElapsedMs);

  // 统计各线程真实 CPU 占用与各硬件中断触发次数
  const taskDurByName = new Map<string, number>();
  let totalTaskDurNs = 0;
  const irqHits = new Map<number, { name: string; count: number }>();
  for (const s of decoded.model.slices ?? []) {
    if (s.category === 'task') {
      const dur = Math.max(0, s.durNs ?? 0);
      taskDurByName.set(s.name, (taskDurByName.get(s.name) ?? 0) + dur);
      totalTaskDurNs += dur;
    } else if (s.category === 'irq' && typeof s.args?.irqId === 'number') {
      const id = s.args.irqId;
      const cur = irqHits.get(id);
      if (cur) {
        cur.count += 1;
      } else {
        irqHits.set(id, { name: s.name, count: 1 });
      }
    }
  }
  const cpuDenomNs = Math.max(decoded.durationNs, totalTaskDurNs, 1);

  const threads: TraceThreadSummary[] = decoded.tasks.map((t) => ({
    addressHex: formatHex32(t.id),
    name: t.name,
    priority: t.priority,
    state: 'ACTIVE',
    cpuPercent: Number((((taskDurByName.get(t.name) ?? 0) / cpuDenomNs) * 100).toFixed(1)),
    stackSize: t.stackSize ?? 0,
    stackUsedBytes: 0,
    stackPeakPercent: 0,
  }));

  const irqs: TraceIrqSummary[] = Array.from(irqHits.entries())
    .map(([irqNum, info]) => ({
      irqNum,
      name: info.name,
      samples: info.count,
    }))
    .sort((a, b) => b.samples - a.samples);
  if (irqs.length === 0) {
    for (const [k, name] of Object.entries(decoded.isrNames)) {
      irqs.push({ irqNum: Number.parseInt(k, 10), name, samples: 0 });
    }
  }

  opts.onProgress?.({
    mode: 'sysview-rtt',
    elapsedMs: totalElapsedMs,
    sampleCount,
    eventCount,
    droppedCount,
    sampleRateHz,
    threadCount: threads.length,
  });

  return {
    mode: 'sysview-rtt',
    title,
    durationMs: totalElapsedMs,
    sampleCount,
    eventCount,
    droppedCount,
    sampleRateHz,
    pftrace,
    threads,
    hotspots: [],
    irqs,
    notes,
  };
}

// ==================== 统一入口 ====================

export async function runSwdTraceCapture(opts: TraceCaptureOptions): Promise<TraceCaptureResult> {
  switch (opts.mode) {
    case 'swd-kernel':
      return runModeASwdKernel(opts);
    case 'mambo-ring':
      return runModeBMamboRing(opts);
    case 'sysview-rtt':
      return runModeCSysviewRtt(opts);
  }
}
