// SPDX-License-Identifier: Apache-2.0
/**
 * 统一目标板 ANSI 彩色日志 & Zephyr Shell 解析与环形缓冲引擎
 *
 * 特性：
 * - 完整解析 ANSI SGR 样式码（标准/亮色前景、背景、粗体、暗淡、下划线、重置），安全剥离非 SGR 控制符
 * - 自动识别 Zephyr Logging 格式（`<err>`/`<wrn>`/`<inf>`/`<dbg>`、目标时间戳、模块名）与普通 Shell 行
 * - 固定上限环形缓冲（默认 5000 行）防内存暴涨，支持按级别/模块/文本或正则高效过滤
 * - 内置命令历史上下翻页、模块表自动收集与带主机时间戳的 `.log` 纯文本导出
 * - 轻量非停核 SEGGER RTT Up/Down 通道读写封装（复用 `_SEGGER_RTT` 内存布局，不 halt CPU）
 */

import type { SwdTraceTransport } from './swd-profiler.ts';
import {
  ALL_STM32_SRAM_REGIONS,
  isAddressInSram,
  textDecoder,
  textEncoder,
  type SramRegion,
} from './types.ts';

export type TargetLogLevel = 'err' | 'wrn' | 'inf' | 'dbg' | 'raw';

export interface AnsiSpan {
  text: string;
  fg?: string;
  bg?: string;
  bold?: boolean;
  dim?: boolean;
  underline?: boolean;
}

export interface TargetLogEntry {
  id: number;
  hostTimestampMs: number;
  targetTimestamp?: string;
  level: TargetLogLevel;
  module?: string;
  message: string;
  plainText: string;
  rawLine: string;
  spans: AnsiSpan[];
}

export interface TargetConsoleFilter {
  levels?: readonly TargetLogLevel[];
  modules?: readonly string[];
  search?: string;
  useRegex?: boolean;
  caseSensitive?: boolean;
}

export interface TargetConsoleBufferOptions {
  /** 最大保留日志行数，默认 5000 */
  maxLines?: number;
  /** 最大命令历史条数，默认 200 */
  maxHistory?: number;
}

export interface RttConsoleOptions {
  /** RTT 通道号，默认 0（Terminal / Shell） */
  channelIndex?: number;
  /** 合法 SRAM 安全区间 */
  sramRegions?: readonly SramRegion[];
  /** 读取 Up 通道后是否回写 RdOff 消费指针，默认 true */
  updateRdOff?: boolean;
}

export const DEFAULT_CONSOLE_MAX_LINES = 5000;
export const DEFAULT_CONSOLE_MAX_HISTORY = 200;

// SEGGER RTT 控制块固定常量（与 swd-profiler.ts / webusb-stlink.ts 一致）
const SEGGER_RTT_MAGIC = new Uint8Array([
  0x53, 0x45, 0x47, 0x47, 0x45, 0x52, 0x20, 0x52, 0x54, 0x54, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
]);
const SEGGER_RTT_HDR_SIZE = 24;
const SEGGER_RTT_DESC_SIZE = 24;

const ANSI_FG_COLORS: Readonly<Record<number, string>> = {
  30: 'black',
  31: 'red',
  32: 'green',
  33: 'yellow',
  34: 'blue',
  35: 'magenta',
  36: 'cyan',
  37: 'white',
  90: 'brightBlack',
  91: 'brightRed',
  92: 'brightGreen',
  93: 'brightYellow',
  94: 'brightBlue',
  95: 'brightMagenta',
  96: 'brightCyan',
  97: 'brightWhite',
};

const ANSI_BG_COLORS: Readonly<Record<number, string>> = {
  40: 'black',
  41: 'red',
  42: 'green',
  43: 'yellow',
  44: 'blue',
  45: 'magenta',
  46: 'cyan',
  47: 'white',
  100: 'brightBlack',
  101: 'brightRed',
  102: 'brightGreen',
  103: 'brightYellow',
  104: 'brightBlue',
  105: 'brightMagenta',
  106: 'brightCyan',
  107: 'brightWhite',
};

interface MutableAnsiStyle {
  fg?: string;
  bg?: string;
  bold?: boolean;
  dim?: boolean;
  underline?: boolean;
}

function sameAnsiStyle(a: AnsiSpan, b: MutableAnsiStyle): boolean {
  return (
    a.fg === b.fg &&
    a.bg === b.bg &&
    Boolean(a.bold) === Boolean(b.bold) &&
    Boolean(a.dim) === Boolean(b.dim) &&
    Boolean(a.underline) === Boolean(b.underline)
  );
}

/** 剥离危险控制字符（保留 TAB 0x09），防止终端注入或不可见垃圾字节污染日志 */
function sanitizeTextChunk(text: string): string {
  let out = '';
  for (let i = 0; i < text.length; i++) {
    const code = text.charCodeAt(i);
    if (code === 0x09 || (code >= 0x20 && code !== 0x7f)) {
      out += text[i];
    }
  }
  return out;
}

function applySgrParams(style: MutableAnsiStyle, paramsRaw: string): void {
  const parts = paramsRaw.length === 0 ? ['0'] : paramsRaw.split(';');
  for (let i = 0; i < parts.length; i++) {
    const code = parts[i] === '' ? 0 : Number.parseInt(parts[i], 10);
    if (!Number.isFinite(code)) continue;

    if (code === 0) {
      style.fg = undefined;
      style.bg = undefined;
      style.bold = undefined;
      style.dim = undefined;
      style.underline = undefined;
    } else if (code === 1) {
      style.bold = true;
    } else if (code === 2) {
      style.dim = true;
    } else if (code === 4) {
      style.underline = true;
    } else if (code === 22) {
      style.bold = undefined;
      style.dim = undefined;
    } else if (code === 24) {
      style.underline = undefined;
    } else if (code === 39) {
      style.fg = undefined;
    } else if (code === 49) {
      style.bg = undefined;
    } else if (ANSI_FG_COLORS[code]) {
      style.fg = ANSI_FG_COLORS[code];
    } else if (ANSI_BG_COLORS[code]) {
      style.bg = ANSI_BG_COLORS[code];
    } else if (code === 38 || code === 48) {
      // 跳过 256 色 (38;5;n) 或真彩色 (38;2;r;g;b) 的后续参数，不破坏后续 SGR 状态
      const mode = Number.parseInt(parts[i + 1] ?? '', 10);
      if (mode === 5) {
        i += 2;
      } else if (mode === 2) {
        i += 4;
      }
    }
  }
}

/**
 * 解析单行 ANSI SGR 转义序列为样式片段数组，并剥离非 SGR 控制序列与危险控制字符
 */
export function parseAnsiLine(rawLine: string): AnsiSpan[] {
  // 先剥离 OSC 序列（如窗口标题 ESC ] ... BEL / ST）
  const withoutOsc = rawLine.replace(/\x1b\][^\x07\x1b]*(?:\x07|\x1b\\)/g, '');
  const spans: AnsiSpan[] = [];
  const style: MutableAnsiStyle = {};

  // 匹配所有 CSI 序列 ESC [ <params> <finalByte>
  const csiRe = /\x1b\[([0-9;?]*)([A-Za-z])/g;
  let lastIndex = 0;

  const emitChunk = (chunk: string) => {
    const clean = sanitizeTextChunk(chunk);
    if (!clean) return;
    const prev = spans[spans.length - 1];
    if (prev && sameAnsiStyle(prev, style)) {
      prev.text += clean;
      return;
    }
    const span: AnsiSpan = { text: clean };
    if (style.fg) span.fg = style.fg;
    if (style.bg) span.bg = style.bg;
    if (style.bold) span.bold = true;
    if (style.dim) span.dim = true;
    if (style.underline) span.underline = true;
    spans.push(span);
  };

  let match: RegExpExecArray | null;
  while ((match = csiRe.exec(withoutOsc)) !== null) {
    if (match.index > lastIndex) {
      emitChunk(withoutOsc.slice(lastIndex, match.index));
    }
    const params = match[1];
    const finalByte = match[2];
    if (finalByte === 'm' && !params.includes('?')) {
      applySgrParams(style, params);
    }
    lastIndex = match.index + match[0].length;
  }

  if (lastIndex < withoutOsc.length) {
    emitChunk(withoutOsc.slice(lastIndex));
  }

  return spans;
}

/** 剥离 ANSI 转义码与危险控制符，仅保留纯文本 */
export function stripAnsiAndControl(rawLine: string): string {
  return parseAnsiLine(rawLine)
    .map((s) => s.text)
    .join('');
}

// 兼容常见 Zephyr Logging 行格式：
// 1. [00:00:12.345,678] <inf> motor_dji: speed=1200
// 2. [00:00:12.345] <wrn> imu: gyro drift
// 3. [123456] <err> can_bus: tx timeout
// 4. <dbg> pid_ctrl: out=0.45
const ZEPHYR_LOG_RE =
  /^\s*(?:\[([0-9:.,]+)\]\s+)?<(err|wrn|inf|dbg)>\s+([A-Za-z0-9_./-]+)(?::\s*(.*))?$/i;

/**
 * 解析单行目标板输出，自动识别 Zephyr Logging 级别/模块/目标时间戳，保留 ANSI 样式切片
 */
export function parseZephyrLogLine(rawLine: string, hostTimestampMs: number): TargetLogEntry {
  const spans = parseAnsiLine(rawLine);
  const plainText = spans.map((s) => s.text).join('');
  const match = plainText.match(ZEPHYR_LOG_RE);

  if (match) {
    const targetTimestamp = match[1]?.trim() || undefined;
    const level = match[2].toLowerCase() as Exclude<TargetLogLevel, 'raw'>;
    const module = match[3].trim();
    const message = (match[4] ?? '').trim();
    return {
      id: 0,
      hostTimestampMs,
      targetTimestamp,
      level,
      module,
      message,
      plainText,
      rawLine,
      spans,
    };
  }

  return {
    id: 0,
    hostTimestampMs,
    level: 'raw',
    message: plainText,
    plainText,
    rawLine,
    spans,
  };
}

/**
 * 统一目标板控制台环形缓冲区（日志存储、多维过滤、模块聚合、命令历史与 `.log` 导出）
 */
export class TargetConsoleBuffer {
  private readonly maxLines: number;
  private readonly maxHistory: number;
  private readonly entries: TargetLogEntry[] = [];
  private readonly moduleCounts = new Map<string, number>();
  private readonly commandHistory: string[] = [];
  private historyCursor = 0;
  private nextEntryId = 1;
  private pendingLine = '';

  constructor(options?: TargetConsoleBufferOptions) {
    this.maxLines = Math.max(1, Math.floor(options?.maxLines ?? DEFAULT_CONSOLE_MAX_LINES));
    this.maxHistory = Math.max(1, Math.floor(options?.maxHistory ?? DEFAULT_CONSOLE_MAX_HISTORY));
  }

  public get size(): number {
    return this.entries.length;
  }

  public get capacity(): number {
    return this.maxLines;
  }

  public pushLine(rawLine: string, hostTimestampMs = Date.now()): TargetLogEntry {
    const parsed = parseZephyrLogLine(rawLine, hostTimestampMs);
    const entry: TargetLogEntry = {
      ...parsed,
      id: this.nextEntryId++,
    };

    if (this.entries.length >= this.maxLines) {
      const evicted = this.entries.shift();
      if (evicted?.module) {
        const count = (this.moduleCounts.get(evicted.module) ?? 1) - 1;
        if (count <= 0) {
          this.moduleCounts.delete(evicted.module);
        } else {
          this.moduleCounts.set(evicted.module, count);
        }
      }
    }

    this.entries.push(entry);
    if (entry.module) {
      this.moduleCounts.set(entry.module, (this.moduleCounts.get(entry.module) ?? 0) + 1);
    }
    return entry;
  }

  /**
   * 喂入流式文本或字节块，自动按 `\r\n` / `\n` 切分行；未结束尾行留在内部待续缓冲
   */
  public pushChunk(chunk: string | Uint8Array, hostTimestampMs = Date.now()): TargetLogEntry[] {
    const text = typeof chunk === 'string' ? chunk : textDecoder.decode(chunk, { stream: true });
    if (!text) return [];

    const combined = this.pendingLine + text;
    const normalized = combined.replace(/\r\n/g, '\n');
    const parts = normalized.split('\n');
    this.pendingLine = parts.pop() ?? '';

    const added: TargetLogEntry[] = [];
    for (const part of parts) {
      // 处理覆盖进度条类孤立 \r：保留最后一个 \r 之后的可见内容
      const lastCr = part.lastIndexOf('\r');
      const line = lastCr >= 0 ? part.slice(lastCr + 1) : part;
      added.push(this.pushLine(line, hostTimestampMs));
    }
    return added;
  }

  /** 将尚未遇到换行符的残留文本立即刷出为一行日志 */
  public flushPending(hostTimestampMs = Date.now()): TargetLogEntry | null {
    if (!this.pendingLine) return null;
    const line = this.pendingLine;
    this.pendingLine = '';
    return this.pushLine(line, hostTimestampMs);
  }

  public getAll(): TargetLogEntry[] {
    return this.entries.slice();
  }

  public getModules(): string[] {
    return Array.from(this.moduleCounts.keys()).sort();
  }

  public filter(options?: TargetConsoleFilter): TargetLogEntry[] {
    if (!options) return this.entries.slice();

    const levelSet =
      options.levels && options.levels.length > 0 ? new Set<TargetLogLevel>(options.levels) : null;
    const moduleSet =
      options.modules && options.modules.length > 0 ? new Set<string>(options.modules) : null;

    const query = options.search?.trim() ?? '';
    let regex: RegExp | null = null;
    let needle = '';

    if (query.length > 0) {
      if (options.useRegex) {
        try {
          regex = new RegExp(query, options.caseSensitive ? '' : 'i');
        } catch {
          // 实时搜索框输入未闭合正则时安全降级为普通子串检索，不抛出崩溃
          needle = options.caseSensitive ? query : query.toLowerCase();
        }
      } else {
        needle = options.caseSensitive ? query : query.toLowerCase();
      }
    }

    const out: TargetLogEntry[] = [];
    for (const entry of this.entries) {
      if (levelSet && !levelSet.has(entry.level)) continue;
      if (moduleSet) {
        if (!entry.module || !moduleSet.has(entry.module)) continue;
      }
      if (regex) {
        if (!regex.test(entry.plainText)) continue;
      } else if (needle) {
        const hay = options.caseSensitive ? entry.plainText : entry.plainText.toLowerCase();
        if (!hay.includes(needle)) continue;
      }
      out.push(entry);
    }
    return out;
  }

  public clear(): void {
    this.entries.length = 0;
    this.moduleCounts.clear();
    this.pendingLine = '';
  }

  // ==================== Shell 命令历史上下翻页 ====================

  public pushCommand(command: string): void {
    const trimmed = command.trim();
    if (!trimmed) return;
    if (this.commandHistory[this.commandHistory.length - 1] !== trimmed) {
      this.commandHistory.push(trimmed);
      if (this.commandHistory.length > this.maxHistory) {
        this.commandHistory.shift();
      }
    }
    this.historyCursor = this.commandHistory.length;
  }

  public prevCommand(): string | null {
    if (this.commandHistory.length === 0) return null;
    if (this.historyCursor > 0) {
      this.historyCursor--;
    }
    return this.commandHistory[this.historyCursor] ?? null;
  }

  public nextCommand(): string | null {
    if (this.commandHistory.length === 0) return null;
    if (this.historyCursor < this.commandHistory.length) {
      this.historyCursor++;
    }
    if (this.historyCursor >= this.commandHistory.length) {
      return '';
    }
    return this.commandHistory[this.historyCursor] ?? '';
  }

  public resetHistoryCursor(): void {
    this.historyCursor = this.commandHistory.length;
  }

  public getCommandHistory(): string[] {
    return this.commandHistory.slice();
  }

  // ==================== 日志导出 ====================

  public exportPlainLog(filter?: TargetConsoleFilter): string {
    const rows = filter ? this.filter(filter) : this.entries;
    return rows
      .map((entry) => `[${new Date(entry.hostTimestampMs).toISOString()}] ${entry.plainText}`)
      .join('\n');
  }

  // ==================== 轻量 RTT 集成便捷方法 ====================

  /**
   * 非停核轮询 `_SEGGER_RTT` Up 通道并将新到达字节流解析追加至当前控制台缓冲
   */
  public async pollFromRtt(
    transport: SwdTraceTransport,
    rttAddr: number,
    options?: RttConsoleOptions
  ): Promise<TargetLogEntry[]> {
    const bytes = await readRttConsoleUp(transport, rttAddr, options);
    if (bytes.byteLength === 0) return [];
    return this.pushChunk(bytes, Date.now());
  }

  /**
   * 向 `_SEGGER_RTT` Down 通道发送 Shell 命令（默认追加 `\n`），全程不 halt CPU
   */
  public async sendCommandToRtt(
    transport: SwdTraceTransport,
    rttAddr: number,
    command: string,
    options?: RttConsoleOptions & { appendNewline?: boolean }
  ): Promise<number> {
    this.pushCommand(command);
    const payload = options?.appendNewline === false ? command : `${command}\n`;
    return writeRttConsoleDown(transport, rttAddr, payload, options);
  }
}

// ==================== 轻量非停核 SEGGER RTT Up/Down 读写封装 ====================

function readU32LE(buf: Uint8Array, offset: number): number {
  return (
    (buf[offset] |
      (buf[offset + 1] << 8) |
      (buf[offset + 2] << 16) |
      (buf[offset + 3] << 24)) >>>
    0
  );
}

function assertRttSramRange(addr: number, size: number, regions: readonly SramRegion[]): void {
  if (!isAddressInSram(addr, size, regions)) {
    throw new Error(
      `RTT SRAM 地址越界拦截: 0x${(addr >>> 0).toString(16).padStart(8, '0')} (len=${size}B)`
    );
  }
}

async function readAlignedRange(
  transport: SwdTraceTransport,
  addr: number,
  len: number
): Promise<Uint8Array> {
  if (len <= 0) return new Uint8Array(0);
  const alignedStart = (addr & ~3) >>> 0;
  const lead = (addr >>> 0) - alignedStart;
  const alignedLen = ((lead + len + 3) & ~3) >>> 0;
  const block = await transport.readMemory(alignedStart, alignedLen);
  return block.subarray(lead, lead + len);
}

async function readRttHeaderValidated(
  transport: SwdTraceTransport,
  rttAddr: number,
  regions: readonly SramRegion[]
): Promise<{ maxUp: number; maxDown: number }> {
  const base = rttAddr >>> 0;
  assertRttSramRange(base, SEGGER_RTT_HDR_SIZE, regions);
  const hdr = await transport.readMemory(base, SEGGER_RTT_HDR_SIZE);
  for (let i = 0; i < SEGGER_RTT_MAGIC.length; i++) {
    if (hdr[i] !== SEGGER_RTT_MAGIC[i]) {
      throw new Error(`地址 0x${base.toString(16).padStart(8, '0')} 处未匹配到 _SEGGER_RTT 控制块魔数`);
    }
  }
  const maxUp = readU32LE(hdr, 16);
  const maxDown = readU32LE(hdr, 20);
  if (maxUp > 32 || maxDown > 32) {
    throw new Error(`_SEGGER_RTT 通道数异常: maxUp=${maxUp}, maxDown=${maxDown}`);
  }
  return { maxUp, maxDown };
}

/**
 * 非停核读取 `_SEGGER_RTT` 上行通道新产生的字节（支持环形缓冲回绕，按需回写 RdOff）
 */
export async function readRttConsoleUp(
  transport: SwdTraceTransport,
  rttAddr: number,
  options?: RttConsoleOptions
): Promise<Uint8Array> {
  const regions = options?.sramRegions ?? ALL_STM32_SRAM_REGIONS;
  const channelIndex = options?.channelIndex ?? 0;
  const { maxUp } = await readRttHeaderValidated(transport, rttAddr, regions);
  if (channelIndex < 0 || channelIndex >= maxUp) {
    throw new Error(`RTT Up 通道号越界: channel=${channelIndex}, maxUp=${maxUp}`);
  }

  const descAddr = ((rttAddr >>> 0) + SEGGER_RTT_HDR_SIZE + channelIndex * SEGGER_RTT_DESC_SIZE) >>> 0;
  assertRttSramRange(descAddr, SEGGER_RTT_DESC_SIZE, regions);
  const desc = await transport.readMemory(descAddr, SEGGER_RTT_DESC_SIZE);

  const pBuffer = readU32LE(desc, 4);
  const sizeOfBuffer = readU32LE(desc, 8);
  const wrOff = readU32LE(desc, 12);
  const rdOff = readU32LE(desc, 16);

  if (pBuffer === 0 || sizeOfBuffer < 2 || sizeOfBuffer > 1024 * 1024) {
    return new Uint8Array(0);
  }
  assertRttSramRange(pBuffer, sizeOfBuffer, regions);

  const start = rdOff % sizeOfBuffer;
  const end = wrOff % sizeOfBuffer;
  if (start === end) return new Uint8Array(0);

  let result: Uint8Array;
  if (end > start) {
    result = await readAlignedRange(transport, (pBuffer + start) >>> 0, end - start);
  } else {
    const tailLen = sizeOfBuffer - start;
    const tail = await readAlignedRange(transport, (pBuffer + start) >>> 0, tailLen);
    if (end > 0) {
      const head = await readAlignedRange(transport, pBuffer, end);
      result = new Uint8Array(tailLen + end);
      result.set(tail, 0);
      result.set(head, tailLen);
    } else {
      result = tail;
    }
  }

  if (options?.updateRdOff !== false && typeof transport.writeMem32 === 'function') {
    await transport.writeMem32((descAddr + 16) >>> 0, end);
  }

  return result;
}

/**
 * 非停核向 `_SEGGER_RTT` 下行通道写入数据（4 字节对齐 RMW，自动处理回绕，返回实际写入字节数）
 */
export async function writeRttConsoleDown(
  transport: SwdTraceTransport,
  rttAddr: number,
  payload: string | Uint8Array,
  options?: RttConsoleOptions
): Promise<number> {
  if (typeof transport.writeMem32 !== 'function') {
    throw new Error(`当前 SWD 探针 (${transport.probeName}) 为只读模式，无法写入 RTT Down 通道`);
  }

  const data = typeof payload === 'string' ? textEncoder.encode(payload) : payload;
  if (data.byteLength === 0) return 0;

  const regions = options?.sramRegions ?? ALL_STM32_SRAM_REGIONS;
  const channelIndex = options?.channelIndex ?? 0;
  const { maxUp, maxDown } = await readRttHeaderValidated(transport, rttAddr, regions);
  if (channelIndex < 0 || channelIndex >= maxDown) {
    throw new Error(`RTT Down 通道号越界: channel=${channelIndex}, maxDown=${maxDown}`);
  }

  const downBase =
    ((rttAddr >>> 0) +
      SEGGER_RTT_HDR_SIZE +
      maxUp * SEGGER_RTT_DESC_SIZE +
      channelIndex * SEGGER_RTT_DESC_SIZE) >>>
    0;
  assertRttSramRange(downBase, SEGGER_RTT_DESC_SIZE, regions);
  const desc = await transport.readMemory(downBase, SEGGER_RTT_DESC_SIZE);

  const pBuffer = readU32LE(desc, 4);
  const sizeOfBuffer = readU32LE(desc, 8);
  let wrOff = readU32LE(desc, 12);
  const rdOff = readU32LE(desc, 16);

  if (pBuffer === 0 || sizeOfBuffer < 2 || sizeOfBuffer > 1024 * 1024) {
    throw new Error(`RTT Down#${channelIndex} 缓冲区尚未初始化`);
  }
  assertRttSramRange(pBuffer, sizeOfBuffer, regions);

  wrOff = wrOff % sizeOfBuffer;
  const normRd = rdOff % sizeOfBuffer;
  const used = wrOff >= normRd ? wrOff - normRd : sizeOfBuffer - normRd + wrOff;
  const free = Math.max(0, sizeOfBuffer - 1 - used);
  const toWrite = Math.min(data.byteLength, free);
  if (toWrite === 0) return 0;

  // 按涉及的 4 字节对齐字分组进行 RMW，兼顾效率与 AHB-AP 对齐安全
  const wordPatches = new Map<number, Array<{ lane: number; byte: number }>>();
  for (let i = 0; i < toWrite; i++) {
    const targetAddr = (pBuffer + ((wrOff + i) % sizeOfBuffer)) >>> 0;
    const alignedWordAddr = (targetAddr & ~3) >>> 0;
    const lane = targetAddr & 3;
    let patches = wordPatches.get(alignedWordAddr);
    if (!patches) {
      patches = [];
      wordPatches.set(alignedWordAddr, patches);
    }
    patches.push({ lane, byte: data[i] });
  }

  for (const [wordAddr, patches] of wordPatches.entries()) {
    assertRttSramRange(wordAddr, 4, regions);
    let word = (await transport.readMem32(wordAddr)) >>> 0;
    for (const p of patches) {
      const shift = p.lane * 8;
      word = ((word & ~(0xff << shift)) | ((p.byte & 0xff) << shift)) >>> 0;
    }
    await transport.writeMem32(wordAddr, word);
  }

  const nextWrOff = (wrOff + toWrite) % sizeOfBuffer;
  await transport.writeMem32((downBase + 12) >>> 0, nextWrOff);
  return toWrite;
}
