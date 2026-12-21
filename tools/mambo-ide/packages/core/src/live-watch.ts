// SPDX-License-Identifier: Apache-2.0
/**
 * 非停核实时变量监视表引擎（对标 Keil Live Watch / SEGGER Ozone）
 *
 * 特性：
 * - 全程仅通过 SWD AHB-AP 进行非停核内存读写，绝不 halt CPU
 * - 自动按地址聚类合并邻近 64 字节内的监视项为连续 4 字节对齐块读，最小化 SWD 事务
 * - 完整支持小端 IEEE-754 浮点（f32 / f64）、有/无符号整数、bool 位域与 hex32
 * - 写回 MCU 时强制校验 STM32F4/H7 合法 SRAM 区间，采用 4 字节对齐 RMW 并执行回读验证
 * - 非重入节流轮询（1..200 Hz / Max），探针异常时自动停表防止挂死调试会话
 */

import type { SwdElfSymbol, SwdTraceTransport } from './swd-profiler.ts';
import {
  ALL_STM32_SRAM_REGIONS,
  BOARD_SPECS,
  isAddressInSram,
  type SramRegion,
  type SupportedBoardId,
} from './types.ts';

export type LiveWatchValueType =
  | 'u8'
  | 'i8'
  | 'u16'
  | 'i16'
  | 'u32'
  | 'i32'
  | 'f32'
  | 'f64'
  | 'bool'
  | 'hex32';

export type LiveWatchDisplayFormat = 'auto' | 'dec' | 'hex' | 'bin' | 'float';

export interface LiveWatchEntry {
  id: string;
  expression: string;
  address: number;
  type: LiveWatchValueType;
  size: number;
  bitOffset?: number;
  format?: LiveWatchDisplayFormat;
  label?: string;
}

export interface LiveWatchSample {
  id: string;
  expression: string;
  address: number;
  type: LiveWatchValueType;
  value: number | boolean;
  formatted: string;
  rawHex: string;
  changed: boolean;
  prevFormatted?: string;
  timestampMs: number;
  history: number[];
}

export interface DecodedWatchValue {
  value: number | boolean;
  formatted: string;
  numeric: number;
  rawHex: string;
}

export type LiveWatchSymbol = Pick<SwdElfSymbol, 'name' | 'address' | 'size'> & {
  type?: string;
  section?: string;
};

export interface WatchStructFieldLayout {
  name: string;
  offset: number;
  type: LiveWatchValueType;
  size?: number;
  bitOffset?: number;
}

export interface WatchStructLayout {
  /** 可选结构体名或关联类型名 */
  name?: string;
  /** 结构体或数组单个元素的字节步长 */
  stride?: number;
  /** 若为纯标量数组，可指定默认元素类型 */
  elementType?: LiveWatchValueType;
  fields?: readonly WatchStructFieldLayout[];
}

export type WatchStructLayoutMap = Record<
  string,
  WatchStructLayout | readonly WatchStructFieldLayout[]
>;

export interface ResolvedWatchExpression {
  expression: string;
  address: number;
  type: LiveWatchValueType;
  size: number;
  bitOffset?: number;
  symbolName?: string;
  label?: string;
}

export interface WatchReadCluster {
  start: number;
  length: number;
  entries: LiveWatchEntry[];
}

export interface SampleOnceOptions {
  entryIds?: ReadonlySet<string>;
  /** 邻近合并允许的最大空洞字节数，默认 64 */
  maxGapBytes?: number;
  /** 单次聚类块读最大长度（字节），默认 1024 */
  maxClusterBytes?: number;
  /** 覆盖采样时间戳（便于确定性测试） */
  nowMs?: number;
}

export const LIVE_WATCH_MAX_HISTORY = 60;
export const LIVE_WATCH_DEFAULT_GAP_BYTES = 64;
export const LIVE_WATCH_MAX_CLUSTER_BYTES = 1024;
export const LIVE_WATCH_MIN_HZ = 1;
export const LIVE_WATCH_MAX_HZ = 200;

const ALL_VALUE_TYPES: ReadonlySet<string> = new Set<LiveWatchValueType>([
  'u8',
  'i8',
  'u16',
  'i16',
  'u32',
  'i32',
  'f32',
  'f64',
  'bool',
  'hex32',
]);

export function liveWatchTypeByteSize(type: LiveWatchValueType): number {
  switch (type) {
    case 'u8':
    case 'i8':
    case 'bool':
      return 1;
    case 'u16':
    case 'i16':
      return 2;
    case 'u32':
    case 'i32':
    case 'f32':
    case 'hex32':
      return 4;
    case 'f64':
      return 8;
  }
}

function inferTypeFromByteSize(size: number): LiveWatchValueType {
  if (size === 1) return 'u8';
  if (size === 2) return 'u16';
  if (size === 8) return 'f64';
  return 'u32';
}

function parseIntLiteral(token: string): number | null {
  const s = token.trim();
  if (/^0[xX][0-9a-fA-F]+$/.test(s)) {
    const v = Number.parseInt(s.slice(2), 16);
    return Number.isSafeInteger(v) ? v : null;
  }
  if (/^\d+$/.test(s)) {
    const v = Number.parseInt(s, 10);
    return Number.isSafeInteger(v) ? v : null;
  }
  return null;
}

function formatHexAddress(addr: number): string {
  return `0x${(addr >>> 0).toString(16).padStart(8, '0')}`;
}

function resolveBoardSramRegions(
  board?: SupportedBoardId | string,
  override?: readonly SramRegion[]
): readonly SramRegion[] {
  if (override && override.length > 0) return override;
  if (board) {
    const exact = BOARD_SPECS[board as SupportedBoardId];
    if (exact) return exact.validSramRegions;
    const lower = board.toLowerCase();
    if (lower.includes('mc02') || lower.includes('h7')) {
      return BOARD_SPECS.dm_mc02.validSramRegions;
    }
    if (lower.includes('board_a') || lower.includes('f427')) {
      return BOARD_SPECS.robomaster_board_a.validSramRegions;
    }
    if (lower.includes('board_c') || lower.includes('f407')) {
      return BOARD_SPECS.robomaster_board_c.validSramRegions;
    }
  }
  return ALL_STM32_SRAM_REGIONS;
}

function normalizeStructLayout(
  raw: WatchStructLayout | readonly WatchStructFieldLayout[] | undefined
): WatchStructLayout | undefined {
  if (!raw) return undefined;
  if (Array.isArray(raw)) {
    return { fields: raw };
  }
  return raw as WatchStructLayout;
}

function computeLayoutStride(layout: WatchStructLayout | undefined): number | undefined {
  if (!layout) return undefined;
  if (typeof layout.stride === 'number' && layout.stride > 0) {
    return layout.stride;
  }
  if (layout.fields && layout.fields.length > 0) {
    let maxEnd = 0;
    for (const f of layout.fields) {
      const fSize = f.size ?? liveWatchTypeByteSize(f.type);
      maxEnd = Math.max(maxEnd, f.offset + fSize);
    }
    if (maxEnd > 0) {
      return (maxEnd + 3) & ~3;
    }
  }
  if (layout.elementType) {
    return liveWatchTypeByteSize(layout.elementType);
  }
  return undefined;
}

/**
 * 解析 Live Watch 监视表达式，支持：
 * - 直接全局符号：`g_imu_hz`
 * - 可选类型前缀：`(f32)g_imu_hz`、`(u16)0x20001000`
 * - 绝对地址与偏移：`0x20001000`、`0x20001000+8`、`0x20001000 - 0x4`
 * - 数组下标与结构体字段：`motors[2]`、`motors[2].speed`、`chassis.pid.kp`、`g_buf[1]+4`
 */
export function resolveWatchExpression(
  expression: string,
  symbols: readonly LiveWatchSymbol[],
  structLayouts?: WatchStructLayoutMap
): ResolvedWatchExpression {
  const original = expression.trim();
  if (!original) {
    throw new Error('监视表达式不能为空');
  }

  let body = original;
  let explicitType: LiveWatchValueType | undefined;

  // 支持可选的前导类型转换：(f32)expr / (u16)0x20001000
  const castMatch = body.match(/^\(\s*([a-zA-Z0-9_]+)\s*\)\s*(.+)$/);
  if (castMatch && ALL_VALUE_TYPES.has(castMatch[1])) {
    explicitType = castMatch[1] as LiveWatchValueType;
    body = castMatch[2].trim();
  }

  // 允许前导 & 取地址写法（如 &g_imu_hz）
  if (body.startsWith('&')) {
    body = body.slice(1).trim();
  }

  // 解析尾部 +/- 字节偏移链（如 expr + 8 - 4）
  let trailingOffset = 0;
  let basePart = body;
  while (true) {
    const offMatch = basePart.match(/^(.+?)\s*([+-])\s*(0[xX][0-9a-fA-F]+|\d+)\s*$/);
    if (!offMatch) break;
    const delta = parseIntLiteral(offMatch[3]);
    if (delta === null) break;
    trailingOffset += offMatch[2] === '+' ? delta : -delta;
    basePart = offMatch[1].trim();
  }

  // 情形 A：纯数字/十六进制绝对地址（如 0x20001000 或 0x20001000+8）
  const directAddr = parseIntLiteral(basePart);
  if (directAddr !== null) {
    const finalAddr = (directAddr + trailingOffset) >>> 0;
    const type = explicitType ?? 'u32';
    return {
      expression: original,
      address: finalAddr,
      type,
      size: liveWatchTypeByteSize(type),
      label: original,
    };
  }

  // 情形 B：符号 + 可选 [index] + 可选 .field 路径
  const rootMatch = basePart.match(/^([A-Za-z_][A-Za-z0-9_]*)(.*)$/);
  if (!rootMatch) {
    throw new Error(`无法解析监视表达式 "${original}"：语法无效`);
  }

  const rootSymName = rootMatch[1];
  const rest = rootMatch[2].trim();
  const symbol = symbols.find((s) => s.name === rootSymName);
  if (!symbol) {
    throw new Error(`未在 ELF 符号表中找到符号 "${rootSymName}"（表达式: "${original}"）`);
  }

  const layout = normalizeStructLayout(structLayouts?.[rootSymName]);
  let address = symbol.address >>> 0;
  let inferredType: LiveWatchValueType =
    layout?.elementType ??
    (symbol.size > 0 && symbol.size <= 8 ? inferTypeFromByteSize(symbol.size) : 'u32');
  let inferredSize = liveWatchTypeByteSize(inferredType);
  let bitOffset: number | undefined;

  let cursor = rest;
  let arrayIndexed = false;

  // 解析前导数组下标（如 motors[2]）
  const indexMatch = cursor.match(/^\[\s*(0[xX][0-9a-fA-F]+|\d+)\s*\](.*)$/);
  if (indexMatch) {
    const idx = parseIntLiteral(indexMatch[1]);
    if (idx === null || idx < 0) {
      throw new Error(`监视表达式 "${original}" 中的数组下标无效`);
    }
    arrayIndexed = true;
    const layoutStride = computeLayoutStride(layout);
    const defaultStride =
      layoutStride ?? (symbol.size > 0 && symbol.size <= 4 ? symbol.size : 4);
    address = (address + idx * defaultStride) >>> 0;
    cursor = indexMatch[2].trim();

    if (layout?.elementType) {
      inferredType = layout.elementType;
      inferredSize = liveWatchTypeByteSize(inferredType);
    } else if (!cursor && layoutStride === undefined) {
      inferredType = inferTypeFromByteSize(defaultStride);
      inferredSize = liveWatchTypeByteSize(inferredType);
    }
  }

  // 解析结构体字段路径（如 .speed 或 .pid.kp）
  if (cursor.length > 0) {
    if (!cursor.startsWith('.')) {
      throw new Error(`无法解析监视表达式 "${original}" 的后缀 "${cursor}"`);
    }
    const fieldPath = cursor.slice(1);
    if (!/^[A-Za-z_][A-Za-z0-9_]*(\.[A-Za-z_][A-Za-z0-9_]*)*$/.test(fieldPath)) {
      throw new Error(`监视表达式 "${original}" 中的字段路径 "${fieldPath}" 非法`);
    }

    const fields = layout?.fields;
    if (!fields || fields.length === 0) {
      throw new Error(
        `监视表达式 "${original}" 引用了字段 ".${fieldPath}"，但未提供 "${rootSymName}" 的结构体布局`
      );
    }

    // 优先匹配完整嵌套路径（如 "pid.kp"），再尝试逐级子结构体查找
    const directField = fields.find((f) => f.name === fieldPath);
    if (directField) {
      address = (address + directField.offset) >>> 0;
      inferredType = directField.type;
      inferredSize = directField.size ?? liveWatchTypeByteSize(directField.type);
      bitOffset = directField.bitOffset;
    } else {
      const segments = fieldPath.split('.');
      let curFields: readonly WatchStructFieldLayout[] | undefined = fields;
      let resolvedField: WatchStructFieldLayout | undefined;

      for (let i = 0; i < segments.length; i++) {
        const seg = segments[i];
        const remaining = segments.slice(i).join('.');
        const matched = curFields?.find((f) => f.name === remaining) ?? curFields?.find((f) => f.name === seg);
        if (!matched) {
          throw new Error(
            `在 "${rootSymName}" 的结构体布局中未找到字段 "${fieldPath}"（缺失段 "${seg}"）`
          );
        }
        address = (address + matched.offset) >>> 0;
        resolvedField = matched;
        if (matched.name === remaining) break;
        const subLayout = normalizeStructLayout(structLayouts?.[seg]);
        curFields = subLayout?.fields;
      }

      if (resolvedField) {
        inferredType = resolvedField.type;
        inferredSize = resolvedField.size ?? liveWatchTypeByteSize(resolvedField.type);
        bitOffset = resolvedField.bitOffset;
      }
    }
  } else if (!arrayIndexed && trailingOffset !== 0 && !explicitType) {
    inferredType = 'u32';
    inferredSize = 4;
  }

  address = (address + trailingOffset) >>> 0;

  const finalType = explicitType ?? inferredType;
  const finalSize = explicitType ? liveWatchTypeByteSize(explicitType) : inferredSize;

  return {
    expression: original,
    address,
    type: finalType,
    size: finalSize,
    bitOffset,
    symbolName: rootSymName,
    label: original,
  };
}

/**
 * 将 JS 数值或布尔值按小端字节序编码为目标 MCU 内存字节
 */
export function encodeWatchValue(value: number | boolean, type: LiveWatchValueType): Uint8Array {
  const size = liveWatchTypeByteSize(type);
  const out = new Uint8Array(size);
  const dv = new DataView(out.buffer);

  if (type === 'bool') {
    const truthy = typeof value === 'boolean' ? value : value !== 0;
    dv.setUint8(0, truthy ? 1 : 0);
    return out;
  }

  const num = typeof value === 'boolean' ? (value ? 1 : 0) : value;
  if (typeof num !== 'number' || Number.isNaN(num)) {
    if (type !== 'f32' && type !== 'f64') {
      throw new Error(`类型 ${type} 无法编码非有限数值: ${String(value)}`);
    }
  } else if (!Number.isFinite(num) && type !== 'f32' && type !== 'f64') {
    throw new Error(`整数类型 ${type} 无法编码无穷值: ${String(value)}`);
  }

  switch (type) {
    case 'u8':
      dv.setUint8(0, num & 0xff);
      break;
    case 'i8':
      dv.setInt8(0, num);
      break;
    case 'u16':
      dv.setUint16(0, num & 0xffff, true);
      break;
    case 'i16':
      dv.setInt16(0, num, true);
      break;
    case 'u32':
    case 'hex32':
      dv.setUint32(0, num >>> 0, true);
      break;
    case 'i32':
      dv.setInt32(0, num | 0, true);
      break;
    case 'f32':
      dv.setFloat32(0, num, true);
      break;
    case 'f64':
      dv.setFloat64(0, num, true);
      break;
  }
  return out;
}

function bytesToLittleEndianWordHex(bytes: Uint8Array, size: number): string {
  let hex = '';
  for (let i = size - 1; i >= 0; i--) {
    hex += (bytes[i] ?? 0).toString(16).padStart(2, '0');
  }
  return `0x${hex}`;
}

function formatFloat32(val: number): string {
  if (!Number.isFinite(val)) return String(val);
  if (Object.is(val, -0)) return '0';
  return String(Number(val.toPrecision(7)));
}

function formatFloat64(val: number): string {
  if (!Number.isFinite(val)) return String(val);
  if (Object.is(val, -0)) return '0';
  return String(val);
}

/**
 * 将小端 MCU 原始字节解码为结构化值与可读文本
 */
export function decodeWatchValue(
  bytes: Uint8Array,
  type: LiveWatchValueType,
  options?: { bitOffset?: number; format?: LiveWatchDisplayFormat }
): DecodedWatchValue {
  const size = liveWatchTypeByteSize(type);
  if (bytes.byteLength < size) {
    throw new Error(`解码 ${type} 至少需要 ${size} 字节，实际仅提供 ${bytes.byteLength} 字节`);
  }

  const dv = new DataView(bytes.buffer, bytes.byteOffset, size);
  const rawHex = bytesToLittleEndianWordHex(bytes, size);
  const format = options?.format ?? 'auto';
  const bitOffset = options?.bitOffset;

  if (type === 'bool') {
    const rawByte = dv.getUint8(0);
    const bit = bitOffset !== undefined ? ((rawByte >>> (bitOffset & 7)) & 1) !== 0 : rawByte !== 0;
    return {
      value: bit,
      formatted: bit ? 'true' : 'false',
      numeric: bit ? 1 : 0,
      rawHex,
    };
  }

  let value: number;
  switch (type) {
    case 'u8':
      value = dv.getUint8(0);
      break;
    case 'i8':
      value = dv.getInt8(0);
      break;
    case 'u16':
      value = dv.getUint16(0, true);
      break;
    case 'i16':
      value = dv.getInt16(0, true);
      break;
    case 'u32':
    case 'hex32':
      value = dv.getUint32(0, true);
      break;
    case 'i32':
      value = dv.getInt32(0, true);
      break;
    case 'f32':
      value = dv.getFloat32(0, true);
      break;
    case 'f64':
      value = dv.getFloat64(0, true);
      break;
  }

  if (bitOffset !== undefined && type !== 'f32' && type !== 'f64') {
    value = ((value >>> bitOffset) & 1) >>> 0;
  }

  let formatted: string;
  if (type === 'hex32' || format === 'hex') {
    if (type === 'f64') {
      formatted = rawHex;
    } else {
      const unsigned = type === 'f32' ? dv.getUint32(0, true) : value >>> 0;
      const maskHex =
        size === 1
          ? (unsigned & 0xff).toString(16).padStart(2, '0')
          : size === 2
            ? (unsigned & 0xffff).toString(16).padStart(4, '0')
            : (unsigned >>> 0).toString(16).padStart(8, '0');
      formatted = `0x${maskHex}`;
    }
  } else if (format === 'bin' && type !== 'f32' && type !== 'f64') {
    const bits = size * 8;
    const unsigned =
      size === 1 ? value & 0xff : size === 2 ? value & 0xffff : value >>> 0;
    formatted = `0b${unsigned.toString(2).padStart(bits, '0')}`;
  } else if (type === 'f32') {
    formatted = formatFloat32(value);
  } else if (type === 'f64') {
    formatted = formatFloat64(value);
  } else {
    formatted = String(value);
  }

  return {
    value,
    formatted,
    numeric: value,
    rawHex,
  };
}

/**
 * 将监视项按地址排序并聚类合并邻近 4 字节对齐区间，最小化 SWD 读事务次数
 */
export function coalesceWatchReadClusters(
  entries: readonly LiveWatchEntry[],
  maxGapBytes = LIVE_WATCH_DEFAULT_GAP_BYTES,
  maxClusterBytes = LIVE_WATCH_MAX_CLUSTER_BYTES
): WatchReadCluster[] {
  if (entries.length === 0) return [];
  const gap = Math.max(0, Math.floor(maxGapBytes));
  const maxSpan = Math.max(8, Math.floor(maxClusterBytes) & ~3);

  const items = entries
    .map((entry) => {
      const alignedStart = (entry.address & ~3) >>> 0;
      const alignedEnd = ((entry.address + entry.size + 3) & ~3) >>> 0;
      return { entry, alignedStart, alignedEnd };
    })
    .sort((a, b) => a.alignedStart - b.alignedStart || a.alignedEnd - b.alignedEnd);

  const clusters: WatchReadCluster[] = [];
  let curStart = items[0].alignedStart;
  let curEnd = items[0].alignedEnd;
  let curEntries: LiveWatchEntry[] = [items[0].entry];

  for (let i = 1; i < items.length; i++) {
    const item = items[i];
    const proposedEnd = Math.max(curEnd, item.alignedEnd);
    const proposedLen = proposedEnd - curStart;
    const canMerge = item.alignedStart <= curEnd + gap && proposedLen <= maxSpan;

    if (canMerge) {
      curEnd = proposedEnd;
      curEntries.push(item.entry);
    } else {
      clusters.push({
        start: curStart,
        length: curEnd - curStart,
        entries: curEntries,
      });
      curStart = item.alignedStart;
      curEnd = item.alignedEnd;
      curEntries = [item.entry];
    }
  }

  clusters.push({
    start: curStart,
    length: curEnd - curStart,
    entries: curEntries,
  });

  return clusters;
}

export class LiveWatchEngine {
  private readonly entries = new Map<string, LiveWatchEntry>();
  private readonly historyById = new Map<string, number[]>();
  private readonly lastFormattedById = new Map<string, string>();
  private nextAutoId = 1;

  private pollTimer: ReturnType<typeof setTimeout> | null = null;
  private polling = false;
  private pollInFlight = false;
  private pollGeneration = 0;

  public addEntry(
    entry: Omit<LiveWatchEntry, 'id' | 'size'> & { id?: string; size?: number }
  ): LiveWatchEntry {
    const id = entry.id?.trim() || `watch-${this.nextAutoId++}`;
    const size = entry.size ?? liveWatchTypeByteSize(entry.type);
    const normalized: LiveWatchEntry = {
      id,
      expression: entry.expression,
      address: entry.address >>> 0,
      type: entry.type,
      size,
      bitOffset: entry.bitOffset,
      format: entry.format,
      label: entry.label,
    };
    this.entries.set(id, normalized);
    if (!this.historyById.has(id)) {
      this.historyById.set(id, []);
    }
    return { ...normalized };
  }

  public removeEntry(id: string): boolean {
    const deleted = this.entries.delete(id);
    this.historyById.delete(id);
    this.lastFormattedById.delete(id);
    return deleted;
  }

  public updateEntry(
    id: string,
    patch: Partial<Omit<LiveWatchEntry, 'id'>>
  ): LiveWatchEntry | undefined {
    const existing = this.entries.get(id);
    if (!existing) return undefined;

    const nextType = patch.type ?? existing.type;
    const nextSize =
      patch.size ?? (patch.type !== undefined ? liveWatchTypeByteSize(nextType) : existing.size);
    const nextAddress = patch.address !== undefined ? patch.address >>> 0 : existing.address;

    const updated: LiveWatchEntry = {
      ...existing,
      ...patch,
      id,
      address: nextAddress,
      type: nextType,
      size: nextSize,
    };

    this.entries.set(id, updated);
    if (nextAddress !== existing.address || nextType !== existing.type) {
      this.historyById.set(id, []);
      this.lastFormattedById.delete(id);
    }
    return { ...updated };
  }

  public listEntries(): LiveWatchEntry[] {
    return Array.from(this.entries.values(), (e) => ({ ...e }));
  }

  public clearEntries(): void {
    this.entries.clear();
    this.historyById.clear();
    this.lastFormattedById.clear();
  }

  public isPolling(): boolean {
    return this.polling;
  }

  private recordSample(
    entry: LiveWatchEntry,
    rawSlice: Uint8Array,
    timestampMs: number
  ): LiveWatchSample {
    const decoded = decodeWatchValue(rawSlice, entry.type, {
      bitOffset: entry.bitOffset,
      format: entry.format,
    });
    const prev = this.lastFormattedById.get(entry.id);
    const changed = prev !== undefined && prev !== decoded.formatted;
    this.lastFormattedById.set(entry.id, decoded.formatted);

    let hist = this.historyById.get(entry.id);
    if (!hist) {
      hist = [];
      this.historyById.set(entry.id, hist);
    }
    if (Number.isFinite(decoded.numeric)) {
      hist.push(decoded.numeric);
      if (hist.length > LIVE_WATCH_MAX_HISTORY) {
        hist.splice(0, hist.length - LIVE_WATCH_MAX_HISTORY);
      }
    }

    return {
      id: entry.id,
      expression: entry.expression,
      address: entry.address,
      type: entry.type,
      value: decoded.value,
      formatted: decoded.formatted,
      rawHex: decoded.rawHex,
      changed,
      prevFormatted: changed ? prev : undefined,
      timestampMs,
      history: hist.slice(),
    };
  }

  /**
   * 执行单次非停核批量采样：合并 64B 邻近区间减少 SWD 事务，绝不 halt CPU
   */
  public async sampleOnce(
    transport: SwdTraceTransport,
    options?: SampleOnceOptions
  ): Promise<LiveWatchSample[]> {
    const ordered = Array.from(this.entries.values()).filter(e => !options?.entryIds || options.entryIds.has(e.id));
    if (ordered.length === 0) return [];

    const clusters = coalesceWatchReadClusters(
      ordered,
      options?.maxGapBytes ?? LIVE_WATCH_DEFAULT_GAP_BYTES,
      options?.maxClusterBytes ?? LIVE_WATCH_MAX_CLUSTER_BYTES
    );

    const sampleById = new Map<string, LiveWatchSample>();
    const timestampMs = options?.nowMs ?? Date.now();

    for (const cluster of clusters) {
      const buf = await transport.readMemory(cluster.start, cluster.length);
      if (buf.byteLength < cluster.length) {
        throw new Error(
          `SWD 块读返回字节不足 @ ${formatHexAddress(cluster.start)}: 期望 ${cluster.length}B，实际 ${buf.byteLength}B`
        );
      }
      for (const entry of cluster.entries) {
        const rel = (entry.address - cluster.start) >>> 0;
        const slice = buf.subarray(rel, rel + entry.size);
        sampleById.set(entry.id, this.recordSample(entry, slice, timestampMs));
      }
    }

    return ordered.map((e) => sampleById.get(e.id)!);
  }

  /**
   * 在不 halt CPU 的前提下将新值写回 MCU 合法 SRAM，采用 4 字节对齐 RMW 并执行回读校验
   */
  public async writeEntryValue(
    transport: SwdTraceTransport,
    id: string,
    newValue: number | boolean,
    board?: SupportedBoardId | string,
    customSramRegions?: readonly SramRegion[]
  ): Promise<LiveWatchSample> {
    const entry = this.entries.get(id);
    if (!entry) {
      throw new Error(`未找到 Live Watch 条目: ${id}`);
    }
    if (typeof transport.writeMem32 !== 'function') {
      throw new Error(`当前 SWD 探针 (${transport.probeName}) 为只读传输，不支持写回变量`);
    }

    const regions = resolveBoardSramRegions(board, customSramRegions);
    const alignedStart = (entry.address & ~3) >>> 0;
    const alignedEnd = ((entry.address + entry.size + 3) & ~3) >>> 0;
    const alignedLen = alignedEnd - alignedStart;

    if (
      !isAddressInSram(entry.address, entry.size, regions) ||
      !isAddressInSram(alignedStart, alignedLen, regions)
    ) {
      throw new Error(
        `SRAM 安全边界越界拦截：拒绝向 ${formatHexAddress(entry.address)} (len=${entry.size}B) 写入（仅允许合法 SRAM 区间，严禁修改 Flash 或外设/SWD 寄存器）`
      );
    }

    const encoded = encodeWatchValue(newValue, entry.type);
    const relOffset = (entry.address - alignedStart) >>> 0;
    const isBitPatch = entry.bitOffset !== undefined && entry.type === 'bool';
    const needsRmw =
      isBitPatch || relOffset !== 0 || relOffset + entry.size !== alignedLen || entry.size < 4;

    const writeBuf = new Uint8Array(alignedLen);
    if (needsRmw) {
      const current = await transport.readMemory(alignedStart, alignedLen);
      if (current.byteLength < alignedLen) {
        throw new Error(`RMW 读取失败 @ ${formatHexAddress(alignedStart)}`);
      }
      writeBuf.set(current.subarray(0, alignedLen), 0);
    }

    const expectedBytes = new Uint8Array(entry.size);
    if (isBitPatch) {
      const bitMask = 1 << (entry.bitOffset! & 7);
      const nextByte =
        encoded[0] !== 0 ? (writeBuf[relOffset] | bitMask) & 0xff : writeBuf[relOffset] & ~bitMask;
      writeBuf[relOffset] = nextByte;
      expectedBytes[0] = nextByte;
    } else {
      writeBuf.set(encoded, relOffset);
      expectedBytes.set(encoded);
    }

    const writeView = new DataView(writeBuf.buffer, writeBuf.byteOffset, writeBuf.byteLength);
    for (let off = 0; off < alignedLen; off += 4) {
      const word = writeView.getUint32(off, true);
      await transport.writeMem32((alignedStart + off) >>> 0, word);
    }

    // 回读验证确保写入真正生效
    const verifyBuf = await transport.readMemory(alignedStart, alignedLen);
    if (verifyBuf.byteLength < alignedLen) {
      throw new Error(`写入回读验证失败 @ ${formatHexAddress(entry.address)}：读取长度不足`);
    }
    const readBackSlice = verifyBuf.subarray(relOffset, relOffset + entry.size);
    for (let i = 0; i < entry.size; i++) {
      if (readBackSlice[i] !== expectedBytes[i]) {
        throw new Error(
          `写入回读校验不匹配 @ ${formatHexAddress(entry.address + i)}: 期望 0x${expectedBytes[i]
            .toString(16)
            .padStart(2, '0')}，读回 0x${readBackSlice[i].toString(16).padStart(2, '0')}`
        );
      }
    }

    return this.recordSample(entry, readBackSlice, Date.now());
  }

  /**
   * 启动非重入节流轮询（1..200 Hz / Max）；发生探针异常时自动停表防止挂死
   */
  public startPolling(
    transport: SwdTraceTransport,
    hz: number | 'max',
    onSamples: (samples: LiveWatchSample[]) => void,
    onError?: (error: Error) => void
  ): void {
    this.stopPolling();

    const safeHz = hz !== 'max' && Number.isFinite(hz)
      ? Math.min(LIVE_WATCH_MAX_HZ, Math.max(LIVE_WATCH_MIN_HZ, hz))
      : 5;
    const intervalMs = hz === 'max' ? 0 : 1000 / safeHz;

    this.polling = true;
    const generation = ++this.pollGeneration;

    const scheduleNext = (delayMs: number) => {
      if (!this.polling || generation !== this.pollGeneration) return;
      this.pollTimer = setTimeout(() => {
        void tick();
      }, Math.max(1, delayMs));
    };

    const tick = async () => {
      if (!this.polling || generation !== this.pollGeneration) return;
      if (this.pollInFlight) {
        scheduleNext(intervalMs);
        return;
      }

      this.pollInFlight = true;
      const startedAt = Date.now();
      try {
        const samples = await this.sampleOnce(transport);
        if (!this.polling || generation !== this.pollGeneration) return;
        onSamples(samples);
      } catch (err) {
        if (generation !== this.pollGeneration) return;
        const error = err instanceof Error ? err : new Error(String(err));
        this.stopPolling();
        onError?.(error);
        return;
      } finally {
        this.pollInFlight = false;
      }

      const elapsed = Date.now() - startedAt;
      scheduleNext(Math.max(1, intervalMs - elapsed));
    };

    // 立即触发首轮采样
    void tick();
  }

  public stopPolling(): void {
    this.polling = false;
    this.pollGeneration++;
    if (this.pollTimer !== null) {
      clearTimeout(this.pollTimer);
      this.pollTimer = null;
    }
  }
}
