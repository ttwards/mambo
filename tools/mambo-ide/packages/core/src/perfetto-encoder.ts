// SPDX-License-Identifier: Apache-2.0

/**
 * 零依赖 Google Perfetto `.pftrace`（Protobuf Wire Format）编码器与 ARES Plotter CSV 融合器。
 *
 * 严格遵循 Perfetto 官方 Proto 定义（`perfetto/protos/perfetto/trace/...`）：
 * - `Trace` / `TracePacket` / `TrackDescriptor` / `TrackEvent` / `DebugAnnotation`
 * - `ProcessDescriptor` / `ThreadDescriptor` / `CounterDescriptor`
 * - `FtraceEventBundle` / `FtraceEvent` / `SchedSwitchFtraceEvent`
 * - `ProcessTree` (`Process` / `Thread`)
 *
 * 特性：
 * - 纯 TypeScript、零第三方运行时依赖，兼容浏览器、Web Worker 与 Node 24
 * - 完整支持 64-bit UUID（BigInt）、IEEE-754 double counter 采样与负数 int32/int64 补码编码
 * - 自动将 `complete` Slice 拆分为 `TYPE_SLICE_BEGIN` + `TYPE_SLICE_END`，并按时间轴与栈闭合顺序稳定排序
 * - 支持将 ARES Plotter CSV 解析为 Counter 序列并按 Protobuf Wire 规范无损拼接到任意已有 `.pftrace`
 */

// ==================== 公共数据模型接口 ====================

export interface PerfettoProcessSpec {
  pid: number;
  name: string;
}

export interface PerfettoThreadSpec {
  pid: number;
  tid: number;
  name: string;
  priority?: number;
}

export interface PerfettoSliceEvent {
  trackUuid: bigint | number;
  tsNs: number;
  durNs?: number;
  name: string;
  category?: string;
  phase?: 'begin' | 'end' | 'complete' | 'instant';
  args?: Record<string, string | number | boolean>;
  /** Perfetto TrackEvent.flow_ids (field 47, fixed64): 从本切片发起的因果连线 ID */
  flowIds?: Array<bigint | number>;
  /** Perfetto TrackEvent.terminating_flow_ids (field 48, fixed64): 在本切片终止的因果连线 ID */
  terminatingFlowIds?: Array<bigint | number>;
}

export interface PerfettoCounterSpec {
  trackUuid: bigint | number;
  parentTrackUuid?: bigint | number;
  name: string;
  unit?: string;
  isIncremental?: boolean;
}

export interface PerfettoCounterSample {
  trackUuid: bigint | number;
  tsNs: number;
  value: number;
}

export interface PerfettoSchedSwitchEvent {
  tsNs: number;
  cpu?: number;
  prevPid: number;
  prevComm: string;
  prevPrio?: number;
  prevState?: number;
  nextPid: number;
  nextComm: string;
  nextPrio?: number;
}

export interface PerfettoSchedWakingEvent {
  tsNs: number;
  cpu?: number;
  /** 发起唤醒的上下文 PID/TID（ISR 中可为 0 或当前被抢占线程 TID） */
  wakerPid?: number;
  /** 被唤醒线程名 */
  comm: string;
  /** 被唤醒线程 TID/PID */
  pid: number;
  prio?: number;
  success?: number;
  targetCpu?: number;
}

export interface PerfettoTrackSpec {
  uuid: bigint | number;
  parentUuid?: bigint | number;
  name: string;
  pid?: number;
  tid?: number;
  counter?: { unit?: string; isIncremental?: boolean };
}

export interface PerfettoTraceModel {
  title?: string;
  baseTimeNs?: number;
  processes?: PerfettoProcessSpec[];
  threads?: PerfettoThreadSpec[];
  tracks?: PerfettoTrackSpec[];
  counters?: PerfettoCounterSpec[];
  slices?: PerfettoSliceEvent[];
  counterSamples?: PerfettoCounterSample[];
  schedSwitches?: PerfettoSchedSwitchEvent[];
  schedWakings?: PerfettoSchedWakingEvent[];
}

export interface PlotterCsvSeries {
  name: string;
  timestampsNs: number[];
  values: number[];
  unit?: string;
}

// ==================== Protobuf Wire Format 常量 ====================

const WIRE_VARINT = 0;
const WIRE_FIXED64 = 1;
const WIRE_LENGTH_DELIMITED = 2;
const WIRE_FIXED32 = 5;

// TrackEvent.Type 枚举常量（compat with erasableSyntaxOnly）
const TRACK_EVENT_TYPE_SLICE_BEGIN = 1;
const TRACK_EVENT_TYPE_SLICE_END = 2;
const TRACK_EVENT_TYPE_INSTANT = 3;
const TRACK_EVENT_TYPE_COUNTER = 4;

// TracePacket.SequenceFlags
const SEQ_INCREMENTAL_STATE_CLEARED = 1;

const textEncoder = new TextEncoder();

// ==================== 零依赖 Protobuf 二进制写入器 ====================

class ProtoWriter {
  private buf: Uint8Array;
  private pos = 0;
  private readonly f64Buf = new ArrayBuffer(8);
  private readonly f64View = new DataView(this.f64Buf);
  private readonly f64Bytes = new Uint8Array(this.f64Buf);

  constructor(initialCapacity = 128) {
    this.buf = new Uint8Array(initialCapacity);
  }

  private ensure(extra: number): void {
    const needed = this.pos + extra;
    if (needed <= this.buf.length) return;
    let nextCap = this.buf.length * 2;
    while (nextCap < needed) {
      nextCap *= 2;
    }
    const next = new Uint8Array(nextCap);
    next.set(this.buf.subarray(0, this.pos));
    this.buf = next;
  }

  private writeRawVarintU32(value: number): void {
    let v = value >>> 0;
    this.ensure(5);
    while (v >= 0x80) {
      this.buf[this.pos++] = (v & 0x7f) | 0x80;
      v >>>= 7;
    }
    this.buf[this.pos++] = v;
  }

  private writeRawVarintU64(value: bigint): void {
    let v = BigInt.asUintN(64, value);
    this.ensure(10);
    while (v >= 0x80n) {
      this.buf[this.pos++] = Number((v & 0x7fn) | 0x80n);
      v >>= 7n;
    }
    this.buf[this.pos++] = Number(v);
  }

  writeTag(fieldNumber: number, wireType: number): void {
    this.writeRawVarintU32((fieldNumber << 3) | wireType);
  }

  writeUint32(fieldNumber: number, value: number): void {
    this.writeTag(fieldNumber, WIRE_VARINT);
    this.writeRawVarintU32(Math.trunc(value));
  }

  writeInt32(fieldNumber: number, value: number): void {
    const truncated = Math.trunc(value);
    this.writeTag(fieldNumber, WIRE_VARINT);
    if (truncated >= 0 && truncated <= 0x7fffffff) {
      this.writeRawVarintU32(truncated);
    } else {
      // Protobuf 规范：负 int32 按 64-bit 补码编码为 10 字节 varint
      this.writeRawVarintU64(BigInt(truncated));
    }
  }

  writeUint64(fieldNumber: number, value: bigint | number): void {
    this.writeTag(fieldNumber, WIRE_VARINT);
    if (typeof value === 'number' && value >= 0 && value <= 0xffffffff && Number.isInteger(value)) {
      this.writeRawVarintU32(value);
      return;
    }
    const big = typeof value === 'bigint' ? value : BigInt(Math.trunc(value));
    this.writeRawVarintU64(big);
  }

  writeInt64(fieldNumber: number, value: bigint | number): void {
    this.writeTag(fieldNumber, WIRE_VARINT);
    if (typeof value === 'number' && value >= 0 && value <= 0xffffffff && Number.isInteger(value)) {
      this.writeRawVarintU32(value);
      return;
    }
    const big = typeof value === 'bigint' ? value : BigInt(Math.trunc(value));
    this.writeRawVarintU64(big);
  }

  writeBool(fieldNumber: number, value: boolean): void {
    this.writeTag(fieldNumber, WIRE_VARINT);
    this.ensure(1);
    this.buf[this.pos++] = value ? 1 : 0;
  }

  writeDouble(fieldNumber: number, value: number): void {
    this.writeTag(fieldNumber, WIRE_FIXED64);
    this.f64View.setFloat64(0, value, true);
    this.ensure(8);
    this.buf.set(this.f64Bytes, this.pos);
    this.pos += 8;
  }

  writeFixed64(fieldNumber: number, value: bigint | number): void {
    const big =
      typeof value === 'bigint'
        ? BigInt.asUintN(64, value)
        : BigInt.asUintN(64, BigInt(Math.trunc(value)));
    this.writeTag(fieldNumber, WIRE_FIXED64);
    this.f64View.setBigUint64(0, big, true);
    this.ensure(8);
    this.buf.set(this.f64Bytes, this.pos);
    this.pos += 8;
  }

  writeBytes(fieldNumber: number, bytes: Uint8Array): void {
    this.writeTag(fieldNumber, WIRE_LENGTH_DELIMITED);
    this.writeRawVarintU32(bytes.length);
    this.ensure(bytes.length);
    this.buf.set(bytes, this.pos);
    this.pos += bytes.length;
  }

  writeString(fieldNumber: number, value: string): void {
    const encoded = textEncoder.encode(value);
    this.writeBytes(fieldNumber, encoded);
  }

  finish(): Uint8Array {
    return this.buf.slice(0, this.pos);
  }
}

// ==================== Perfetto 子消息编码器 ====================

function toUuidBigInt(uuid: bigint | number): bigint {
  if (typeof uuid === 'bigint') {
    return BigInt.asUintN(64, uuid);
  }
  return BigInt.asUintN(64, BigInt(Math.trunc(uuid)));
}

function clampNs(value: number): number {
  if (!Number.isFinite(value) || value <= 0) return 0;
  return Math.round(value);
}

function encodeProcessTree(
  processes: PerfettoProcessSpec[],
  threads: PerfettoThreadSpec[],
): Uint8Array {
  const w = new ProtoWriter(128);
  for (const proc of processes) {
    const pw = new ProtoWriter(32);
    pw.writeInt32(1, proc.pid); // pid = 1
    pw.writeInt32(2, 0); // ppid = 2
    if (proc.name.length > 0) {
      pw.writeString(3, proc.name); // repeated string cmdline = 3
    }
    w.writeBytes(1, pw.finish()); // repeated Process processes = 1
  }
  for (const th of threads) {
    const tw = new ProtoWriter(32);
    tw.writeInt32(1, th.tid); // tid = 1
    tw.writeInt32(3, th.pid); // tgid = 3
    if (th.name.length > 0) {
      tw.writeString(5, th.name); // name = 5
    }
    w.writeBytes(2, tw.finish()); // repeated Thread threads = 2
  }
  return w.finish();
}

function encodeTrackDescriptor(spec: PerfettoTrackSpec): Uint8Array {
  const w = new ProtoWriter(64);
  w.writeUint64(1, toUuidBigInt(spec.uuid)); // uuid = 1
  if (spec.name.length > 0) {
    w.writeString(2, spec.name); // name = 2
  }
  if (spec.tid !== undefined) {
    const tw = new ProtoWriter(32);
    tw.writeInt32(1, spec.pid ?? 0); // ThreadDescriptor.pid = 1
    tw.writeInt32(2, spec.tid); // ThreadDescriptor.tid = 2
    if (spec.name.length > 0) {
      tw.writeString(5, spec.name); // ThreadDescriptor.thread_name = 5
    }
    w.writeBytes(4, tw.finish()); // TrackDescriptor.thread = 4
  } else if (spec.pid !== undefined) {
    const pw = new ProtoWriter(32);
    pw.writeInt32(1, spec.pid); // ProcessDescriptor.pid = 1
    if (spec.name.length > 0) {
      pw.writeString(6, spec.name); // ProcessDescriptor.process_name = 6
    }
    w.writeBytes(3, pw.finish()); // TrackDescriptor.process = 3
  }
  if (spec.parentUuid !== undefined) {
    w.writeUint64(5, toUuidBigInt(spec.parentUuid)); // parent_uuid = 5
  }
  if (spec.counter !== undefined) {
    const cw = new ProtoWriter(24);
    if (spec.counter.isIncremental !== undefined) {
      cw.writeBool(4, spec.counter.isIncremental); // CounterDescriptor.is_incremental = 4
    }
    if (spec.counter.unit !== undefined && spec.counter.unit.length > 0) {
      cw.writeString(6, spec.counter.unit); // CounterDescriptor.unit_name = 6
    }
    w.writeBytes(8, cw.finish()); // TrackDescriptor.counter = 8
  }
  return w.finish();
}

function encodeDebugAnnotation(name: string, value: string | number | boolean): Uint8Array {
  const w = new ProtoWriter(32);
  w.writeString(10, name); // DebugAnnotation.name = 10
  if (typeof value === 'boolean') {
    w.writeBool(2, value); // bool_value = 2
  } else if (typeof value === 'string') {
    w.writeString(6, value); // string_value = 6
  } else if (Number.isInteger(value) && Number.isSafeInteger(value)) {
    w.writeInt64(4, value); // int_value = 4
  } else {
    w.writeDouble(5, value); // double_value = 5
  }
  return w.finish();
}

function encodeTrackEventSlice(params: {
  type: number;
  trackUuid: bigint | number;
  name?: string;
  category?: string;
  args?: Record<string, string | number | boolean>;
  flowIds?: Array<bigint | number>;
  terminatingFlowIds?: Array<bigint | number>;
}): Uint8Array {
  const w = new ProtoWriter(64);
  if (params.args) {
    for (const [k, v] of Object.entries(params.args)) {
      if (v === undefined) continue;
      w.writeBytes(4, encodeDebugAnnotation(k, v)); // repeated DebugAnnotation debug_annotations = 4
    }
  }
  w.writeUint32(9, params.type); // Type type = 9
  w.writeUint64(11, toUuidBigInt(params.trackUuid)); // uint64 track_uuid = 11
  if (params.category !== undefined && params.category.length > 0) {
    w.writeString(22, params.category); // repeated string categories = 22
  }
  if (params.name !== undefined && params.name.length > 0) {
    w.writeString(23, params.name); // string name = 23
  }
  if (params.flowIds) {
    for (const fid of params.flowIds) {
      w.writeFixed64(47, toUuidBigInt(fid)); // repeated fixed64 flow_ids = 47
    }
  }
  if (params.terminatingFlowIds) {
    for (const fid of params.terminatingFlowIds) {
      w.writeFixed64(48, toUuidBigInt(fid)); // repeated fixed64 terminating_flow_ids = 48
    }
  }
  return w.finish();
}

function encodeTrackEventCounter(trackUuid: bigint | number, value: number): Uint8Array {
  const w = new ProtoWriter(32);
  w.writeUint32(9, TRACK_EVENT_TYPE_COUNTER); // Type type = 9
  w.writeUint64(11, toUuidBigInt(trackUuid)); // uint64 track_uuid = 11
  w.writeDouble(44, value); // double double_counter_value = 44（完整保留浮点精度）
  return w.finish();
}

function encodeSchedSwitchBundle(ev: PerfettoSchedSwitchEvent, tsNs: number): Uint8Array {
  const sw = new ProtoWriter(48);
  sw.writeString(1, ev.prevComm); // prev_comm = 1
  sw.writeInt32(2, ev.prevPid); // prev_pid = 2
  sw.writeInt32(3, ev.prevPrio ?? 120); // prev_prio = 3
  sw.writeInt64(4, ev.prevState ?? 0); // prev_state = 4
  sw.writeString(5, ev.nextComm); // next_comm = 5
  sw.writeInt32(6, ev.nextPid); // next_pid = 6
  sw.writeInt32(7, ev.nextPrio ?? 120); // next_prio = 7

  const fe = new ProtoWriter(64);
  fe.writeUint64(1, tsNs); // FtraceEvent.timestamp = 1
  fe.writeUint32(2, ev.prevPid < 0 ? 0 : ev.prevPid); // FtraceEvent.pid = 2
  fe.writeBytes(4, sw.finish()); // FtraceEvent.sched_switch = 4

  const bundle = new ProtoWriter(80);
  bundle.writeUint32(1, ev.cpu ?? 0); // FtraceEventBundle.cpu = 1
  bundle.writeBytes(2, fe.finish()); // repeated FtraceEvent event = 2
  return bundle.finish();
}

function encodeSchedWakingBundle(ev: PerfettoSchedWakingEvent, tsNs: number): Uint8Array {
  const wk = new ProtoWriter(40);
  wk.writeString(1, ev.comm); // SchedWakingFtraceEvent.comm = 1
  wk.writeInt32(2, ev.pid); // SchedWakingFtraceEvent.pid = 2
  wk.writeInt32(3, ev.prio ?? 120); // SchedWakingFtraceEvent.prio = 3
  wk.writeInt32(4, ev.success ?? 1); // SchedWakingFtraceEvent.success = 4
  wk.writeInt32(5, ev.targetCpu ?? ev.cpu ?? 0); // SchedWakingFtraceEvent.target_cpu = 5

  const wakerPid = ev.wakerPid ?? 0;
  const fe = new ProtoWriter(56);
  fe.writeUint64(1, tsNs); // FtraceEvent.timestamp = 1
  fe.writeUint32(2, wakerPid < 0 ? 0 : wakerPid); // FtraceEvent.pid = 2
  fe.writeBytes(20, wk.finish()); // FtraceEvent.sched_waking = 20

  const bundle = new ProtoWriter(72);
  bundle.writeUint32(1, ev.cpu ?? 0); // FtraceEventBundle.cpu = 1
  bundle.writeBytes(2, fe.finish()); // repeated FtraceEvent event = 2
  return bundle.finish();
}

// ==================== 核心 Trace 编码逻辑 ====================

interface TimedPacketEntry {
  tsNs: number;
  /**
   * 同时间戳排序优先级：
   * 1 = 非零时长 Slice 闭合 END（确保同时间相邻切片先闭合前一个再开启下一个）
   * 2 = 零时长 Complete Slice 的 BEGIN
   * 3 = 零时长 Complete Slice 的 END
   * 4 = 普通 BEGIN
   * 5 = INSTANT / COUNTER / FTRACE
   */
  sortOrder: number;
  seqIndex: number;
  kind: 'track_event' | 'ftrace';
  payload: Uint8Array;
}

function encodePerfettoTraceInternal(
  model: PerfettoTraceModel,
  sequenceId: number,
): Uint8Array {
  const traceWriter = new ProtoWriter(512);
  const baseTimeNs = model.baseTimeNs ?? 0;

  const writeTracePacket = (packetBytes: Uint8Array): void => {
    traceWriter.writeBytes(1, packetBytes); // Trace.packet = 1
  };

  let sequenceStateClearedWritten = false;
  const writeSequenceHeader = (pw: ProtoWriter): void => {
    pw.writeUint32(10, sequenceId); // trusted_packet_sequence_id = 10
    if (!sequenceStateClearedWritten) {
      pw.writeUint32(13, SEQ_INCREMENTAL_STATE_CLEARED); // sequence_flags = 13
      sequenceStateClearedWritten = true;
    }
  };

  // 1. 声明性 ProcessTree 包放最前
  const processes = model.processes ?? [];
  const threads = model.threads ?? [];
  if (processes.length > 0 || threads.length > 0) {
    const pw = new ProtoWriter(128);
    pw.writeBytes(2, encodeProcessTree(processes, threads)); // TracePacket.process_tree = 2
    writeTracePacket(pw.finish());
  }

  // 2. 声明性 TrackDescriptor 包（含 tracks 和 counters，按 uuid 去重）
  const emittedTrackUuids = new Set<bigint>();
  const allTrackSpecs: PerfettoTrackSpec[] = [];

  for (const track of model.tracks ?? []) {
    const key = toUuidBigInt(track.uuid);
    if (emittedTrackUuids.has(key)) continue;
    emittedTrackUuids.add(key);
    allTrackSpecs.push(track);
  }

  for (const counter of model.counters ?? []) {
    const key = toUuidBigInt(counter.trackUuid);
    if (emittedTrackUuids.has(key)) continue;
    emittedTrackUuids.add(key);
    allTrackSpecs.push({
      uuid: counter.trackUuid,
      parentUuid: counter.parentTrackUuid,
      name: counter.name,
      counter: {
        unit: counter.unit,
        isIncremental: counter.isIncremental,
      },
    });
  }

  for (const spec of allTrackSpecs) {
    const pw = new ProtoWriter(96);
    writeSequenceHeader(pw);
    pw.writeBytes(60, encodeTrackDescriptor(spec)); // TracePacket.track_descriptor = 60
    writeTracePacket(pw.finish());
  }

  // 3. 收集所有带时间戳的事件包，随后按 timestamp 升序排列
  const timedEntries: TimedPacketEntry[] = [];
  let seqIndex = 0;

  for (const slice of model.slices ?? []) {
    const startNs = clampNs(baseTimeNs + slice.tsNs);
    const phase =
      slice.phase ??
      (slice.durNs !== undefined && slice.durNs >= 0 ? 'complete' : 'instant');

    if (phase === 'complete') {
      const durNs = Math.max(0, Math.round(slice.durNs ?? 0));
      const endNs = clampNs(startNs + durNs);
      const isZeroDur = endNs === startNs;

      timedEntries.push({
        tsNs: startNs,
        sortOrder: isZeroDur ? 2 : 4,
        seqIndex: seqIndex++,
        kind: 'track_event',
        payload: encodeTrackEventSlice({
          type: TRACK_EVENT_TYPE_SLICE_BEGIN,
          trackUuid: slice.trackUuid,
          name: slice.name,
          category: slice.category,
          args: slice.args,
          flowIds: slice.flowIds,
          terminatingFlowIds: slice.terminatingFlowIds,
        }),
      });

      timedEntries.push({
        tsNs: endNs,
        sortOrder: isZeroDur ? 3 : 1,
        seqIndex: seqIndex++,
        kind: 'track_event',
        payload: encodeTrackEventSlice({
          type: TRACK_EVENT_TYPE_SLICE_END,
          trackUuid: slice.trackUuid,
        }),
      });
    } else if (phase === 'begin') {
      timedEntries.push({
        tsNs: startNs,
        sortOrder: 4,
        seqIndex: seqIndex++,
        kind: 'track_event',
        payload: encodeTrackEventSlice({
          type: TRACK_EVENT_TYPE_SLICE_BEGIN,
          trackUuid: slice.trackUuid,
          name: slice.name,
          category: slice.category,
          args: slice.args,
          flowIds: slice.flowIds,
          terminatingFlowIds: slice.terminatingFlowIds,
        }),
      });
    } else if (phase === 'end') {
      timedEntries.push({
        tsNs: startNs,
        sortOrder: 1,
        seqIndex: seqIndex++,
        kind: 'track_event',
        payload: encodeTrackEventSlice({
          type: TRACK_EVENT_TYPE_SLICE_END,
          trackUuid: slice.trackUuid,
          args: slice.args,
        }),
      });
    } else {
      timedEntries.push({
        tsNs: startNs,
        sortOrder: 5,
        seqIndex: seqIndex++,
        kind: 'track_event',
        payload: encodeTrackEventSlice({
          type: TRACK_EVENT_TYPE_INSTANT,
          trackUuid: slice.trackUuid,
          name: slice.name,
          category: slice.category,
          args: slice.args,
          flowIds: slice.flowIds,
          terminatingFlowIds: slice.terminatingFlowIds,
        }),
      });
    }
  }

  for (const sample of model.counterSamples ?? []) {
    if (!Number.isFinite(sample.value)) continue;
    const tsNs = clampNs(baseTimeNs + sample.tsNs);
    timedEntries.push({
      tsNs,
      sortOrder: 5,
      seqIndex: seqIndex++,
      kind: 'track_event',
      payload: encodeTrackEventCounter(sample.trackUuid, sample.value),
    });
  }

  for (const wk of model.schedWakings ?? []) {
    const tsNs = clampNs(baseTimeNs + wk.tsNs);
    timedEntries.push({
      tsNs,
      sortOrder: 4,
      seqIndex: seqIndex++,
      kind: 'ftrace',
      payload: encodeSchedWakingBundle(wk, tsNs),
    });
  }

  for (const sw of model.schedSwitches ?? []) {
    const tsNs = clampNs(baseTimeNs + sw.tsNs);
    timedEntries.push({
      tsNs,
      sortOrder: 5,
      seqIndex: seqIndex++,
      kind: 'ftrace',
      payload: encodeSchedSwitchBundle(sw, tsNs),
    });
  }

  // 稳定排序：timestamp 升序 -> 同时间戳闭合顺序 -> 原始插入顺序
  timedEntries.sort((a, b) => {
    if (a.tsNs !== b.tsNs) return a.tsNs - b.tsNs;
    if (a.sortOrder !== b.sortOrder) return a.sortOrder - b.sortOrder;
    return a.seqIndex - b.seqIndex;
  });

  for (const entry of timedEntries) {
    const pw = new ProtoWriter(entry.payload.length + 24);
    pw.writeUint64(8, entry.tsNs); // TracePacket.timestamp = 8
    if (entry.kind === 'track_event') {
      writeSequenceHeader(pw);
      pw.writeBytes(11, entry.payload); // TracePacket.track_event = 11
    } else {
      pw.writeBytes(1, entry.payload); // TracePacket.ftrace_events = 1
    }
    writeTracePacket(pw.finish());
  }

  return traceWriter.finish();
}

/**
 * 将高层次 PerfettoTraceModel 编码为标准 Google Perfetto `.pftrace` 二进制流。
 */
export function encodePerfettoTrace(model: PerfettoTraceModel): Uint8Array {
  return encodePerfettoTraceInternal(model, 1);
}

// ==================== Phase 2: ARES Plotter CSV 解析与无损融合 ====================

type TimeUnitResolved = 'ns' | 'us' | 'ms' | 's';

function splitCsvLine(line: string, delimiter: string): string[] {
  const cells: string[] = [];
  let current = '';
  let inQuotes = false;

  for (let i = 0; i < line.length; i++) {
    const ch = line[i];
    if (ch === '"') {
      if (inQuotes && line[i + 1] === '"') {
        current += '"';
        i++;
      } else {
        inQuotes = !inQuotes;
      }
    } else if (!inQuotes && ch === delimiter) {
      cells.push(current.trim());
      current = '';
    } else {
      current += ch;
    }
  }
  cells.push(current.trim());
  return cells;
}

function detectDelimiter(line: string): string {
  let commas = 0;
  let tabs = 0;
  let inQuotes = false;
  for (let i = 0; i < line.length; i++) {
    const ch = line[i];
    if (ch === '"') inQuotes = !inQuotes;
    else if (!inQuotes) {
      if (ch === ',') commas++;
      else if (ch === '\t') tabs++;
    }
  }
  if (tabs > commas) return '\t';
  if (commas > 0) return ',';
  return '\t';
}

function parseFiniteNumber(raw: string): number | null {
  if (raw.length === 0) return null;
  const n = Number(raw);
  return Number.isFinite(n) ? n : null;
}

function extractNameAndUnit(headerCell: string): { name: string; unit?: string } {
  const trimmed = headerCell.trim();
  const parenMatch = /^(.+?)\s*\(([^()]+)\)$/.exec(trimmed);
  if (parenMatch) {
    return { name: parenMatch[1].trim(), unit: parenMatch[2].trim() };
  }
  const bracketMatch = /^(.+?)\s*\[([^\[\]]+)\]$/.exec(trimmed);
  if (bracketMatch) {
    return { name: bracketMatch[1].trim(), unit: bracketMatch[2].trim() };
  }
  return { name: trimmed };
}

function inferUnitFromHeader(headerCell: string): TimeUnitResolved | null {
  const lower = headerCell.trim().toLowerCase();
  if (/(?:^|[_\s(\[])(ns|nanos|nanoseconds?)(?:[\s)\]]|$)/.test(lower)) return 'ns';
  if (/(?:^|[_\s(\[])(us|µs|μs|micros|microseconds?)(?:[\s)\]]|$)/.test(lower)) return 'us';
  if (/(?:^|[_\s(\[])(ms|millis|milliseconds?)(?:[\s)\]]|$)/.test(lower)) return 'ms';
  if (/(?:^|[_\s(\[])(s|sec|secs|seconds?)(?:[\s)\]]|$)/.test(lower)) return 's';
  return null;
}

function inferUnitFromTimestamps(rawTimestamps: number[]): TimeUnitResolved {
  if (rawTimestamps.length === 0) return 'ms';

  let maxAbs = 0;
  const deltas: number[] = [];
  for (let i = 0; i < rawTimestamps.length; i++) {
    const absVal = Math.abs(rawTimestamps[i]);
    if (absVal > maxAbs) maxAbs = absVal;
    if (i > 0) {
      const d = rawTimestamps[i] - rawTimestamps[i - 1];
      if (d > 0) deltas.push(d);
    }
  }

  if (maxAbs >= 1e14) return 'ns';

  let medianDelta = 0;
  if (deltas.length > 0) {
    deltas.sort((a, b) => a - b);
    medianDelta = deltas[Math.floor(deltas.length / 2)];
  }

  if (medianDelta >= 1e5) return 'ns';
  // 典型 JS Epoch 毫秒时间戳（~1.7e12）
  if (maxAbs >= 1e11 && maxAbs < 1e14) return 'ms';
  // 小数秒（例如 0.001, 0.005, 0.01）
  if (medianDelta > 0 && medianDelta < 0.1) return 's';
  // 微秒步长（例如 500, 1000, 2000）
  if (medianDelta >= 100 && medianDelta < 1e5) return 'us';
  return 'ms';
}

function timeUnitScaleNs(unit: TimeUnitResolved): number {
  switch (unit) {
    case 'ns':
      return 1;
    case 'us':
      return 1_000;
    case 'ms':
      return 1_000_000;
    case 's':
      return 1_000_000_000;
  }
}

/**
 * 将 ARES Plotter 导出的 CSV/TSV 波形文本解析为多通道时间序列（纳秒时间戳 + 浮点值）。
 *
 * - 支持逗号（`,`）与制表符（`\t`）自动识别
 * - 支持带表头（如 `timestamp,ch1,ch2,ACC_MAG` / `time_ms,roll,pitch,yaw`）与无表头纯数字 CSV
 * - 自动推断时间单位（表头后缀优先，其次按步长与量级启发式判断）
 * - 自动过滤时间戳或通道中的 `NaN` / 空单元格，不破坏同行其他有效通道
 */
export function parsePlotterCsvToCounters(
  csvText: string,
  options?: { timeUnit?: 'auto' | 'ms' | 'us' | 's' | 'ns'; baseOffsetNs?: number },
): PlotterCsvSeries[] {
  const cleaned = csvText.replace(/^\uFEFF/, '');
  const rawLines = cleaned.split(/\r\n|\n|\r/);
  const lines: string[] = [];
  for (const line of rawLines) {
    const trimmed = line.trim();
    if (trimmed.length === 0) continue;
    if (trimmed.startsWith('#') || trimmed.startsWith('//') || trimmed.startsWith(';')) continue;
    lines.push(trimmed);
  }
  if (lines.length === 0) return [];

  const delimiter = detectDelimiter(lines[0]);
  const firstCells = splitCsvLine(lines[0], delimiter);
  if (firstCells.length < 2) return [];

  // 若首行任一单元格非有限数字，则视为表头行
  const hasHeader = firstCells.some((cell) => parseFiniteNumber(cell) === null);
  const dataStartIdx = hasHeader ? 1 : 0;
  if (dataStartIdx >= lines.length) return [];

  // 定位时间列（默认第 0 列，若有表头则优先匹配常见时间列名）
  let timeColIdx = 0;
  if (hasHeader) {
    const timeColMatch = firstCells.findIndex((cell) =>
      /^(?:time|timestamp|ts|t)(?:[_\s(\[].*)?$/i.test(cell.trim()),
    );
    if (timeColMatch >= 0) {
      timeColIdx = timeColMatch;
    }
  }

  // 构建通道元数据
  interface ChannelAcc {
    colIdx: number;
    name: string;
    unit?: string;
    rawTs: number[];
    values: number[];
  }
  const channels: ChannelAcc[] = [];
  let autoChNum = 1;
  for (let col = 0; col < firstCells.length; col++) {
    if (col === timeColIdx) continue;
    if (hasHeader) {
      const parsed = extractNameAndUnit(firstCells[col]);
      channels.push({
        colIdx: col,
        name: parsed.name || `ch${autoChNum}`,
        unit: parsed.unit,
        rawTs: [],
        values: [],
      });
    } else {
      channels.push({
        colIdx: col,
        name: `ch${autoChNum}`,
        rawTs: [],
        values: [],
      });
    }
    autoChNum++;
  }

  const allRawTimestamps: number[] = [];
  for (let i = dataStartIdx; i < lines.length; i++) {
    const cells = splitCsvLine(lines[i], delimiter);
    if (timeColIdx >= cells.length) continue;
    const rawTs = parseFiniteNumber(cells[timeColIdx]);
    if (rawTs === null) continue;
    allRawTimestamps.push(rawTs);

    for (const ch of channels) {
      if (ch.colIdx >= cells.length) continue;
      const val = parseFiniteNumber(cells[ch.colIdx]);
      if (val === null) continue;
      ch.rawTs.push(rawTs);
      ch.values.push(val);
    }
  }

  if (allRawTimestamps.length === 0) return [];

  const requestedUnit = options?.timeUnit ?? 'auto';
  let resolvedUnit: TimeUnitResolved;
  if (requestedUnit !== 'auto') {
    resolvedUnit = requestedUnit;
  } else {
    const fromHeader = hasHeader ? inferUnitFromHeader(firstCells[timeColIdx]) : null;
    resolvedUnit = fromHeader ?? inferUnitFromTimestamps(allRawTimestamps);
  }

  const scale = timeUnitScaleNs(resolvedUnit);
  const baseOffsetNs = options?.baseOffsetNs ?? 0;

  return channels.map((ch) => {
    const timestampsNs = ch.rawTs.map((t) => Math.round(t * scale + baseOffsetNs));
    const result: PlotterCsvSeries = {
      name: ch.name,
      timestampsNs,
      values: ch.values,
    };
    if (ch.unit !== undefined) {
      result.unit = ch.unit;
    }
    return result;
  });
}

// ==================== 轻量 Protobuf Wire 扫描器（用于无损融合） ====================

interface ExistingTraceScanResult {
  minTimestampNs: number | null;
  maxSequenceId: number;
  usedTrackUuids: Set<bigint>;
}

function readVarintFromSlice(
  bytes: Uint8Array,
  offset: number,
  end: number,
): { value: bigint; nextOffset: number } | null {
  let result = 0n;
  let shift = 0n;
  let pos = offset;
  while (pos < end && shift < 70n) {
    const b = bytes[pos++];
    result |= BigInt(b & 0x7f) << shift;
    if ((b & 0x80) === 0) {
      return { value: result, nextOffset: pos };
    }
    shift += 7n;
  }
  return null;
}

function skipWireField(
  bytes: Uint8Array,
  wireType: number,
  offset: number,
  end: number,
): number | null {
  switch (wireType) {
    case WIRE_VARINT: {
      const v = readVarintFromSlice(bytes, offset, end);
      return v ? v.nextOffset : null;
    }
    case WIRE_FIXED64:
      return offset + 8 <= end ? offset + 8 : null;
    case WIRE_LENGTH_DELIMITED: {
      const len = readVarintFromSlice(bytes, offset, end);
      if (!len) return null;
      const next = len.nextOffset + Number(len.value);
      return next <= end ? next : null;
    }
    case WIRE_FIXED32:
      return offset + 4 <= end ? offset + 4 : null;
    default:
      return null;
  }
}

function scanSubMessageUint64Field(
  bytes: Uint8Array,
  start: number,
  end: number,
  targetFieldNo: number,
): bigint | null {
  let pos = start;
  while (pos < end) {
    const tagRes = readVarintFromSlice(bytes, pos, end);
    if (!tagRes) break;
    pos = tagRes.nextOffset;
    const fieldNo = Number(tagRes.value >> 3n);
    const wireType = Number(tagRes.value & 7n);
    if (fieldNo === targetFieldNo && wireType === WIRE_VARINT) {
      const valRes = readVarintFromSlice(bytes, pos, end);
      return valRes ? valRes.value : null;
    }
    const next = skipWireField(bytes, wireType, pos, end);
    if (next === null) break;
    pos = next;
  }
  return null;
}

function scanFtraceBundleMinTs(
  bytes: Uint8Array,
  start: number,
  end: number,
  onTs: (tsNs: number) => void,
): void {
  let pos = start;
  while (pos < end) {
    const tagRes = readVarintFromSlice(bytes, pos, end);
    if (!tagRes) break;
    pos = tagRes.nextOffset;
    const fieldNo = Number(tagRes.value >> 3n);
    const wireType = Number(tagRes.value & 7n);
    if (fieldNo === 2 && wireType === WIRE_LENGTH_DELIMITED) {
      const lenRes = readVarintFromSlice(bytes, pos, end);
      if (!lenRes) break;
      const evStart = lenRes.nextOffset;
      const evEnd = evStart + Number(lenRes.value);
      if (evEnd > end) break;
      const ts = scanSubMessageUint64Field(bytes, evStart, evEnd, 1);
      if (ts !== null) {
        onTs(Number(ts));
      }
      pos = evEnd;
    } else {
      const next = skipWireField(bytes, wireType, pos, end);
      if (next === null) break;
      pos = next;
    }
  }
}

function scanExistingPftrace(bytes: Uint8Array): ExistingTraceScanResult {
  let minTimestampNs: number | null = null;
  let maxSequenceId = 0;
  const usedTrackUuids = new Set<bigint>();

  const recordTs = (ts: number): void => {
    if (!Number.isFinite(ts) || ts < 0) return;
    if (minTimestampNs === null || ts < minTimestampNs) {
      minTimestampNs = ts;
    }
  };

  let pos = 0;
  const end = bytes.length;
  while (pos < end) {
    const tagRes = readVarintFromSlice(bytes, pos, end);
    if (!tagRes) break;
    pos = tagRes.nextOffset;
    const fieldNo = Number(tagRes.value >> 3n);
    const wireType = Number(tagRes.value & 7n);

    if (fieldNo === 1 && wireType === WIRE_LENGTH_DELIMITED) {
      const lenRes = readVarintFromSlice(bytes, pos, end);
      if (!lenRes) break;
      const pktStart = lenRes.nextOffset;
      const pktEnd = pktStart + Number(lenRes.value);
      if (pktEnd > end) break;

      let pPos = pktStart;
      while (pPos < pktEnd) {
        const pTag = readVarintFromSlice(bytes, pPos, pktEnd);
        if (!pTag) break;
        pPos = pTag.nextOffset;
        const pField = Number(pTag.value >> 3n);
        const pWire = Number(pTag.value & 7n);

        if (pField === 8 && pWire === WIRE_VARINT) {
          const tsRes = readVarintFromSlice(bytes, pPos, pktEnd);
          if (!tsRes) break;
          recordTs(Number(tsRes.value));
          pPos = tsRes.nextOffset;
        } else if (pField === 10 && pWire === WIRE_VARINT) {
          const seqRes = readVarintFromSlice(bytes, pPos, pktEnd);
          if (!seqRes) break;
          const seqId = Number(seqRes.value);
          if (seqId > maxSequenceId) maxSequenceId = seqId;
          pPos = seqRes.nextOffset;
        } else if (pField === 60 && pWire === WIRE_LENGTH_DELIMITED) {
          const tdLen = readVarintFromSlice(bytes, pPos, pktEnd);
          if (!tdLen) break;
          const tdEnd = tdLen.nextOffset + Number(tdLen.value);
          if (tdEnd > pktEnd) break;
          const uuid = scanSubMessageUint64Field(bytes, tdLen.nextOffset, tdEnd, 1);
          if (uuid !== null) usedTrackUuids.add(uuid);
          pPos = tdEnd;
        } else if (pField === 11 && pWire === WIRE_LENGTH_DELIMITED) {
          const teLen = readVarintFromSlice(bytes, pPos, pktEnd);
          if (!teLen) break;
          const teEnd = teLen.nextOffset + Number(teLen.value);
          if (teEnd > pktEnd) break;
          const uuid = scanSubMessageUint64Field(bytes, teLen.nextOffset, teEnd, 11);
          if (uuid !== null) usedTrackUuids.add(uuid);
          pPos = teEnd;
        } else if (pField === 1 && pWire === WIRE_LENGTH_DELIMITED) {
          const ftLen = readVarintFromSlice(bytes, pPos, pktEnd);
          if (!ftLen) break;
          const ftEnd = ftLen.nextOffset + Number(ftLen.value);
          if (ftEnd > pktEnd) break;
          scanFtraceBundleMinTs(bytes, ftLen.nextOffset, ftEnd, recordTs);
          pPos = ftEnd;
        } else {
          const next = skipWireField(bytes, pWire, pPos, pktEnd);
          if (next === null) break;
          pPos = next;
        }
      }
      pos = pktEnd;
    } else {
      const next = skipWireField(bytes, wireType, pos, end);
      if (next === null) break;
      pos = next;
    }
  }

  return { minTimestampNs, maxSequenceId, usedTrackUuids };
}

/**
 * 将解析后的 Plotter CSV 波形序列以 Counter Tracks 形式无损合并到已有 `.pftrace` 中。
 *
 * - 自动扫描原 trace 的最小时间戳、已用 `trusted_packet_sequence_id` 与 `track_uuid`
 * - 默认将 CSV 起始时间对齐到原 trace 的最小时间戳（或由 `options.alignStartNs` 显式指定）
 * - 利用 Protobuf `repeated TracePacket` 的 Wire 可拼接特性，原样保留 `existingPftrace` 全部字节
 */
export function mergePlotterCountersIntoTrace(
  existingPftrace: Uint8Array,
  series: PlotterCsvSeries[],
  options?: { groupName?: string; alignStartNs?: number },
): Uint8Array {
  const nonEmptySeries = series.filter(
    (s) => s.timestampsNs.length > 0 && s.values.length > 0,
  );
  if (nonEmptySeries.length === 0) {
    return existingPftrace.slice();
  }

  const scan = scanExistingPftrace(existingPftrace);
  const nextSequenceId = Math.max(1, scan.maxSequenceId + 1);

  // 计算 CSV 序列整体最小时间戳以便时间轴对齐
  let seriesMinTsNs = Number.POSITIVE_INFINITY;
  for (const s of nonEmptySeries) {
    const len = Math.min(s.timestampsNs.length, s.values.length);
    for (let i = 0; i < len; i++) {
      const t = s.timestampsNs[i];
      if (Number.isFinite(t) && t < seriesMinTsNs) {
        seriesMinTsNs = t;
      }
    }
  }
  if (!Number.isFinite(seriesMinTsNs)) {
    return existingPftrace.slice();
  }

  const targetStartNs = options?.alignStartNs ?? scan.minTimestampNs ?? 0;
  const deltaNs = targetStartNs - seriesMinTsNs;

  // 分配绝不与原 trace 冲突的 64-bit UUID
  let nextUuid = 0x504c_4f54_0000_0001n; // "PLOT" 命名空间前缀
  const allocUuid = (): bigint => {
    while (scan.usedTrackUuids.has(nextUuid)) {
      nextUuid += 1n;
    }
    const allocated = nextUuid;
    scan.usedTrackUuids.add(allocated);
    nextUuid += 1n;
    return allocated;
  };

  const tracks: PerfettoTrackSpec[] = [];
  const counters: PerfettoCounterSpec[] = [];
  const counterSamples: PerfettoCounterSample[] = [];

  let groupUuid: bigint | undefined;
  const groupName = options?.groupName?.trim();
  if (groupName && groupName.length > 0) {
    groupUuid = allocUuid();
    tracks.push({
      uuid: groupUuid,
      name: groupName,
    });
  }

  for (const s of nonEmptySeries) {
    const trackUuid = allocUuid();
    counters.push({
      trackUuid,
      parentTrackUuid: groupUuid,
      name: s.name,
      unit: s.unit,
      isIncremental: false,
    });

    const len = Math.min(s.timestampsNs.length, s.values.length);
    for (let i = 0; i < len; i++) {
      const val = s.values[i];
      const rawTs = s.timestampsNs[i];
      if (!Number.isFinite(val) || !Number.isFinite(rawTs)) continue;
      counterSamples.push({
        trackUuid,
        tsNs: clampNs(rawTs + deltaNs),
        value: val,
      });
    }
  }

  const appendedBytes = encodePerfettoTraceInternal(
    {
      tracks,
      counters,
      counterSamples,
    },
    nextSequenceId,
  );

  const merged = new Uint8Array(existingPftrace.length + appendedBytes.length);
  merged.set(existingPftrace, 0);
  merged.set(appendedBytes, existingPftrace.length);
  return merged;
}
