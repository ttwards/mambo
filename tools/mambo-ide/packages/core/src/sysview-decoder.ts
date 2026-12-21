// SPDX-License-Identifier: Apache-2.0

/**
 * 纯 TypeScript 零依赖 SEGGER SystemView 协议解码器（支持 RTT 实时流与 `.SVDat` 离线文件）。
 *
 * 严格遵循 SEGGER SystemView 公开二进制协议（对照 Zephyr `modules/debug/segger/SEGGER/SEGGER_SYSVIEW.h`
 * 与 `SEGGER_SYSVIEW.c`）：
 * - 事件 ID `0`（NOP/SYNC）为单字节 `0x00`，无负载与时间戳
 * - 事件 ID `1..23` 为固定结构系统事件：`[EventId(1B)] [Payload...] [DeltaTs(LEB128)]`
 * - 事件 ID `>= 24`（含 `24..31` 与 `>= 32` 扩展/RTOS API 事件）带显式负载长度：
 *   `[EventId(LEB128)] [PayloadLen(LEB128)] [Payload(PayloadLen B)] [DeltaTs(LEB128)]`
 *
 * 特性：
 * - 完整流式分片缓冲，支持任意字节边界（含逐字节）调用 `feed(chunk)`，绝不丢同步或抛异常
 * - 延迟 tick->ns 换算，自动采纳流中 `INIT` 包或 `.SVDat` 头下发的精确时钟频率与 `TimeShift`
 * - `finalize()` 幂等无副作用，可在 RTT 采集过程中随时增量快照导出 `.pftrace`
 * - 将任务切换、ISR 嵌套、定时器回调、User/Mark 标记、Print 日志、任务栈水位完整映射至 Perfetto 模型
 */

import {
  encodePerfettoTrace,
  type PerfettoCounterSample,
  type PerfettoCounterSpec,
  type PerfettoProcessSpec,
  type PerfettoSchedSwitchEvent,
  type PerfettoSchedWakingEvent,
  type PerfettoSliceEvent,
  type PerfettoThreadSpec,
  type PerfettoTraceModel,
  type PerfettoTrackSpec,
} from './perfetto-encoder.ts';

// ==================== 公共接口定义 ====================

export interface SystemViewHeaderMeta {
  targetName?: string;
  osName?: string;
  cpuFreqHz: number;
  timestampFreqHz: number;
  timeShift?: number;
  rawHeaderLines: string[];
}

export interface SystemViewTaskMeta {
  id: number;
  name: string;
  priority: number;
  stackBase?: number;
  stackSize?: number;
}

export interface SystemViewDecodedTrace {
  header: SystemViewHeaderMeta;
  tasks: SystemViewTaskMeta[];
  isrNames: Record<number, string>;
  eventCount: number;
  droppedEvents: number;
  durationNs: number;
  model: PerfettoTraceModel;
}

/**
 * 官方 SEGGER SystemView 核心事件 ID（对照 `SEGGER_SYSVIEW.h` V2/V3 及 Zephyr 官方集成）。
 */
export const SYSVIEW_EVTID = {
  NOP: 0,
  OVERFLOW: 1,
  ISR_ENTER: 2,
  ISR_EXIT: 3,
  TASK_START_EXEC: 4,
  TASK_STOP_EXEC: 5,
  TASK_START_READY: 6,
  TASK_STOP_READY: 7,
  TASK_CREATE: 8,
  TASK_INFO: 9,
  TRACE_START: 10,
  TRACE_STOP: 11,
  SYSTIME_CYCLES: 12,
  SYSTIME_US: 13,
  SYSDESC: 14,
  USER_START: 15,
  USER_STOP: 16,
  IDLE: 17,
  ISR_TO_SCHEDULER: 18,
  TIMER_ENTER: 19,
  TIMER_EXIT: 20,
  STACK_INFO: 21,
  MODULEDESC: 22,
  DATA_SAMPLE: 23,
  INIT: 24,
  NAME_RESOURCE: 25,
  PRINT_FORMATTED: 26,
  NUMMODULES: 27,
  END_CALL: 28,
  TASK_TERMINATE: 29,
  END_CALL_U32: 30,
  EX: 31,
} as const;

const SYSVIEW_EVTID_EX_MARK = 0;
const SYSVIEW_EVTID_EX_NAME_MARKER = 1;

const DEFAULT_FREQ_HZ = 168_000_000;
const MAX_VARINT_BYTES = 10;

// Perfetto 轨道 UUID 命名空间（与 Plotter 的 0x504C4F54... 隔离）
const UUID_PROCESS_ROOT = 0x5359_5356_0000_0001n; // "SYSV"
const UUID_IRQ_TRACK = 0x5359_5356_0000_0010n;
const UUID_TIMER_TRACK = 0x5359_5356_0000_0011n;
const UUID_MARKER_TRACK = 0x5359_5356_0000_0012n;
const UUID_LOG_TRACK = 0x5359_5356_0000_0013n;
const UUID_TASK_TRACK_BASE = 0x5359_5356_0001_0000n;
const UUID_STACK_COUNTER_BASE = 0x5359_5356_0002_0000n;
const UUID_DATA_COUNTER_BASE = 0x5359_5356_0003_0000n;

const textDecoder = new TextDecoder('utf-8', { fatal: false });

// ARM Cortex-M 标准系统异常号默认名（用户 isrNameMap 或 SYSDESC 中的 I#n 优先覆盖）
const CORTEX_M_SYSTEM_EXCEPTIONS: Record<number, string> = {
  2: 'NMI',
  3: 'HardFault',
  4: 'MemManage',
  5: 'BusFault',
  6: 'UsageFault',
  11: 'SVCall',
  12: 'DebugMonitor',
  14: 'PendSV',
  15: 'SysTick',
};

// ==================== 内部事件记录与二进制解码基元 ====================

type DecodedRecord =
  | { kind: 'overflow'; tsTicks: bigint; dropped: number }
  | { kind: 'isr_enter'; tsTicks: bigint; irqId: number }
  | { kind: 'isr_exit'; tsTicks: bigint; toScheduler: boolean }
  | { kind: 'task_start_exec'; tsTicks: bigint; rawTaskId: number }
  | { kind: 'task_stop_exec'; tsTicks: bigint }
  | { kind: 'task_start_ready'; tsTicks: bigint; rawTaskId: number }
  | { kind: 'task_stop_ready'; tsTicks: bigint; rawTaskId: number; cause: number }
  | { kind: 'task_create'; tsTicks: bigint; rawTaskId: number }
  | { kind: 'task_terminate'; tsTicks: bigint; rawTaskId: number }
  | { kind: 'idle'; tsTicks: bigint }
  | { kind: 'timer_enter'; tsTicks: bigint; timerId: number }
  | { kind: 'timer_exit'; tsTicks: bigint }
  | { kind: 'user_start'; tsTicks: bigint; markerId: number }
  | { kind: 'user_stop'; tsTicks: bigint; markerId: number }
  | { kind: 'mark_instant'; tsTicks: bigint; markerId: number }
  | { kind: 'print'; tsTicks: bigint; message: string; flags: number }
  | {
      kind: 'stack_info';
      tsTicks: bigint;
      rawTaskId: number;
      stackBase: number;
      stackSize: number;
      stackUnused: number;
    }
  | { kind: 'data_sample'; tsTicks: bigint; dataId: number; value: number };

interface InternalTaskInfo {
  rawId: number;
  name?: string;
  priority: number;
  stackBase?: number;
  stackSize?: number;
}

type ReadStatus<T> =
  | { status: 'ok'; value: T; nextOffset: number }
  | { status: 'incomplete' }
  | { status: 'corrupt' };

function readLeb128U32(bytes: Uint8Array, offset: number, end: number): ReadStatus<number> {
  let result = 0;
  let shift = 0;
  let pos = offset;
  let count = 0;

  while (pos < end) {
    const b = bytes[pos++];
    count++;
    if (count > MAX_VARINT_BYTES) {
      return { status: 'corrupt' };
    }
    // 兼容超过 32 位的高位 varint，使用浮点安全范围累加
    result += (b & 0x7f) * 2 ** shift;
    if ((b & 0x80) === 0) {
      return { status: 'ok', value: result, nextOffset: pos };
    }
    shift += 7;
  }
  return { status: 'incomplete' };
}

function readSysViewString(bytes: Uint8Array, offset: number, end: number): ReadStatus<string> {
  if (offset >= end) return { status: 'incomplete' };
  const len = bytes[offset];
  const strStart = offset + 1;
  const strEnd = strStart + len;
  if (strEnd > end) return { status: 'incomplete' };
  const text = textDecoder.decode(bytes.subarray(strStart, strEnd));
  return { status: 'ok', value: text, nextOffset: strEnd };
}

function formatSysViewPrintPayload(payload: Uint8Array): { message: string; flags: number } {
  const end = payload.length;
  const strRes = readSysViewString(payload, 0, end);
  if (strRes.status !== 'ok') {
    return { message: textDecoder.decode(payload), flags: 0 };
  }
  let pos = strRes.nextOffset;
  let flags = 0;
  if (pos < end) {
    const flagsRes = readLeb128U32(payload, pos, end);
    if (flagsRes.status === 'ok') {
      flags = flagsRes.value;
      pos = flagsRes.nextOffset;
    }
  }

  let message = strRes.value;
  if (pos < end) {
    const numArgsRes = readLeb128U32(payload, pos, end);
    if (numArgsRes.status === 'ok' && numArgsRes.value > 0) {
      const numArgs = Math.min(numArgsRes.value, 16);
      pos = numArgsRes.nextOffset;
      const args: Array<number | string> = [];
      // 根据格式说明符顺序解析参数
      const specifiers = Array.from(message.matchAll(/%(?:[-+ #0]*\d*(?:\.\d+)?[hlL]*)([%diuoxXpPs])/g))
        .map((m) => m[1])
        .filter((spec) => spec !== '%');

      for (let i = 0; i < numArgs && pos < end; i++) {
        const spec = specifiers[i];
        if (spec === 's') {
          const sRes = readSysViewString(payload, pos, end);
          if (sRes.status !== 'ok') break;
          args.push(sRes.value);
          pos = sRes.nextOffset;
        } else {
          const nRes = readLeb128U32(payload, pos, end);
          if (nRes.status !== 'ok') break;
          args.push(nRes.value);
          pos = nRes.nextOffset;
        }
      }

      if (args.length > 0) {
        let argIdx = 0;
        message = message.replace(
          /%(?:[-+ #0]*\d*(?:\.\d+)?[hlL]*)([%diuoxXpPs])/g,
          (full, spec: string) => {
            if (spec === '%') return '%';
            if (argIdx >= args.length) return full;
            const val = args[argIdx++];
            if (typeof val === 'string') return val;
            switch (spec) {
              case 'x':
                return (val >>> 0).toString(16);
              case 'X':
                return (val >>> 0).toString(16).toUpperCase();
              case 'p':
              case 'P':
                return `0x${(val >>> 0).toString(16)}`;
              case 'o':
                return (val >>> 0).toString(8);
              case 'd':
              case 'i':
                return String(val | 0);
              default:
                return String(val >>> 0);
            }
          },
        );
      }
    }
  }

  return { message, flags };
}

function parseFrequencyHz(raw: string): number | null {
  const cleaned = raw.trim().replace(/[,_]/g, '');
  const m = /^(\d+(?:\.\d+)?)\s*(ghz|mhz|khz|hz)?$/i.exec(cleaned);
  if (!m) return null;
  const num = Number(m[1]);
  if (!Number.isFinite(num) || num <= 0) return null;
  const unit = (m[2] ?? 'hz').toLowerCase();
  if (unit === 'ghz') return Math.round(num * 1_000_000_000);
  if (unit === 'mhz') return Math.round(num * 1_000_000);
  if (unit === 'khz') return Math.round(num * 1_000);
  return Math.round(num);
}

// ==================== 流式 SystemView 解码器 ====================

export class SystemViewStreamDecoder {
  private readonly optsIsrNameMap: Record<number, string>;
  private cpuFreqHz: number;
  private timestampFreqHz: number;
  private hasExplicitCpuFreq: boolean;
  private hasExplicitTsFreq: boolean;
  private timeShift = 0;
  private targetName?: string;
  private osName?: string;
  private appName?: string;
  private readonly rawHeaderLines: string[] = [];

  private ramBase = 0;
  private idShift = 0;

  private pendingBuf: Uint8Array = new Uint8Array(0);
  private accumTicks = 0n;
  private eventCount = 0;
  private droppedEvents = 0;

  private readonly tasksByRawId = new Map<number, InternalTaskInfo>();
  private readonly isrNames: Record<number, string> = {};
  private readonly markerNames = new Map<number, string>();
  private readonly resourceNames = new Map<number, string>();
  private readonly records: DecodedRecord[] = [];

  constructor(opts?: {
    cpuFreqHz?: number;
    timestampFreqHz?: number;
    isrNameMap?: Record<number, string>;
  }) {
    this.hasExplicitCpuFreq = opts?.cpuFreqHz !== undefined && opts.cpuFreqHz > 0;
    this.hasExplicitTsFreq = opts?.timestampFreqHz !== undefined && opts.timestampFreqHz > 0;
    this.cpuFreqHz = this.hasExplicitCpuFreq ? opts!.cpuFreqHz! : DEFAULT_FREQ_HZ;
    this.timestampFreqHz = this.hasExplicitTsFreq
      ? opts!.timestampFreqHz!
      : this.cpuFreqHz;
    this.optsIsrNameMap = opts?.isrNameMap ? { ...opts.isrNameMap } : {};
    for (const [k, v] of Object.entries(this.optsIsrNameMap)) {
      const id = Number(k);
      if (Number.isInteger(id)) {
        this.isrNames[id] = v;
      }
    }
  }

  /**
   * 内部辅助：由 `decodeSvdatFile` 注入 `.SVDat` 注释头解析出的元数据。
   */
  applyHeaderMeta(meta: Partial<SystemViewHeaderMeta>): void {
    if (meta.rawHeaderLines) {
      this.rawHeaderLines.push(...meta.rawHeaderLines);
    }
    if (meta.targetName && !this.targetName) {
      this.targetName = meta.targetName;
    }
    if (meta.osName && !this.osName) {
      this.osName = meta.osName;
    }
    if (meta.cpuFreqHz && meta.cpuFreqHz > 0) {
      this.cpuFreqHz = meta.cpuFreqHz;
      this.hasExplicitCpuFreq = true;
      if (!this.hasExplicitTsFreq) {
        this.timestampFreqHz = meta.cpuFreqHz;
      }
    }
    if (meta.timestampFreqHz && meta.timestampFreqHz > 0) {
      this.timestampFreqHz = meta.timestampFreqHz;
      this.hasExplicitTsFreq = true;
    }
    if (meta.timeShift !== undefined && meta.timeShift >= 0 && meta.timeShift <= 31) {
      this.timeShift = Math.trunc(meta.timeShift);
    }
  }

  private ensureTask(rawId: number): InternalTaskInfo {
    let info = this.tasksByRawId.get(rawId);
    if (!info) {
      info = { rawId, priority: 0 };
      this.tasksByRawId.set(rawId, info);
    }
    return info;
  }

  private parseSysDesc(desc: string): void {
    // 格式示例："N=App,O=Zephyr,D=Cortex-M4" 或 "I#15=SysTick,I#53=TIM2"
    const parts = desc.split(',');
    for (const rawPart of parts) {
      const part = rawPart.trim();
      if (part.length === 0) continue;
      const eqIdx = part.indexOf('=');
      if (eqIdx <= 0) continue;
      const key = part.slice(0, eqIdx).trim();
      const val = part.slice(eqIdx + 1).trim();
      if (val.length === 0) continue;

      if (key === 'N') {
        this.appName = val;
      } else if (key === 'O') {
        this.osName = val;
      } else if (key === 'D') {
        this.targetName = val;
      } else if (key === 'C' && !this.targetName) {
        this.targetName = val;
      } else if (key.startsWith('I#')) {
        const irqId = Number(key.slice(2));
        if (Number.isInteger(irqId) && irqId >= 0) {
          // 构造函数显式传入的 isrNameMap 保持最高优先级
          if (!(irqId in this.optsIsrNameMap)) {
            this.isrNames[irqId] = val;
          }
        }
      } else if (key.startsWith('M#')) {
        const markerId = Number(key.slice(2));
        if (Number.isInteger(markerId) && markerId >= 0) {
          this.markerNames.set(markerId, val);
        }
      }
    }
  }

  private advanceTimestamp(deltaRaw: number): bigint {
    const shifted = BigInt(Math.trunc(deltaRaw)) << BigInt(this.timeShift);
    this.accumTicks += shifted;
    return this.accumTicks;
  }

  /**
   * 喂入一段 RTT 实时字节流或 `.SVDat` 二进制块。
   * 任意跨块边界的残缺事件将被安全缓冲直至后续 chunk 补全。
   */
  feed(chunk: Uint8Array): void {
    if (chunk.length === 0) return;

    let buf: Uint8Array;
    if (this.pendingBuf.length === 0) {
      buf = chunk;
    } else {
      buf = new Uint8Array(this.pendingBuf.length + chunk.length);
      buf.set(this.pendingBuf, 0);
      buf.set(chunk, this.pendingBuf.length);
    }

    let cursor = 0;
    const end = buf.length;

    while (cursor < end) {
      const frameStart = cursor;
      const firstByte = buf[cursor];

      // 0x00 = SYSVIEW_EVTID_NOP / 同步填充字节（无 payload，无 deltaTs）
      if (firstByte === SYSVIEW_EVTID.NOP) {
        cursor += 1;
        continue;
      }

      // 读取事件 ID（< 128 单字节，>= 128 为 2+ 字节 LEB128）
      const idRes = readLeb128U32(buf, cursor, end);
      if (idRes.status === 'incomplete') {
        cursor = frameStart;
        break;
      }
      if (idRes.status === 'corrupt') {
        cursor = frameStart + 1;
        continue;
      }

      const eventId = idRes.value;
      cursor = idRes.nextOffset;

      if (eventId >= 24) {
        // 标准 >= 24 事件帧：[EventId] [PayloadLen] [Payload(PayloadLen B)] [DeltaTs]
        const lenRes = readLeb128U32(buf, cursor, end);
        if (lenRes.status === 'incomplete') {
          cursor = frameStart;
          break;
        }
        if (lenRes.status === 'corrupt') {
          cursor = frameStart + 1;
          continue;
        }

        const payloadLen = lenRes.value;
        const payloadStart = lenRes.nextOffset;
        const payloadEnd = payloadStart + payloadLen;
        if (payloadEnd > end) {
          cursor = frameStart;
          break;
        }

        const deltaRes = readLeb128U32(buf, payloadEnd, end);
        if (deltaRes.status === 'incomplete') {
          cursor = frameStart;
          break;
        }
        if (deltaRes.status === 'corrupt') {
          cursor = frameStart + 1;
          continue;
        }

        cursor = deltaRes.nextOffset;
        const tsTicks = this.advanceTimestamp(deltaRes.value);
        this.eventCount += 1;
        this.handleLengthPrefixedEvent(
          eventId,
          buf.subarray(payloadStart, payloadEnd),
          tsTicks,
        );
        continue;
      }

      // 1..23 固定结构事件帧：[EventId] [Payload...] [DeltaTs]
      const fixedStatus = this.parseFixedEvent(eventId, buf, cursor, end);
      if (fixedStatus.status === 'incomplete') {
        cursor = frameStart;
        break;
      }
      if (fixedStatus.status === 'corrupt') {
        cursor = frameStart + 1;
        continue;
      }
      cursor = fixedStatus.nextOffset;
    }

    this.pendingBuf = cursor < end ? buf.slice(cursor) : new Uint8Array(0);
  }

  private handleLengthPrefixedEvent(
    eventId: number,
    payload: Uint8Array,
    tsTicks: bigint,
  ): void {
    const end = payload.length;
    switch (eventId) {
      case SYSVIEW_EVTID.INIT: {
        let pos = 0;
        const sysFreqRes = readLeb128U32(payload, pos, end);
        if (sysFreqRes.status !== 'ok') return;
        pos = sysFreqRes.nextOffset;
        const cpuFreqRes = readLeb128U32(payload, pos, end);
        if (cpuFreqRes.status !== 'ok') return;
        pos = cpuFreqRes.nextOffset;
        const ramBaseRes = readLeb128U32(payload, pos, end);
        if (ramBaseRes.status !== 'ok') return;
        pos = ramBaseRes.nextOffset;
        const idShiftRes = readLeb128U32(payload, pos, end);
        if (idShiftRes.status !== 'ok') return;

        if (sysFreqRes.value > 0) {
          this.timestampFreqHz = sysFreqRes.value;
          this.hasExplicitTsFreq = true;
        }
        if (cpuFreqRes.value > 0) {
          this.cpuFreqHz = cpuFreqRes.value;
          this.hasExplicitCpuFreq = true;
        }
        this.ramBase = ramBaseRes.value;
        this.idShift = idShiftRes.value;
        return;
      }

      case SYSVIEW_EVTID.NAME_RESOURCE: {
        const resId = readLeb128U32(payload, 0, end);
        if (resId.status !== 'ok') return;
        const nameRes = readSysViewString(payload, resId.nextOffset, end);
        if (nameRes.status !== 'ok') return;
        this.resourceNames.set(resId.value, nameRes.value);
        return;
      }

      case SYSVIEW_EVTID.PRINT_FORMATTED: {
        const { message, flags } = formatSysViewPrintPayload(payload);
        this.records.push({ kind: 'print', tsTicks, message, flags });
        return;
      }

      case SYSVIEW_EVTID.TASK_TERMINATE: {
        const taskIdRes = readLeb128U32(payload, 0, end);
        if (taskIdRes.status !== 'ok') return;
        this.ensureTask(taskIdRes.value);
        this.records.push({
          kind: 'task_terminate',
          tsTicks,
          rawTaskId: taskIdRes.value,
        });
        return;
      }

      case SYSVIEW_EVTID.EX: {
        const exIdRes = readLeb128U32(payload, 0, end);
        if (exIdRes.status !== 'ok') return;
        const pos = exIdRes.nextOffset;
        if (exIdRes.value === SYSVIEW_EVTID_EX_MARK) {
          const markerRes = readLeb128U32(payload, pos, end);
          if (markerRes.status === 'ok') {
            this.records.push({
              kind: 'mark_instant',
              tsTicks,
              markerId: markerRes.value,
            });
          }
        } else if (exIdRes.value === SYSVIEW_EVTID_EX_NAME_MARKER) {
          const markerRes = readLeb128U32(payload, pos, end);
          if (markerRes.status === 'ok') {
            const nameRes = readSysViewString(payload, markerRes.nextOffset, end);
            if (nameRes.status === 'ok') {
              this.markerNames.set(markerRes.value, nameRes.value);
            }
          }
        }
        return;
      }

      case SYSVIEW_EVTID.NUMMODULES:
      case SYSVIEW_EVTID.END_CALL:
      case SYSVIEW_EVTID.END_CALL_U32:
      default:
        // 其余 >= 24 扩展/RTOS API 事件已完成精确跳帧与时间累加
        return;
    }
  }

  private parseFixedEvent(
    eventId: number,
    buf: Uint8Array,
    offset: number,
    end: number,
  ): ReadStatus<void> {
    let pos = offset;

    switch (eventId) {
      case SYSVIEW_EVTID.OVERFLOW: {
        const dropRes = readLeb128U32(buf, pos, end);
        if (dropRes.status !== 'ok') return dropRes;
        pos = dropRes.nextOffset;
        const deltaRes = readLeb128U32(buf, pos, end);
        if (deltaRes.status !== 'ok') return deltaRes;
        const tsTicks = this.advanceTimestamp(deltaRes.value);
        this.eventCount += 1;
        this.droppedEvents += dropRes.value;
        this.records.push({ kind: 'overflow', tsTicks, dropped: dropRes.value });
        return { status: 'ok', value: undefined, nextOffset: deltaRes.nextOffset };
      }

      case SYSVIEW_EVTID.ISR_ENTER: {
        const irqRes = readLeb128U32(buf, pos, end);
        if (irqRes.status !== 'ok') return irqRes;
        pos = irqRes.nextOffset;
        const deltaRes = readLeb128U32(buf, pos, end);
        if (deltaRes.status !== 'ok') return deltaRes;
        const tsTicks = this.advanceTimestamp(deltaRes.value);
        this.eventCount += 1;
        this.records.push({ kind: 'isr_enter', tsTicks, irqId: irqRes.value });
        return { status: 'ok', value: undefined, nextOffset: deltaRes.nextOffset };
      }

      case SYSVIEW_EVTID.ISR_EXIT:
      case SYSVIEW_EVTID.ISR_TO_SCHEDULER: {
        const deltaRes = readLeb128U32(buf, pos, end);
        if (deltaRes.status !== 'ok') return deltaRes;
        const tsTicks = this.advanceTimestamp(deltaRes.value);
        this.eventCount += 1;
        this.records.push({
          kind: 'isr_exit',
          tsTicks,
          toScheduler: eventId === SYSVIEW_EVTID.ISR_TO_SCHEDULER,
        });
        return { status: 'ok', value: undefined, nextOffset: deltaRes.nextOffset };
      }

      case SYSVIEW_EVTID.TASK_START_EXEC: {
        const taskRes = readLeb128U32(buf, pos, end);
        if (taskRes.status !== 'ok') return taskRes;
        pos = taskRes.nextOffset;
        const deltaRes = readLeb128U32(buf, pos, end);
        if (deltaRes.status !== 'ok') return deltaRes;
        const tsTicks = this.advanceTimestamp(deltaRes.value);
        this.eventCount += 1;
        this.ensureTask(taskRes.value);
        this.records.push({
          kind: 'task_start_exec',
          tsTicks,
          rawTaskId: taskRes.value,
        });
        return { status: 'ok', value: undefined, nextOffset: deltaRes.nextOffset };
      }

      case SYSVIEW_EVTID.TASK_STOP_EXEC: {
        const deltaRes = readLeb128U32(buf, pos, end);
        if (deltaRes.status !== 'ok') return deltaRes;
        const tsTicks = this.advanceTimestamp(deltaRes.value);
        this.eventCount += 1;
        this.records.push({ kind: 'task_stop_exec', tsTicks });
        return { status: 'ok', value: undefined, nextOffset: deltaRes.nextOffset };
      }

      case SYSVIEW_EVTID.TASK_START_READY: {
        const taskRes = readLeb128U32(buf, pos, end);
        if (taskRes.status !== 'ok') return taskRes;
        pos = taskRes.nextOffset;
        const deltaRes = readLeb128U32(buf, pos, end);
        if (deltaRes.status !== 'ok') return deltaRes;
        const tsTicks = this.advanceTimestamp(deltaRes.value);
        this.eventCount += 1;
        this.ensureTask(taskRes.value);
        this.records.push({
          kind: 'task_start_ready',
          tsTicks,
          rawTaskId: taskRes.value,
        });
        return { status: 'ok', value: undefined, nextOffset: deltaRes.nextOffset };
      }

      case SYSVIEW_EVTID.TASK_STOP_READY: {
        const taskRes = readLeb128U32(buf, pos, end);
        if (taskRes.status !== 'ok') return taskRes;
        pos = taskRes.nextOffset;
        const causeRes = readLeb128U32(buf, pos, end);
        if (causeRes.status !== 'ok') return causeRes;
        pos = causeRes.nextOffset;
        const deltaRes = readLeb128U32(buf, pos, end);
        if (deltaRes.status !== 'ok') return deltaRes;
        const tsTicks = this.advanceTimestamp(deltaRes.value);
        this.eventCount += 1;
        this.ensureTask(taskRes.value);
        this.records.push({
          kind: 'task_stop_ready',
          tsTicks,
          rawTaskId: taskRes.value,
          cause: causeRes.value,
        });
        return { status: 'ok', value: undefined, nextOffset: deltaRes.nextOffset };
      }

      case SYSVIEW_EVTID.TASK_CREATE: {
        const taskRes = readLeb128U32(buf, pos, end);
        if (taskRes.status !== 'ok') return taskRes;
        pos = taskRes.nextOffset;
        const deltaRes = readLeb128U32(buf, pos, end);
        if (deltaRes.status !== 'ok') return deltaRes;
        const tsTicks = this.advanceTimestamp(deltaRes.value);
        this.eventCount += 1;
        this.ensureTask(taskRes.value);
        this.records.push({
          kind: 'task_create',
          tsTicks,
          rawTaskId: taskRes.value,
        });
        return { status: 'ok', value: undefined, nextOffset: deltaRes.nextOffset };
      }

      case SYSVIEW_EVTID.TASK_INFO: {
        const taskRes = readLeb128U32(buf, pos, end);
        if (taskRes.status !== 'ok') return taskRes;
        pos = taskRes.nextOffset;
        const prioRes = readLeb128U32(buf, pos, end);
        if (prioRes.status !== 'ok') return prioRes;
        pos = prioRes.nextOffset;
        const nameRes = readSysViewString(buf, pos, end);
        if (nameRes.status !== 'ok') return nameRes;
        pos = nameRes.nextOffset;
        const deltaRes = readLeb128U32(buf, pos, end);
        if (deltaRes.status !== 'ok') return deltaRes;
        this.advanceTimestamp(deltaRes.value);
        this.eventCount += 1;

        const info = this.ensureTask(taskRes.value);
        info.priority = prioRes.value;
        if (nameRes.value.length > 0) {
          info.name = nameRes.value;
        }
        return { status: 'ok', value: undefined, nextOffset: deltaRes.nextOffset };
      }

      case SYSVIEW_EVTID.TRACE_START:
      case SYSVIEW_EVTID.TRACE_STOP: {
        const deltaRes = readLeb128U32(buf, pos, end);
        if (deltaRes.status !== 'ok') return deltaRes;
        this.advanceTimestamp(deltaRes.value);
        this.eventCount += 1;
        return { status: 'ok', value: undefined, nextOffset: deltaRes.nextOffset };
      }

      case SYSVIEW_EVTID.SYSTIME_CYCLES: {
        const cycRes = readLeb128U32(buf, pos, end);
        if (cycRes.status !== 'ok') return cycRes;
        pos = cycRes.nextOffset;
        const deltaRes = readLeb128U32(buf, pos, end);
        if (deltaRes.status !== 'ok') return deltaRes;
        this.advanceTimestamp(deltaRes.value);
        this.eventCount += 1;
        return { status: 'ok', value: undefined, nextOffset: deltaRes.nextOffset };
      }

      case SYSVIEW_EVTID.SYSTIME_US: {
        const lowRes = readLeb128U32(buf, pos, end);
        if (lowRes.status !== 'ok') return lowRes;
        pos = lowRes.nextOffset;
        const highRes = readLeb128U32(buf, pos, end);
        if (highRes.status !== 'ok') return highRes;
        pos = highRes.nextOffset;
        const deltaRes = readLeb128U32(buf, pos, end);
        if (deltaRes.status !== 'ok') return deltaRes;
        this.advanceTimestamp(deltaRes.value);
        this.eventCount += 1;
        return { status: 'ok', value: undefined, nextOffset: deltaRes.nextOffset };
      }

      case SYSVIEW_EVTID.SYSDESC: {
        const descRes = readSysViewString(buf, pos, end);
        if (descRes.status !== 'ok') return descRes;
        pos = descRes.nextOffset;
        const deltaRes = readLeb128U32(buf, pos, end);
        if (deltaRes.status !== 'ok') return deltaRes;
        this.advanceTimestamp(deltaRes.value);
        this.eventCount += 1;
        this.parseSysDesc(descRes.value);
        return { status: 'ok', value: undefined, nextOffset: deltaRes.nextOffset };
      }

      case SYSVIEW_EVTID.USER_START: {
        const idRes = readLeb128U32(buf, pos, end);
        if (idRes.status !== 'ok') return idRes;
        pos = idRes.nextOffset;
        const deltaRes = readLeb128U32(buf, pos, end);
        if (deltaRes.status !== 'ok') return deltaRes;
        const tsTicks = this.advanceTimestamp(deltaRes.value);
        this.eventCount += 1;
        this.records.push({ kind: 'user_start', tsTicks, markerId: idRes.value });
        return { status: 'ok', value: undefined, nextOffset: deltaRes.nextOffset };
      }

      case SYSVIEW_EVTID.USER_STOP: {
        const idRes = readLeb128U32(buf, pos, end);
        if (idRes.status !== 'ok') return idRes;
        pos = idRes.nextOffset;
        const deltaRes = readLeb128U32(buf, pos, end);
        if (deltaRes.status !== 'ok') return deltaRes;
        const tsTicks = this.advanceTimestamp(deltaRes.value);
        this.eventCount += 1;
        this.records.push({ kind: 'user_stop', tsTicks, markerId: idRes.value });
        return { status: 'ok', value: undefined, nextOffset: deltaRes.nextOffset };
      }

      case SYSVIEW_EVTID.IDLE: {
        const deltaRes = readLeb128U32(buf, pos, end);
        if (deltaRes.status !== 'ok') return deltaRes;
        const tsTicks = this.advanceTimestamp(deltaRes.value);
        this.eventCount += 1;
        this.records.push({ kind: 'idle', tsTicks });
        return { status: 'ok', value: undefined, nextOffset: deltaRes.nextOffset };
      }

      case SYSVIEW_EVTID.TIMER_ENTER: {
        const timerRes = readLeb128U32(buf, pos, end);
        if (timerRes.status !== 'ok') return timerRes;
        pos = timerRes.nextOffset;
        const deltaRes = readLeb128U32(buf, pos, end);
        if (deltaRes.status !== 'ok') return deltaRes;
        const tsTicks = this.advanceTimestamp(deltaRes.value);
        this.eventCount += 1;
        this.records.push({
          kind: 'timer_enter',
          tsTicks,
          timerId: timerRes.value,
        });
        return { status: 'ok', value: undefined, nextOffset: deltaRes.nextOffset };
      }

      case SYSVIEW_EVTID.TIMER_EXIT: {
        const deltaRes = readLeb128U32(buf, pos, end);
        if (deltaRes.status !== 'ok') return deltaRes;
        const tsTicks = this.advanceTimestamp(deltaRes.value);
        this.eventCount += 1;
        this.records.push({ kind: 'timer_exit', tsTicks });
        return { status: 'ok', value: undefined, nextOffset: deltaRes.nextOffset };
      }

      case SYSVIEW_EVTID.STACK_INFO: {
        const taskRes = readLeb128U32(buf, pos, end);
        if (taskRes.status !== 'ok') return taskRes;
        pos = taskRes.nextOffset;
        const baseRes = readLeb128U32(buf, pos, end);
        if (baseRes.status !== 'ok') return baseRes;
        pos = baseRes.nextOffset;
        const sizeRes = readLeb128U32(buf, pos, end);
        if (sizeRes.status !== 'ok') return sizeRes;
        pos = sizeRes.nextOffset;
        const unusedRes = readLeb128U32(buf, pos, end);
        if (unusedRes.status !== 'ok') return unusedRes;
        pos = unusedRes.nextOffset;
        const deltaRes = readLeb128U32(buf, pos, end);
        if (deltaRes.status !== 'ok') return deltaRes;
        const tsTicks = this.advanceTimestamp(deltaRes.value);
        this.eventCount += 1;

        let stackBase = baseRes.value;
        let stackSize = sizeRes.value;
        // 兼容 Zephyr 上游 sysview_config.c (sys_trace_thread_info) 将 StackBase 与 StackSize
        // 赋值写反的历史 Bug（将 0x2000xxxx SRAM 地址塞入 StackSize 导致 550 MB 误显示）
        if (stackSize >= 0x1000_0000 && stackBase > 0 && stackBase <= 256 * 1024) {
          const tmp = stackBase;
          stackBase = stackSize;
          stackSize = tmp;
        }

        const info = this.ensureTask(taskRes.value);
        info.stackBase = stackBase;
        info.stackSize = stackSize;
        this.records.push({
          kind: 'stack_info',
          tsTicks,
          rawTaskId: taskRes.value,
          stackBase,
          stackSize,
          stackUnused: unusedRes.value,
        });
        return { status: 'ok', value: undefined, nextOffset: deltaRes.nextOffset };
      }

      case SYSVIEW_EVTID.MODULEDESC: {
        const modIdRes = readLeb128U32(buf, pos, end);
        if (modIdRes.status !== 'ok') return modIdRes;
        pos = modIdRes.nextOffset;
        const offsetRes = readLeb128U32(buf, pos, end);
        if (offsetRes.status !== 'ok') return offsetRes;
        pos = offsetRes.nextOffset;
        const descRes = readSysViewString(buf, pos, end);
        if (descRes.status !== 'ok') return descRes;
        pos = descRes.nextOffset;
        const deltaRes = readLeb128U32(buf, pos, end);
        if (deltaRes.status !== 'ok') return deltaRes;
        this.advanceTimestamp(deltaRes.value);
        this.eventCount += 1;
        return { status: 'ok', value: undefined, nextOffset: deltaRes.nextOffset };
      }

      case SYSVIEW_EVTID.DATA_SAMPLE: {
        const dataIdRes = readLeb128U32(buf, pos, end);
        if (dataIdRes.status !== 'ok') return dataIdRes;
        pos = dataIdRes.nextOffset;
        const valRes = readLeb128U32(buf, pos, end);
        if (valRes.status !== 'ok') return valRes;
        pos = valRes.nextOffset;
        const deltaRes = readLeb128U32(buf, pos, end);
        if (deltaRes.status !== 'ok') return deltaRes;
        const tsTicks = this.advanceTimestamp(deltaRes.value);
        this.eventCount += 1;
        this.records.push({
          kind: 'data_sample',
          tsTicks,
          dataId: dataIdRes.value,
          value: valRes.value,
        });
        return { status: 'ok', value: undefined, nextOffset: deltaRes.nextOffset };
      }

      default:
        return { status: 'corrupt' };
    }
  }

  getEventCount(): number {
    return this.eventCount;
  }

  /**
   * 返回已解码事件中出现过的所有中断号（Cortex-M 异常号）。
   */
  getObservedIrqIds(): number[] {
    const ids = new Set<number>();
    for (const rec of this.records) {
      if (rec.kind === 'isr_enter') {
        ids.add(rec.irqId);
      }
    }
    return Array.from(ids).sort((a, b) => a - b);
  }

  /**
   * 注入低优先级回退中断名称（例如从 Zephyr `_sw_isr_table` 反解出的真实驱动 ISR 函数名）。
   * 仅填充尚未被 `opts.isrNameMap` 或 `SYSDESC` 命名的中断号。
   */
  applyFallbackIsrNames(fallbackMap: Record<number, string>): void {
    for (const [k, name] of Object.entries(fallbackMap)) {
      const irqId = Number.parseInt(k, 10);
      if (!Number.isInteger(irqId) || !name) continue;
      if (this.optsIsrNameMap[irqId] || this.isrNames[irqId]) continue;
      this.isrNames[irqId] = name;
    }
  }

  private unshrinkId(rawId: number): number {
    if (this.ramBase === 0 && this.idShift === 0) return rawId;
    return rawId * 2 ** this.idShift + this.ramBase;
  }

  private ticksToNs(ticks: bigint): number {
    const freq = BigInt(Math.max(1, Math.round(this.timestampFreqHz)));
    return Number((ticks * 1_000_000_000n) / freq);
  }

  private resolveIsrName(irqId: number): string {
    return (
      this.optsIsrNameMap[irqId] ??
      this.isrNames[irqId] ??
      CORTEX_M_SYSTEM_EXCEPTIONS[irqId] ??
      `IRQ#${irqId}`
    );
  }

  /**
   * 将当前已解码的 SystemView 状态转换为完整的 `SystemViewDecodedTrace` 与 `PerfettoTraceModel`。
   * 本方法无副作用，可在实时采集过程中反复调用。
   */
  finalize(title?: string): SystemViewDecodedTrace {
    const resolvedTitle =
      title ??
      this.appName ??
      (this.osName && this.targetName
        ? `${this.osName} on ${this.targetName}`
        : this.osName ?? this.targetName ?? 'SystemView Trace');

    const header: SystemViewHeaderMeta = {
      cpuFreqHz: this.cpuFreqHz,
      timestampFreqHz: this.timestampFreqHz,
      rawHeaderLines: [...this.rawHeaderLines],
    };
    if (this.targetName !== undefined) header.targetName = this.targetName;
    if (this.osName !== undefined) header.osName = this.osName;
    if (this.timeShift > 0) header.timeShift = this.timeShift;

    // 整理任务元数据并分配稳定的 Perfetto TID 与 Track UUID
    const tasks: SystemViewTaskMeta[] = [];
    const taskTidByRawId = new Map<number, number>();
    const taskUuidByRawId = new Map<number, bigint>();
    const taskMetaByRawId = new Map<number, SystemViewTaskMeta>();
    const usedTids = new Set<number>([0]);

    let autoTid = 100;
    let taskIdx = 0n;
    for (const [rawId, info] of this.tasksByRawId.entries()) {
      const realId = this.unshrinkId(rawId);
      const name = info.name ?? `Task_${realId.toString(16)}`;
      const meta: SystemViewTaskMeta = {
        id: realId,
        name,
        priority: info.priority,
      };
      if (info.stackBase !== undefined) meta.stackBase = info.stackBase;
      if (info.stackSize !== undefined) meta.stackSize = info.stackSize;
      tasks.push(meta);
      taskMetaByRawId.set(rawId, meta);

      // 优先使用合法 int32 正整数任务 ID 作为 TID，避免与 0(idle) 冲突
      let tid: number;
      if (realId > 0 && realId <= 0x7fffffff && !usedTids.has(realId)) {
        tid = realId;
      } else {
        while (usedTids.has(autoTid)) autoTid++;
        tid = autoTid++;
      }
      usedTids.add(tid);
      taskTidByRawId.set(rawId, tid);
      taskUuidByRawId.set(rawId, UUID_TASK_TRACK_BASE + taskIdx);
      taskIdx += 1n;
    }

    const processPid = 1;
    const processName = this.osName ?? this.appName ?? this.targetName ?? 'SystemView';
    const processes: PerfettoProcessSpec[] = [{ pid: processPid, name: processName }];
    const threads: PerfettoThreadSpec[] = [];
    const tracks: PerfettoTrackSpec[] = [
      {
        uuid: UUID_PROCESS_ROOT,
        name: processName,
        pid: processPid,
      },
    ];

    for (const [rawId, meta] of taskMetaByRawId.entries()) {
      const tid = taskTidByRawId.get(rawId)!;
      const trackUuid = taskUuidByRawId.get(rawId)!;
      threads.push({
        pid: processPid,
        tid,
        name: meta.name,
        priority: meta.priority,
      });
      tracks.push({
        uuid: trackUuid,
        parentUuid: UUID_PROCESS_ROOT,
        name: meta.name,
        pid: processPid,
        tid,
      });
    }

    const counters: PerfettoCounterSpec[] = [];
    const stackCounterUuidByRawId = new Map<number, bigint>();
    const dataCounterUuidById = new Map<number, bigint>();
    const slices: PerfettoSliceEvent[] = [];
    const counterSamples: PerfettoCounterSample[] = [];
    const schedSwitches: PerfettoSchedSwitchEvent[] = [];
    const schedWakings: PerfettoSchedWakingEvent[] = [];

    let hasIrqTrack = false;
    let hasTimerTrack = false;
    let hasMarkerTrack = false;
    let hasLogTrack = false;

    const ensureIrqTrack = (): void => {
      if (hasIrqTrack) return;
      hasIrqTrack = true;
      tracks.push({ uuid: UUID_IRQ_TRACK, parentUuid: UUID_PROCESS_ROOT, name: 'IRQ' });
    };
    const ensureTimerTrack = (): void => {
      if (hasTimerTrack) return;
      hasTimerTrack = true;
      tracks.push({ uuid: UUID_TIMER_TRACK, parentUuid: UUID_PROCESS_ROOT, name: 'Timers' });
    };
    const ensureMarkerTrack = (): void => {
      if (hasMarkerTrack) return;
      hasMarkerTrack = true;
      tracks.push({ uuid: UUID_MARKER_TRACK, parentUuid: UUID_PROCESS_ROOT, name: 'Markers' });
    };
    const ensureLogTrack = (): void => {
      if (hasLogTrack) return;
      hasLogTrack = true;
      tracks.push({ uuid: UUID_LOG_TRACK, parentUuid: UUID_PROCESS_ROOT, name: 'Logs' });
    };

    const ensureStackCounter = (rawId: number): bigint => {
      const existing = stackCounterUuidByRawId.get(rawId);
      if (existing !== undefined) return existing;
      const uuid = UUID_STACK_COUNTER_BASE + BigInt(stackCounterUuidByRawId.size);
      const taskName = taskMetaByRawId.get(rawId)?.name ?? `Task_${rawId}`;
      stackCounterUuidByRawId.set(rawId, uuid);
      counters.push({
        trackUuid: uuid,
        parentTrackUuid: UUID_PROCESS_ROOT,
        name: `${taskName} Stack Used`,
        unit: 'bytes',
        isIncremental: false,
      });
      return uuid;
    };

    const ensureDataCounter = (dataId: number): bigint => {
      const existing = dataCounterUuidById.get(dataId);
      if (existing !== undefined) return existing;
      const uuid = UUID_DATA_COUNTER_BASE + BigInt(dataCounterUuidById.size);
      const name = this.resourceNames.get(dataId) ?? `Data#${dataId}`;
      dataCounterUuidById.set(dataId, uuid);
      counters.push({
        trackUuid: uuid,
        parentTrackUuid: UUID_PROCESS_ROOT,
        name,
        isIncremental: false,
      });
      return uuid;
    };

    // 状态机回放，生成 SchedSwitch / SchedWaking / Task Slice / 嵌套 ISR / Flow 唤醒因果链 / Marker / Log / Stack Counter
    interface PendingWakeup {
      flowId: bigint;
      wakerName: string;
      wakerKind: 'irq' | 'task' | 'timer';
      wakeupTsNs: number;
    }

    let currentTaskRawId: number | null = null;
    let currentTaskStartNs = 0;
    let currentTaskWakeup: PendingWakeup | null = null;
    let currentTaskFlowIds: bigint[] = [];
    let currentTaskWokenTasks: string[] = [];

    const isrStack: Array<{
      irqId: number;
      startNs: number;
      flowIds: bigint[];
      wokenTasks: string[];
    }> = [];
    const timerStack: Array<{
      timerId: number;
      startNs: number;
      flowIds: bigint[];
      wokenTasks: string[];
    }> = [];
    const markerStacks = new Map<number, number[]>();
    const pendingWakeups = new Map<number, PendingWakeup>();
    let nextFlowId = 1n;

    const emitCurrentTaskSlice = (endNs: number, unclosed = false): void => {
      if (currentTaskRawId === null) return;
      const meta = taskMetaByRawId.get(currentTaskRawId)!;
      const uuid = taskUuidByRawId.get(currentTaskRawId)!;
      const args: Record<string, string | number | boolean> = {
        priority: meta.priority,
      };
      if (unclosed) {
        args.unclosed = true;
      }
      if (currentTaskWakeup) {
        args.woken_by = currentTaskWakeup.wakerName;
        args.waker_kind = currentTaskWakeup.wakerKind;
        if (currentTaskStartNs >= currentTaskWakeup.wakeupTsNs) {
          args.wakeup_latency_us = Number(
            ((currentTaskStartNs - currentTaskWakeup.wakeupTsNs) / 1000).toFixed(3),
          );
        }
      }
      if (currentTaskWokenTasks.length > 0) {
        args.woken_tasks = currentTaskWokenTasks.join(', ');
      }
      const slice: PerfettoSliceEvent = {
        trackUuid: uuid,
        tsNs: currentTaskStartNs,
        durNs: Math.max(0, endNs - currentTaskStartNs),
        name: meta.name,
        category: 'task',
        phase: 'complete',
        args,
      };
      if (currentTaskFlowIds.length > 0) {
        slice.flowIds = currentTaskFlowIds;
      }
      if (currentTaskWakeup) {
        slice.terminatingFlowIds = [currentTaskWakeup.flowId];
      }
      slices.push(slice);
    };

    const startTaskExec = (rawTaskId: number, tsNs: number): void => {
      currentTaskRawId = rawTaskId;
      currentTaskStartNs = tsNs;
      currentTaskWakeup = pendingWakeups.get(rawTaskId) ?? null;
      pendingWakeups.delete(rawTaskId);
      currentTaskFlowIds = [];
      currentTaskWokenTasks = [];
    };

    let firstTsNs: number | null = null;
    let lastTsNs = 0;

    for (const rec of this.records) {
      const tsNs = this.ticksToNs(rec.tsTicks);
      if (firstTsNs === null) firstTsNs = tsNs;
      if (tsNs > lastTsNs) lastTsNs = tsNs;

      switch (rec.kind) {
        case 'task_start_exec': {
          const nextMeta = taskMetaByRawId.get(rec.rawTaskId)!;
          const nextTid = taskTidByRawId.get(rec.rawTaskId)!;

          if (currentTaskRawId !== null && currentTaskRawId !== rec.rawTaskId) {
            const prevMeta = taskMetaByRawId.get(currentTaskRawId)!;
            const prevTid = taskTidByRawId.get(currentTaskRawId)!;
            emitCurrentTaskSlice(tsNs);
            schedSwitches.push({
              tsNs,
              cpu: 0,
              prevPid: prevTid,
              prevComm: prevMeta.name,
              prevPrio: prevMeta.priority,
              prevState: 0, // TASK_RUNNING（被抢占）
              nextPid: nextTid,
              nextComm: nextMeta.name,
              nextPrio: nextMeta.priority,
            });
            startTaskExec(rec.rawTaskId, tsNs);
          } else if (currentTaskRawId === null) {
            schedSwitches.push({
              tsNs,
              cpu: 0,
              prevPid: 0,
              prevComm: 'idle',
              prevPrio: 120,
              prevState: 0,
              nextPid: nextTid,
              nextComm: nextMeta.name,
              nextPrio: nextMeta.priority,
            });
            startTaskExec(rec.rawTaskId, tsNs);
          }
          break;
        }

        case 'task_stop_exec':
        case 'idle': {
          if (currentTaskRawId !== null) {
            const prevMeta = taskMetaByRawId.get(currentTaskRawId)!;
            const prevTid = taskTidByRawId.get(currentTaskRawId)!;
            emitCurrentTaskSlice(tsNs);
            schedSwitches.push({
              tsNs,
              cpu: 0,
              prevPid: prevTid,
              prevComm: prevMeta.name,
              prevPrio: prevMeta.priority,
              prevState: 1, // TASK_INTERRUPTIBLE（主动让出/进入空闲）
              nextPid: 0,
              nextComm: 'idle',
              nextPrio: 120,
            });
            currentTaskRawId = null;
            currentTaskWakeup = null;
            currentTaskFlowIds = [];
            currentTaskWokenTasks = [];
          }
          break;
        }

        case 'isr_enter': {
          ensureIrqTrack();
          isrStack.push({ irqId: rec.irqId, startNs: tsNs, flowIds: [], wokenTasks: [] });
          break;
        }

        case 'isr_exit': {
          ensureIrqTrack();
          const top = isrStack.pop();
          if (top) {
            const irqName = this.resolveIsrName(top.irqId);
            const args: Record<string, string | number | boolean> = {
              irqId: top.irqId,
              toScheduler: rec.toScheduler,
            };
            if (top.wokenTasks.length > 0) {
              args.woken_tasks = top.wokenTasks.join(', ');
            }
            const irqSlice: PerfettoSliceEvent = {
              trackUuid: UUID_IRQ_TRACK,
              tsNs: top.startNs,
              durNs: Math.max(0, tsNs - top.startNs),
              name: irqName,
              category: 'irq',
              phase: 'complete',
              args,
            };
            if (top.flowIds.length > 0) {
              irqSlice.flowIds = top.flowIds;
            }
            slices.push(irqSlice);
          }
          break;
        }

        case 'timer_enter': {
          ensureTimerTrack();
          timerStack.push({ timerId: rec.timerId, startNs: tsNs, flowIds: [], wokenTasks: [] });
          break;
        }

        case 'timer_exit': {
          ensureTimerTrack();
          const top = timerStack.pop();
          if (top) {
            const timerName =
              this.resourceNames.get(top.timerId) ?? `Timer#${top.timerId}`;
            const args: Record<string, string | number | boolean> = {
              timerId: top.timerId,
            };
            if (top.wokenTasks.length > 0) {
              args.woken_tasks = top.wokenTasks.join(', ');
            }
            const timerSlice: PerfettoSliceEvent = {
              trackUuid: UUID_TIMER_TRACK,
              tsNs: top.startNs,
              durNs: Math.max(0, tsNs - top.startNs),
              name: timerName,
              category: 'timer',
              phase: 'complete',
              args,
            };
            if (top.flowIds.length > 0) {
              timerSlice.flowIds = top.flowIds;
            }
            slices.push(timerSlice);
          }
          break;
        }

        case 'user_start': {
          ensureMarkerTrack();
          let stack = markerStacks.get(rec.markerId);
          if (!stack) {
            stack = [];
            markerStacks.set(rec.markerId, stack);
          }
          stack.push(tsNs);
          break;
        }

        case 'user_stop': {
          ensureMarkerTrack();
          const stack = markerStacks.get(rec.markerId);
          const startNs = stack?.pop();
          const name = this.markerNames.get(rec.markerId) ?? `Marker#${rec.markerId}`;
          if (startNs !== undefined) {
            slices.push({
              trackUuid: UUID_MARKER_TRACK,
              tsNs: startNs,
              durNs: Math.max(0, tsNs - startNs),
              name,
              category: 'marker',
              phase: 'complete',
              args: { markerId: rec.markerId },
            });
          } else {
            slices.push({
              trackUuid: UUID_MARKER_TRACK,
              tsNs,
              name: `${name} (stop)`,
              category: 'marker',
              phase: 'instant',
              args: { markerId: rec.markerId },
            });
          }
          break;
        }

        case 'mark_instant': {
          ensureMarkerTrack();
          const name = this.markerNames.get(rec.markerId) ?? `Marker#${rec.markerId}`;
          slices.push({
            trackUuid: UUID_MARKER_TRACK,
            tsNs,
            name,
            category: 'marker',
            phase: 'instant',
            args: { markerId: rec.markerId },
          });
          break;
        }

        case 'print': {
          ensureLogTrack();
          slices.push({
            trackUuid: UUID_LOG_TRACK,
            tsNs,
            name: rec.message,
            category: 'log',
            phase: 'instant',
            args: { flags: rec.flags },
          });
          break;
        }

        case 'overflow': {
          ensureMarkerTrack();
          slices.push({
            trackUuid: UUID_MARKER_TRACK,
            tsNs,
            name: `OVERFLOW (${rec.dropped} dropped)`,
            category: 'overflow',
            phase: 'instant',
            args: { dropped: rec.dropped },
          });
          break;
        }

        case 'stack_info': {
          // 仅在固件上报了合法栈大小与有效剩余/使用量时生成 Stack Used Counter；
          // Zephyr 默认只报 StackBase/StackSize 而将第 4 字段留 0，避免把 0 误算成 100% 满栈告警
          if (
            rec.stackSize > 0 &&
            rec.stackSize <= 1024 * 1024 &&
            rec.stackUnused > 0 &&
            rec.stackUnused <= rec.stackSize
          ) {
            const counterUuid = ensureStackCounter(rec.rawTaskId);
            const usedBytes = Math.max(0, rec.stackSize - rec.stackUnused);
            counterSamples.push({
              trackUuid: counterUuid,
              tsNs,
              value: usedBytes,
            });
          }
          break;
        }

        case 'data_sample': {
          const counterUuid = ensureDataCounter(rec.dataId);
          counterSamples.push({
            trackUuid: counterUuid,
            tsNs,
            value: rec.value,
          });
          break;
        }

        case 'task_start_ready': {
          const targetMeta = taskMetaByRawId.get(rec.rawTaskId);
          const targetTid = taskTidByRawId.get(rec.rawTaskId);
          if (targetMeta && targetTid !== undefined) {
            schedWakings.push({
              tsNs,
              cpu: 0,
              wakerPid:
                currentTaskRawId !== null ? (taskTidByRawId.get(currentTaskRawId) ?? 0) : 0,
              comm: targetMeta.name,
              pid: targetTid,
              prio: targetMeta.priority,
              success: 1,
              targetCpu: 0,
            });

            if (isrStack.length > 0) {
              const topIsr = isrStack[isrStack.length - 1];
              const flowId = nextFlowId++;
              topIsr.flowIds.push(flowId);
              if (!topIsr.wokenTasks.includes(targetMeta.name)) {
                topIsr.wokenTasks.push(targetMeta.name);
              }
              pendingWakeups.set(rec.rawTaskId, {
                flowId,
                wakerName: this.resolveIsrName(topIsr.irqId),
                wakerKind: 'irq',
                wakeupTsNs: tsNs,
              });
            } else if (timerStack.length > 0) {
              const topTimer = timerStack[timerStack.length - 1];
              const timerName =
                this.resourceNames.get(topTimer.timerId) ?? `Timer#${topTimer.timerId}`;
              const flowId = nextFlowId++;
              topTimer.flowIds.push(flowId);
              if (!topTimer.wokenTasks.includes(targetMeta.name)) {
                topTimer.wokenTasks.push(targetMeta.name);
              }
              pendingWakeups.set(rec.rawTaskId, {
                flowId,
                wakerName: timerName,
                wakerKind: 'timer',
                wakeupTsNs: tsNs,
              });
            } else if (currentTaskRawId !== null && currentTaskRawId !== rec.rawTaskId) {
              const wakerMeta = taskMetaByRawId.get(currentTaskRawId);
              if (wakerMeta) {
                const flowId = nextFlowId++;
                currentTaskFlowIds.push(flowId);
                if (!currentTaskWokenTasks.includes(targetMeta.name)) {
                  currentTaskWokenTasks.push(targetMeta.name);
                }
                pendingWakeups.set(rec.rawTaskId, {
                  flowId,
                  wakerName: wakerMeta.name,
                  wakerKind: 'task',
                  wakeupTsNs: tsNs,
                });
              }
            }
          }
          break;
        }

        case 'task_stop_ready':
          pendingWakeups.delete(rec.rawTaskId);
          break;

        case 'task_create':
        case 'task_terminate':
          // 任务已注册到 taskMetaByRawId；此处无需额外冗余切片，保持时间轴清晰
          break;
      }
    }

    // 自动闭合末尾尚未结束的活动任务 / ISR / Timer 切片，避免丢失尾段执行区间
    if (currentTaskRawId !== null && lastTsNs >= currentTaskStartNs) {
      emitCurrentTaskSlice(lastTsNs, true);
    }

    while (isrStack.length > 0) {
      const top = isrStack.pop()!;
      const args: Record<string, string | number | boolean> = {
        irqId: top.irqId,
        unclosed: true,
      };
      if (top.wokenTasks.length > 0) {
        args.woken_tasks = top.wokenTasks.join(', ');
      }
      const irqSlice: PerfettoSliceEvent = {
        trackUuid: UUID_IRQ_TRACK,
        tsNs: top.startNs,
        durNs: Math.max(0, lastTsNs - top.startNs),
        name: this.resolveIsrName(top.irqId),
        category: 'irq',
        phase: 'complete',
        args,
      };
      if (top.flowIds.length > 0) {
        irqSlice.flowIds = top.flowIds;
      }
      slices.push(irqSlice);
    }

    while (timerStack.length > 0) {
      const top = timerStack.pop()!;
      const args: Record<string, string | number | boolean> = {
        timerId: top.timerId,
        unclosed: true,
      };
      if (top.wokenTasks.length > 0) {
        args.woken_tasks = top.wokenTasks.join(', ');
      }
      const timerSlice: PerfettoSliceEvent = {
        trackUuid: UUID_TIMER_TRACK,
        tsNs: top.startNs,
        durNs: Math.max(0, lastTsNs - top.startNs),
        name: this.resourceNames.get(top.timerId) ?? `Timer#${top.timerId}`,
        category: 'timer',
        phase: 'complete',
        args,
      };
      if (top.flowIds.length > 0) {
        timerSlice.flowIds = top.flowIds;
      }
      slices.push(timerSlice);
    }

    // 整理对外暴露的 isrNames（包含发现并解析过的中断名）
    const exportedIsrNames: Record<number, string> = { ...this.isrNames };
    for (const rec of this.records) {
      if (rec.kind === 'isr_enter' && !(rec.irqId in exportedIsrNames)) {
        const defaultName = CORTEX_M_SYSTEM_EXCEPTIONS[rec.irqId];
        if (defaultName) {
          exportedIsrNames[rec.irqId] = defaultName;
        }
      }
    }

    const durationNs = firstTsNs !== null ? Math.max(0, lastTsNs - firstTsNs) : 0;

    const model: PerfettoTraceModel = {
      title: resolvedTitle,
      processes,
      threads,
      tracks,
      counters,
      slices,
      counterSamples,
      schedSwitches,
      schedWakings,
    };

    return {
      header,
      tasks,
      isrNames: exportedIsrNames,
      eventCount: this.eventCount,
      droppedEvents: this.droppedEvents,
      durationNs,
      model,
    };
  }

  /**
   * 一步生成标准 Perfetto `.pftrace` 二进制流。
   */
  toPftrace(title?: string): Uint8Array {
    const decoded = this.finalize(title);
    return encodePerfettoTrace(decoded.model);
  }
}

// ==================== `.SVDat` 离线文件解析入口 ====================

function parseSvdatTextHeader(bytes: Uint8Array): {
  headerMeta: Partial<SystemViewHeaderMeta>;
  binaryOffset: number;
} {
  const rawHeaderLines: string[] = [];
  const headerMeta: Partial<SystemViewHeaderMeta> = { rawHeaderLines };

  let offset = 0;
  // 跳过可选 UTF-8 BOM
  if (
    bytes.length >= 3 &&
    bytes[0] === 0xef &&
    bytes[1] === 0xbb &&
    bytes[2] === 0xbf
  ) {
    offset = 3;
  }

  // `.SVDat` 文本注释头每行严格以 `;` (0x3B) 开头，避免误判二进制流中的 0x0A 字节
  while (offset < bytes.length && bytes[offset] === 0x3b) {
    let lineEnd = offset;
    while (lineEnd < bytes.length && bytes[lineEnd] !== 0x0a) {
      lineEnd++;
    }
    const contentEnd =
      lineEnd > offset && bytes[lineEnd - 1] === 0x0d ? lineEnd - 1 : lineEnd;
    const line = textDecoder.decode(bytes.subarray(offset, contentEnd));
    rawHeaderLines.push(line);

    const body = line.slice(1).trim();
    const colonIdx = body.indexOf(':');
    if (colonIdx > 0) {
      const key = body.slice(0, colonIdx).trim().toLowerCase().replace(/\s+/g, '');
      const val = body.slice(colonIdx + 1).trim();
      if (val.length > 0) {
        if (key === 'target' || key === 'device') {
          headerMeta.targetName = val;
        } else if (key === 'os') {
          headerMeta.osName = val;
        } else if (key === 'cpufreq' || key === 'cpufrequency') {
          const hz = parseFrequencyHz(val);
          if (hz !== null) headerMeta.cpuFreqHz = hz;
        } else if (
          key === 'timestampfreq' ||
          key === 'timestampfrequency' ||
          key === 'sysfreq'
        ) {
          const hz = parseFrequencyHz(val);
          if (hz !== null) headerMeta.timestampFreqHz = hz;
        } else if (key === 'timeshift') {
          const shift = Number(val);
          if (Number.isInteger(shift) && shift >= 0 && shift <= 31) {
            headerMeta.timeShift = shift;
          }
        }
      }
    }

    offset = lineEnd < bytes.length ? lineEnd + 1 : lineEnd;
  }

  return { headerMeta, binaryOffset: offset };
}

/**
 * 解析离线 SEGGER SystemView `.SVDat` 文件并直接导出标准 Perfetto `.pftrace`。
 */
export function decodeSvdatFile(
  bytes: Uint8Array,
  opts?: { title?: string; isrNameMap?: Record<number, string> },
): { decoded: SystemViewDecodedTrace; pftrace: Uint8Array } {
  const { headerMeta, binaryOffset } = parseSvdatTextHeader(bytes);
  const decoder = new SystemViewStreamDecoder({
    cpuFreqHz: headerMeta.cpuFreqHz,
    timestampFreqHz: headerMeta.timestampFreqHz,
    isrNameMap: opts?.isrNameMap,
  });
  decoder.applyHeaderMeta(headerMeta);
  if (binaryOffset < bytes.length) {
    decoder.feed(bytes.subarray(binaryOffset));
  }
  const decoded = decoder.finalize(opts?.title);
  const pftrace = encodePerfettoTrace(decoded.model);
  return { decoded, pftrace };
}
