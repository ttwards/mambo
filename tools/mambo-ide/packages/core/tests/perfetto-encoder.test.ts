// SPDX-License-Identifier: Apache-2.0
import assert from 'node:assert/strict';
import test from 'node:test';

import {
  encodePerfettoTrace,
  mergePlotterCountersIntoTrace,
  parsePlotterCsvToCounters,
  type PerfettoTraceModel,
} from '../src/perfetto-encoder.ts';

// ==================== 微型独立 Protobuf Wire Reader（逐字段反解析校验） ====================

interface WireField {
  fieldNumber: number;
  wireType: number;
  varint?: bigint;
  fixed64?: Uint8Array;
  bytes?: Uint8Array;
  fixed32?: Uint8Array;
}

const textDecoder = new TextDecoder('utf-8');

function readProtobufFields(buf: Uint8Array): WireField[] {
  const fields: WireField[] = [];
  let pos = 0;

  const readVarint = (): bigint => {
    let value = 0n;
    let shift = 0n;
    while (pos < buf.length) {
      const b = buf[pos++];
      value |= BigInt(b & 0x7f) << shift;
      if ((b & 0x80) === 0) return value;
      shift += 7n;
      if (shift > 70n) throw new Error('Varint overflow (>10 bytes)');
    }
    throw new Error('Unexpected EOF while reading varint');
  };

  while (pos < buf.length) {
    const tag = readVarint();
    const fieldNumber = Number(tag >> 3n);
    const wireType = Number(tag & 7n);

    if (wireType === 0) {
      fields.push({ fieldNumber, wireType, varint: readVarint() });
    } else if (wireType === 1) {
      assert.ok(pos + 8 <= buf.length, 'Unexpected EOF in fixed64');
      fields.push({ fieldNumber, wireType, fixed64: buf.slice(pos, pos + 8) });
      pos += 8;
    } else if (wireType === 2) {
      const len = Number(readVarint());
      assert.ok(pos + len <= buf.length, `Unexpected EOF in length-delimited (${len})`);
      fields.push({ fieldNumber, wireType, bytes: buf.slice(pos, pos + len) });
      pos += len;
    } else if (wireType === 5) {
      assert.ok(pos + 4 <= buf.length, 'Unexpected EOF in fixed32');
      fields.push({ fieldNumber, wireType, fixed32: buf.slice(pos, pos + 4) });
      pos += 4;
    } else {
      throw new Error(`Unsupported wireType=${wireType} at field=${fieldNumber}`);
    }
  }

  return fields;
}

function getField(fields: WireField[], fieldNumber: number): WireField | undefined {
  return fields.find((f) => f.fieldNumber === fieldNumber);
}

function getFields(fields: WireField[], fieldNumber: number): WireField[] {
  return fields.filter((f) => f.fieldNumber === fieldNumber);
}

function decodeString(f: WireField | undefined): string {
  assert.ok(f && f.bytes !== undefined, 'Expected length-delimited string field');
  return textDecoder.decode(f.bytes);
}

function decodeDouble(f: WireField | undefined): number {
  assert.ok(f && f.fixed64 !== undefined && f.fixed64.length === 8, 'Expected fixed64 double field');
  const view = new DataView(f.fixed64.buffer, f.fixed64.byteOffset, 8);
  return view.getFloat64(0, true);
}

function decodeSignedInt64(v: bigint | undefined): bigint {
  assert.ok(v !== undefined, 'Expected varint field');
  return BigInt.asIntN(64, v);
}

function decodeTracePackets(pftrace: Uint8Array): WireField[][] {
  const topFields = readProtobufFields(pftrace);
  assert.ok(
    topFields.every((f) => f.fieldNumber === 1 && f.wireType === 2 && f.bytes !== undefined),
    'Trace 顶层所有字段应为 repeated TracePacket packet = 1',
  );
  return topFields.map((f) => readProtobufFields(f.bytes!));
}

// ==================== 1. Trace / ProcessTree / TrackDescriptor / TrackEvent 校验 ====================

test('encodePerfettoTrace: 逐字段反解析校验 ProcessTree、TrackDescriptor、Slice 与 DebugAnnotation', () => {
  const BIG_ROOT_UUID = 0x1234_5678_9abc_def0n;
  const BIG_THREAD_UUID = 0x1234_5678_9abc_def1n;
  const BIG_COUNTER_UUID = 0xfedc_ba98_7654_3210n;

  const model: PerfettoTraceModel = {
    title: 'Mambo Core Test',
    baseTimeNs: 1_000_000,
    processes: [{ pid: 42, name: 'ZephyrRTOS' }],
    threads: [{ pid: 42, tid: 101, name: 'imu_task', priority: 5 }],
    tracks: [
      { uuid: BIG_ROOT_UUID, name: 'ZephyrRTOS', pid: 42 },
      {
        uuid: BIG_THREAD_UUID,
        parentUuid: BIG_ROOT_UUID,
        name: 'imu_task',
        pid: 42,
        tid: 101,
      },
    ],
    counters: [
      {
        trackUuid: BIG_COUNTER_UUID,
        parentTrackUuid: BIG_ROOT_UUID,
        name: 'gyro_z',
        unit: 'rad/s',
        isIncremental: false,
      },
    ],
    slices: [
      // 故意乱序输入，校验输出按 timestamp 升序
      {
        trackUuid: BIG_THREAD_UUID,
        tsNs: 500,
        name: 'sync_pulse',
        category: 'diag',
        phase: 'instant',
        args: { ok: true, retries: -3, ratio: 3.141592653589793, note: '中文校验' },
      },
      {
        trackUuid: BIG_THREAD_UUID,
        tsNs: 100,
        durNs: 250,
        name: 'ekf_update',
        category: 'control',
        phase: 'complete',
        args: { iter: 7 },
      },
    ],
    counterSamples: [
      { trackUuid: BIG_COUNTER_UUID, tsNs: 200, value: -0.00123456789 },
      { trackUuid: BIG_COUNTER_UUID, tsNs: 350, value: 0 },
    ],
  };

  const bytes = encodePerfettoTrace(model);
  const packets = decodeTracePackets(bytes);

  // 1 ProcessTree + 3 TrackDescriptor + 2 (complete slice) + 1 (instant) + 2 (counter) = 9
  assert.equal(packets.length, 9);

  // Packet 0: ProcessTree (field 2) 必须在最前
  const procTreeField = getField(packets[0], 2);
  assert.ok(procTreeField?.bytes, 'Packet 0 应为 ProcessTree (field 2)');
  const ptFields = readProtobufFields(procTreeField.bytes);
  const procMsg = readProtobufFields(getField(ptFields, 1)!.bytes!);
  assert.equal(Number(getField(procMsg, 1)!.varint), 42); // pid = 1
  assert.equal(decodeString(getField(procMsg, 3)), 'ZephyrRTOS'); // cmdline = 3
  const thMsg = readProtobufFields(getField(ptFields, 2)!.bytes!);
  assert.equal(Number(getField(thMsg, 1)!.varint), 101); // tid = 1
  assert.equal(Number(getField(thMsg, 3)!.varint), 42); // tgid = 3
  assert.equal(decodeString(getField(thMsg, 5)), 'imu_task'); // name = 5

  // Packet 1..3: TrackDescriptor (field 60)，首个序列包置 sequence_flags = 1 (field 13)
  assert.equal(Number(getField(packets[1], 10)!.varint), 1); // trusted_packet_sequence_id = 10
  assert.equal(Number(getField(packets[1], 13)!.varint), 1); // SEQ_INCREMENTAL_STATE_CLEARED
  assert.equal(getField(packets[2], 13), undefined, '非首包不应重复设置 sequence_flags');

  const tdProc = readProtobufFields(getField(packets[1], 60)!.bytes!);
  assert.equal(getField(tdProc, 1)!.varint, BIG_ROOT_UUID);
  assert.equal(decodeString(getField(tdProc, 2)), 'ZephyrRTOS');
  const procDesc = readProtobufFields(getField(tdProc, 3)!.bytes!);
  assert.equal(Number(getField(procDesc, 1)!.varint), 42);
  assert.equal(decodeString(getField(procDesc, 6)), 'ZephyrRTOS');

  const tdThread = readProtobufFields(getField(packets[2], 60)!.bytes!);
  assert.equal(getField(tdThread, 1)!.varint, BIG_THREAD_UUID);
  assert.equal(getField(tdThread, 5)!.varint, BIG_ROOT_UUID);
  const threadDesc = readProtobufFields(getField(tdThread, 4)!.bytes!);
  assert.equal(Number(getField(threadDesc, 1)!.varint), 42);
  assert.equal(Number(getField(threadDesc, 2)!.varint), 101);
  assert.equal(decodeString(getField(threadDesc, 5)), 'imu_task');

  const tdCounter = readProtobufFields(getField(packets[3], 60)!.bytes!);
  assert.equal(getField(tdCounter, 1)!.varint, BIG_COUNTER_UUID);
  assert.equal(getField(tdCounter, 5)!.varint, BIG_ROOT_UUID);
  assert.equal(decodeString(getField(tdCounter, 2)), 'gyro_z');
  const counterDesc = readProtobufFields(getField(tdCounter, 8)!.bytes!);
  assert.equal(Number(getField(counterDesc, 4)!.varint), 0); // is_incremental = false
  assert.equal(decodeString(getField(counterDesc, 6)), 'rad/s'); // unit_name = 6

  // Packet 4..8: 所有事件包按 timestamp (field 8) 严格升序排列（含 baseTimeNs = 1_000_000）
  const timestamps = packets.slice(4).map((p) => Number(getField(p, 8)!.varint));
  assert.deepEqual(timestamps, [1_000_100, 1_000_200, 1_000_350, 1_000_350, 1_000_500]);

  // Packet 4: ekf_update SLICE_BEGIN (type = 1)
  const teBegin = readProtobufFields(getField(packets[4], 11)!.bytes!);
  assert.equal(Number(getField(teBegin, 9)!.varint), 1); // TYPE_SLICE_BEGIN
  assert.equal(getField(teBegin, 11)!.varint, BIG_THREAD_UUID);
  assert.equal(decodeString(getField(teBegin, 22)), 'control');
  assert.equal(decodeString(getField(teBegin, 23)), 'ekf_update');
  const beginAnnots = getFields(teBegin, 4).map((f) => readProtobufFields(f.bytes!));
  assert.equal(beginAnnots.length, 1);
  assert.equal(decodeString(getField(beginAnnots[0], 10)), 'iter');
  assert.equal(decodeSignedInt64(getField(beginAnnots[0], 4)!.varint), 7n);

  // Packet 5: Counter double_counter_value = 44 (-0.00123456789 精确无损)
  const teCounter1 = readProtobufFields(getField(packets[5], 11)!.bytes!);
  assert.equal(Number(getField(teCounter1, 9)!.varint), 4); // TYPE_COUNTER
  assert.equal(getField(teCounter1, 11)!.varint, BIG_COUNTER_UUID);
  assert.equal(decodeDouble(getField(teCounter1, 44)), -0.00123456789);

  // Packet 6: 在 t=1_000_350，ekf_update 的 SLICE_END (type = 2) 排在同时间戳 counter 之前
  const teEnd = readProtobufFields(getField(packets[6], 11)!.bytes!);
  assert.equal(Number(getField(teEnd, 9)!.varint), 2); // TYPE_SLICE_END
  assert.equal(getField(teEnd, 11)!.varint, BIG_THREAD_UUID);

  // Packet 7: Counter 值为 0.0 也必须显式写入 double_counter_value = 44
  const teCounter2 = readProtobufFields(getField(packets[7], 11)!.bytes!);
  assert.equal(Number(getField(teCounter2, 9)!.varint), 4);
  assert.equal(decodeDouble(getField(teCounter2, 44)), 0);

  // Packet 8: Instant 事件与全部 4 种 DebugAnnotation 类型（bool/负 int64/double/UTF-8 string）
  const teInstant = readProtobufFields(getField(packets[8], 11)!.bytes!);
  assert.equal(Number(getField(teInstant, 9)!.varint), 3); // TYPE_INSTANT
  assert.equal(decodeString(getField(teInstant, 23)), 'sync_pulse');
  const annotMap = new Map<string, WireField[]>();
  for (const af of getFields(teInstant, 4)) {
    const sub = readProtobufFields(af.bytes!);
    annotMap.set(decodeString(getField(sub, 10)), sub);
  }
  assert.equal(Number(getField(annotMap.get('ok')!, 2)!.varint), 1);
  assert.equal(decodeSignedInt64(getField(annotMap.get('retries')!, 4)!.varint), -3n);
  assert.equal(decodeDouble(getField(annotMap.get('ratio')!, 5)), 3.141592653589793);
  assert.equal(decodeString(getField(annotMap.get('note')!, 6)), '中文校验');
});

// ==================== 2. 同时间戳相邻 Slice 与零时长 Slice 栈顺序 ====================

test('encodePerfettoTrace: 相邻 Slice 先 END 后 BEGIN，零时长 Slice 先 BEGIN 后 END', () => {
  const bytes = encodePerfettoTrace({
    tracks: [{ uuid: 10, name: 'worker' }],
    slices: [
      { trackUuid: 10, tsNs: 100, durNs: 100, name: 'slice_a', phase: 'complete' },
      { trackUuid: 10, tsNs: 200, durNs: 0, name: 'slice_zero', phase: 'complete' },
      { trackUuid: 10, tsNs: 200, durNs: 100, name: 'slice_b', phase: 'complete' },
    ],
  });

  const packets = decodeTracePackets(bytes);
  // 跳过 1 个 TrackDescriptor
  const events = packets.slice(1).map((p) => {
    const te = readProtobufFields(getField(p, 11)!.bytes!);
    return {
      ts: Number(getField(p, 8)!.varint),
      type: Number(getField(te, 9)!.varint),
      name: getField(te, 23) ? decodeString(getField(te, 23)) : undefined,
    };
  });

  assert.deepEqual(events, [
    { ts: 100, type: 1, name: 'slice_a' },
    { ts: 200, type: 2, name: undefined }, // slice_a 先闭合
    { ts: 200, type: 1, name: 'slice_zero' }, // 零时长 BEGIN
    { ts: 200, type: 2, name: undefined }, // 零时长 END
    { ts: 200, type: 1, name: 'slice_b' }, // slice_b 再开启
    { ts: 300, type: 2, name: undefined }, // slice_b 闭合
  ]);
});

// ==================== 3. Ftrace SchedSwitch 逐字段校验 ====================

test('encodePerfettoTrace: FtraceEventBundle 与 SchedSwitchFtraceEvent 字段号与补码校验', () => {
  const bytes = encodePerfettoTrace({
    schedSwitches: [
      {
        tsNs: 50_000,
        cpu: 0,
        prevPid: 0,
        prevComm: 'idle',
        prevPrio: 120,
        prevState: 0,
        nextPid: 7,
        nextComm: 'pid_loop',
        nextPrio: -2, // 负优先级（Zephyr 协作式线程常见负优先级！）
      },
      {
        tsNs: 10_000, // 乱序，应排在前面
        cpu: 1,
        prevPid: 7,
        prevComm: 'pid_loop',
        prevPrio: -2,
        prevState: 1,
        nextPid: 0,
        nextComm: 'idle',
        nextPrio: 120,
      },
    ],
  });

  const packets = decodeTracePackets(bytes);
  assert.equal(packets.length, 2);

  // 第一个包应是 tsNs = 10_000
  assert.equal(Number(getField(packets[0], 8)!.varint), 10_000);
  const bundle0 = readProtobufFields(getField(packets[0], 1)!.bytes!);
  assert.equal(Number(getField(bundle0, 1)!.varint), 1); // cpu = 1
  const fe0 = readProtobufFields(getField(bundle0, 2)!.bytes!);
  assert.equal(Number(getField(fe0, 1)!.varint), 10_000); // FtraceEvent.timestamp = 1
  assert.equal(Number(getField(fe0, 2)!.varint), 7); // FtraceEvent.pid = 2
  const sw0 = readProtobufFields(getField(fe0, 4)!.bytes!);
  assert.equal(decodeString(getField(sw0, 1)), 'pid_loop'); // prev_comm = 1
  assert.equal(Number(getField(sw0, 2)!.varint), 7); // prev_pid = 2
  assert.equal(Number(decodeSignedInt64(getField(sw0, 3)!.varint)), -2); // prev_prio = 3 (负数 10B varint)
  assert.equal(Number(getField(sw0, 4)!.varint), 1); // prev_state = 4
  assert.equal(decodeString(getField(sw0, 5)), 'idle'); // next_comm = 5
  assert.equal(Number(getField(sw0, 6)!.varint), 0); // next_pid = 6 (显式写入 0)
  assert.equal(Number(getField(sw0, 7)!.varint), 120); // next_prio = 7

  // 第二个包应是 tsNs = 50_000
  assert.equal(Number(getField(packets[1], 8)!.varint), 50_000);
  const bundle1 = readProtobufFields(getField(packets[1], 1)!.bytes!);
  const fe1 = readProtobufFields(getField(bundle1, 2)!.bytes!);
  const sw1 = readProtobufFields(getField(fe1, 4)!.bytes!);
  assert.equal(Number(getField(sw1, 2)!.varint), 0); // prev_pid = 0 (idle)
  assert.equal(Number(decodeSignedInt64(getField(sw1, 7)!.varint)), -2); // next_prio = -2
});

// ==================== 4. ARES Plotter CSV 解析校验 ====================

test('parsePlotterCsvToCounters: 支持表头单位推断、NaN 过滤、TSV 与无表头 CSV', () => {
  // 场景 A: 带单位后缀表头 + 括号/方括号通道单位 + NaN/空单元格
  const csvA = [
    '\uFEFF# ARES Plotter export',
    'time_ms,roll (deg),pitch [rad],yaw',
    '0,1.25,-0.5,10.0',
    '2,NaN,-0.25,11.5',
    'bad_ts,9.9,9.9,9.9',
    '5,2.5,,12.25',
  ].join('\r\n');

  const seriesA = parsePlotterCsvToCounters(csvA, { baseOffsetNs: 500 });
  assert.equal(seriesA.length, 3);
  assert.deepEqual(seriesA[0], {
    name: 'roll',
    unit: 'deg',
    timestampsNs: [500, 5_000_500],
    values: [1.25, 2.5],
  });
  assert.deepEqual(seriesA[1], {
    name: 'pitch',
    unit: 'rad',
    timestampsNs: [500, 2_000_500],
    values: [-0.5, -0.25],
  });
  assert.deepEqual(seriesA[2], {
    name: 'yaw',
    timestampsNs: [500, 2_000_500, 5_000_500],
    values: [10.0, 11.5, 12.25],
  });

  // 场景 B: 制表符分隔 + 小数秒自动推断
  const tsvB = ['timestamp\tACC_MAG\tGYRO_X', '0.000\t9.81\t0.01', '0.002\t9.82\t0.02', '0.004\t9.80\t0.03'].join(
    '\n',
  );
  const seriesB = parsePlotterCsvToCounters(tsvB);
  assert.equal(seriesB.length, 2);
  assert.equal(seriesB[0].name, 'ACC_MAG');
  assert.deepEqual(seriesB[0].timestampsNs, [0, 2_000_000, 4_000_000]);
  assert.deepEqual(seriesB[0].values, [9.81, 9.82, 9.8]);

  // 场景 C: 无表头纯数字 CSV + 微秒步长自动推断
  const rawC = ['1000,0.1,0.2', '2000,0.3,0.4', '3000,0.5,0.6'].join('\n');
  const seriesC = parsePlotterCsvToCounters(rawC);
  assert.equal(seriesC.length, 2);
  assert.equal(seriesC[0].name, 'ch1');
  assert.equal(seriesC[1].name, 'ch2');
  assert.deepEqual(seriesC[0].timestampsNs, [1_000_000, 2_000_000, 3_000_000]);

  // 场景 D: 显式覆盖 timeUnit
  const seriesD = parsePlotterCsvToCounters(rawC, { timeUnit: 'ns' });
  assert.deepEqual(seriesD[0].timestampsNs, [1000, 2000, 3000]);
});

// ==================== 5. Plotter CSV 无损合并入既有 .pftrace ====================

test('mergePlotterCountersIntoTrace: 逐字节无损保留原 Trace、自动对齐时间轴且多次合并零冲突', () => {
  // 构造一个带既有轨道、事件和模拟未知外部字段的 .pftrace
  const baseTrace = encodePerfettoTrace({
    tracks: [{ uuid: 1, name: 'main_thread', pid: 1, tid: 1 }],
    slices: [
      { trackUuid: 1, tsNs: 10_000_000, durNs: 2_000_000, name: 'control_step', phase: 'complete' },
    ],
  });

  const csv1 = 'time_ms,motor_iq (A),bus_v (V)\n100,1.5,24.1\n102,2.75,24.0\n';
  const series1 = parsePlotterCsvToCounters(csv1);

  const merged1 = mergePlotterCountersIntoTrace(baseTrace, series1, {
    groupName: 'ARES Plotter',
  });

  // 1. 前缀字节必须与原 trace 100% 逐字节一致（无损拼接）
  assert.ok(merged1.length > baseTrace.length);
  assert.deepEqual(merged1.subarray(0, baseTrace.length), baseTrace);

  // 2. 反解析整个 merged1，校验自动对齐到原 trace 最小时间戳 10_000_000 ns
  const packets1 = decodeTracePackets(merged1);
  const trackDescs = packets1
    .map((p) => getField(p, 60))
    .filter((f): f is WireField => f !== undefined)
    .map((f) => readProtobufFields(f.bytes!));

  // 原有 1 个 + 分组 1 个 + 2 个 Counter = 4 个 TrackDescriptor
  assert.equal(trackDescs.length, 4);
  const groupTd = trackDescs.find((td) => decodeString(getField(td, 2)) === 'ARES Plotter');
  assert.ok(groupTd, '应创建 ARES Plotter 分组轨道');
  const groupUuid = getField(groupTd, 1)!.varint!;

  const motorTd = trackDescs.find((td) => decodeString(getField(td, 2)) === 'motor_iq');
  assert.ok(motorTd, '应创建 motor_iq Counter 轨道');
  assert.equal(getField(motorTd, 5)!.varint, groupUuid, 'Counter 应挂在 groupName 父轨下');
  const motorUuid = getField(motorTd, 1)!.varint!;

  const motorSamples = packets1
    .filter((p) => {
      const teField = getField(p, 11);
      if (!teField?.bytes) return false;
      const te = readProtobufFields(teField.bytes);
      return Number(getField(te, 9)?.varint) === 4 && getField(te, 11)?.varint === motorUuid;
    })
    .map((p) => ({
      ts: Number(getField(p, 8)!.varint),
      val: decodeDouble(getField(readProtobufFields(getField(p, 11)!.bytes!), 44)),
      seqId: Number(getField(p, 10)!.varint),
    }));

  assert.deepEqual(motorSamples, [
    { ts: 10_000_000, val: 1.5, seqId: 2 },
    { ts: 12_000_000, val: 2.75, seqId: 2 },
  ]);

  // 3. 第二次连续合并使用显式 alignStartNs，校验 sequence_id 与 UUID 均不冲突
  const csv2 = 'time_ms,temp_c\n0,45.2\n1,45.5\n';
  const merged2 = mergePlotterCountersIntoTrace(merged1, parsePlotterCsvToCounters(csv2), {
    alignStartNs: 50_000_000,
  });
  assert.deepEqual(merged2.subarray(0, merged1.length), merged1);

  const packets2 = decodeTracePackets(merged2);
  const allUuids = packets2
    .map((p) => getField(p, 60))
    .filter((f): f is WireField => f !== undefined)
    .map((f) => getField(readProtobufFields(f.bytes!), 1)!.varint!);
  assert.equal(new Set(allUuids).size, allUuids.length, '所有 TrackDescriptor UUID 必须全局唯一');

  const seqIds = new Set(
    packets2
      .map((p) => getField(p, 10)?.varint)
      .filter((v): v is bigint => v !== undefined)
      .map((v) => Number(v)),
  );
  assert.deepEqual([...seqIds].sort((a, b) => a - b), [1, 2, 3]);

  const tempTd = packets2
    .map((p) => getField(p, 60))
    .filter((f): f is WireField => f !== undefined)
    .map((f) => readProtobufFields(f.bytes!))
    .find((td) => decodeString(getField(td, 2)) === 'temp_c');
  assert.ok(tempTd);
  const tempUuid = getField(tempTd, 1)!.varint!;
  const tempTs = packets2
    .filter((p) => {
      const teField = getField(p, 11);
      if (!teField?.bytes) return false;
      const te = readProtobufFields(teField.bytes);
      return Number(getField(te, 9)?.varint) === 4 && getField(te, 11)?.varint === tempUuid;
    })
    .map((p) => Number(getField(p, 8)!.varint));
  assert.deepEqual(tempTs, [50_000_000, 51_000_000]);
});

// ==================== 6. 边界场景：显式 begin/end、含未知扩展字段的外部 .pftrace 无损兼容 ====================

test('encodePerfettoTrace & mergePlotterCountersIntoTrace: 显式 begin/end 与外部未知扩展字段兼容', () => {
  const bytes = encodePerfettoTrace({
    tracks: [{ uuid: 5, name: 'spi_bus' }],
    slices: [
      { trackUuid: 5, tsNs: 1000, name: 'spi_xfer', phase: 'begin', args: { len: 16 } },
      { trackUuid: 5, tsNs: 2500, name: 'spi_xfer', phase: 'end', args: { ok: true } },
    ],
  });
  const pkts = decodeTracePackets(bytes);
  assert.equal(pkts.length, 3); // 1 TrackDescriptor + begin + end
  const teBegin = readProtobufFields(getField(pkts[1], 11)!.bytes!);
  const teEnd = readProtobufFields(getField(pkts[2], 11)!.bytes!);
  assert.equal(Number(getField(teBegin, 9)!.varint), 1);
  assert.equal(Number(getField(teEnd, 9)!.varint), 2);
  assert.equal(getFields(teEnd, 4).length, 1);

  // 手工构造包含未知字段 (field 99, wire 2) 与仅内层 FtraceEvent.timestamp 的外部 .pftrace
  // TracePacket = { ftrace_events(1) = { cpu(1)=0, event(2)={ timestamp(1)=77777 } }, unknown(99)="EXT" }
  const externalPftrace = new Uint8Array([
    0x0a, // Trace.packet (field 1, wire 2)
    18, // packet len (12B ftrace_events + 6B unknown field 99)
    0x0a, // ftrace_events (field 1, wire 2)
    10, // bundle len
    0x08, 0x00, // cpu = 0
    0x12, 6, // event (field 2, wire 2), len 6
    0x08, 0xd1, 0xdf, 0x04, // timestamp = 77777 (0x12fd1 -> 0xd1, 0xdf, 0x04)
    0x10, 0x01, // pid = 1
    0x9a, 0x06, 3, 0x45, 0x58, 0x54, // unknown field 99 = "EXT"
  ]);

  const series = parsePlotterCsvToCounters('time_ns,vbus\n100,24.5\n200,24.6\n');
  const merged = mergePlotterCountersIntoTrace(externalPftrace, series);
  assert.deepEqual(merged.subarray(0, externalPftrace.length), externalPftrace);

  const mergedPkts = decodeTracePackets(merged);
  // 应自动提取到内层 FtraceEvent.timestamp = 77777 并对齐 CSV 起点
  const counterTs = mergedPkts
    .slice(1)
    .filter((p) => getField(p, 11) !== undefined)
    .map((p) => Number(getField(p, 8)!.varint));
  assert.deepEqual(counterTs, [77777, 77877]);

  // 空 series 合并应原样返回副本
  const unchanged = mergePlotterCountersIntoTrace(externalPftrace, []);
  assert.deepEqual(unchanged, externalPftrace);
});

// ==================== 7. Flow 因果连线 (fixed64 47/48) 与 Ftrace sched_waking (field 20) ====================

test('encodePerfettoTrace: TrackEvent flow_ids/terminating_flow_ids (fixed64) 与 Ftrace sched_waking (20)', () => {
  const bytes = encodePerfettoTrace({
    tracks: [
      { uuid: 100n, name: 'IRQ' },
      { uuid: 101n, name: 'imu_thread', pid: 1, tid: 7 },
    ],
    slices: [
      {
        trackUuid: 100n,
        tsNs: 1000,
        durNs: 400,
        name: 'IRQ#26 (stm32_exti_isr)',
        category: 'irq',
        phase: 'complete',
        flowIds: [42n],
      },
      {
        trackUuid: 101n,
        tsNs: 1600,
        durNs: 800,
        name: 'imu_thread',
        category: 'task',
        phase: 'complete',
        terminatingFlowIds: [42n],
        args: { woken_by: 'IRQ#26 (stm32_exti_isr)', wakeup_latency_us: 0.4 },
      },
    ],
    schedWakings: [
      {
        tsNs: 1200,
        cpu: 0,
        wakerPid: 0,
        comm: 'imu_thread',
        pid: 7,
        prio: -14,
        success: 1,
        targetCpu: 0,
      },
    ],
  });

  const pkts = decodeTracePackets(bytes);
  // 2 TrackDescriptor + IRQ BEGIN(1000) + sched_waking(1200) + IRQ END(1400) + Task BEGIN(1600) + Task END(2400)
  assert.equal(pkts.length, 7);

function decodeFixed64(f: WireField | undefined): bigint {
  assert.ok(f && f.fixed64 !== undefined && f.fixed64.length === 8, 'Expected fixed64 field');
  return new DataView(f.fixed64.buffer, f.fixed64.byteOffset, 8).getBigUint64(0, true);
}

  // IRQ BEGIN (ts=1000) 应携带 fixed64 flow_ids = 47 (wireType = 1)
  const irqBegin = readProtobufFields(getField(pkts[2], 11)!.bytes!);
  const flowOut = getField(irqBegin, 47);
  assert.ok(flowOut, 'IRQ BEGIN 应编码 flow_ids (field 47)');
  assert.equal(flowOut.wireType, 1, 'flow_ids 必须使用 Protobuf fixed64 (wireType=1)');
  assert.equal(decodeFixed64(flowOut), 42n);

  // Ftrace sched_waking (ts=1200): FtraceEvent.sched_waking = 20
  assert.equal(Number(getField(pkts[3], 8)!.varint), 1200);
  const bundle = readProtobufFields(getField(pkts[3], 1)!.bytes!);
  const fe = readProtobufFields(getField(bundle, 2)!.bytes!);
  assert.equal(Number(getField(fe, 1)!.varint), 1200);
  const wk = readProtobufFields(getField(fe, 20)!.bytes!);
  assert.equal(decodeString(getField(wk, 1)), 'imu_thread');
  assert.equal(Number(getField(wk, 2)!.varint), 7);
  assert.equal(Number(decodeSignedInt64(getField(wk, 3)!.varint)), -14);
  assert.equal(Number(getField(wk, 4)!.varint), 1);
  assert.equal(Number(getField(wk, 5)!.varint), 0);

  // Task BEGIN (ts=1600) 应携带 fixed64 terminating_flow_ids = 48 (wireType = 1)
  const taskBegin = readProtobufFields(getField(pkts[5], 11)!.bytes!);
  const flowIn = getField(taskBegin, 48);
  assert.ok(flowIn, 'Task BEGIN 应编码 terminating_flow_ids (field 48)');
  assert.equal(flowIn.wireType, 1, 'terminating_flow_ids 必须使用 Protobuf fixed64 (wireType=1)');
  assert.equal(decodeFixed64(flowIn), 42n);
});

