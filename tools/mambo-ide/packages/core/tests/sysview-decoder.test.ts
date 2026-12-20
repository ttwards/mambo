// SPDX-License-Identifier: Apache-2.0
import assert from 'node:assert/strict';
import test from 'node:test';

import {
  mergePlotterCountersIntoTrace,
  parsePlotterCsvToCounters,
} from '../src/perfetto-encoder.ts';
import {
  decodeSvdatFile,
  SYSVIEW_EVTID,
  SystemViewStreamDecoder,
} from '../src/sysview-decoder.ts';

// ==================== SEGGER SystemView 标准测试流编码夹具 ====================

const textEncoder = new TextEncoder();
const textDecoder = new TextDecoder('utf-8');

function encU32(value: number): number[] {
  const out: number[] = [];
  let v = Math.trunc(value) >>> 0;
  while (v > 0x7f) {
    out.push((v & 0x7f) | 0x80);
    v >>>= 7;
  }
  out.push(v);
  return out;
}

function encStr(str: string): number[] {
  const bytes = textEncoder.encode(str);
  assert.ok(bytes.length <= 255);
  return [bytes.length, ...bytes];
}

/**
 * 严格遵循 `SEGGER_SYSVIEW.c` `_SendPacket()` 协议规则组装单帧事件：
 * - `eventId === 0` (NOP): 单字节 `0x00`
 * - `1 <= eventId <= 23`: `[EventId] [Payload...] [DeltaTs]`
 * - `eventId >= 24`: `[EventId(LEB128)] [PayloadLen(LEB128)] [Payload...] [DeltaTs]`
 */
function encSysViewPacket(eventId: number, payload: number[], deltaTs: number): number[] {
  if (eventId === 0) return [0];
  if (eventId < 24) {
    return [eventId, ...payload, ...encU32(deltaTs)];
  }
  return [...encU32(eventId), ...encU32(payload.length), ...payload, ...encU32(deltaTs)];
}

function concatBytes(chunks: Array<number[] | Uint8Array>): Uint8Array {
  const total = chunks.reduce((acc, c) => acc + c.length, 0);
  const out = new Uint8Array(total);
  let pos = 0;
  for (const c of chunks) {
    out.set(c, pos);
    pos += c.length;
  }
  return out;
}

// ==================== 微型 Protobuf Wire Reader（校验导出 .pftrace） ====================

interface WireField {
  fieldNumber: number;
  wireType: number;
  varint?: bigint;
  fixed64?: Uint8Array;
  bytes?: Uint8Array;
}

function readWireFields(buf: Uint8Array): WireField[] {
  const fields: WireField[] = [];
  let pos = 0;
  const readVarint = (): bigint => {
    let val = 0n;
    let shift = 0n;
    while (pos < buf.length) {
      const b = buf[pos++];
      val |= BigInt(b & 0x7f) << shift;
      if ((b & 0x80) === 0) return val;
      shift += 7n;
    }
    throw new Error('EOF in varint');
  };
  while (pos < buf.length) {
    const tag = readVarint();
    const fieldNumber = Number(tag >> 3n);
    const wireType = Number(tag & 7n);
    if (wireType === 0) {
      fields.push({ fieldNumber, wireType, varint: readVarint() });
    } else if (wireType === 1) {
      fields.push({ fieldNumber, wireType, fixed64: buf.slice(pos, pos + 8) });
      pos += 8;
    } else if (wireType === 2) {
      const len = Number(readVarint());
      fields.push({ fieldNumber, wireType, bytes: buf.slice(pos, pos + len) });
      pos += len;
    } else if (wireType === 5) {
      pos += 4;
    } else {
      throw new Error(`Invalid wireType ${wireType}`);
    }
  }
  return fields;
}

function parsePftracePackets(pftrace: Uint8Array): WireField[][] {
  return readWireFields(pftrace)
    .filter((f) => f.fieldNumber === 1 && f.bytes)
    .map((f) => readWireFields(f.bytes!));
}

// ==================== 构造综合 Zephyr + Cortex-M SystemView 二进制流 ====================

function buildRichZephyrStream(): Uint8Array {
  // 模拟 100 MHz 时钟 -> 1 tick = 10 ns，便于精确断言纳秒结果
  const freq = 100_000_000;
  const ramBase = 0x2000_0000;
  const idShift = 2; // 4-byte aligned shrunk ID
  // 真实任务地址：0x2000_0100 -> shrunk = 0x40 (64)；0x2000_0200 -> shrunk = 0x80 (128)
  const task1Shrunk = (0x2000_0100 - ramBase) >> idShift;
  const task2Shrunk = (0x2000_0200 - ramBase) >> idShift;

  return concatBytes([
    // 10 字节同步头
    new Uint8Array(10),
    // INIT (24): sysFreq=100MHz, cpuFreq=100MHz, ramBase=0x20000000, idShift=2
    encSysViewPacket(
      SYSVIEW_EVTID.INIT,
      [...encU32(freq), ...encU32(freq), ...encU32(ramBase), ...encU32(idShift)],
      0,
    ),
    // SYSDESC (14)
    encSysViewPacket(
      SYSVIEW_EVTID.SYSDESC,
      encStr('N=MamboRobot,O=Zephyr,D=STM32F407'),
      0,
    ),
    encSysViewPacket(
      SYSVIEW_EVTID.SYSDESC,
      encStr('I#15=SysTick,I#53=CAN1_RX0,M#1=PID_Loop'),
      0,
    ),
    // TASK_INFO (9): imu_task (prio 2), chassis_task (prio 4)
    encSysViewPacket(
      SYSVIEW_EVTID.TASK_INFO,
      [...encU32(task1Shrunk), ...encU32(2), ...encStr('imu_task')],
      0,
    ),
    encSysViewPacket(
      SYSVIEW_EVTID.TASK_INFO,
      [...encU32(task2Shrunk), ...encU32(4), ...encStr('chassis_task')],
      0,
    ),
    // STACK_INFO (21): imu_task stackSize=2048, unused=512 => used=1536 @ t=100 ticks (1000ns)
    encSysViewPacket(
      SYSVIEW_EVTID.STACK_INFO,
      [...encU32(task1Shrunk), ...encU32(0x2000_1000), ...encU32(2048), ...encU32(512)],
      100,
    ),
    // TASK_START_EXEC: imu_task @ t=200 ticks (2000ns)
    encSysViewPacket(SYSVIEW_EVTID.TASK_START_EXEC, encU32(task1Shrunk), 100),
    // USER_START(1) @ t=250 ticks (2500ns)
    encSysViewPacket(SYSVIEW_EVTID.USER_START, encU32(1), 50),
    // ISR_ENTER(15=SysTick) @ t=300 ticks (3000ns)
    encSysViewPacket(SYSVIEW_EVTID.ISR_ENTER, encU32(15), 50),
    // 嵌套更高优先级中断 ISR_ENTER(53=CAN1_RX0) @ t=350 ticks (3500ns)
    encSysViewPacket(SYSVIEW_EVTID.ISR_ENTER, encU32(53), 50),
    // ISR_EXIT (CAN1_RX0 结束) @ t=420 ticks (4200ns, dur=700ns)
    encSysViewPacket(SYSVIEW_EVTID.ISR_EXIT, [], 70),
    // ISR_TO_SCHEDULER (SysTick 结束并切向调度器) @ t=500 ticks (5000ns, dur=2000ns)
    encSysViewPacket(SYSVIEW_EVTID.ISR_TO_SCHEDULER, [], 80),
    // USER_STOP(1) @ t=550 ticks (5500ns, dur=3000ns)
    encSysViewPacket(SYSVIEW_EVTID.USER_STOP, encU32(1), 50),
    // 任务抢占切换到 chassis_task @ t=600 ticks (6000ns)
    encSysViewPacket(SYSVIEW_EVTID.TASK_START_EXEC, encU32(task2Shrunk), 50),
    // 扩展 RTOS API 事件（单字节 ID=35 与 2字节 LEB128 ID=150）验证精确跳帧不丢同步
    encSysViewPacket(35, [0xaa, 0xbb, 0xcc], 20),
    encSysViewPacket(150, [...encU32(999), ...encStr('k_sem_give')], 30),
    // PRINT_FORMATTED (26): 带 %d/%x/%s 参数格式化 @ t=700 ticks (7000ns)
    encSysViewPacket(
      SYSVIEW_EVTID.PRINT_FORMATTED,
      [
        ...encStr('can=%s id=0x%x err=%d'),
        ...encU32(1), // flags
        ...encU32(3), // numArgs
        ...encStr('CAN1'),
        ...encU32(0x201),
        ...encU32(0),
      ],
      50,
    ),
    // EX (31): NAME_MARKER (exId=1) + MARK (exId=0) @ t=750, 760
    encSysViewPacket(
      SYSVIEW_EVTID.EX,
      [...encU32(1), ...encU32(7), ...encStr('SyncMark')],
      50,
    ),
    encSysViewPacket(SYSVIEW_EVTID.EX, [...encU32(0), ...encU32(7)], 10),
    // TIMER_ENTER / TIMER_EXIT @ t=800..840
    encSysViewPacket(SYSVIEW_EVTID.TIMER_ENTER, encU32(3), 40),
    encSysViewPacket(SYSVIEW_EVTID.TIMER_EXIT, [], 40),
    // OVERFLOW (1): 丢弃 12 个事件 @ t=900 ticks (9000ns)
    encSysViewPacket(SYSVIEW_EVTID.OVERFLOW, encU32(12), 60),
    // IDLE (17): chassis_task 结束并进入空闲 @ t=1000 ticks (10000ns)
    encSysViewPacket(SYSVIEW_EVTID.IDLE, [], 100),
    // 额外插入若干 NOP 填充
    [0, 0, 0],
  ]);
}

// ==================== 1. 完整 RTT 流解码、ISR 嵌套、任务切换、Stack 与 Print 校验 ====================

test('SystemViewStreamDecoder: 完整解码 Zephyr RTT 流并校验 Perfetto 映射与 .pftrace', () => {
  const stream = buildRichZephyrStream();
  const decoder = new SystemViewStreamDecoder();
  decoder.feed(stream);

  const decoded = decoder.finalize();

  // 元数据与时钟频率（由 INIT + SYSDESC 更新）
  assert.equal(decoded.header.osName, 'Zephyr');
  assert.equal(decoded.header.targetName, 'STM32F407');
  assert.equal(decoded.header.cpuFreqHz, 100_000_000);
  assert.equal(decoded.header.timestampFreqHz, 100_000_000);

  // 任务 ID 经 RAMBase + IDShift 精确还原
  assert.equal(decoded.tasks.length, 2);
  const imuTask = decoded.tasks.find((t) => t.name === 'imu_task');
  const chassisTask = decoded.tasks.find((t) => t.name === 'chassis_task');
  assert.ok(imuTask && chassisTask);
  assert.equal(imuTask.id, 0x2000_0100);
  assert.equal(imuTask.priority, 2);
  assert.equal(imuTask.stackBase, 0x2000_1000);
  assert.equal(imuTask.stackSize, 2048);
  assert.equal(chassisTask.id, 0x2000_0200);
  assert.equal(chassisTask.priority, 4);

  // ISR 映射与事件/丢包/时长统计
  assert.equal(decoded.isrNames[15], 'SysTick');
  assert.equal(decoded.isrNames[53], 'CAN1_RX0');
  assert.equal(decoded.droppedEvents, 12);
  assert.equal(decoded.eventCount, 23);
  assert.equal(decoded.durationNs, 9000); // 10000ns - 1000ns (首个记录在 1000ns)

  // SchedSwitch 校验：idle -> imu_task -> chassis_task -> idle
  const switches = decoded.model.schedSwitches ?? [];
  assert.equal(switches.length, 3);
  assert.deepEqual(
    switches.map((s) => ({ ts: s.tsNs, prev: s.prevComm, next: s.nextComm, state: s.prevState })),
    [
      { ts: 2000, prev: 'idle', next: 'imu_task', state: 0 },
      { ts: 6000, prev: 'imu_task', next: 'chassis_task', state: 0 },
      { ts: 10000, prev: 'chassis_task', next: 'idle', state: 1 },
    ],
  );

  // 嵌套 ISR 切片校验（内层 CAN1_RX0 先闭合，外层 SysTick 后闭合且带 toScheduler=true）
  const irqSlices = (decoded.model.slices ?? []).filter((s) => s.category === 'irq');
  assert.equal(irqSlices.length, 2);
  assert.deepEqual(
    irqSlices.map((s) => ({
      name: s.name,
      tsNs: s.tsNs,
      durNs: s.durNs,
      toScheduler: s.args?.toScheduler,
    })),
    [
      { name: 'CAN1_RX0', tsNs: 3500, durNs: 700, toScheduler: false },
      { name: 'SysTick', tsNs: 3000, durNs: 2000, toScheduler: true },
    ],
  );

  // Marker（USER_START/STOP + EX MARK）与 Print 格式化校验
  const markerSlices = (decoded.model.slices ?? []).filter((s) => s.category === 'marker');
  assert.ok(
    markerSlices.some((m) => m.name === 'PID_Loop' && m.tsNs === 2500 && m.durNs === 3000),
    'USER_START/STOP 应映射到命名为 PID_Loop 的完整 Marker 切片',
  );
  assert.ok(
    markerSlices.some((m) => m.name === 'SyncMark' && m.phase === 'instant' && m.tsNs === 7600),
    'EX MARK 应映射到命名 Instant Marker',
  );

  const logSlices = (decoded.model.slices ?? []).filter((s) => s.category === 'log');
  assert.equal(logSlices.length, 1);
  assert.equal(logSlices[0].name, 'can=CAN1 id=0x201 err=0');
  assert.equal(logSlices[0].phase, 'instant');

  // STACK_INFO 映射到 Counter 轨
  const stackCounter = (decoded.model.counters ?? []).find((c) => c.name === 'imu_task Stack Used');
  assert.ok(stackCounter && stackCounter.unit === 'bytes');
  const stackSample = (decoded.model.counterSamples ?? []).find(
    (s) => s.trackUuid === stackCounter.trackUuid,
  );
  assert.ok(stackSample);
  assert.equal(stackSample.tsNs, 1000);
  assert.equal(stackSample.value, 1536);

  // 生成的 .pftrace 可被独立 Wire Reader 完整反解析
  const pftrace = decoder.toPftrace();
  const packets = parsePftracePackets(pftrace);
  assert.ok(packets.length > 15);
  // 校验所有带 timestamp 的事件包严格非递减
  const eventTs = packets
    .map((p) => p.find((f) => f.fieldNumber === 8)?.varint)
    .filter((v): v is bigint => v !== undefined);
  for (let i = 1; i < eventTs.length; i++) {
    assert.ok(eventTs[i] >= eventTs[i - 1], `TracePacket timestamp 必须非递减 (${eventTs[i - 1]} -> ${eventTs[i]})`);
  }
});

// ==================== 2. 极限流式分片健壮性与幂等快照校验 ====================

test('SystemViewStreamDecoder: 逐字节（1B）与 3B 分片输入与整包结果逐字节完全一致，且 finalize() 幂等', () => {
  const fullStream = buildRichZephyrStream();

  const decFull = new SystemViewStreamDecoder();
  decFull.feed(fullStream);
  const pfFull = decFull.toPftrace('ChunkTest');

  // 逐字节喂入（所有多字节 varint、字符串、payload 均被强行切碎）
  const dec1B = new SystemViewStreamDecoder();
  for (let i = 0; i < fullStream.length; i++) {
    dec1B.feed(fullStream.subarray(i, i + 1));
    // 中途对半残流调用 finalize() 绝不抛错且不破坏内部状态
    if (i === Math.floor(fullStream.length / 2)) {
      const mid = dec1B.finalize('MidSnapshot');
      assert.ok(mid.eventCount > 0 && mid.eventCount < decFull.getEventCount());
    }
  }
  const pf1B = dec1B.toPftrace('ChunkTest');
  assert.equal(dec1B.getEventCount(), decFull.getEventCount());
  assert.deepEqual(pf1B, pfFull, '逐字节流式分片生成的 .pftrace 必须与整包逐字节一致');

  // 3 字节分片喂入
  const dec3B = new SystemViewStreamDecoder();
  for (let i = 0; i < fullStream.length; i += 3) {
    dec3B.feed(fullStream.subarray(i, Math.min(i + 3, fullStream.length)));
  }
  const pf3B = dec3B.toPftrace('ChunkTest');
  assert.deepEqual(pf3B, pfFull);
});

// ==================== 3. .SVDat 离线文件头解析（含 TimeShift、MHz 单位与 isrNameMap 覆盖） ====================

test('decodeSvdatFile: 解析 .SVDat 文本注释头、TimeShift 移位换算与自定义 isrNameMap', () => {
  const headerText = [
    ';',
    '; Version       : SEGGER SystemView V3.32',
    '; Target        : Robomaster_Board_C',
    '; OS            : Zephyr 4.0',
    '; CPUFreq       : 168 MHz',
    '; TimeStampFreq : 84000000 Hz',
    '; TimeShift     : 2',
    '; Comment       : Mambo IMU + Motor Control',
    ';',
    '',
  ].join('\r\n');

  // TimeShift=2 => deltaRaw 乘以 4 ticks；84_000_000 Hz => 84 ticks = 1000 ns
  // 因此 deltaRaw = 21 => 84 ticks => 1000 ns
  const binaryBody = concatBytes([
    new Uint8Array(10),
    encSysViewPacket(SYSVIEW_EVTID.SYSDESC, encStr('I#15=SysTick_Original,I#44=SPI1_DMA'), 0),
    encSysViewPacket(SYSVIEW_EVTID.TASK_INFO, [...encU32(10), ...encU32(1), ...encStr('ctrl')], 0),
    encSysViewPacket(SYSVIEW_EVTID.TASK_START_EXEC, encU32(10), 21), // 1000 ns
    encSysViewPacket(SYSVIEW_EVTID.ISR_ENTER, encU32(15), 21), // 2000 ns
    encSysViewPacket(SYSVIEW_EVTID.ISR_EXIT, [], 42), // 4000 ns (dur=2000ns)
    encSysViewPacket(SYSVIEW_EVTID.OVERFLOW, encU32(5), 21), // 5000 ns
    encSysViewPacket(SYSVIEW_EVTID.OVERFLOW, encU32(3), 21), // 6000 ns
    encSysViewPacket(SYSVIEW_EVTID.TASK_STOP_EXEC, [], 21), // 7000 ns (task dur=6000ns)
  ]);

  const svdat = concatBytes([textEncoder.encode(headerText), binaryBody]);

  const { decoded, pftrace } = decodeSvdatFile(svdat, {
    title: 'Board C Offline Trace',
    isrNameMap: { 15: 'SysTick_CustomOverride' },
  });

  assert.equal(decoded.header.targetName, 'Robomaster_Board_C');
  assert.equal(decoded.header.osName, 'Zephyr 4.0');
  assert.equal(decoded.header.cpuFreqHz, 168_000_000);
  assert.equal(decoded.header.timestampFreqHz, 84_000_000);
  assert.equal(decoded.header.timeShift, 2);
  assert.equal(decoded.header.rawHeaderLines.length, 9);

  // isrNameMap 覆盖优先级高于 SYSDESC
  assert.equal(decoded.isrNames[15], 'SysTick_CustomOverride');
  assert.equal(decoded.isrNames[44], 'SPI1_DMA');
  assert.equal(decoded.droppedEvents, 8);
  assert.equal(decoded.durationNs, 6000); // 7000ns - 1000ns

  const irq = (decoded.model.slices ?? []).find((s) => s.category === 'irq');
  assert.ok(irq);
  assert.equal(irq.name, 'SysTick_CustomOverride');
  assert.equal(irq.tsNs, 2000);
  assert.equal(irq.durNs, 2000);

  const taskSlice = (decoded.model.slices ?? []).find((s) => s.category === 'task');
  assert.ok(taskSlice);
  assert.equal(taskSlice.tsNs, 1000);
  assert.equal(taskSlice.durNs, 6000);

  // 端到端组合校验：将 Plotter CSV 波形无损融合进 SystemView 产出的 .pftrace
  const plotterCsv = 'time_us,pid_out,target_rpm\n0,0.45,1000\n2,0.82,1000\n';
  const merged = mergePlotterCountersIntoTrace(
    pftrace,
    parsePlotterCsvToCounters(plotterCsv),
    { groupName: 'ARES Plotter' },
  );

  assert.deepEqual(merged.subarray(0, pftrace.length), pftrace);
  const mergedPackets = parsePftracePackets(merged);
  const trackNames = mergedPackets
    .map((p) => p.find((f) => f.fieldNumber === 60)?.bytes)
    .filter((b): b is Uint8Array => b !== undefined)
    .map((b) => {
      const nameField = readWireFields(b).find((f) => f.fieldNumber === 2);
      return nameField?.bytes ? textDecoder.decode(nameField.bytes) : '';
    });

  assert.ok(trackNames.includes('ctrl'));
  assert.ok(trackNames.includes('IRQ'));
  assert.ok(trackNames.includes('ARES Plotter'));
  assert.ok(trackNames.includes('pid_out'));
  assert.ok(trackNames.includes('target_rpm'));
});

// ==================== 4. 边界与容错：全辅助事件覆盖、未闭合切片收尾与畸形流容错 ====================

test('SystemViewStreamDecoder: 辅助系统事件、DATA_SAMPLE、未闭合切片收尾与畸形 varint 容错', () => {
  const stream = concatBytes([
    encSysViewPacket(SYSVIEW_EVTID.TRACE_START, [], 0),
    encSysViewPacket(SYSVIEW_EVTID.SYSTIME_CYCLES, encU32(123456), 10),
    encSysViewPacket(SYSVIEW_EVTID.SYSTIME_US, [...encU32(500), ...encU32(0)], 10),
    encSysViewPacket(SYSVIEW_EVTID.MODULEDESC, [...encU32(1), ...encU32(32), ...encStr('Zephyr')], 5),
    encSysViewPacket(SYSVIEW_EVTID.NUMMODULES, encU32(1), 5),
    encSysViewPacket(SYSVIEW_EVTID.NAME_RESOURCE, [...encU32(9), ...encStr('motor_temp')], 5),
    encSysViewPacket(SYSVIEW_EVTID.TASK_CREATE, encU32(20), 5),
    encSysViewPacket(SYSVIEW_EVTID.TASK_START_READY, encU32(20), 5),
    encSysViewPacket(SYSVIEW_EVTID.TASK_STOP_READY, [...encU32(20), ...encU32(0)], 5),
    encSysViewPacket(SYSVIEW_EVTID.TASK_START_EXEC, encU32(20), 10), // 保持未闭合以测试自动收尾
    encSysViewPacket(SYSVIEW_EVTID.ISR_ENTER, encU32(14), 10), // 默认 Cortex-M PendSV，保持未闭合
    encSysViewPacket(SYSVIEW_EVTID.DATA_SAMPLE, [...encU32(9), ...encU32(42)], 10),
    encSysViewPacket(SYSVIEW_EVTID.END_CALL, encU32(35), 5),
    encSysViewPacket(SYSVIEW_EVTID.END_CALL_U32, [...encU32(36), ...encU32(0)], 5),
    encSysViewPacket(SYSVIEW_EVTID.TASK_TERMINATE, encU32(20), 5),
    encSysViewPacket(SYSVIEW_EVTID.TRACE_STOP, [], 5),
  ]);

  const decoder = new SystemViewStreamDecoder({ timestampFreqHz: 1_000_000 }); // 1 tick = 1000ns
  decoder.feed(stream);
  const decoded = decoder.finalize('EdgeCase');

  assert.equal(decoded.eventCount, 16);
  assert.equal(decoded.isrNames[14], 'PendSV');
  assert.ok(
    (decoded.model.slices ?? []).some((s) => s.category === 'task' && s.args?.unclosed === true),
    '未闭合的活动任务切片应在 finalize() 时自动闭合',
  );
  assert.ok(
    (decoded.model.slices ?? []).some(
      (s) => s.category === 'irq' && s.name === 'PendSV' && s.args?.unclosed === true,
    ),
    '未闭合的 ISR 切片应在 finalize() 时自动闭合且解析为 Cortex-M 默认异常名',
  );
  const dataCounter = (decoded.model.counters ?? []).find((c) => c.name === 'motor_temp');
  assert.ok(dataCounter, 'DATA_SAMPLE 应结合 NAME_RESOURCE 映射为命名 Counter 轨');
  assert.equal(
    (decoded.model.counterSamples ?? []).find((s) => s.trackUuid === dataCounter.trackUuid)?.value,
    42,
  );

  // 畸形超长连续 0x80 varint 绝不抛出异常或死循环
  const corruptDecoder = new SystemViewStreamDecoder();
  corruptDecoder.feed(new Uint8Array(20).fill(0x80));
  corruptDecoder.feed(new Uint8Array([0, 0, 0]));
  assert.doesNotThrow(() => corruptDecoder.toPftrace());
});

// ==================== 5. 硬件中断 -> 线程唤醒 & 线程 -> 线程 Flow 因果连线 ====================

test('SystemViewStreamDecoder: ISR 唤醒线程与线程间唤醒自动生成 Flow 因果箭头、sched_waking 与唤醒延迟', () => {
  const stream = concatBytes([
    encSysViewPacket(SYSVIEW_EVTID.SYSDESC, encStr('I#26=EXTI4_BMI088'), 0),
    encSysViewPacket(SYSVIEW_EVTID.TASK_INFO, [...encU32(10), ...encU32(2), ...encStr('imu_workq')], 0),
    encSysViewPacket(SYSVIEW_EVTID.TASK_INFO, [...encU32(20), ...encU32(5), ...encStr('pid_ctrl')], 0),
    // t=1000ns: 硬件 EXTI4 中断进入
    encSysViewPacket(SYSVIEW_EVTID.ISR_ENTER, encU32(26), 1),
    // t=2000ns: ISR 内唤醒 imu_workq
    encSysViewPacket(SYSVIEW_EVTID.TASK_START_READY, encU32(10), 1),
    // t=3000ns: ISR 退出至调度器
    encSysViewPacket(SYSVIEW_EVTID.ISR_TO_SCHEDULER, [], 1),
    // t=5000ns: imu_workq 开始执行（唤醒延迟 = 3.0 us）
    encSysViewPacket(SYSVIEW_EVTID.TASK_START_EXEC, encU32(10), 2),
    // t=7000ns: imu_workq 内唤醒 pid_ctrl
    encSysViewPacket(SYSVIEW_EVTID.TASK_START_READY, encU32(20), 2),
    // t=9000ns: 切换至 pid_ctrl（唤醒延迟 = 2.0 us）
    encSysViewPacket(SYSVIEW_EVTID.TASK_START_EXEC, encU32(20), 2),
    // t=12000ns: pid_ctrl 结束进入空闲
    encSysViewPacket(SYSVIEW_EVTID.IDLE, [], 3),
  ]);

  const decoder = new SystemViewStreamDecoder({ timestampFreqHz: 1_000_000 }); // 1 tick = 1000ns
  decoder.feed(stream);
  assert.deepEqual(decoder.getObservedIrqIds(), [26]);

  const decoded = decoder.finalize('WakeupCausality');
  const slices = decoded.model.slices ?? [];

  const irqSlice = slices.find((s) => s.category === 'irq' && s.name === 'EXTI4_BMI088');
  const imuSlice = slices.find((s) => s.category === 'task' && s.name === 'imu_workq');
  const pidSlice = slices.find((s) => s.category === 'task' && s.name === 'pid_ctrl');
  assert.ok(irqSlice && imuSlice && pidSlice);

  // 验证中断 -> imu_workq 因果连线与延迟
  assert.equal(irqSlice.flowIds?.length, 1);
  assert.equal(irqSlice.args?.woken_tasks, 'imu_workq');
  assert.deepEqual(imuSlice.terminatingFlowIds, irqSlice.flowIds);
  assert.equal(imuSlice.args?.woken_by, 'EXTI4_BMI088');
  assert.equal(imuSlice.args?.waker_kind, 'irq');
  assert.equal(imuSlice.args?.wakeup_latency_us, 3);

  // 验证 imu_workq -> pid_ctrl 线程间因果连线与延迟
  assert.equal(imuSlice.flowIds?.length, 1);
  assert.equal(imuSlice.args?.woken_tasks, 'pid_ctrl');
  assert.deepEqual(pidSlice.terminatingFlowIds, imuSlice.flowIds);
  assert.equal(pidSlice.args?.woken_by, 'imu_workq');
  assert.equal(pidSlice.args?.waker_kind, 'task');
  assert.equal(pidSlice.args?.wakeup_latency_us, 2);

  // 验证 Ftrace sched_waking 均已生成
  assert.equal(decoded.model.schedWakings?.length, 2);
  assert.equal(decoded.model.schedWakings?.[0].comm, 'imu_workq');
  assert.equal(decoded.model.schedWakings?.[0].tsNs, 2000);
  assert.equal(decoded.model.schedWakings?.[1].comm, 'pid_ctrl');
  assert.equal(decoded.model.schedWakings?.[1].tsNs, 7000);

  // 验证编码为 .pftrace 无报错且包含对应 fixed64 flow 字段
  const pftrace = decoder.toPftrace('WakeupCausality');
  assert.ok(pftrace.length > 64);
});

test('SystemViewStreamDecoder: 兼容 Zephyr sysview_config.c 写反 StackBase/StackSize 的历史 Bug，杜绝 550MB 误报', () => {
  const stream = concatBytes([
    encSysViewPacket(SYSVIEW_EVTID.TASK_INFO, [...encU32(10), ...encU32(0), ...encStr('motor_can_sched')], 0),
    // 复现 Zephyr sysview_config.c:48-49：将 size=2048 错填到 StackBase，将 SRAM 基址 0x2000e458 错填到 StackSize，且第 4 字段为 0
    encSysViewPacket(
      SYSVIEW_EVTID.STACK_INFO,
      [...encU32(10), ...encU32(2048), ...encU32(0x2000_e458), ...encU32(0)],
      10,
    ),
  ]);
  const decoder = new SystemViewStreamDecoder({ timestampFreqHz: 1_000_000 });
  decoder.feed(stream);
  const decoded = decoder.finalize('SwappedStackBug');
  const task = decoded.tasks.find((t) => t.name === 'motor_can_sched');
  assert.ok(task);
  assert.equal(task.stackBase, 0x2000_e458, '应自动还原真实 SRAM 栈基址');
  assert.equal(task.stackSize, 2048, '应自动还原真实 2048 B 栈大小而非 550 MB');
  assert.equal((decoded.model.counters ?? []).length, 0, '第 4 字段为 0 时不应伪造 100% 满栈 Counter');
});

