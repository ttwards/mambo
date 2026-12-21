// SPDX-License-Identifier: Apache-2.0
import assert from 'node:assert/strict';
import { execFileSync } from 'node:child_process';
import fs from 'node:fs';
import path from 'node:path';
import test from 'node:test';
import { fileURLToPath } from 'node:url';

import {
  MAMBO_TRACE_MAGIC,
  resolveZephyrKernelLayout,
  runSwdTraceCapture,
  type SwdElfSymbol,
  type SwdTraceTransport,
} from '../src/swd-profiler.ts';

const __filename = fileURLToPath(import.meta.url);
const __dirname = path.dirname(__filename);
const REPO_ROOT = path.resolve(__dirname, '../../../../..');

// ==================== 虚拟 Cortex-M SRAM + 外设寄存器内存模拟器 ====================

class VirtualCortexMTransport implements SwdTraceTransport {
  readonly probeName = 'MockSWD-CortexM';
  readonly sramBase: number;
  readonly sram: Uint8Array;
  readonly regs = new Map<number, number>();
  readonly writtenRegs = new Map<number, number[]>();
  private readonly readHook?: (addr: number, readCount: number) => void;
  private readCount = 0;

  constructor(
    sramBase = 0x20000000,
    sramSize = 64 * 1024,
    readHook?: (addr: number, readCount: number) => void
  ) {
    this.sramBase = sramBase >>> 0;
    this.sram = new Uint8Array(sramSize);
    this.readHook = readHook;
  }

  writeU32(addr: number, value: number): void {
    const a = addr >>> 0;
    if (a >= this.sramBase && a + 4 <= this.sramBase + this.sram.length) {
      const off = a - this.sramBase;
      const dv = new DataView(this.sram.buffer, this.sram.byteOffset + off, 4);
      dv.setUint32(0, value >>> 0, true);
      return;
    }
    this.regs.set(a, value >>> 0);
  }

  writeU16(addr: number, value: number): void {
    const off = (addr >>> 0) - this.sramBase;
    const dv = new DataView(this.sram.buffer, this.sram.byteOffset + off, 2);
    dv.setUint16(0, value & 0xffff, true);
  }

  writeI8(addr: number, value: number): void {
    const off = (addr >>> 0) - this.sramBase;
    this.sram[off] = value & 0xff;
  }

  writeF32(addr: number, value: number): void {
    const off = (addr >>> 0) - this.sramBase;
    const dv = new DataView(this.sram.buffer, this.sram.byteOffset + off, 4);
    dv.setFloat32(0, value, true);
  }

  writeBytes(addr: number, bytes: Uint8Array): void {
    const off = (addr >>> 0) - this.sramBase;
    this.sram.set(bytes, off);
  }

  writeAscii(addr: number, str: string, padTo?: number): void {
    const off = (addr >>> 0) - this.sramBase;
    const len = padTo ?? str.length + 1;
    this.sram.fill(0, off, off + len);
    for (let i = 0; i < str.length && i < len - 1; i++) {
      this.sram[off + i] = str.charCodeAt(i);
    }
  }

  readU32Sync(addr: number): number {
    const a = addr >>> 0;
    if (a >= this.sramBase && a + 4 <= this.sramBase + this.sram.length) {
      const off = a - this.sramBase;
      const dv = new DataView(this.sram.buffer, this.sram.byteOffset + off, 4);
      return dv.getUint32(0, true);
    }
    return (this.regs.get(a) ?? 0) >>> 0;
  }

  async readMemory(addr: number, length: number): Promise<Uint8Array> {
    const a = addr >>> 0;
    this.readCount++;
    this.readHook?.(a, this.readCount);
    if (a >= this.sramBase && a + length <= this.sramBase + this.sram.length) {
      const off = a - this.sramBase;
      return this.sram.slice(off, off + length);
    }
    throw new Error(`Out-of-range mock SRAM read @ 0x${a.toString(16)} (${length}B)`);
  }

  async readMem32(addr: number): Promise<number> {
    const a = addr >>> 0;
    this.readCount++;
    this.readHook?.(a, this.readCount);
    return this.readU32Sync(a);
  }

  async writeMem32(addr: number, value: number): Promise<void> {
    const a = addr >>> 0;
    const history = this.writtenRegs.get(a) ?? [];
    history.push(value >>> 0);
    this.writtenRegs.set(a, history);
    this.writeU32(a, value);
  }

  async close(): Promise<void> {
    // no-op
  }
}

/** 校验二进制流为合法 Perfetto protobuf Trace（全由顶层 field 1 length-delimited TracePacket 组成） */
function assertValidPerfettoBytes(pftrace: Uint8Array): number {
  assert.ok(pftrace instanceof Uint8Array && pftrace.byteLength > 0, 'pftrace 不能为空');
  let offset = 0;
  let packetCount = 0;
  while (offset < pftrace.byteLength) {
    const tag = pftrace[offset++];
    assert.equal(tag, 0x0a, `偏移 ${offset - 1} 期望 TracePacket tag 0x0a，实际 0x${tag.toString(16)}`);
    let len = 0;
    let shift = 0;
    while (true) {
      assert.ok(offset < pftrace.byteLength, 'varint 长度截断');
      const b = pftrace[offset++];
      len |= (b & 0x7f) << shift;
      if ((b & 0x80) === 0) break;
      shift += 7;
    }
    assert.ok(offset + len <= pftrace.byteLength, `TracePacket 长度越界 (${offset + len} > ${pftrace.byteLength})`);
    offset += len;
    packetCount++;
  }
  assert.ok(packetCount >= 1, 'pftrace 至少包含 1 个 TracePacket');
  return packetCount;
}

function encodeUleb128(value: number): number[] {
  const out: number[] = [];
  let v = value >>> 0;
  do {
    let byte = v & 0x7f;
    v >>>= 7;
    if (v !== 0) byte |= 0x80;
    out.push(byte);
  } while (v !== 0);
  return out;
}

function encodeSysViewString(text: string): number[] {
  const bytes = Array.from(text, (ch) => ch.charCodeAt(0) & 0x7f);
  return [bytes.length, ...bytes];
}

// ==================== 1. Zephyr 内核偏移量解析测试 ====================

test('resolveZephyrKernelLayout: 解析实测 Zephyr 4.x offsets.h + .config（关闭/开启 CONFIG_THREAD_NAME）', () => {
  const offsetsHDefault = `
#define ___cpu_t_nested_OFFSET 0x0
#define ___cpu_t_current_OFFSET 0x8
#define ___kernel_t_ready_q_OFFSET 0x20
#define ___thread_t_base_OFFSET 0x0
#define ___thread_base_t_user_options_OFFSET 0xc
#define ___thread_t_callee_saved_OFFSET 0x40
#define ___thread_t_stack_info_OFFSET 0x8c
`;
  const dotConfigDefault = `
CONFIG_SYS_CLOCK_HW_CYCLES_PER_SEC=168000000
# CONFIG_THREAD_NAME is not set
CONFIG_THREAD_STACK_INFO=y
`;

  const layoutNoName = resolveZephyrKernelLayout({
    offsetsH: offsetsHDefault,
    dotConfig: dotConfigDefault,
  });

  assert.equal(layoutNoName.cpuNestedOffset, 0x0);
  assert.equal(layoutNoName.cpuCurrentOffset, 0x8);
  assert.equal(layoutNoName.cpuIdleThreadOffset, 0xc);
  assert.equal(layoutNoName.threadPrioOffset, 0xe);
  assert.equal(layoutNoName.threadStateOffset, 0x10);
  assert.equal(layoutNoName.threadEntryOffset, 0x78);
  assert.equal(layoutNoName.threadNextOffset, 0x88);
  assert.equal(layoutNoName.threadNameOffset, null);
  assert.equal(layoutNoName.threadStackInfoOffset, 0x8c);
  assert.equal(layoutNoName.cpuFreqHz, 168_000_000);

  // 开启 CONFIG_THREAD_NAME=y + CONFIG_SCHED_SCALABLE=y (STM32H723 550 MHz)
  const offsetsHWithName = `
#define ___cpu_t_nested_OFFSET 0x0
#define ___cpu_t_current_OFFSET 0x8
#define ___kernel_t_ready_q_OFFSET 0x20
#define ___thread_t_base_OFFSET 0x0
#define ___thread_base_t_user_options_OFFSET 0xc
#define ___thread_t_stack_info_OFFSET 0xac
`;
  const dotConfigWithName = `
CONFIG_SYS_CLOCK_HW_CYCLES_PER_SEC=550000000
CONFIG_THREAD_NAME=y
CONFIG_THREAD_MAX_NAME_LEN=32
CONFIG_SCHED_SCALABLE=y
CONFIG_THREAD_STACK_INFO=y
`;

  const layoutWithName = resolveZephyrKernelLayout({
    offsetsH: offsetsHWithName,
    dotConfig: dotConfigWithName,
  });

  assert.equal(layoutWithName.threadStateOffset, 0x14);
  assert.equal(layoutWithName.threadNextOffset, 0x88);
  assert.equal(layoutWithName.threadNameOffset, 0x8c);
  assert.equal(layoutWithName.threadNameMaxLen, 32);
  assert.equal(layoutWithName.threadStackInfoOffset, 0xac);
  assert.equal(layoutWithName.cpuFreqHz, 550_000_000);
});

// ==================== 2. Mode A: 零改动 Zephyr 内核 SWD 实时剖析 ====================

test('Mode A (swd-kernel): 线程切换、自校准、0xAA 栈水位、ICSR 中断、DWT_PCSR 热点与 Watch Counter 端到端', async () => {
  const KERNEL_ADDR = 0x20000100;
  const CALIBRATED_THREADS_OFF = 0x48; // 刻意偏离默认 0x28，验证运行时自校准

  const TH_PID = 0x20001000;
  const TH_MAIN = 0x20001200;
  const TH_IDLE = 0x20001400;

  const STACK_PID = 0x20002000;
  const STACK_MAIN = 0x20003000;
  const STACK_IDLE = 0x20004000;

  const WATCH_RPM_ADDR = 0x20000800;
  const WATCH_ERR_ADDR = 0x20000804;

  const SCB_ICSR = 0xe000ed04;
  const DWT_PCSR = 0xe000101c;
  const DHCSR = 0xe000edf0;

  const threadCycle = [TH_PID, TH_PID, TH_MAIN, TH_IDLE, TH_PID, TH_MAIN];
  const icsrCycle = [0, 15, 0, 16 + 20, 0, 16 + 20]; // 15=SysTick, 36=CAN1_RX0
  const pcsrCycle = [0x08001010, 0x08001024, 0x08001210, 0x08001408, 0x08001030, 0x08001220];

  let step = 0;
  let injectedErrors = 0;

  const transport = new VirtualCortexMTransport(0x20000000, 64 * 1024, (addr) => {
    if (addr === KERNEL_ADDR + 0x8) {
      // 模拟 2 次偶发 SWD 瞬态异常，验证容错不中断录制
      if (step === 3 && injectedErrors < 2) {
        injectedErrors++;
        throw new Error('SWD AP_WAIT transient');
      }
      const idx = step % threadCycle.length;
      transport.writeU32(KERNEL_ADDR + 0x8, threadCycle[idx]);
      transport.writeU32(SCB_ICSR, icsrCycle[idx]);
      transport.writeU32(DWT_PCSR, pcsrCycle[idx]);
      transport.writeF32(WATCH_RPM_ADDR, 1500.5 + idx * 10);
      transport.writeU32(WATCH_ERR_ADDR, (idx - 2) >>> 0);
      step++;
    }
  });

  // 配置开启 CONFIG_THREAD_NAME=y 的布局：next @ 0x88, name[32] @ 0x8C, stack_info @ 0xAC
  const dotConfig = `
CONFIG_SYS_CLOCK_HW_CYCLES_PER_SEC=168000000
CONFIG_THREAD_NAME=y
CONFIG_THREAD_MAX_NAME_LEN=32
CONFIG_THREAD_STACK_INFO=y
`;

  // 初始化 _kernel：current @ +0x8, idle @ +0xC, threads @ +0x48 (自校准目标)
  transport.writeU32(KERNEL_ADDR + 0x8, TH_PID);
  transport.writeU32(KERNEL_ADDR + 0xc, TH_IDLE);
  transport.writeU32(KERNEL_ADDR + CALIBRATED_THREADS_OFF, TH_PID);

  // 辅助写入 k_thread 节点
  const setupThread = (opts: {
    addr: number;
    prio: number;
    state: number;
    entry: number;
    next: number;
    name?: string;
    stackStart: number;
    stackSize: number;
    stackUnusedBytes: number;
  }) => {
    transport.writeI8(opts.addr + 0x0e, opts.prio);
    transport.writeI8(opts.addr + 0x10, opts.state);
    transport.writeU32(opts.addr + 0x78, opts.entry);
    transport.writeU32(opts.addr + 0x88, opts.next);
    if (opts.name) {
      transport.writeAscii(opts.addr + 0x8c, opts.name, 32);
    }
    transport.writeU32(opts.addr + 0xac, opts.stackStart);
    transport.writeU32(opts.addr + 0xb0, opts.stackSize);

    // 填充栈：低地址 stackUnusedBytes 为 0xAA，高地址为已使用数据 0x55
    const buf = new Uint8Array(opts.stackSize);
    buf.fill(0x55);
    buf.fill(0xaa, 0, opts.stackUnusedBytes);
    transport.writeBytes(opts.stackStart, buf);
  };

  setupThread({
    addr: TH_PID,
    prio: 2,
    state: 0x80,
    entry: 0x08001001,
    next: TH_MAIN,
    name: 'pid_ctrl',
    stackStart: STACK_PID,
    stackSize: 1024,
    stackUnusedBytes: 640, // 已用 384B (37.5%)
  });
  setupThread({
    addr: TH_MAIN,
    prio: 0,
    state: 0x80,
    entry: 0x08001201,
    next: TH_IDLE,
    // 不写 k_thread.name[]，测试通过 ELF 对象符号 z_main_thread 命名
    stackStart: STACK_MAIN,
    stackSize: 2048,
    stackUnusedBytes: 1024, // 已用 1024B (50.0%)
  });
  setupThread({
    addr: TH_IDLE,
    prio: 15,
    state: 0x80,
    entry: 0x08001401,
    next: 0,
    // 不写 name 且不给对象符号，测试通过 entry.pEntry 函数符号 idle_loop 命名
    stackStart: STACK_IDLE,
    stackSize: 512,
    stackUnusedBytes: 400, // 已用 112B (21.9%)
  });

  const symbols: SwdElfSymbol[] = [
    { name: '_kernel', address: KERNEL_ADDR, size: 128, type: 'object' },
    { name: 'z_main_thread', address: TH_MAIN, size: 200, type: 'object' },
    { name: 'pid_compute', address: 0x08001000, size: 0x100, type: 'function' },
    { name: 'can_rx_handler', address: 0x08001200, size: 0x100, type: 'function' },
    { name: 'idle_loop', address: 0x08001400, size: 0x80, type: 'function' },
  ];

  let progressCalls = 0;
  const result = await runSwdTraceCapture({
    mode: 'swd-kernel',
    transport,
    board: 'robomaster_board_c',
    durationMs: 60,
    symbols,
    dotConfig,
    isrNameMap: { 20: 'CAN1_RX0' },
    sramRanges: [{ start: 0x20000000, end: 0x20010000 }],
    watchSymbols: [
      { name: 'g_motor_rpm', address: WATCH_RPM_ADDR, type: 'f32' },
      { name: 'g_err_cnt', address: WATCH_ERR_ADDR, type: 'i32' },
    ],
    onProgress: () => {
      progressCalls++;
    },
  });

  // 1) 非停核硬红线：绝不写入 DHCSR
  assert.equal(transport.writtenRegs.has(DHCSR), false, '绝对禁止写入 DHCSR 暂停 CPU');
  // 2) 自动使能 DEMCR.TRCENA 与 DWT_CTRL.PCSAMPLEENA
  assert.ok(((transport.regs.get(0xe000edfc) ?? 0) & (1 << 24)) !== 0, '应使能 DEMCR.TRCENA');
  assert.ok(((transport.regs.get(0xe0001000) ?? 0) & (1 << 12)) !== 0, '应使能 DWT_CTRL.PCSAMPLEENA');

  // 3) 校验线程发现、优先级命名与 0xAA 栈水位
  assert.equal(result.mode, 'swd-kernel');
  assert.equal(result.threads.length, 3);
  const pidTh = result.threads.find((t) => t.name === 'pid_ctrl');
  const mainTh = result.threads.find((t) => t.name === 'z_main_thread');
  const idleTh = result.threads.find((t) => t.name === 'idle_loop');
  assert.ok(pidTh && mainTh && idleTh, `线程命名未按预期解析: ${JSON.stringify(result.threads)}`);
  assert.equal(pidTh.stackSize, 1024);
  assert.equal(pidTh.stackUsedBytes, 384);
  assert.equal(pidTh.stackPeakPercent, 37.5);
  assert.equal(mainTh.stackSize, 2048);
  assert.equal(mainTh.stackUsedBytes, 1024);
  assert.equal(mainTh.stackPeakPercent, 50);
  assert.equal(idleTh.stackUsedBytes, 112);

  // 4) 校验 IRQ 解码
  const sysTick = result.irqs.find((q) => q.irqNum === 15);
  const canIrq = result.irqs.find((q) => q.irqNum === 36);
  assert.equal(sysTick?.name, 'SysTick');
  assert.equal(canIrq?.name, 'CAN1_RX0');
  assert.ok((canIrq?.samples ?? 0) > 0);

  // 5) 校验 DWT_PCSR 热点归类
  const hotspotNames = new Set(result.hotspots.map((h) => h.symbol));
  assert.ok(hotspotNames.has('pid_compute'), '热点应包含 pid_compute');
  assert.ok(hotspotNames.has('can_rx_handler'), '热点应包含 can_rx_handler');

  // 6) 校验自校准日志与瞬态恢复日志
  assert.ok(result.notes.some((n) => n.includes('自校准') && n.includes('0x48')));
  assert.ok(result.notes.some((n) => n.includes('瞬态 SWD 读取异常')));
  assert.ok(progressCalls >= 1);

  // 7) 校验合法 Perfetto .pftrace 二进制输出
  const packets = assertValidPerfettoBytes(result.pftrace);
  assert.ok(packets >= 5, `期望 >=5 个 TracePacket，实际 ${packets}`);
  const traceText = Buffer.from(result.pftrace).toString('latin1');
  assert.ok(traceText.includes('pid_ctrl'), 'pftrace 应包含线程名 pid_ctrl');
  assert.ok(traceText.includes('Stack: pid_ctrl (Bytes)'), 'pftrace 应包含栈水位 Counter 轨');
  assert.ok(traceText.includes('Watch: g_motor_rpm'), 'pftrace 应包含同轴 Watch Counter 轨');
  assert.ok(traceText.includes('CAN1_RX0'), 'pftrace 应包含外设中断名 CAN1_RX0');
});

// ==================== 3. Mode B: Mambo Ring 魔数定位、CYCCNT 32 位回绕与嵌套火焰图 ====================

test('Mode B (mambo-ring): SRAM 魔数定位、32 位 CYCCNT 回绕展开、嵌套 BEGIN/END 与浮点 Counter', async () => {
  const RING_ADDR = 0x20002400;
  const CAPACITY = 16;
  const MAX_STRINGS = 8;
  const STR_LEN = 24;
  const CPU_HZ = 168_000_000;
  const STRINGS_ADDR = RING_ADDR + 0x28;
  const EVENTS_ADDR = STRINGS_ADDR + MAX_STRINGS * STR_LEN;

  let pollRounds = 0;
  let extraAppended = false;

  const writeRingEvent = (
    tr: VirtualCortexMTransport,
    slotIdx: number,
    cyccnt: number,
    type: number,
    strId: number,
    valueU32: number
  ) => {
    const base = EVENTS_ADDR + (slotIdx & (CAPACITY - 1)) * 16;
    tr.writeU32(base + 0, cyccnt);
    tr.writeU16(base + 4, type);
    tr.writeU16(base + 6, strId);
    tr.writeU32(base + 8, valueU32);
    tr.writeU32(base + 12, 0);
  };

  const transport = new VirtualCortexMTransport(0x20000000, 32 * 1024, (addr) => {
    if (addr === RING_ADDR + 0x18) {
      pollRounds++;
      // 第二轮轮询时动态追加一对新事件，验证增量采集与新字符串同步
      if (pollRounds === 2 && !extraAppended) {
        extraAppended = true;
        transport.writeAscii(STRINGS_ADDR + 5 * STR_LEN, 'can_tx', STR_LEN);
        writeRingEvent(transport, 7, 0x00002000, 1, 5, 0); // BEGIN can_tx
        writeRingEvent(transport, 8, 0x00002800, 2, 5, 0); // END can_tx
        transport.writeU32(RING_ADDR + 0x24, 6); // str_count = 6
        transport.writeU32(RING_ADDR + 0x18, 9); // write_idx = 9
      }
    }
  });

  // 写入 mambo_trace_ring_t 头
  transport.writeU32(RING_ADDR + 0x00, MAMBO_TRACE_MAGIC);
  transport.writeU32(RING_ADDR + 0x04, 1); // version
  transport.writeU32(RING_ADDR + 0x08, CPU_HZ);
  transport.writeU32(RING_ADDR + 0x0c, CAPACITY);
  transport.writeU32(RING_ADDR + 0x10, MAX_STRINGS);
  transport.writeU32(RING_ADDR + 0x14, STR_LEN);
  transport.writeU32(RING_ADDR + 0x18, 7); // 初始 write_idx = 7
  transport.writeU32(RING_ADDR + 0x1c, 0); // read_idx
  transport.writeU32(RING_ADDR + 0x20, 0); // dropped
  transport.writeU32(RING_ADDR + 0x24, 5); // str_count = 5

  // 写入字符串表
  const initialNames = ['chassis_loop', 'pid_step', 'imu_sync', 'pwm_out', 'yaw_deg'];
  initialNames.forEach((name, idx) => {
    transport.writeAscii(STRINGS_ADDR + idx * STR_LEN, name, STR_LEN);
  });

  // 构造 IEEE-754 float 45.25f 位模式 (0x42350000)
  const f32Buf = new ArrayBuffer(4);
  new DataView(f32Buf).setFloat32(0, 45.25, true);
  const yawBits = new DataView(f32Buf).getUint32(0, true);

  // 写入跨越 32 位 CYCCNT 回绕边界 (0xFFFFF000 -> 0x00001800) 的 7 条事件
  writeRingEvent(transport, 0, 0xfffff000, 1, 0, 0); // BEGIN chassis_loop
  writeRingEvent(transport, 1, 0xfffff800, 1, 1, 0); // BEGIN pid_step (嵌套)
  writeRingEvent(transport, 2, 0x00000100, 4, 3, (-1250) >>> 0); // COUNTER_I32 pwm_out = -1250
  writeRingEvent(transport, 3, 0x00000800, 5, 4, yawBits); // COUNTER_F32 yaw_deg = 45.25f
  writeRingEvent(transport, 4, 0x00001000, 2, 1, 0); // END pid_step
  writeRingEvent(transport, 5, 0x00001200, 3, 2, 15); // INSTANT imu_sync @ SysTick (15)
  writeRingEvent(transport, 6, 0x00001800, 2, 0, 0); // END chassis_loop

  // 不传符号表，强制走 SRAM 魔数扫描定位
  const result = await runSwdTraceCapture({
    mode: 'mambo-ring',
    transport,
    board: 'robomaster_board_c',
    durationMs: 40,
    sramRanges: [{ start: 0x20000000, end: 0x20008000 }],
  });

  assert.equal(result.mode, 'mambo-ring');
  assert.equal(result.sampleCount, 9, `期望采集 9 条事件（7 初始 + 2 增量），实际 ${result.sampleCount}`);
  assert.equal(result.droppedCount, 0);
  assert.equal(transport.readU32Sync(RING_ADDR + 0x1c), 9, '应回写 read_idx = 9');
  assert.ok(result.notes.some((n) => n.includes('魔数扫描') && n.includes('20002400')));

  const hotspotNames = new Set(result.hotspots.map((h) => h.symbol));
  assert.ok(hotspotNames.has('chassis_loop'));
  assert.ok(hotspotNames.has('pid_step'));
  assert.ok(hotspotNames.has('can_tx'));
  assert.equal(result.irqs.find((q) => q.irqNum === 15)?.name, 'SysTick');

  const packets = assertValidPerfettoBytes(result.pftrace);
  assert.ok(packets >= 5);
  const traceText = Buffer.from(result.pftrace).toString('latin1');
  assert.ok(traceText.includes('chassis_loop'));
  assert.ok(traceText.includes('pid_step'));
  assert.ok(traceText.includes('can_tx'));
  assert.ok(traceText.includes('Counter: yaw_deg'));
  assert.ok(traceText.includes('Counter: pwm_out'));
});

// ==================== 4. Mode C: SEGGER RTT SystemView 采集 ====================

test('Mode C (sysview-rtt): _SEGGER_RTT 魔数扫描、环形回绕读取与 SystemViewStreamDecoder 端到端', async () => {
  const RTT_ADDR = 0x20003000;
  const NAME0_ADDR = 0x20003200;
  const NAME1_ADDR = 0x20003220;
  const UP0_BUF_ADDR = 0x20003400;
  const UP1_BUF_ADDR = 0x20003800;
  const UP1_BUF_SIZE = 128;

  const transport = new VirtualCortexMTransport(0x20000000, 32 * 1024);

  // 写入 _SEGGER_RTT 控制块头："SEGGER RTT\0\0\0\0\0\0", MaxUp=2, MaxDown=2
  transport.writeAscii(RTT_ADDR, 'SEGGER RTT', 16);
  transport.writeU32(RTT_ADDR + 16, 2);
  transport.writeU32(RTT_ADDR + 20, 2);

  // Up#0: "Terminal"
  transport.writeAscii(NAME0_ADDR, 'Terminal', 16);
  const up0 = RTT_ADDR + 24;
  transport.writeU32(up0 + 0, NAME0_ADDR);
  transport.writeU32(up0 + 4, UP0_BUF_ADDR);
  transport.writeU32(up0 + 8, 64);
  transport.writeU32(up0 + 12, 0);
  transport.writeU32(up0 + 16, 0);
  transport.writeU32(up0 + 20, 0);

  // 构造严格符合 SEGGER SystemView 官方 V2/V3 二进制协议的事件流：
  // 10B Sync + INIT(24, 带长度前缀) + SYSDESC(14) + TASK_INFO(9) + TASK_START_EXEC(4) + ISR_ENTER(2) + ISR_EXIT(3) + IDLE(17)
  const initPayload = [
    ...encodeUleb128(168_000_000),
    ...encodeUleb128(168_000_000),
    ...encodeUleb128(0x20000000),
    ...encodeUleb128(0),
  ];
  const svStream = new Uint8Array([
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, // 10-byte sync
    24, ...encodeUleb128(initPayload.length), ...initPayload, ...encodeUleb128(100), // INIT
    14, ...encodeSysViewString('N=MamboApp,O=Zephyr,I#15=SysTick,I#36=CAN1_RX0'), ...encodeUleb128(50), // SYSDESC
    9, ...encodeUleb128(0x100), ...encodeUleb128(2), ...encodeSysViewString('gimbal_task'), ...encodeUleb128(200), // TASK_INFO
    4, ...encodeUleb128(0x100), ...encodeUleb128(500), // TASK_START_EXEC
    2, ...encodeUleb128(36), ...encodeUleb128(300), // ISR_ENTER (CAN1_RX0)
    3, ...encodeUleb128(150), // ISR_EXIT
    17, ...encodeUleb128(400), // IDLE
  ]);

  // 故意安排从 RdOff = 100 写入导致环形回绕（WrOff < RdOff）
  const initialRdOff = 100;
  let wrOff = initialRdOff;
  for (let i = 0; i < svStream.length; i++) {
    transport.sram[(UP1_BUF_ADDR - 0x20000000) + wrOff] = svStream[i];
    wrOff = (wrOff + 1) % UP1_BUF_SIZE;
  }
  assert.ok(wrOff < initialRdOff, '测试前置条件：应发生 RTT 环形缓冲区写回绕');

  // Up#1: "SysView"
  transport.writeAscii(NAME1_ADDR, 'SysView', 16);
  const up1 = RTT_ADDR + 24 + 24;
  transport.writeU32(up1 + 0, NAME1_ADDR);
  transport.writeU32(up1 + 4, UP1_BUF_ADDR);
  transport.writeU32(up1 + 8, UP1_BUF_SIZE);
  transport.writeU32(up1 + 12, wrOff);
  transport.writeU32(up1 + 16, initialRdOff);
  transport.writeU32(up1 + 20, 0);

  const result = await runSwdTraceCapture({
    mode: 'sysview-rtt',
    transport,
    board: 'robomaster_board_c',
    durationMs: 35,
    cpuFreqHz: 168_000_000,
    sramRanges: [{ start: 0x20000000, end: 0x20008000 }],
  });

  assert.equal(result.mode, 'sysview-rtt');
  assert.ok(result.sampleCount >= 1, '应至少消费 1 批 RTT 数据块');
  assert.equal(result.eventCount, 7, `期望解码 7 条 SystemView 事件，实际 ${result.eventCount}`);
  assert.equal(transport.readU32Sync(up1 + 16), wrOff, '消费完成后应回写 RdOff === WrOff');
  assert.ok(result.notes.some((n) => n.includes('魔数扫描') && n.includes('20003000')));
  assert.ok(result.notes.some((n) => n.includes('SysView')));
  const gimbalTh = result.threads.find((th) => th.name === 'gimbal_task');
  assert.ok(gimbalTh, `应解码出任务 gimbal_task，实际 threads=${JSON.stringify(result.threads)}`);
  assert.equal(gimbalTh.priority, 2);
  assert.ok(result.irqs.some((q) => q.irqNum === 36 && q.name === 'CAN1_RX0'), '应解码出 CAN1_RX0 中断名');

  const packets = assertValidPerfettoBytes(result.pftrace);
  assert.ok(packets >= 4, `期望 >=4 个 TracePacket，实际 ${packets}`);
  const traceText = Buffer.from(result.pftrace).toString('latin1');
  assert.ok(traceText.includes('gimbal_task'), 'pftrace 应包含解码后的任务名 gimbal_task');
  assert.ok(traceText.includes('CAN1_RX0'), 'pftrace 应包含解码后的中断名 CAN1_RX0');
});

test('Mode C (sysview-rtt): RTT Down 通道自动握手与 Zephyr _sw_isr_table 驱动 ISR 名称反解', async () => {
  const RTT_ADDR = 0x20003000;
  const NAME1_ADDR = 0x20003220;
  const UP1_BUF_ADDR = 0x20003400;
  const DOWN1_BUF_ADDR = 0x20003600;
  const SW_ISR_TABLE_ADDR = 0x20004000;
  const transport = new VirtualCortexMTransport(0x20000000, 32 * 1024);

  transport.writeAscii(RTT_ADDR, 'SEGGER RTT', 16);
  transport.writeU32(RTT_ADDR + 16, 2); // MaxUp=2
  transport.writeU32(RTT_ADDR + 20, 2); // MaxDown=2
  transport.writeAscii(NAME1_ADDR, 'SysView', 16);

  // _sw_isr_table[10] (对应 Cortex-M irqId = 16 + 10 = 26, STM32 EXTI4) -> stm32_exti_isr @ 0x08005401
  transport.writeU32(SW_ISR_TABLE_ADDR + 10 * 8 + 0, 0);
  transport.writeU32(SW_ISR_TABLE_ADDR + 10 * 8 + 4, 0x08005401);

  // SystemView 流：不写 SYSDESC 中的 I#26，验证 _sw_isr_table 自动反解与 ISR->线程唤醒因果
  const svStream = new Uint8Array([
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    9, ...encodeUleb128(0x100), ...encodeUleb128(1), ...encodeSysViewString('imu_workq'), ...encodeUleb128(10),
    2, ...encodeUleb128(26), ...encodeUleb128(100), // ISR_ENTER(26)
    6, ...encodeUleb128(0x100), ...encodeUleb128(50), // TASK_START_READY(imu_workq)
    18, ...encodeUleb128(50), // ISR_TO_SCHEDULER
    4, ...encodeUleb128(0x100), ...encodeUleb128(100), // TASK_START_EXEC(imu_workq)
    17, ...encodeUleb128(500), // IDLE
  ]);
  for (let i = 0; i < svStream.length; i++) {
    transport.sram[(UP1_BUF_ADDR - 0x20000000) + i] = svStream[i];
  }

  // Up#1 ("SysView")
  const up1 = RTT_ADDR + 24 + 24;
  transport.writeU32(up1 + 0, NAME1_ADDR);
  transport.writeU32(up1 + 4, UP1_BUF_ADDR);
  transport.writeU32(up1 + 8, 256);
  transport.writeU32(up1 + 12, svStream.length);
  transport.writeU32(up1 + 16, 0);

  // Down#1 ("SysView") 位于 aUp[0..1] 之后: RTT_ADDR + 24 + 2*24 + 1*24
  const down1 = RTT_ADDR + 24 + 2 * 24 + 24;
  transport.writeU32(down1 + 0, NAME1_ADDR);
  transport.writeU32(down1 + 4, DOWN1_BUF_ADDR);
  transport.writeU32(down1 + 8, 32);
  transport.writeU32(down1 + 12, 0);
  transport.writeU32(down1 + 16, 0);

  const result = await runSwdTraceCapture({
    mode: 'sysview-rtt',
    transport,
    board: 'robomaster_board_c',
    durationMs: 30,
    cpuFreqHz: 168_000_000,
    symbols: [
      { name: '_SEGGER_RTT', address: RTT_ADDR, size: 120, type: 'object' },
      { name: '_sw_isr_table', address: SW_ISR_TABLE_ADDR, size: 64 * 8, type: 'object' },
      { name: 'stm32_exti_isr', address: 0x08005400, size: 0x80, type: 'function' },
    ],
  });

  // 1) 验证 RTT Down Channel 写入了 STOP(0x02), START(0x01), GET_SYSDESC(0x05), GET_TASKLIST(0x04) 及收尾 STOP(0x02)
  assert.equal(transport.readU32Sync(down1 + 12), 5);
  const downOff = DOWN1_BUF_ADDR - 0x20000000;
  assert.deepEqual(Array.from(transport.sram.subarray(downOff, downOff + 5)), [0x02, 0x01, 0x05, 0x04, 0x02]);

  // 2) 验证 _sw_isr_table 反解出真实驱动名且带真实命中次数与 CPU 占比
  const extiIrq = result.irqs.find((q) => q.irqNum === 26);
  assert.ok(extiIrq, `应解析出 irqNum=26，实际=${JSON.stringify(result.irqs)}`);
  assert.equal(extiIrq.name, 'IRQ#26 (stm32_exti_isr)');
  assert.equal(extiIrq.samples, 1);

  const imuTh = result.threads.find((t) => t.name === 'imu_workq');
  assert.ok(imuTh && imuTh.cpuPercent > 0, `应统计 imu_workq 真实 CPU%，实际=${JSON.stringify(result.threads)}`);

  const traceText = Buffer.from(result.pftrace).toString('latin1');
  assert.ok(traceText.includes('IRQ#26 (stm32_exti_isr)'));
  assert.ok(traceText.includes('woken_by'));
});

// ==================== 5. AbortSignal 提前取消与资源安全性 ====================

test('AbortSignal 可在长录制期间立即优雅中止并保留合法 .pftrace', async () => {
  const RING_ADDR = 0x20001000;
  const transport = new VirtualCortexMTransport(0x20000000, 16 * 1024);
  transport.writeU32(RING_ADDR + 0x00, MAMBO_TRACE_MAGIC);
  transport.writeU32(RING_ADDR + 0x04, 1);
  transport.writeU32(RING_ADDR + 0x08, 168_000_000);
  transport.writeU32(RING_ADDR + 0x0c, 16);
  transport.writeU32(RING_ADDR + 0x10, 8);
  transport.writeU32(RING_ADDR + 0x14, 24);
  transport.writeU32(RING_ADDR + 0x18, 0);
  transport.writeU32(RING_ADDR + 0x24, 0);

  const controller = new AbortController();
  setTimeout(() => controller.abort(), 25);

  const t0 = performance.now();
  const res = await runSwdTraceCapture({
    mode: 'mambo-ring',
    transport,
    board: 'robomaster_board_c',
    durationMs: 10_000,
    symbols: [{ name: '__mambo_trace_ring', address: RING_ADDR, size: 512, type: 'object' }],
    signal: controller.signal,
  });
  const elapsed = performance.now() - t0;

  assert.ok(elapsed < 1000, `AbortSignal 应快速终止，实际耗时 ${elapsed.toFixed(1)}ms`);
  assertValidPerfettoBytes(res.pftrace);
});

test('Mode B (mambo-ring): 忽略录制前历史丢包并在窗口环形溢出时自动闭合火焰图切片', async () => {
  const RING_ADDR = 0x20002800;
  const CAPACITY = 8;
  const MAX_STRINGS = 4;
  const STR_LEN = 24;
  const CPU_HZ = 168_000_000;
  const STRINGS_ADDR = RING_ADDR + 0x28;
  const EVENTS_ADDR = STRINGS_ADDR + MAX_STRINGS * STR_LEN;

  const writeRingEvent = (
    tr: VirtualCortexMTransport,
    slotIdx: number,
    cyccnt: number,
    type: number,
    strId: number,
    valueU32: number
  ) => {
    const base = EVENTS_ADDR + (slotIdx & (CAPACITY - 1)) * 16;
    tr.writeU32(base + 0, cyccnt);
    tr.writeU16(base + 4, type);
    tr.writeU16(base + 6, strId);
    tr.writeU32(base + 8, valueU32);
    tr.writeU32(base + 12, 0);
  };

  // 场景 1：MCU 已上电跑几十秒（write_idx = 316180, dropped = 315156），点录制后仅产生 2 条正常事件，丢包应为 0
  let poll1 = 0;
  const trPreHistory = new VirtualCortexMTransport(0x20000000, 32 * 1024, (addr) => {
    if (addr === RING_ADDR + 0x18) {
      poll1++;
      // poll1 === 1 是启动时刷新 baselineDropped；poll1 === 2 时写入录制窗口内的 2 条新事件
      if (poll1 === 2) {
        writeRingEvent(trPreHistory, 316180, 100_000, 1, 0, 0); // BEGIN ctrl_loop
        writeRingEvent(trPreHistory, 316181, 108_400, 2, 0, 0); // END ctrl_loop
        trPreHistory.writeU32(RING_ADDR + 0x18, 316182);
      }
    }
  });
  trPreHistory.writeU32(RING_ADDR + 0x00, MAMBO_TRACE_MAGIC);
  trPreHistory.writeU32(RING_ADDR + 0x04, 1);
  trPreHistory.writeU32(RING_ADDR + 0x08, CPU_HZ);
  trPreHistory.writeU32(RING_ADDR + 0x0c, CAPACITY);
  trPreHistory.writeU32(RING_ADDR + 0x10, MAX_STRINGS);
  trPreHistory.writeU32(RING_ADDR + 0x14, STR_LEN);
  trPreHistory.writeU32(RING_ADDR + 0x18, 316180);
  trPreHistory.writeU32(RING_ADDR + 0x1c, 1024);
  trPreHistory.writeU32(RING_ADDR + 0x20, 315156); // 录制前历史丢包
  trPreHistory.writeU32(RING_ADDR + 0x24, 1);
  trPreHistory.writeAscii(STRINGS_ADDR, 'ctrl_loop', STR_LEN);

  const resClean = await runSwdTraceCapture({
    mode: 'mambo-ring',
    transport: trPreHistory,
    board: 'robomaster_board_c',
    durationMs: 35,
    symbols: [{ name: '__mambo_trace_ring', address: RING_ADDR, size: 512, type: 'object' }],
  });
  assert.equal(resClean.droppedCount, 0, '录制前的历史 dropped 绝不应算入本次录制丢包');
  assert.equal(resClean.sampleCount, 2, '应仅采集录制启动后的 2 条新事件');
  assert.equal(trPreHistory.readU32Sync(RING_ADDR + 0x1c), 316182, '应将 read_idx 同步追平');

  // 场景 2：录制窗口内先读到一个未闭合 BEGIN，随后发生环形缓冲溢出跳跃 (delta > capacity)，必须自动闭合旧栈再继续
  let poll2 = 0;
  const trOverrun = new VirtualCortexMTransport(0x20000000, 32 * 1024, (addr) => {
    if (addr === RING_ADDR + 0x18) {
      poll2++;
      if (poll2 === 2) {
        // 先写入一条未闭合 BEGIN
        writeRingEvent(trOverrun, 100, 10_000, 1, 0, 0); // BEGIN outer_task (未闭合)
        trOverrun.writeU32(RING_ADDR + 0x18, 101);
      } else if (poll2 === 3) {
        // 突发跳跃 12 条（> capacity=8），触发 4 条窗口溢出，并写入新的一对闭合事件
        for (let k = 105; k < 113; k++) {
          const isEnd = (k - 105) % 2 === 1;
          writeRingEvent(trOverrun, k, 20_000 + (k - 105) * 1000, isEnd ? 2 : 1, 1, 0);
        }
        trOverrun.writeU32(RING_ADDR + 0x18, 113);
      }
    }
  });
  trOverrun.writeU32(RING_ADDR + 0x00, MAMBO_TRACE_MAGIC);
  trOverrun.writeU32(RING_ADDR + 0x04, 1);
  trOverrun.writeU32(RING_ADDR + 0x08, CPU_HZ);
  trOverrun.writeU32(RING_ADDR + 0x0c, CAPACITY);
  trOverrun.writeU32(RING_ADDR + 0x10, MAX_STRINGS);
  trOverrun.writeU32(RING_ADDR + 0x14, STR_LEN);
  trOverrun.writeU32(RING_ADDR + 0x18, 100);
  trOverrun.writeU32(RING_ADDR + 0x1c, 0);
  trOverrun.writeU32(RING_ADDR + 0x20, 999);
  trOverrun.writeU32(RING_ADDR + 0x24, 2);
  trOverrun.writeAscii(STRINGS_ADDR, 'outer_task', STR_LEN);
  trOverrun.writeAscii(STRINGS_ADDR + STR_LEN, 'inner_job', STR_LEN);

  const resOverrun = await runSwdTraceCapture({
    mode: 'mambo-ring',
    transport: trOverrun,
    board: 'robomaster_board_c',
    durationMs: 40,
    symbols: [{ name: '__mambo_trace_ring', address: RING_ADDR, size: 512, type: 'object' }],
  });
  assert.equal(resOverrun.droppedCount, 4, '应精确统计窗口内溢出 12 - 8 = 4 条，不含录制前 999');
  assertValidPerfettoBytes(resOverrun.pftrace);
  // 校验 pftrace 中 outer_task 与 inner_job 均有对应切片（未因溢出崩溃或缺失闭合）
  const traceText = Buffer.from(resOverrun.pftrace).toString('latin1');
  assert.ok(traceText.includes('outer_task'));
  assert.ok(traceText.includes('inner_job'));
});

// ==================== 6. mambo_trace.h GCC C99/C11 零警告语法验证 ====================

test('include/ares/trace/mambo_trace.h 通过 gcc -fsyntax-only -Wall -Wextra -Werror', (t) => {
  const headerPath = path.join(REPO_ROOT, 'include/ares/trace/mambo_trace.h');
  const includeDir = path.join(REPO_ROOT, 'include');
  assert.ok(fs.existsSync(headerPath), `缺少头文件 ${headerPath}`);

  let hasGcc = false;
  try {
    execFileSync('gcc', ['--version'], { stdio: 'ignore' });
    hasGcc = true;
  } catch {
    hasGcc = false;
  }
  if (!hasGcc) {
    t.skip('当前宿主环境未安装 gcc（请在 WSL/Linux 中运行以执行 C99/C11 语法检查）');
    return;
  }

  for (const std of ['c99', 'c11']) {
    execFileSync(
      'gcc',
      [`-std=${std}`, '-Wall', '-Wextra', '-Werror', '-x', 'c', '-fsyntax-only', `-I${includeDir}`, headerPath],
      { stdio: 'pipe' }
    );
  }
});
