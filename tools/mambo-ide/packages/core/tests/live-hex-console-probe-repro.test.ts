// SPDX-License-Identifier: Apache-2.0
import assert from 'node:assert/strict';
import test from 'node:test';

import type { SwdElfSymbol, SwdTraceTransport } from '../src/swd-profiler.ts';
import {
  LIVE_WATCH_MAX_HISTORY,
  LiveWatchEngine,
  coalesceWatchReadClusters,
  decodeWatchValue,
  encodeWatchValue,
  resolveWatchExpression,
} from '../src/live-watch.ts';
import {
  MAX_HEX_MEMORY_PAGE_BYTES,
  decodeSelectionAt,
  getBoardMemoryPresets,
  readMemoryPage,
  writeMemoryBytes,
} from '../src/hex-memory.ts';
import {
  TargetConsoleBuffer,
  parseAnsiLine,
  parseZephyrLogLine,
  readRttConsoleUp,
  stripAnsiAndControl,
  writeRttConsoleDown,
} from '../src/target-console.ts';
import {
  ProbeRegistry,
  formatProbeLabel,
  type DetectedProbeInput,
} from '../src/probe-registry.ts';
import {
  MAX_REPRO_URL_PARAM_BYTES,
  createReproBundle,
  decodeReproFromUrlParam,
  encodeReproToUrlParam,
  parseAndVerifyReproBundle,
  summarizeReproBundle,
} from '../src/repro-bundle.ts';
import {
  HW_BRIDGE_CHANNEL,
  ST_VENDOR_ID,
  WebUsbStLinkDriver,
  listAuthorizedStLinkDevices,
  type UsbDeviceLike,
} from '../src/webusb-stlink.ts';
import {
  DAP_INFO_ID_FW_VER,
  DAP_INFO_ID_PRODUCT,
  DAP_INFO_ID_SERIAL,
  WebHidCmsisDapDriver,
  listAuthorizedCmsisDapDevices,
  requestCmsisDapHidDevice,
  type HidDeviceLike,
  type HidInputReportEventLike,
} from '../src/webhid-cmsis-dap.ts';

// ==================== Mock SWD 内存与外设模拟器 ====================

const DHCSR_ADDR = 0xe000edf0;

class MockSwdMemoryTransport implements SwdTraceTransport {
  readonly probeName = 'MockSWD-LiveTest';
  readonly sramBase: number;
  readonly sram: Uint8Array;
  readonly peripheralRegs = new Map<number, number>();
  readonly readMemoryCalls: Array<{ addr: number; length: number }> = [];
  readonly readMem32Calls: number[] = [];
  readonly writeMem32Calls: Array<{ addr: number; value: number }> = [];
  public failNextReadError: Error | null = null;
  public readDelayMs = 0;

  constructor(sramBase = 0x20000000, sramSize = 64 * 1024) {
    this.sramBase = sramBase >>> 0;
    this.sram = new Uint8Array(sramSize);
  }

  public setBytes(addr: number, data: Uint8Array): void {
    const off = (addr >>> 0) - this.sramBase;
    assert.ok(off >= 0 && off + data.byteLength <= this.sram.byteLength, 'mock SRAM 写入越界');
    this.sram.set(data, off);
  }

  public getBytes(addr: number, length: number): Uint8Array {
    const off = (addr >>> 0) - this.sramBase;
    assert.ok(off >= 0 && off + length <= this.sram.byteLength, 'mock SRAM 读取越界');
    return this.sram.slice(off, off + length);
  }

  public setU32(addr: number, value: number): void {
    const a = addr >>> 0;
    if (a >= this.sramBase && a + 4 <= this.sramBase + this.sram.byteLength) {
      const off = a - this.sramBase;
      new DataView(this.sram.buffer, this.sram.byteOffset + off, 4).setUint32(0, value >>> 0, true);
      return;
    }
    this.peripheralRegs.set(a, value >>> 0);
  }

  public setF32(addr: number, value: number): void {
    const off = (addr >>> 0) - this.sramBase;
    new DataView(this.sram.buffer, this.sram.byteOffset + off, 4).setFloat32(0, value, true);
  }

  public setF64(addr: number, value: number): void {
    const off = (addr >>> 0) - this.sramBase;
    new DataView(this.sram.buffer, this.sram.byteOffset + off, 8).setFloat64(0, value, true);
  }

  public async readMemory(addr: number, length: number): Promise<Uint8Array> {
    if (this.readDelayMs > 0) {
      await new Promise((r) => setTimeout(r, this.readDelayMs));
    }
    if (this.failNextReadError) {
      const err = this.failNextReadError;
      this.failNextReadError = null;
      throw err;
    }
    const a = addr >>> 0;
    // 严格验证调用方始终以 4 字节对齐方式访问 AHB-AP
    assert.equal(a & 3, 0, `readMemory 地址未 4 字节对齐: 0x${a.toString(16)}`);
    assert.equal(length & 3, 0, `readMemory 长度未 4 字节对齐: ${length}`);
    this.readMemoryCalls.push({ addr: a, length });

    const out = new Uint8Array(length);
    if (a >= this.sramBase && a + length <= this.sramBase + this.sram.byteLength) {
      const off = a - this.sramBase;
      out.set(this.sram.subarray(off, off + length), 0);
      return out;
    }
    const dv = new DataView(out.buffer);
    for (let off = 0; off < length; off += 4) {
      dv.setUint32(off, this.peripheralRegs.get((a + off) >>> 0) ?? 0, true);
    }
    return out;
  }

  public async readMem32(addr: number): Promise<number> {
    const a = addr >>> 0;
    assert.equal(a & 3, 0, `readMem32 地址未 4 字节对齐: 0x${a.toString(16)}`);
    this.readMem32Calls.push(a);
    if (a >= this.sramBase && a + 4 <= this.sramBase + this.sram.byteLength) {
      const off = a - this.sramBase;
      return new DataView(this.sram.buffer, this.sram.byteOffset + off, 4).getUint32(0, true);
    }
    return this.peripheralRegs.get(a) ?? 0;
  }

  public async writeMem32(addr: number, value: number): Promise<void> {
    const a = addr >>> 0;
    assert.equal(a & 3, 0, `writeMem32 地址未 4 字节对齐: 0x${a.toString(16)}`);
    // 绝不允许任何测试中的非停核模块触碰 DHCSR 停核寄存器
    assert.notEqual(a, DHCSR_ADDR, '非停核引擎禁止写入 DHCSR 停核 CPU');
    this.writeMem32Calls.push({ addr: a, value: value >>> 0 });
    this.setU32(a, value >>> 0);
  }

  public async close(): Promise<void> {
    // no-op
  }
}

// ==================== 1. Live Watch 测试（5 项） ====================

test('LiveWatch: resolveWatchExpression 支持全局符号、数组下标、结构体字段与地址偏移', () => {
  const symbols: SwdElfSymbol[] = [
    { name: 'g_imu_hz', address: 0x20001000, size: 4, type: 'object' },
    { name: 'g_flag', address: 0x20001004, size: 1, type: 'object' },
    { name: 'motors', address: 0x20002000, size: 64, type: 'object' },
    { name: 'chassis', address: 0x20003000, size: 32, type: 'object' },
  ];
  const structLayouts = {
    motors: {
      stride: 16,
      fields: [
        { name: 'speed', offset: 0, type: 'i16' as const },
        { name: 'angle', offset: 4, type: 'f32' as const },
        { name: 'enabled', offset: 8, type: 'bool' as const, bitOffset: 2 },
      ],
    },
    chassis: [
      { name: 'pid.kp', offset: 12, type: 'f32' as const },
    ],
  };

  const r1 = resolveWatchExpression('g_imu_hz', symbols, structLayouts);
  assert.equal(r1.address, 0x20001000);
  assert.equal(r1.type, 'u32');
  assert.equal(r1.size, 4);

  const r2 = resolveWatchExpression('(f32)g_imu_hz', symbols, structLayouts);
  assert.equal(r2.address, 0x20001000);
  assert.equal(r2.type, 'f32');
  assert.equal(r2.size, 4);

  const r3 = resolveWatchExpression('g_flag', symbols);
  assert.equal(r3.type, 'u8');
  assert.equal(r3.size, 1);

  const r4 = resolveWatchExpression('motors[2]', symbols, structLayouts);
  assert.equal(r4.address, 0x20002020);

  const r5 = resolveWatchExpression('motors[2].angle', symbols, structLayouts);
  assert.equal(r5.address, 0x20002024);
  assert.equal(r5.type, 'f32');
  assert.equal(r5.size, 4);

  const r6 = resolveWatchExpression('motors[1].enabled', symbols, structLayouts);
  assert.equal(r6.address, 0x20002018);
  assert.equal(r6.type, 'bool');
  assert.equal(r6.bitOffset, 2);

  const r7 = resolveWatchExpression('chassis.pid.kp', symbols, structLayouts);
  assert.equal(r7.address, 0x2000300c);
  assert.equal(r7.type, 'f32');

  const r8 = resolveWatchExpression('0x20001000+8', symbols);
  assert.equal(r8.address, 0x20001008);
  assert.equal(r8.type, 'u32');

  assert.throws(() => resolveWatchExpression('non_existent_var', symbols), /未在 ELF 符号表中找到/);
});

test('LiveWatch: encodeWatchValue 与 decodeWatchValue 全类型小端 IEEE-754 编解码', () => {
  const f32Bytes = encodeWatchValue(123.5, 'f32');
  assert.equal(f32Bytes.byteLength, 4);
  const f32Dec = decodeWatchValue(f32Bytes, 'f32');
  assert.equal(f32Dec.value, 123.5);
  assert.equal(f32Dec.formatted, '123.5');
  assert.equal(f32Dec.rawHex, '0x42f70000');

  const f64Bytes = encodeWatchValue(-3.141592653589793, 'f64');
  assert.equal(f64Bytes.byteLength, 8);
  const f64Dec = decodeWatchValue(f64Bytes, 'f64');
  assert.equal(f64Dec.value, -3.141592653589793);

  const i8Dec = decodeWatchValue(encodeWatchValue(-42, 'i8'), 'i8');
  assert.equal(i8Dec.value, -42);
  assert.equal(i8Dec.formatted, '-42');

  const i16Dec = decodeWatchValue(encodeWatchValue(-12345, 'i16'), 'i16');
  assert.equal(i16Dec.value, -12345);

  const u16Dec = decodeWatchValue(encodeWatchValue(0xabcd, 'u16'), 'u16', { format: 'hex' });
  assert.equal(u16Dec.value, 0xabcd);
  assert.equal(u16Dec.formatted, '0xabcd');

  const hex32Dec = decodeWatchValue(encodeWatchValue(0xdeadbeef, 'hex32'), 'hex32');
  assert.equal(hex32Dec.value, 0xdeadbeef);
  assert.equal(hex32Dec.formatted, '0xdeadbeef');

  const boolBit = decodeWatchValue(new Uint8Array([0b0000_0100]), 'bool', { bitOffset: 2 });
  assert.equal(boolBit.value, true);
  assert.equal(boolBit.numeric, 1);
  assert.equal(boolBit.formatted, 'true');
});

test('LiveWatch: 地址聚类合并 64B 内连续块读、变更标记与 60 点历史截断', async () => {
  const transport = new MockSwdMemoryTransport(0x20000000, 64 * 1024);
  transport.setF32(0x20000100, 1.5);
  transport.setU32(0x20000110, 42);
  transport.setU32(0x20000148, 99); // 与 0x114 相距 52B <= 64B，应并入同一聚类
  transport.setU32(0x20000500, 777); // 远离 > 64B，应单独成为第二个聚类

  const engine = new LiveWatchEngine();
  engine.addEntry({ id: 'a', expression: 'a', address: 0x20000100, type: 'f32' });
  engine.addEntry({ id: 'b', expression: 'b', address: 0x20000110, type: 'u32' });
  engine.addEntry({ id: 'c', expression: 'c', address: 0x20000148, type: 'u32' });
  engine.addEntry({ id: 'far', expression: 'far', address: 0x20000500, type: 'u32' });

  const clusters = coalesceWatchReadClusters(engine.listEntries(), 64);
  assert.equal(clusters.length, 2);
  assert.equal(clusters[0].start, 0x20000100);
  assert.equal(clusters[0].length, 0x4c);
  assert.equal(clusters[1].start, 0x20000500);

  const s1 = await engine.sampleOnce(transport, { nowMs: 1000 });
  // 4 个监视项合并为仅 2 次 SWD 块读
  assert.equal(transport.readMemoryCalls.length, 2);
  assert.equal(s1[0].value, 1.5);
  assert.equal(s1[0].changed, false);
  assert.equal(s1[1].value, 42);
  assert.equal(s1[2].value, 99);
  assert.equal(s1[3].value, 777);

  // 修改变量 b 后二次采样，验证 changed 与 prevFormatted
  transport.setU32(0x20000110, 128);
  const s2 = await engine.sampleOnce(transport, { nowMs: 1100 });
  assert.equal(s2[0].changed, false);
  assert.equal(s2[1].changed, true);
  assert.equal(s2[1].formatted, '128');
  assert.equal(s2[1].prevFormatted, '42');

  // 连续采样 65 次，验证历史长度严格上限 60
  for (let i = 0; i < 65; i++) {
    transport.setU32(0x20000500, i);
    await engine.sampleOnce(transport, { nowMs: 2000 + i });
  }
  const latest = await engine.sampleOnce(transport, { nowMs: 3000 });
  assert.equal(latest[3].history.length, LIVE_WATCH_MAX_HISTORY);
  assert.equal(latest[3].history[latest[3].history.length - 1], 64);
});

test('LiveWatch: writeEntryValue 4字节对齐 RMW 写回、回读验证与 SRAM 越界硬拦截', async () => {
  const transport = new MockSwdMemoryTransport(0x20000000, 128 * 1024);
  transport.setBytes(0x20000200, new Uint8Array([0xaa, 0xbb, 0xcc, 0xdd]));

  const engine = new LiveWatchEngine();
  engine.addEntry({ id: 'byte1', expression: 'flag', address: 0x20000201, type: 'u8' });
  engine.addEntry({ id: 'half', expression: 'rpm', address: 0x20000202, type: 'i16' });
  engine.addEntry({ id: 'kp', expression: 'kp', address: 0x20000210, type: 'f32' });
  engine.addEntry({ id: 'flashVar', expression: 'flash', address: 0x08000100, type: 'u32' });
  engine.addEntry({ id: 'swdGpio', expression: 'gpioa', address: 0x40020000, type: 'u32' });

  // 写单字节 0x55 到 +1，验证邻近字节 0xAA / 0xCC / 0xDD 不受影响
  const res1 = await engine.writeEntryValue(transport, 'byte1', 0x55, 'robomaster_board_c');
  assert.equal(res1.value, 0x55);
  assert.deepEqual(Array.from(transport.getBytes(0x20000200, 4)), [0xaa, 0x55, 0xcc, 0xdd]);

  // 写 i16 -300 到 +2，验证前两个字节 0xAA / 0x55 不受影响
  const res2 = await engine.writeEntryValue(transport, 'half', -300, 'robomaster_board_c');
  assert.equal(res2.value, -300);
  const afterHalf = transport.getBytes(0x20000200, 4);
  assert.equal(afterHalf[0], 0xaa);
  assert.equal(afterHalf[1], 0x55);
  assert.equal(new DataView(afterHalf.buffer).getInt16(2, true), -300);

  // 写 f32
  const res3 = await engine.writeEntryValue(transport, 'kp', 12.25, 'robomaster_board_c');
  assert.equal(res3.value, 12.25);

  // 越界拦截：Flash 与 GPIOA(SWD) 绝对不允许写入
  const prevWrites = transport.writeMem32Calls.length;
  await assert.rejects(
    () => engine.writeEntryValue(transport, 'flashVar', 0x1234, 'robomaster_board_c'),
    /SRAM 安全边界越界拦截/
  );
  await assert.rejects(
    () => engine.writeEntryValue(transport, 'swdGpio', 0x0, 'robomaster_board_c'),
    /SRAM 安全边界越界拦截/
  );
  assert.equal(transport.writeMem32Calls.length, prevWrites);
});

test('LiveWatch: startPolling 非重入节流轮询与探针异常自动停表', async () => {
  const transport = new MockSwdMemoryTransport(0x20000000, 64 * 1024);
  transport.setU32(0x20000010, 7);
  const engine = new LiveWatchEngine();
  engine.addEntry({ id: 'tick', expression: 'tick', address: 0x20000010, type: 'u32' });

  let sampleBatches = 0;
  let capturedErr: Error | null = null;

  await new Promise<void>((resolve) => {
    engine.startPolling(
      transport,
      20,
      (samples) => {
        sampleBatches++;
        assert.equal(samples[0].value, 7);
        if (sampleBatches === 1) {
          // 在第一轮成功后注入异常，验证第二轮自动停表
          transport.failNextReadError = new Error('SWD USB disconnected');
        }
      },
      (err) => {
        capturedErr = err;
        resolve();
      }
    );
  });

  assert.ok(capturedErr !== null);
  assert.match((capturedErr as Error).message, /SWD USB disconnected/);
  assert.equal(engine.isPolling(), false);
  assert.equal(sampleBatches, 1);
});

// ==================== 2. Hex Memory 测试（5 项） ====================

test('HexMemory: readMemoryPage 强制 4B 对齐读取、4096B 上限与 16B/行 ASCII 格式化', async () => {
  const transport = new MockSwdMemoryTransport(0x20000000, 64 * 1024);
  const hello = new TextEncoder().encode('HelloMambo!12345');
  transport.setBytes(0x20000000, hello);

  // 请求非对齐地址 0x20000002，长度 14B -> 向下对齐到 0x20000000，长度 16B
  const page = await readMemoryPage(transport, 0x20000002, 14);
  assert.equal(page.baseAddress, 0x20000000);
  assert.equal(page.length, 16);
  assert.equal(page.rows.length, 1);
  assert.equal(page.rows[0].addressHex, '0x20000000');
  assert.equal(page.rows[0].ascii, 'HelloMambo!12345');
  assert.equal(page.rows[0].hexCells[0], '48');

  // 请求超长 8192B -> 自动钳位至 4096B 防阻塞
  const bigPage = await readMemoryPage(transport, 0x20000000, 8192);
  assert.equal(bigPage.length, MAX_HEX_MEMORY_PAGE_BYTES);
  assert.equal(bigPage.rows.length, MAX_HEX_MEMORY_PAGE_BYTES / 16);
});

test('HexMemory: readMemoryPage 逐字节 Diff 高亮 changedOffsets 与行 changedColumns', async () => {
  const transport = new MockSwdMemoryTransport(0x20000000, 64 * 1024);
  transport.setBytes(0x20000100, new Uint8Array(32).fill(0x11));

  const p1 = await readMemoryPage(transport, 0x20000100, 32);
  assert.deepEqual(p1.changedOffsets, []);

  // 修改第 3 字节与第 18 字节（第 2 行第 2 列）
  transport.setBytes(0x20000103, new Uint8Array([0xfe]));
  transport.setBytes(0x20000112, new Uint8Array([0xca]));

  const p2 = await readMemoryPage(transport, 0x20000100, 32, p1.bytes);
  assert.deepEqual(p2.changedOffsets, [3, 18]);
  assert.deepEqual(p2.rows[0].changedColumns, [3]);
  assert.deepEqual(p2.rows[1].changedColumns, [2]);
});

test('HexMemory: decodeSelectionAt 实时解码标量、f32 与边界优雅降级', () => {
  const buf = new Uint8Array(6);
  const dv = new DataView(buf.buffer);
  dv.setFloat32(0, -2.5, true); // bytes 0..3: 00 00 20 C0
  buf[4] = 0x41; // 'A'
  buf[5] = 0xff; // -1 as i8

  const d0 = decodeSelectionAt(buf, 0);
  assert.equal(d0.f32, -2.5);
  assert.equal(d0.u32, 0xc0200000);
  assert.equal(d0.i32, -1071644672);
  assert.equal(d0.u8, 0x00);
  assert.equal(d0.hex, '0x00');
  assert.equal(d0.bin, '0b00000000');
  assert.equal(d0.ascii, '.');

  // 偏移 4 仅剩 2 字节：u8/i8/u16/i16 有效，u32/i32/f32 为 null
  const d4 = decodeSelectionAt(buf, 4);
  assert.equal(d4.u8, 0x41);
  assert.equal(d4.ascii, 'A');
  assert.equal(d4.hex, '0x41');
  assert.equal(d4.bin, '0b01000001');
  assert.equal(d4.u16, 0xff41);
  assert.equal(d4.u32, null);
  assert.equal(d4.f32, null);

  // 越界偏移返回空结果不崩溃
  const oob = decodeSelectionAt(buf, 99);
  assert.equal(oob.u8, null);
  assert.equal(oob.availableBytes, 0);
});

test('HexMemory: writeMemoryBytes SRAM 非对齐 RMW 安全写入与危险外设硬拒绝', async () => {
  const transport = new MockSwdMemoryTransport(0x20000000, 128 * 1024);
  transport.setBytes(0x20000300, new Uint8Array([0x10, 0x20, 0x30, 0x40, 0x50, 0x60, 0x70, 0x80]));

  // 1. 合法 SRAM 非对齐跨字写入（+1 写 5 字节），首尾 0x10 / 0x70 / 0x80 须原样保留
  const res = await writeMemoryBytes(
    transport,
    0x20000301,
    new Uint8Array([0xaa, 0xbb, 0xcc, 0xdd, 0xee]),
    { board: 'robomaster_board_c', verify: true }
  );
  assert.equal(res.alignedAddress, 0x20000300);
  assert.equal(res.alignedLength, 8);
  assert.deepEqual(
    Array.from(transport.getBytes(0x20000300, 8)),
    [0x10, 0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0x70, 0x80]
  );

  // 2. 默认模式禁止写入普通外设（如 TIM1 @ 0x40010000）
  await assert.rejects(
    () => writeMemoryBytes(transport, 0x40010000, new Uint8Array([1, 0, 0, 0])),
    /allowPeripheralWrite/
  );

  // 3. 显式 allowPeripheralWrite=true 允许写入安全外设 TIM1
  await writeMemoryBytes(transport, 0x40010000, new Uint8Array([0x34, 0x12, 0x00, 0x00]), {
    allowPeripheralWrite: true,
    board: 'robomaster_board_c',
  });
  assert.equal(transport.peripheralRegs.get(0x40010000), 0x00001234);

  // 4. 即使 allowPeripheralWrite=true，硬拒绝 F4/H7 FLASH_OPTCR、GPIOA(SWD) 与 Flash 主存
  const forbiddenTargets = [
    0x40023c14, // F4 FLASH_OPTCR
    0x5200201c, // H7 FLASH_OPTCR
    0x40020000, // F4 GPIOA MODER (PA13/PA14 SWD)
    0x58020000, // H7 GPIOA MODER (PA13/PA14 SWD)
    0x08000000, // Flash 主存区
  ];
  const writesBefore = transport.writeMem32Calls.length;
  for (const addr of forbiddenTargets) {
    await assert.rejects(
      () =>
        writeMemoryBytes(transport, addr, new Uint8Array([0, 0, 0, 0]), {
          allowPeripheralWrite: true,
        }),
      /危险地址写入硬拦截/
    );
  }
  assert.equal(transport.writeMem32Calls.length, writesBefore);
});

test('HexMemory: getBoardMemoryPresets 返回三款板卡精准基址预设', () => {
  const c = getBoardMemoryPresets('robomaster_board_c');
  const a = getBoardMemoryPresets('robomaster_board_a');
  const h7 = getBoardMemoryPresets('dm_mc02');

  for (const presets of [c, a, h7]) {
    const ids = new Set(presets.map((p) => p.id));
    assert.ok(ids.has('sram'));
    assert.ok(ids.has('flash'));
    assert.ok(ids.has('rcc'));
    assert.ok(ids.has('can1'));
    assert.ok(ids.has('tim1'));
    assert.ok(ids.has('spi1'));
  }

  assert.equal(c.find((p) => p.id === 'ccm')?.address, 0x10000000);
  assert.equal(a.find((p) => p.id === 'sram')?.sizeBytes, 192 * 1024);
  assert.equal(h7.find((p) => p.id === 'sram')?.address, 0x24000000);
  assert.equal(h7.find((p) => p.id === 'dtcm')?.address, 0x20000000);
  assert.equal(h7.find((p) => p.id === 'rcc')?.address, 0x58024400);
  assert.equal(h7.find((p) => p.id === 'can1')?.address, 0x4000a000);
});

// ==================== 3. Target Console 测试（4 项） ====================

test('TargetConsole: parseAnsiLine 解析 SGR 颜色/样式并剥离危险控制符', () => {
  const raw = '\x1b[1;31mERR\x1b[0m \x1b[2;92;44mOK\x1b[2K\x07\x00!\x1b[0m';
  const spans = parseAnsiLine(raw);

  assert.equal(spans.length, 3);
  assert.deepEqual(spans[0], { text: 'ERR', fg: 'red', bold: true });
  assert.deepEqual(spans[1], { text: ' ' });
  assert.deepEqual(spans[2], { text: 'OK!', fg: 'brightGreen', bg: 'blue', dim: true });
  assert.equal(stripAnsiAndControl(raw), 'ERR OK!');
});

test('TargetConsole: parseZephyrLogLine 识别各级别 Zephyr 日志与普通 Shell 行', () => {
  const infLine = parseZephyrLogLine(
    '\x1b[32m[00:00:12.345,678] <inf> motor_dji: speed=1200\x1b[0m',
    1700000000000
  );
  assert.equal(infLine.level, 'inf');
  assert.equal(infLine.module, 'motor_dji');
  assert.equal(infLine.targetTimestamp, '00:00:12.345,678');
  assert.equal(infLine.message, 'speed=1200');
  assert.equal(infLine.plainText, '[00:00:12.345,678] <inf> motor_dji: speed=1200');
  assert.equal(infLine.spans[0].fg, 'green');

  const errLine = parseZephyrLogLine('[00:01:00.000] <err> imu_bmi088: spi timeout', 1700000000100);
  assert.equal(errLine.level, 'err');
  assert.equal(errLine.module, 'imu_bmi088');

  const dbgLine = parseZephyrLogLine('<dbg> pid_ctrl: out=0.45', 1700000000200);
  assert.equal(dbgLine.level, 'dbg');
  assert.equal(dbgLine.module, 'pid_ctrl');
  assert.equal(dbgLine.targetTimestamp, undefined);

  const shellLine = parseZephyrLogLine('uart:~$ kernel threads', 1700000000300);
  assert.equal(shellLine.level, 'raw');
  assert.equal(shellLine.module, undefined);
  assert.equal(shellLine.plainText, 'uart:~$ kernel threads');
});

test('TargetConsole: TargetConsoleBuffer 环形缓冲、多维过滤、命令历史与 .log 导出', () => {
  const buf = new TargetConsoleBuffer({ maxLines: 4 });
  buf.pushLine('[00:00:01.000] <dbg> old_mod: dropped soon', 1000);
  buf.pushLine('[00:00:02.000] <inf> motor_dji: speed=1200', 2000);
  buf.pushLine('[00:00:03.000] <wrn> can_bus: retry=2', 3000);
  buf.pushLine('[00:00:04.000] <err> motor_dji: overtemp 85C', 4000);
  buf.pushLine('uart:~$ status', 5000);

  // 超出容量 4，最旧的 old_mod 自动淘汰
  assert.equal(buf.size, 4);
  assert.deepEqual(buf.getModules(), ['can_bus', 'motor_dji']);

  // 按级别 + 模块 + 正则过滤
  const errs = buf.filter({ levels: ['err'], modules: ['motor_dji'], search: 'overtemp\\s+\\d+C', useRegex: true });
  assert.equal(errs.length, 1);
  assert.equal(errs[0].level, 'err');

  // 非法正则安全降级不抛异常
  const fallback = buf.filter({ search: '[unclosed', useRegex: true });
  assert.equal(fallback.length, 0);

  // 命令历史上下翻页
  buf.pushCommand('motor list');
  buf.pushCommand('imu cal');
  buf.pushCommand('imu cal'); // 连续重复去重
  assert.equal(buf.prevCommand(), 'imu cal');
  assert.equal(buf.prevCommand(), 'motor list');
  assert.equal(buf.prevCommand(), 'motor list'); // 顶界保持
  assert.equal(buf.nextCommand(), 'imu cal');
  assert.equal(buf.nextCommand(), ''); // 越过最新回空串

  // 纯文本 .log 导出含 ISO 主机时间戳
  const exported = buf.exportPlainLog({ levels: ['inf', 'err'] });
  const lines = exported.split('\n');
  assert.equal(lines.length, 2);
  assert.ok(lines[0].startsWith('[1970-01-01T00:00:02.000Z] '));
  assert.ok(lines[1].includes('overtemp 85C'));
});

test('TargetConsole: 非停核 SEGGER RTT Up/Down 通道环形回绕读写', async () => {
  const transport = new MockSwdMemoryTransport(0x20000000, 64 * 1024);
  const rttAddr = 0x20001000;
  const upBufAddr = 0x20001200;
  const downBufAddr = 0x20001300;
  const upSize = 32;
  const downSize = 32;

  // 写入 "SEGGER RTT\0\0\0\0\0\0" + maxUp=1 + maxDown=1
  const magic = new TextEncoder().encode('SEGGER RTT');
  transport.setBytes(rttAddr, magic);
  transport.setU32(rttAddr + 16, 1);
  transport.setU32(rttAddr + 20, 1);

  // Up#0 描述符 @ rttAddr + 24：模拟回绕场景 rdOff=26, wrOff=14（共写入 20 字节）
  const msg = new TextEncoder().encode('<inf> rtt: wrap-ok!\n'); // 20 bytes
  for (let i = 0; i < msg.length; i++) {
    const pos = (26 + i) % upSize;
    transport.setBytes(upBufAddr + pos, new Uint8Array([msg[i]]));
  }
  transport.setU32(rttAddr + 24 + 4, upBufAddr);
  transport.setU32(rttAddr + 24 + 8, upSize);
  transport.setU32(rttAddr + 24 + 12, (26 + msg.length) % upSize); // wrOff = 14
  transport.setU32(rttAddr + 24 + 16, 26); // rdOff = 26

  // Down#0 描述符 @ rttAddr + 48：wrOff=28, rdOff=28（验证跨末尾回绕写入）
  transport.setU32(rttAddr + 48 + 4, downBufAddr);
  transport.setU32(rttAddr + 48 + 8, downSize);
  transport.setU32(rttAddr + 48 + 12, 28);
  transport.setU32(rttAddr + 48 + 16, 28);

  const consoleBuf = new TargetConsoleBuffer();
  const entries = await consoleBuf.pollFromRtt(transport, rttAddr);
  assert.equal(entries.length, 1);
  assert.equal(entries[0].level, 'inf');
  assert.equal(entries[0].module, 'rtt');
  assert.equal(entries[0].message, 'wrap-ok!');
  // 验证 RdOff 已推进到 wrOff (14)
  assert.equal(await transport.readMem32(rttAddr + 24 + 16), 14);
  // 再次轮询无新数据
  const empty = await readRttConsoleUp(transport, rttAddr);
  assert.equal(empty.byteLength, 0);

  // 写入 Down 通道 8 字节 "status\r\n"（从 28 回绕至 4）
  const written = await writeRttConsoleDown(transport, rttAddr, 'status\r\n');
  assert.equal(written, 8);
  assert.equal(await transport.readMem32(rttAddr + 48 + 12), 4);
  const tailPart = new TextDecoder().decode(transport.getBytes(downBufAddr + 28, 4));
  const headPart = new TextDecoder().decode(transport.getBytes(downBufAddr, 4));
  assert.equal(tailPart + headPart, 'status\r\n');
});

// ==================== 4. Probe Registry 测试（2 项） ====================

test('ProbeRegistry: 多探针合并、别名记忆、活跃切换与标签格式化', () => {
  const reg = new ProbeRegistry();
  const detected: DetectedProbeInput[] = [
    {
      kind: 'stlink',
      serialNumber: '066EFF535550',
      productName: 'STM32 STLink',
      vendorId: 0x0483,
      productId: 0x3748,
    },
    {
      kind: 'stlink',
      serialNumber: '002A001B4741',
      productName: 'STLINK-V3MINI',
      vendorId: 0x0483,
      productId: 0x374f,
    },
    {
      kind: 'cmsis-dap',
      serialNumber: 'DAP-998877',
      productName: 'DAPLink CMSIS-DAP',
      vendorId: 0x0d28,
      productId: 0x0204,
    },
  ];

  const probes = reg.upsertDetectedProbes(detected, { nowMs: 1000 });
  assert.equal(probes.length, 3);

  const gimbal = probes.find((p) => p.serialNumber === '066EFF535550')!;
  const chassisDap = probes.find((p) => p.serialNumber === 'DAP-998877')!;
  const v3 = probes.find((p) => p.serialNumber === '002A001B4741')!;

  reg.setAlias(gimbal.id, '云台-STLink');
  reg.setAlias(chassisDap.id, '底盘-DAP');
  reg.setPreferredBoard(gimbal.id, 'robomaster_board_c');

  assert.equal(reg.formatProbeLabel(reg.getProbe(gimbal.id)!), '云台-STLink (SN: 066EFF535550)');
  assert.equal(formatProbeLabel(reg.getProbe(v3.id)!), 'STLINK-V3MINI (SN: 002A001B4741)');

  // 切换活跃 ST-Link 为 V3MINI
  reg.selectActiveProbe('stlink', v3.id, 2000);
  assert.equal(reg.getActiveProbe('stlink')?.id, v3.id);
  assert.equal(reg.getPreferredSerial('stlink'), '002A001B4741');
  assert.equal(reg.getPreferredSerial('cmsis-dap'), 'DAP-998877');

  // 跨类型错选拦截
  assert.throws(() => reg.selectActiveProbe('stlink', chassisDap.id), /探针类型不匹配/);

  // 拔掉 V3MINI 后再次扫描，原记录标记 offline 且别名不丢失
  reg.upsertDetectedProbes([detected[0], detected[2]], { nowMs: 3000 });
  assert.equal(reg.getProbe(v3.id)?.online, false);
  assert.equal(reg.getProbe(gimbal.id)?.online, true);
  assert.equal(reg.getProbe(gimbal.id)?.alias, '云台-STLink');

  // 移除别名
  reg.removeAlias(gimbal.id);
  assert.equal(reg.getProbe(gimbal.id)?.alias, undefined);
});

test('ProbeRegistry: toJSON 与 fromJSON 无损持久化与损坏数据容错', () => {
  const reg = new ProbeRegistry();
  const [p1] = reg.upsertDetectedProbes(
    [
      {
        kind: 'stlink',
        serialNumber: 'SN-123456',
        productName: 'ST-LINK/V2',
        vendorId: 0x0483,
        productId: 0x3748,
      },
    ],
    { nowMs: 5000 }
  );
  reg.setAlias(p1.id, '主控-STLink');
  reg.setPreferredBoard(p1.id, 'dm_mc02');
  reg.selectActiveProbe('stlink', p1.id, 6000);

  const serialized = JSON.stringify(reg.toJSON());
  const restored = ProbeRegistry.fromJSON(serialized);

  assert.equal(restored.getActiveProbe('stlink')?.alias, '主控-STLink');
  assert.equal(restored.getActiveProbe('stlink')?.preferredBoard, 'dm_mc02');
  assert.equal(restored.getPreferredSerial('stlink'), 'SN-123456');

  // 损坏 JSON 安全回退为空注册表
  const broken = ProbeRegistry.fromJSON('{not-valid-json');
  assert.equal(broken.listProbes().length, 0);
});

// ==================== 5. Repro Bundle 测试（3 项） ====================

test('ReproBundle: createReproBundle 与 parseAndVerifyReproBundle SHA-256 完整性及篡改拦截', async () => {
  const { bundle, json, filename } = await createReproBundle({
    title: 'Gimbal PID oscillation at 1kHz',
    notes: 'Reproduced on robomaster_board_c with IMU SPI1',
    board: 'robomaster_board_c',
    app: 'mambo/samples/motor_dji',
    runner: 'webusb-stlink',
    buildOptions: { pristine: true, swdSpeedKhz: 1800 },
    unifiedDiff: [
      'diff --git a/src/main.c b/src/main.c',
      '--- a/src/main.c',
      '+++ b/src/main.c',
      '@@ -10,3 +10,4 @@',
      ' float kp = 1.0f;',
      '-float ki = 0.1f;',
      '+float ki = 0.25f;',
      '+float kd = 0.02f;',
    ].join('\n'),
    crashSnapshot: { cfsr: 0x00008200, bfar: 0xdead0000, summary: 'PRECISERR' },
  });

  assert.equal(bundle.schemaVersion, 1);
  assert.match(bundle.checksumSha256, /^[0-9a-f]{64}$/);
  assert.ok(filename.endsWith('.mambo-repro.json'));

  const verified = await parseAndVerifyReproBundle(json);
  assert.equal(verified.ok, true);
  assert.equal(verified.bundle?.checksumSha256, bundle.checksumSha256);
  assert.equal(verified.summary?.hasCrashSnapshot, true);

  // 篡改 diff 中任意一字节，必须触发 CHECKSUM_MISMATCH
  const tampered = json.replace('0.25f', '0.99f');
  const rejected = await parseAndVerifyReproBundle(tampered);
  assert.equal(rejected.ok, false);
  assert.equal(rejected.errorCode, 'CHECKSUM_MISMATCH');

  // 不支持的版本号拦截
  const badVer = JSON.stringify({ ...bundle, schemaVersion: 2 });
  const verRejected = await parseAndVerifyReproBundle(badVer);
  assert.equal(verRejected.ok, false);
  assert.equal(verRejected.errorCode, 'UNSUPPORTED_VERSION');
});

test('ReproBundle: summarizeReproBundle 精确解析多文件 Unified Diff 增删统计', async () => {
  const diff = [
    'diff --git a/src/pid.c b/src/pid.c',
    '--- a/src/pid.c',
    '+++ b/src/pid.c',
    '@@ -1,3 +1,4 @@',
    ' int a = 1;',
    '-int b = 2;',
    '+int b = 3;',
    '+int c = 4;',
    'diff --git a/src/new_filter.h b/src/new_filter.h',
    'new file mode 100644',
    '--- /dev/null',
    '+++ b/src/new_filter.h',
    '@@ -0,0 +1,2 @@',
    '+#pragma once',
    '+float lpf(float x);',
    'diff --git a/src/legacy.c b/src/legacy.c',
    'deleted file mode 100644',
    '--- a/src/legacy.c',
    '+++ /dev/null',
    '@@ -1,2 +0,0 @@',
    '-void old_fn(void) {}',
    '-int unused = 0;',
  ].join('\n');

  const { bundle } = await createReproBundle({
    title: 'Multi-file diff preview',
    board: 'dm_mc02',
    app: 'mambo/samples/imu',
    unifiedDiff: diff,
    plotterCsvSample: 't,yaw\n0,0.1\n1,0.2\n',
  });

  const summary = summarizeReproBundle(bundle);
  assert.equal(summary.fileCount, 3);
  assert.equal(summary.totalAdditions, 4);
  assert.equal(summary.totalDeletions, 3);
  assert.equal(summary.hasPlotterSample, true);
  assert.equal(summary.hasTrace, false);
  assert.deepEqual(
    summary.files.map((f) => ({ path: f.path, status: f.status, add: f.additions, del: f.deletions })),
    [
      { path: 'src/pid.c', status: 'modified', add: 2, del: 1 },
      { path: 'src/new_filter.h', status: 'added', add: 2, del: 0 },
      { path: 'src/legacy.c', status: 'deleted', add: 0, del: 2 },
    ]
  );
});

test('ReproBundle: ?repro= URL 压缩编解码与超 6 KB 降级提示', async () => {
  const { bundle } = await createReproBundle({
    title: 'CAN bus retry spike',
    board: 'robomaster_board_c',
    app: 'mambo/samples/can',
    unifiedDiff: '--- a/prj.conf\n+++ b/prj.conf\n@@ -1,1 +1,2 @@\n CONFIG_CAN=y\n+CONFIG_LOG=y\n',
  });

  const encoded = await encodeReproToUrlParam(bundle);
  assert.equal(encoded.tooLargeForUrl, false);
  assert.ok(encoded.param && encoded.queryString?.startsWith('?repro='));
  assert.ok(encoded.encodedBytes <= MAX_REPRO_URL_PARAM_BYTES);

  // 支持直接传 queryString (?repro=...) 解码还原并校验 SHA-256
  const decoded = await decodeReproFromUrlParam(encoded.queryString!);
  assert.equal(decoded.ok, true);
  assert.equal(decoded.bundle?.title, bundle.title);
  assert.equal(decoded.bundle?.checksumSha256, bundle.checksumSha256);

  // 携带大段高熵模拟 .pftrace 二进制载荷（压缩后仍超过 6 KB）-> 返回 tooLargeForUrl: true
  const bigNoise = new Uint8Array(10 * 1024);
  let state = 0x12345678;
  for (let i = 0; i < bigNoise.length; i++) {
    state ^= state << 13;
    state ^= state >>> 17;
    state ^= state << 5;
    bigNoise[i] = state & 0xff;
  }
  let bin = '';
  for (let i = 0; i < bigNoise.length; i++) bin += String.fromCharCode(bigNoise[i]);
  const { bundle: heavyBundle } = await createReproBundle({
    title: 'Heavy trace snapshot',
    board: 'dm_mc02',
    app: 'mambo/samples/trace',
    unifiedDiff: '',
    traceBase64: btoa(bin),
  });

  const heavyEncoded = await encodeReproToUrlParam(heavyBundle);
  assert.equal(heavyEncoded.tooLargeForUrl, true);
  assert.equal(heavyEncoded.param, undefined);
  assert.match(heavyEncoded.reason ?? '', /\.mambo-repro\.json/);
});

// ==================== 6. 多探针驱动支持测试（4 项） ====================

function withMockedNavigator<T>(mockNav: unknown, fn: () => Promise<T>): Promise<T> {
  const origDesc = Object.getOwnPropertyDescriptor(globalThis, 'navigator');
  Object.defineProperty(globalThis, 'navigator', {
    value: mockNav,
    configurable: true,
    writable: true,
  });
  return fn().finally(() => {
    if (origDesc) {
      Object.defineProperty(globalThis, 'navigator', origDesc);
    } else {
      delete (globalThis as Record<string, unknown>).navigator;
    }
  });
}

function createMockCmsisDapHidDevice(options: {
  vendorId?: number;
  productId?: number;
  productName?: string;
  dapInfo?: Record<number, string | Uint8Array | 'throw'>;
}): { device: HidDeviceLike; sentReports: Uint8Array[] } {
  const listeners = new Set<(event: HidInputReportEventLike) => void>();
  const sentReports: Uint8Array[] = [];

  const emitInput = (bytes: Uint8Array) => {
    const packet = new Uint8Array(64);
    packet.set(bytes.subarray(0, 64), 0);
    const ev: HidInputReportEventLike = {
      reportId: 0,
      data: new DataView(packet.buffer),
    };
    queueMicrotask(() => {
      for (const fn of listeners) fn(ev);
    });
  };

  const device: HidDeviceLike = {
    vendorId: options.vendorId ?? 0x0d28,
    productId: options.productId ?? 0x0204,
    productName: options.productName,
    opened: false,
    async open() {
      this.opened = true;
    },
    async close() {
      this.opened = false;
    },
    async sendReport(_reportId: number, data: BufferSource) {
      const bytes =
        data instanceof ArrayBuffer
          ? new Uint8Array(data).slice()
          : new Uint8Array(data.buffer, data.byteOffset, data.byteLength).slice();
      sentReports.push(bytes);
      const cmd = bytes[0];
      if (cmd === 0x00) {
        // DAP_Info
        const infoId = bytes[1];
        const entry = options.dapInfo?.[infoId];
        if (entry === 'throw') {
          throw new Error('DAP_Info not supported by firmware');
        }
        if (entry === undefined) {
          emitInput(new Uint8Array([0x00, 0x00]));
        } else if (typeof entry === 'string') {
          const encoded = new TextEncoder().encode(entry);
          const resp = new Uint8Array(2 + encoded.byteLength);
          resp[0] = 0x00;
          resp[1] = encoded.byteLength;
          resp.set(encoded, 2);
          emitInput(resp);
        } else {
          const resp = new Uint8Array(2 + entry.byteLength);
          resp[0] = 0x00;
          resp[1] = entry.byteLength;
          resp.set(entry, 2);
          emitInput(resp);
        }
      } else if (cmd === 0x02) {
        // DAP_Connect(SWD)
        emitInput(new Uint8Array([0x02, bytes[1]]));
      } else if (cmd === 0x03) {
        // DAP_Disconnect
        emitInput(new Uint8Array([0x03, 0x00]));
      } else if (cmd === 0x04 || cmd === 0x11 || cmd === 0x12) {
        // DAP_TransferConfigure / DAP_SWJ_Clock / DAP_SWJ_Sequence
        emitInput(new Uint8Array([cmd, 0x00]));
      } else if (cmd === 0x05) {
        // DAP_Transfer (single DP read/write)
        const req = bytes[3];
        const isRead = (req & 0x02) !== 0;
        const resp = new Uint8Array(7);
        resp[0] = 0x05;
        resp[1] = 0x01; // count=1
        resp[2] = 0x01; // DAP_TRANSFER_OK
        if (isRead && (req & 0x0c) === 0x04) {
          // DP_CTRL_STAT: CDBGPWRUPACK | CSYSPWRUPACK
          new DataView(resp.buffer).setUint32(3, 0xf0000000, true);
        }
        emitInput(resp);
      }
    },
    addEventListener(type, listener) {
      if (type === 'inputreport') listeners.add(listener);
    },
    removeEventListener(type, listener) {
      if (type === 'inputreport') listeners.delete(listener);
    },
  };

  return { device, sentReports };
}

test('MultiProbe/CMSIS-DAP: DAP_Info(0x00, 0x03) 解析序列号、connectSwd 自动缓存与失败容错', async () => {
  // 1. 显式读取 Product / Serial (含 NUL 终止符) / FW Version (无 NUL 终止符)
  const mock1 = createMockCmsisDapHidDevice({
    productName: '  DAPLink CMSIS-DAP  ',
    dapInfo: {
      [DAP_INFO_ID_PRODUCT]: 'DAPLink CMSIS-DAP\0',
      [DAP_INFO_ID_SERIAL]: '070000014741AB12\0',
      [DAP_INFO_ID_FW_VER]: '2.1.0',
    },
  });
  const drv1 = new WebHidCmsisDapDriver(mock1.device);
  assert.equal(drv1.productName, 'DAPLink CMSIS-DAP');
  assert.equal(drv1.serialNumber, undefined);

  await drv1.open();
  try {
    assert.equal(await drv1.readDapInfoString(DAP_INFO_ID_PRODUCT), 'DAPLink CMSIS-DAP');
    assert.equal(await drv1.readDapInfoString(DAP_INFO_ID_FW_VER), '2.1.0');
    const sn = await drv1.readSerialNumber();
    assert.equal(sn, '070000014741AB12');
    assert.equal(drv1.serialNumber, '070000014741AB12');
    assert.ok(
      mock1.sentReports.some((r) => r[0] === 0x00 && r[1] === DAP_INFO_ID_SERIAL),
      '应发送标准 DAP_Info(0x00, 0x03) 命令帧'
    );
  } finally {
    await drv1.close();
  }

  // 2. connectSwd() 成功时自动读取并缓存 serialNumber
  const mock2 = createMockCmsisDapHidDevice({
    productName: 'CMSIS-DAP v2',
    dapInfo: {
      [DAP_INFO_ID_SERIAL]: 'SN-AUTO-CACHE\0',
    },
  });
  const drv2 = new WebHidCmsisDapDriver(mock2.device);
  await drv2.open();
  try {
    await drv2.connectSwd();
    assert.equal(drv2.isConnected, true);
    assert.equal(drv2.serialNumber, 'SN-AUTO-CACHE');
  } finally {
    await drv2.close();
  }

  // 3. DAP_Info 抛错或返回空长度时，绝不影响 connectSwd() 连接成功
  const mock3 = createMockCmsisDapHidDevice({
    productName: '',
    dapInfo: {
      [DAP_INFO_ID_SERIAL]: 'throw',
    },
  });
  const drv3 = new WebHidCmsisDapDriver(mock3.device);
  assert.equal(drv3.productName, undefined);
  await drv3.open();
  try {
    await drv3.connectSwd();
    assert.equal(drv3.isConnected, true);
    assert.equal(drv3.serialNumber, undefined);
  } finally {
    await drv3.close();
  }
});

test('MultiProbe/ST-Link: listAuthorizedStLinkDevices VID 过滤、桥接合并与 WebUsbStLinkDriver getter', async () => {
  const makeStubUsbDevice = (partial: Partial<UsbDeviceLike>): UsbDeviceLike => ({
    vendorId: partial.vendorId ?? ST_VENDOR_ID,
    productId: partial.productId ?? 0x3748,
    productName: partial.productName,
    manufacturerName: partial.manufacturerName,
    serialNumber: partial.serialNumber,
    opened: false,
    configuration: null,
    configurations: [],
    async open() {},
    async close() {},
    async selectConfiguration() {},
    async claimInterface() {},
    async releaseInterface() {},
    async transferIn() {
      return { status: 'ok' };
    },
    async transferOut() {
      return { status: 'ok', bytesWritten: 0 };
    },
  });

  // 1. WebUsbStLinkDriver.serialNumber / productName 只读 getter
  const d1 = new WebUsbStLinkDriver(
    makeStubUsbDevice({ serialNumber: '066EFF535550', productName: 'STM32 STLink' })
  );
  assert.equal(d1.serialNumber, '066EFF535550');
  assert.equal(d1.productName, 'STM32 STLink');

  const dEmpty = new WebUsbStLinkDriver(makeStubUsbDevice({ serialNumber: '   ', productName: '' }));
  assert.equal(dEmpty.serialNumber, undefined);
  assert.equal(dEmpty.productName, undefined);

  // 2. listAuthorizedStLinkDevices(usbImpl) 仅保留 VID 0x0483 并清洗空白字段
  const filtered = await listAuthorizedStLinkDevices({
    async getDevices() {
      return [
        {
          vendorId: ST_VENDOR_ID,
          productId: 0x3748,
          serialNumber: '066EFF535550',
          productName: 'STM32 STLink',
          manufacturerName: 'STMicroelectronics',
        },
        {
          vendorId: 0x0d28,
          productId: 0x0204,
          serialNumber: 'DAP-IGNORED',
          productName: 'DAPLink CMSIS-DAP',
        },
        {
          vendorId: ST_VENDOR_ID,
          productId: 0x374f,
          serialNumber: '002A001B4741',
          productName: 'STLINK-V3MINI',
          manufacturerName: '  ',
        },
      ];
    },
  });
  assert.equal(filtered.length, 2);
  assert.deepEqual(filtered[0], {
    vendorId: 0x0483,
    productId: 0x3748,
    serialNumber: '066EFF535550',
    productName: 'STM32 STLink',
    manufacturerName: 'STMicroelectronics',
  });
  assert.deepEqual(filtered[1], {
    vendorId: 0x0483,
    productId: 0x374f,
    serialNumber: '002A001B4741',
    productName: 'STLINK-V3MINI',
  });

  // 3. 异常安全：getDevices 抛错永不抛出未处理异常
  const safeEmpty = await listAuthorizedStLinkDevices({
    async getDevices() {
      throw new Error('USB backend unavailable');
    },
  });
  assert.deepEqual(safeEmpty, []);

  // 4. Worker 桥接环境：合并本地 getDevices 与 BroadcastChannel('mambo-hw-bridge') usb.list
  const hostCh = new BroadcastChannel(HW_BRIDGE_CHANNEL);
  let sawUsbList = false;
  hostCh.onmessage = (ev: MessageEvent<Record<string, unknown>>) => {
    const msg = ev.data;
    if (msg && msg.type === 'usb.list') {
      sawUsbList = true;
      hostCh.postMessage({
        type: 'usb.listed',
        id: msg.id,
        ok: true,
        devices: [
          // 与本地重复的一台（应去重并补全 manufacturerName）
          {
            vendorId: ST_VENDOR_ID,
            productId: 0x3748,
            serialNumber: 'SN-LOCAL-1',
            productName: 'ST-LINK/V2',
            manufacturerName: 'ST',
          },
          // 仅宿主页可见的第二台 ST-Link
          {
            vendorId: ST_VENDOR_ID,
            productId: 0x374e,
            serialNumber: 'SN-BRIDGED-2',
            productName: 'STLINK-V3SET',
            manufacturerName: 'STMicroelectronics',
          },
          // 非 ST 设备应被二次过滤
          {
            vendorId: 0x1234,
            productId: 0x9999,
            serialNumber: 'NON-ST',
          },
        ],
      });
    }
  };
  try {
    const merged = await withMockedNavigator(
      {
        usb: {
          // Worker 环境无 requestDevice，仅具备 getDevices
          async getDevices() {
            return [{ vendorId: ST_VENDOR_ID, productId: 0x3748, serialNumber: 'SN-LOCAL-1' }];
          },
        },
      },
      () => listAuthorizedStLinkDevices()
    );
    assert.equal(sawUsbList, true);
    assert.equal(merged.length, 2);
    assert.equal(merged[0].serialNumber, 'SN-LOCAL-1');
    assert.equal(merged[0].manufacturerName, 'ST');
    assert.equal(merged[1].serialNumber, 'SN-BRIDGED-2');
    assert.equal(merged[1].productId, 0x374e);
  } finally {
    hostCh.close();
  }
});

test('MultiProbe/CMSIS-DAP: listAuthorizedCmsisDapDevices 直接枚举与 mambo-hw-bridge hid.list', async () => {
  // 1. 直接 hidImpl 枚举与异常安全
  const direct = await listAuthorizedCmsisDapDevices({
    async getDevices() {
      return [
        { vendorId: 0x0d28, productId: 0x0204, productName: 'Gimbal CMSIS-DAP', opened: false },
        { vendorId: 0x1a86, productId: 0x8010, productName: 'WCH-Link', opened: true },
      ];
    },
  });
  assert.deepEqual(direct, [
    { index: 0, vendorId: 0x0d28, productId: 0x0204, productName: 'Gimbal CMSIS-DAP', opened: false },
    { index: 1, vendorId: 0x1a86, productId: 0x8010, productName: 'WCH-Link', opened: true },
  ]);

  const safeErr = await listAuthorizedCmsisDapDevices({
    async getDevices() {
      throw new Error('WebHID disabled');
    },
  });
  assert.deepEqual(safeErr, []);

  // 2. Worker 无 navigator.hid 时走 mambo-hw-bridge hid.list -> hid.listed
  const hostCh = new BroadcastChannel(HW_BRIDGE_CHANNEL);
  let sawHidList = false;
  hostCh.onmessage = (ev: MessageEvent<Record<string, unknown>>) => {
    const msg = ev.data;
    if (msg && msg.type === 'hid.list') {
      sawHidList = true;
      hostCh.postMessage({
        type: 'hid.listed',
        id: msg.id,
        ok: true,
        devices: [
          { index: 0, vendorId: 0x0d28, productId: 0x0204, productName: 'DAPLink #0', opened: false },
          { index: 1, vendorId: 0x0d28, productId: 0x0204, productName: 'DAPLink #1', opened: true },
        ],
      });
    }
  };
  try {
    const bridged = await withMockedNavigator({}, () => listAuthorizedCmsisDapDevices());
    assert.equal(sawHidList, true);
    assert.deepEqual(bridged, [
      { index: 0, vendorId: 0x0d28, productId: 0x0204, productName: 'DAPLink #0', opened: false },
      { index: 1, vendorId: 0x0d28, productId: 0x0204, productName: 'DAPLink #1', opened: true },
    ]);
  } finally {
    hostCh.close();
  }
});

test('MultiProbe/CMSIS-DAP: requestCmsisDapHidDevice 多探针选项与 BridgedHidDevice hid.open 透传', async () => {
  const dev0 = createMockCmsisDapHidDevice({ productName: 'Gimbal CMSIS-DAP' }).device;
  const dev1 = createMockCmsisDapHidDevice({ productName: 'Chassis CMSIS-DAP' }).device;
  const devPicked = createMockCmsisDapHidDevice({ productName: 'Chooser CMSIS-DAP' }).device;

  let requestDeviceCalls = 0;

  // 1. 直接 navigator.hid 模式：单设备无参向后兼容 + 多设备 preferredIndex / preferredProductName / forceChooser
  await withMockedNavigator(
    {
      hid: {
        async getDevices() {
          return [dev0];
        },
        async requestDevice() {
          requestDeviceCalls++;
          return [devPicked];
        },
      },
    },
    async () => {
      const autoSingle = await requestCmsisDapHidDevice();
      assert.equal(autoSingle, dev0);
      assert.equal(requestDeviceCalls, 0);

      const forced = await requestCmsisDapHidDevice({ forceChooser: true });
      assert.equal(forced, devPicked);
      assert.equal(requestDeviceCalls, 1);
    }
  );

  requestDeviceCalls = 0;
  await withMockedNavigator(
    {
      hid: {
        async getDevices() {
          return [dev0, dev1];
        },
        async requestDevice() {
          requestDeviceCalls++;
          return [devPicked];
        },
      },
    },
    async () => {
      const byIndex = await requestCmsisDapHidDevice({ preferredIndex: 1 });
      assert.equal(byIndex, dev1);
      assert.equal(requestDeviceCalls, 0);

      const byName = await requestCmsisDapHidDevice({ preferredProductName: 'Gimbal' });
      assert.equal(byName, dev0);
      assert.equal(requestDeviceCalls, 0);

      // 2+ 已授权设备且未指定偏好 -> 弹出选择器防误连错板
      const multiChooser = await requestCmsisDapHidDevice();
      assert.equal(multiChooser, devPicked);
      assert.equal(requestDeviceCalls, 1);
    }
  );

  // 2. Worker BridgedHidDevice 模式：hid.open 透传 forceChooser / preferredIndex / preferredProductName
  const hostCh = new BroadcastChannel(HW_BRIDGE_CHANNEL);
  let capturedOpenMsg: Record<string, unknown> | null = null;
  hostCh.onmessage = (ev: MessageEvent<Record<string, unknown>>) => {
    const msg = ev.data;
    if (msg && msg.type === 'hid.open') {
      capturedOpenMsg = msg;
      hostCh.postMessage({
        type: 'hid.opened',
        id: msg.id,
        ok: true,
        vendorId: 0x0d28,
        productId: 0x0204,
        productName: 'Chassis CMSIS-DAP',
      });
    }
  };
  try {
    const bridgedDev = await withMockedNavigator({}, () =>
      requestCmsisDapHidDevice({
        forceChooser: true,
        preferredIndex: 1,
        preferredProductName: 'Chassis CMSIS-DAP',
        preferredSerial: 'DAP-02',
      })
    );
    await bridgedDev.open();
    assert.ok(capturedOpenMsg !== null);
    assert.equal(capturedOpenMsg!['forceChooser'], true);
    assert.equal(capturedOpenMsg!['preferredIndex'], 1);
    assert.equal(capturedOpenMsg!['preferredProductName'], 'Chassis CMSIS-DAP');
    assert.equal(capturedOpenMsg!['preferredSerial'], 'DAP-02');
    assert.equal(bridgedDev.productName, 'Chassis CMSIS-DAP');
    await bridgedDev.close();
  } finally {
    hostCh.close();
  }
});
