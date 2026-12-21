// SPDX-License-Identifier: Apache-2.0
import assert from 'node:assert/strict';
import test from 'node:test';
import { benchmark, decodeSnapshot, parseLimits, decodePair, observePair } from '../src/motor-bench.ts';

function sample(n: number, signature = 0x4d420213) {
  const data = new Uint8Array(60);
  const v = new DataView(data.buffer);
  v.setUint32(0, n, true);
  v.setUint32(4, signature, true);
  for (const offset of [8, 32]) {
    v.setUint32(offset, n, true);
    v.setUint32(offset + 4, 1000, true);
    v.setUint32(offset + 8, n, true);
  }
  data.set([0x10, 0, 0xfe, 0xa2, 0xfc, 0x18, 45, 0], 24);
  data.set([0x81, 0xff, 0xff, 0, 0x0f, 0xff, 35, 39], 48);
  v.setUint32(56, n, true);
  return data;
}

test('bench decodes GM6020 signed current and rpm, DM4310 MIT fields and state', () => {
  const data = sample(7);
  const [gm, dm] = decodeSnapshot(data, 'dm_mc02')!.channels;
  assert.equal(gm.speed, -350);
  assert.equal(gm.torque, -0.10986);
  assert.match(gm.detail, /180.00°.*-1000.*45 °C/);
  assert.equal(dm.speed, -900 / Math.PI);
  assert.equal(dm.torque, 10);
  assert.match(dm.detail, /故障 0x8.*12.5000 rad.*35 \/ 39/);
  data.set([0x11, 0, 0, 255, 240, 0], 48);
  const custom = decodeSnapshot(data, 'dm_mc02', parseLimits('12.5，50, 8'))!.channels[1];
  assert.equal(custom.speed, 1500 / Math.PI);
  assert.equal(custom.torque, -8);
  assert.match(custom.detail, /已使能.*-12.5000 rad/);
  for (const text of ['1,2', '0,2,3', '-1,2,3', '1,2,NaN', '1,Infinity,3']) {
    assert.equal(parseLimits(text), undefined);
  }
});

test('bench rejects wrong board, v1 firmware, malformed and torn reads', () => {
  const data = sample(7);
  assert.throws(() => decodeSnapshot(data, 'robomaster_board_c'));
  assert.ok(decodeSnapshot(sample(7, 0x4d420203), 'robomaster_board_c'));
  assert.throws(() => decodeSnapshot(sample(7, 0x4d420117), 'dm_mc02'));
  assert.throws(() => decodeSnapshot(data.slice(4), 'dm_mc02'));
  data[56] = 8;
  assert.equal(decodeSnapshot(data, 'dm_mc02'), undefined);
});

test('bench distinguishes transport delay, stale, missing and offline CAN', async () => {
  let ms = 0;
  const probe = { readMemory: async () => sample(ms += 5) };
  const report = await benchmark(probe, 0, 'dm_mc02', () => false, () => ms);
  assert.match(report, /5.00 \/ 5.00 \/ 5.00/);
  assert.match(report, /200.0 Hz/);
  assert.match(report, /1000 .* -350.00 .* -0.1099/);
  assert.match(report, /故障 0x8/);
  for (const ready of [true, false]) {
    const readMemory = async () => {
      const bytes = sample(ms += 5, ready ? 0x4d420213 : 0x4d420211);
      bytes[20] = 101;
      bytes.fill(0, 32, 56);
      return bytes;
    };
    const result = await benchmark({ readMemory }, 0, 'dm_mc02', () => false, () => ms);
    assert.match(result, /反馈超时/);
    assert.match(result, ready ? /无新增帧/ : /CAN 未就绪/);
    assert.doesNotMatch(result, /已使能|未使能/);
  }
  await assert.rejects(benchmark(probe, 0, 'dm_mc02', () => true), /取消/);
  await assert.rejects(benchmark({ readMemory: async () => sample(1) }, 0, 'dm_mc02',
    () => false, () => ms += 20), /心跳/);
});

test('coaxial report reverses GM speed and torque, rejects torn and foreign records', () => {
  const bytes = new Uint8Array(60);
  const v = new DataView(bytes.buffer);
  for (const [offset, n] of [[0, 3], [4, 0x43415801], [8, 7], [28, 20], [32, 24],
    [36, 10], [40, 250], [52, 12], [56, 3]]) v.setUint32(offset, n, true);
  [120, -120, 55, 40].forEach((n, i) => v.setInt16(44 + i * 2, n, true));
  const result = decodePair(bytes)!;
  assert.equal(result.ended, true);
  assert.ok(result.text.includes('GM6020 | -12 | 12 | -0.04'));
  assert.ok(result.text.includes('DM4310 | 12 | 12 | 0.055'));
  assert.match(result.text, /20 ms.*24 ms.*10 ms/);
  bytes[8] = 8;
  bytes[12] = 9;
  assert.match(decodePair(bytes)!.text, /方向异常/);
  assert.doesNotMatch(decodePair(bytes)!.text, /加载末/);
  bytes[56] = 1;
  assert.equal(decodePair(bytes), undefined);
  assert.throws(() => decodePair(sample(1)));
  assert.throws(() => decodePair(bytes.slice(1)));
});

test('coaxial monitor requires a moving heartbeat and cancellation is read-only', async () => {
  let seq = 0;
  const probe = { readMemory: async () => {
    const data = new Uint8Array(60);
    data[0] = data[56] = ++seq;
    new DataView(data.buffer).setUint32(4, 0x43415801, true);
    data[8] = 8;
    data[12] = 2;
    return data;
  } };
  await assert.rejects(observePair(probe, 0, () => true, () => {}), /取消监测/);
  assert.equal(seq, 0);
  assert.match(await observePair(probe, 0, () => false, () => {}), /运行触点断开/);
  assert.equal(seq, 2);
});
