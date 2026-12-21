// SPDX-License-Identifier: Apache-2.0
import assert from 'node:assert/strict';
import test from 'node:test';
import { benchmark, decodeSnapshot, parseLimits } from '../src/motor-bench.ts';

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
