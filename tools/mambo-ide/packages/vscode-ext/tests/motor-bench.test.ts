// SPDX-License-Identifier: Apache-2.0
import assert from 'node:assert/strict';
import test from 'node:test';
import { benchmark, decodeSnapshot } from '../src/motor-bench.ts';

function sample(n: number) {
  const data = new Uint8Array(60);
  const v = new DataView(data.buffer);
  v.setUint32(0, n, true);
  v.setUint32(4, 0x4d420117, true);
  v.setUint32(8, n, true);
  v.setUint32(12, 1000, true);
  v.setInt32(16, -350, true);
  v.setInt32(52, 4000, true);
  v.setUint32(56, n, true);
  return data;
}

test('bench validates board, length, sequence, signed RPM and GQ units', () => {
  const data = sample(7);
  const snap = decodeSnapshot(data, 'dm_mc02')!;
  assert.equal(snap.channels[0].speed, -350);
  assert.equal(snap.channels[3].speed, 60);
  assert.throws(() => decodeSnapshot(data, 'robomaster_board_c'));
  assert.throws(() => decodeSnapshot(data.slice(4), 'dm_mc02'));
  data[56] = 8;
  assert.equal(decodeSnapshot(data, 'dm_mc02'), undefined);
});

test('bench reports transport delay separately from CAN interval, rejects stalled board and cancellation', async () => {
  let ms = 0;
  const probe = { readMemory: async () => sample(ms += 5) };
  const report = await benchmark(probe, 0, 'dm_mc02', () => false, () => ms);
  assert.match(report, /5.00 \/ 5.00 \/ 5.00/);
  assert.match(report, /200.0 Hz/);
  assert.match(report, /1000 .* -350.00/);
  assert.match(report, /未验证/);
  await assert.rejects(benchmark(probe, 0, 'dm_mc02', () => true), /取消/);
  await assert.rejects(benchmark({ readMemory: async () => sample(1) }, 0, 'dm_mc02',
    () => false, () => ms += 20), /心跳/);
});
