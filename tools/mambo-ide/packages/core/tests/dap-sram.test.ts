// SPDX-License-Identifier: Apache-2.0
import test from 'node:test';
import assert from 'node:assert/strict';
import { WebHidCmsisDapDriver } from '../src/webhid-cmsis-dap.ts';

function mock(reply?: (cmd: Uint8Array, index: number) => Uint8Array | undefined) {
  const driver = new WebHidCmsisDapDriver({ addEventListener() {} } as never);
  const commands: number[] = [];
  let tar = 0;
  Object.assign(driver, { dapCommand: async (cmd: Uint8Array) => {
    commands.push(cmd[0]);
    const block = cmd[0] === 6;
    if (!block) {
      assert.equal(cmd[0], 5);
      assert.equal(cmd[3], 1);
      assert.equal(cmd[8], 5);
      tar = new DataView(cmd.buffer).getUint32(9, true);
      assert.ok(cmd.slice(13).every(r => r === 15));
    } else assert.equal(cmd[4], 15);
    const override = reply?.(cmd, commands.length);
    if (override) return override;
    const words = cmd[2] - (block ? 0 : 2);
    assert.ok(words > 0 && words <= 15);
    const response = new Uint8Array(64);
    response.set(block ? [6, words, 0, 1] : [5, words + 2, 1]);
    for (let i = 0; i < words; i++) {
      new DataView(response.buffer).setUint32((block ? 4 : 3) + i * 4, tar, true);
      tar = (tar & ~1023) | ((tar + 4) & 1023);
    }
    return response;
  } });
  return { driver, commands };
}

test('SRAM: one report for a scalar, block continuation and TAR reload at 1 KiB', async () => {
  const { driver, commands } = mock();
  assert.equal(await driver.readMemU32(0x20000004), 0x20000004);
  const buf = await driver.readMem32Block(0x200003bc, 132);
  assert.deepEqual(commands, [5, 5, 6, 5, 6]);
  for (let i = 0; i < 132; i += 4) assert.equal(new DataView(buf.buffer).getUint32(i, true), 0x200003bc + i);
});

test('SRAM: partial WAIT or unsupported block restarts at current TAR, rejects corruption', async () => {
  for (const error of [[6, 1, 0, 2], [255]]) {
    const { driver, commands } = mock((_, n) => n === 2 ? Uint8Array.from(error) : undefined);
    const buf = await driver.readMem32Block(0x20000000, 68);
    assert.deepEqual(commands, [5, 6, 5]);
    assert.equal(new DataView(buf.buffer).getUint32(64, true), 0x20000040);
  }
  for (const error of [[5, 3, 1], [5, 2, 1, 1, 2, 3, 4], [5, 0, 4], [6, 3, 1]]) {
    await assert.rejects(mock(() => Uint8Array.from(error)).driver.readMemU32(0x20000000));
  }
});
