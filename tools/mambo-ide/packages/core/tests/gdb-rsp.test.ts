// SPDX-License-Identifier: Apache-2.0
import assert from 'node:assert/strict';
import { existsSync } from 'node:fs';
import { readFile } from 'node:fs/promises';
import { createRequire } from 'node:module';
import test from 'node:test';

import {
  AIRCR_SYSRESETREQ,
  BOARD_SPECS,
  BUILD_OUTPUT_PATHS,
  CORTEX_M_DEBUG_REGS,
  CORTEX_M_FAULT_REGS,
  CortexMHardwareDebug,
  CortexMRspServer,
  DEMCR_TRCENA,
  DEMCR_VC_CORERESET,
  DFSR_BKPT,
  DHCSR_C_DEBUGEN,
  DHCSR_C_HALT,
  DHCSR_C_MASKINTS,
  DHCSR_C_STEP,
  DHCSR_DBGKEY,
  DHCSR_S_HALT,
  DHCSR_S_REGRDY,
  MamboCompilerPipeline,
  ObjectCache,
  PyodideConfigScheduler,
  applyUserDebugFlags,
  buildArmMProfileTargetXml,
  buildBoardMemoryMapXml,
  computeConfigFingerprint,
  createCmsisDapDebugTransport,
  createStLinkDebugTransport,
  encodeRspPacket,
  escapeRspBinary,
  hasWasmJspi,
  loadGdbWasmAssets,
  rspChecksum,
  startArmGdbSession,
  unescapeRspBinary,
  type CortexMHaltEvent,
  type CortexMSwdTransport,
  type CreateGdbFactory,
  type WebHidCmsisDapDriver,
  type WebUsbStLinkDriver,
} from '../src/index.ts';

const encoder = new TextEncoder();
const decoder = new TextDecoder();

// ==================== Mock Cortex-M SWD 目标板 ====================

interface MockCortexMOptions {
  fpbRev: 0 | 1;
  fpbNumCode: number;
  dwtNumComp: number;
  failDbgmcuWrites?: boolean;
}

class MockCortexMSwdTarget implements CortexMSwdTransport {
  public readonly probeName = 'Mock Cortex-M SWD';
  public readonly regs = new Map<number, number>();
  public readonly mem = new Map<number, number>(); // byte address -> byte value
  public readonly dhcsrWrites: number[] = [];
  public readonly fpCompWrites: number[] = [];
  public readonly dbgmcuWrites = new Map<number, number>();
  public readonly fpComp = new Uint32Array(16);
  public readonly dwtComp = new Uint32Array(8);
  public readonly dwtMask = new Uint32Array(8);
  public readonly dwtFunction = new Uint32Array(8);

  public dhcsr = DHCSR_C_DEBUGEN | DHCSR_C_HALT | DHCSR_S_HALT | DHCSR_S_REGRDY;
  public demcr = 0;
  public dfsr = 0;
  public fpCtrl: number;
  public dwtCtrl: number;
  public cfsr = 0;
  public hfsr = 0;
  public mmfar = 0;
  public bfar = 0;
  public dcrdr = 0;
  public aircrResets = 0;
  public resetEntryPc = 0x08000100;
  public resetMsp = 0x20020000;
  private readonly failDbgmcuWrites: boolean;

  constructor(options: MockCortexMOptions) {
    // FP_CTRL: REV [31:28], NUM_CODE[6:4] at [14:12], NUM_CODE[3:0] at [7:4]
    const numLo = options.fpbNumCode & 0x0f;
    const numHi = (options.fpbNumCode >>> 4) & 0x07;
    this.fpCtrl = (((options.fpbRev & 0x0f) << 28) | (numHi << 12) | (numLo << 4)) >>> 0;
    this.dwtCtrl = ((options.dwtNumComp & 0x0f) << 28) >>> 0;
    this.failDbgmcuWrites = Boolean(options.failDbgmcuWrites);

    // 预设初始核心寄存器
    for (let i = 0; i <= 12; i++) {
      this.regs.set(i, (0x11110000 + i) >>> 0);
    }
    this.regs.set(13, 0x2001fff0); // sp
    this.regs.set(14, 0x08000201); // lr
    this.regs.set(15, 0x08000100); // pc
    this.regs.set(16, 0x01000000); // xpsr (Thumb bit set)
    this.regs.set(17, 0x2001fff0); // msp
    this.regs.set(18, 0x20010000); // psp
    this.regs.set(20, 0x02000001); // control=0x02, primask=0x01
  }

  public seedMemory(addr: number, data: Uint8Array): void {
    for (let i = 0; i < data.byteLength; i++) {
      this.mem.set((addr + i) >>> 0, data[i]);
    }
  }

  public triggerHardwareBreakpointHit(pc: number): void {
    this.regs.set(15, pc >>> 0);
    this.dfsr |= DFSR_BKPT;
    this.dhcsr = (DHCSR_C_DEBUGEN | DHCSR_C_HALT | DHCSR_S_HALT | DHCSR_S_REGRDY) >>> 0;
  }

  public async readU32(addr: number): Promise<number> {
    const a = addr >>> 0;
    if (a === CORTEX_M_DEBUG_REGS.DHCSR) return this.dhcsr >>> 0;
    if (a === CORTEX_M_DEBUG_REGS.DCRDR) return this.dcrdr >>> 0;
    if (a === CORTEX_M_DEBUG_REGS.DEMCR) return this.demcr >>> 0;
    if (a === CORTEX_M_DEBUG_REGS.DFSR) return this.dfsr >>> 0;
    if (a === CORTEX_M_DEBUG_REGS.FP_CTRL) return this.fpCtrl >>> 0;
    if (a >= CORTEX_M_DEBUG_REGS.FP_COMP0 && a < CORTEX_M_DEBUG_REGS.FP_COMP0 + 64) {
      return this.fpComp[(a - CORTEX_M_DEBUG_REGS.FP_COMP0) >>> 2] >>> 0;
    }
    if (a === CORTEX_M_DEBUG_REGS.DWT_CTRL) return this.dwtCtrl >>> 0;
    if (a >= CORTEX_M_DEBUG_REGS.DWT_COMP0 && a < CORTEX_M_DEBUG_REGS.DWT_COMP0 + 8 * 16) {
      const idx = Math.floor((a - CORTEX_M_DEBUG_REGS.DWT_COMP0) / 16);
      const off = (a - CORTEX_M_DEBUG_REGS.DWT_COMP0) % 16;
      if (off === 0) return this.dwtComp[idx] >>> 0;
      if (off === 4) return this.dwtMask[idx] >>> 0;
      if (off === 8) return this.dwtFunction[idx] >>> 0;
    }
    if (a === CORTEX_M_FAULT_REGS.CFSR) return this.cfsr >>> 0;
    if (a === CORTEX_M_FAULT_REGS.HFSR) return this.hfsr >>> 0;
    if (a === CORTEX_M_FAULT_REGS.MMFAR) return this.mmfar >>> 0;
    if (a === CORTEX_M_FAULT_REGS.BFAR) return this.bfar >>> 0;

    const bytes = await this.readMem32(a, 4);
    return new DataView(bytes.buffer).getUint32(0, true);
  }

  public async writeU32(addr: number, value: number): Promise<void> {
    const a = addr >>> 0;
    const v = value >>> 0;

    if (
      a === CORTEX_M_DEBUG_REGS.DBGMCU_F4_APB1_FZ ||
      a === CORTEX_M_DEBUG_REGS.DBGMCU_F4_APB2_FZ ||
      a === CORTEX_M_DEBUG_REGS.DBGMCU_H7_APB3FZ1 ||
      a === CORTEX_M_DEBUG_REGS.DBGMCU_H7_APB1LFZ1 ||
      a === CORTEX_M_DEBUG_REGS.DBGMCU_H7_APB2FZ1 ||
      a === CORTEX_M_DEBUG_REGS.DBGMCU_H7_APB4FZ1
    ) {
      if (this.failDbgmcuWrites) {
        throw new Error(`Simulated DBGMCU write fault @ 0x${a.toString(16)}`);
      }
      this.dbgmcuWrites.set(a, v);
      return;
    }

    if (a === CORTEX_M_DEBUG_REGS.DHCSR) {
      this.dhcsrWrites.push(v);
      if ((v & 0xffff0000) >>> 0 !== DHCSR_DBGKEY) return;
      const ctrl = v & 0x0f;
      if (ctrl & DHCSR_C_HALT) {
        this.dhcsr = (ctrl | DHCSR_S_HALT | DHCSR_S_REGRDY) >>> 0;
      } else if (ctrl & DHCSR_C_STEP) {
        // 单步推进 2 字节 Thumb 指令并自动回到停机态
        const curPc = this.regs.get(15) ?? 0;
        this.regs.set(15, (curPc + 2) >>> 0);
        this.dhcsr = ((ctrl & ~DHCSR_C_STEP) | DHCSR_C_HALT | DHCSR_S_HALT | DHCSR_S_REGRDY) >>> 0;
      } else {
        // 恢复运行
        this.dhcsr = (ctrl | DHCSR_S_REGRDY) >>> 0;
      }
      return;
    }

    if (a === CORTEX_M_DEBUG_REGS.DCRDR) {
      this.dcrdr = v;
      return;
    }
    if (a === CORTEX_M_DEBUG_REGS.DCRSR) {
      const regSel = v & 0x7f;
      const isWrite = (v & (1 << 16)) !== 0;
      if (isWrite) {
        this.regs.set(regSel, this.dcrdr >>> 0);
      } else {
        this.dcrdr = (this.regs.get(regSel) ?? 0) >>> 0;
      }
      this.dhcsr |= DHCSR_S_REGRDY;
      return;
    }
    if (a === CORTEX_M_DEBUG_REGS.DEMCR) {
      this.demcr = v;
      return;
    }
    if (a === CORTEX_M_DEBUG_REGS.DFSR) {
      // Write-1-to-clear
      this.dfsr = (this.dfsr & ~v) >>> 0;
      return;
    }
    if (a === CORTEX_M_DEBUG_REGS.AIRCR && v === AIRCR_SYSRESETREQ) {
      this.aircrResets++;
      this.regs.set(15, this.resetEntryPc);
      this.regs.set(13, this.resetMsp);
      this.regs.set(17, this.resetMsp);
      if ((this.demcr & DEMCR_VC_CORERESET) !== 0) {
        this.dhcsr = (DHCSR_C_DEBUGEN | DHCSR_C_HALT | DHCSR_S_HALT | DHCSR_S_REGRDY) >>> 0;
      } else {
        this.dhcsr = (DHCSR_C_DEBUGEN | DHCSR_S_REGRDY) >>> 0;
      }
      return;
    }
    if (a === CORTEX_M_DEBUG_REGS.FP_CTRL) {
      if ((v & 0x2) !== 0) {
        this.fpCtrl = ((this.fpCtrl & ~1) | (v & 1)) >>> 0;
      }
      return;
    }
    if (a >= CORTEX_M_DEBUG_REGS.FP_COMP0 && a < CORTEX_M_DEBUG_REGS.FP_COMP0 + 64) {
      this.fpComp[(a - CORTEX_M_DEBUG_REGS.FP_COMP0) >>> 2] = v;
      this.fpCompWrites.push(v);
      return;
    }
    if (a >= CORTEX_M_DEBUG_REGS.DWT_COMP0 && a < CORTEX_M_DEBUG_REGS.DWT_COMP0 + 8 * 16) {
      const idx = Math.floor((a - CORTEX_M_DEBUG_REGS.DWT_COMP0) / 16);
      const off = (a - CORTEX_M_DEBUG_REGS.DWT_COMP0) % 16;
      if (off === 0) this.dwtComp[idx] = v;
      if (off === 4) this.dwtMask[idx] = v;
      if (off === 8) this.dwtFunction[idx] = v;
      return;
    }

    const buf = new Uint8Array(4);
    new DataView(buf.buffer).setUint32(0, v, true);
    await this.writeMem32(a, buf);
  }

  public async readMem32(addr: number, length: number): Promise<Uint8Array> {
    assert.equal(addr & 3, 0, `readMem32 addr 必须 4 字节对齐: 0x${addr.toString(16)}`);
    assert.equal(length & 3, 0, `readMem32 length 必须 4 字节对齐: ${length}`);
    const out = new Uint8Array(length);
    for (let i = 0; i < length; i++) {
      out[i] = this.mem.get((addr + i) >>> 0) ?? 0;
    }
    return out;
  }

  public async writeMem32(addr: number, data: Uint8Array): Promise<void> {
    assert.equal(addr & 3, 0, `writeMem32 addr 必须 4 字节对齐: 0x${addr.toString(16)}`);
    assert.equal(data.byteLength & 3, 0, `writeMem32 length 必须 4 字节对齐: ${data.byteLength}`);
    for (let i = 0; i < data.byteLength; i++) {
      this.mem.set((addr + i) >>> 0, data[i]);
    }
  }
}

/** 从 RSP 原始回复流中解析出所有 ACK/NACK 与帧载荷 */
function parseRspStream(raw: string): { acks: string[]; packets: string[] } {
  const acks: string[] = [];
  const packets: string[] = [];
  let i = 0;
  while (i < raw.length) {
    const ch = raw[i];
    if (ch === '+' || ch === '-') {
      acks.push(ch);
      i++;
    } else if (ch === '$') {
      const hash = raw.indexOf('#', i + 1);
      assert.ok(hash > i, `不完整的 RSP 响应帧: ${raw.slice(i)}`);
      const payload = raw.slice(i + 1, hash);
      const csum = raw.slice(hash + 1, hash + 3);
      const expected = rspChecksum(encoder.encode(payload)).toString(16).padStart(2, '0');
      assert.equal(csum.toLowerCase(), expected, `RSP 响应校验和错误: ${payload}`);
      packets.push(payload);
      i = hash + 3;
    } else {
      i++;
    }
  }
  return { acks, packets };
}

function createHarness(target: MockCortexMSwdTarget, board: 'robomaster_board_c' | 'robomaster_board_a' | 'dm_mc02') {
  let replyLog = '';
  const halts: CortexMHaltEvent[] = [];
  const server = new CortexMRspServer({
    transport: target,
    board,
    pollIntervalMs: 10,
    onReply: (bytes) => {
      replyLog += decoder.decode(bytes);
    },
    onHalted: (ev) => {
      halts.push(ev);
    },
  });

  const send = async (payload: string | Uint8Array): Promise<{ acks: string[]; packets: string[]; raw: string }> => {
    replyLog = '';
    server.feedBytes(encodeRspPacket(payload));
    await server.flush();
    const parsed = parseRspStream(replyLog);
    return { ...parsed, raw: replyLog };
  };

  return {
    server,
    halts,
    send,
    takeRaw: () => {
      const out = replyLog;
      replyLog = '';
      return out;
    },
  };
}

// ==================== 1. RSP 帧编解码、转义、校验和与 NoAckMode ====================

test('RSP 帧解析、二进制转义、校验和、分片粘包与 QStartNoAckMode', async () => {
  const tricky = new Uint8Array([0x00, 0x24 /* $ */, 0x23 /* # */, 0x7d /* } */, 0x2a /* * */, 0xff]);
  const escaped = escapeRspBinary(tricky);
  assert.ok(!escaped.includes(0x24) && !escaped.includes(0x23) && !escaped.includes(0x2a));
  assert.deepEqual(unescapeRspBinary(escaped), tricky);

  const target = new MockCortexMSwdTarget({ fpbRev: 0, fpbNumCode: 6, dwtNumComp: 4 });
  const h = createHarness(target, 'robomaster_board_c');

  // 坏校验和应回 '-'
  h.server.feedBytes(encoder.encode('$?#00'));
  await h.server.flush();
  assert.equal(h.takeRaw(), '-');

  // 逐字节分片 + 多包粘包喂入
  const combined = new Uint8Array([
    ...encodeRspPacket('qC'),
    ...encodeRspPacket('qfThreadInfo'),
    ...encodeRspPacket('qsThreadInfo'),
  ]);
  for (let i = 0; i < combined.byteLength; i++) {
    h.server.feedBytes(combined.subarray(i, i + 1));
  }
  await h.server.flush();
  const multi = parseRspStream(h.takeRaw());
  assert.deepEqual(multi.acks, ['+', '+', '+']);
  assert.deepEqual(multi.packets, ['QC01', 'm01', 'l']);

  // NACK 重发上一次响应包
  h.server.feedBytes(encoder.encode('-'));
  await h.server.flush();
  assert.deepEqual(parseRspStream(h.takeRaw()).packets, ['l']);

  // 协商 QStartNoAckMode：协商包本身带 '+' ACK，之后关闭 ACK
  const noAck = await h.send('QStartNoAckMode');
  assert.deepEqual(noAck.acks, ['+']);
  assert.deepEqual(noAck.packets, ['OK']);
  assert.equal(h.server.isNoAckMode, true);

  const after = await h.send('?');
  assert.deepEqual(after.acks, []);
  assert.deepEqual(after.packets, ['T05thread:01;']);

  await h.server.dispose();
});

// ==================== 2. STM32F407 (FPB v1) 全套硬件调试与 RSP 协议 ====================

test('STM32F407 (FPB v1): target.xml / memory-map / 寄存器 / 非对齐内存 / 断点 / 观察点 / 屏蔽中断单步 / monitor / DBGMCU', async () => {
  const target = new MockCortexMSwdTarget({ fpbRev: 0, fpbNumCode: 6, dwtNumComp: 4 });
  target.seedMemory(0x20000000, new Uint8Array([0x10, 0x20, 0x30, 0x40, 0x50, 0x60, 0x70, 0x80, 0x90, 0xa0, 0xb0, 0xc0]));
  target.cfsr = (1 << 9) | (1 << 15) | (1 << 25); // PRECISERR | BFARVALID | DIVBYZERO
  target.hfsr = 1 << 30; // FORCED
  target.bfar = 0xdeadbeef;

  const h = createHarness(target, 'robomaster_board_c');
  const attachInfo = await h.server.attach();
  assert.equal(attachInfo.fpbRev, 0);
  assert.equal(attachInfo.fpbNumCode, 6);
  assert.equal(attachInfo.dwtNumComp, 4);
  assert.equal((target.demcr & DEMCR_TRCENA) !== 0, true);
  // 验证 F4 DBGMCU 冻结 TIM/WWDG/IWDG
  assert.ok(target.dbgmcuWrites.has(CORTEX_M_DEBUG_REGS.DBGMCU_F4_APB1_FZ));
  assert.ok(target.dbgmcuWrites.has(CORTEX_M_DEBUG_REGS.DBGMCU_F4_APB2_FZ));

  // qSupported
  const sup = await h.send('qSupported:multiprocess+;xmlRegisters=arm');
  assert.ok(sup.packets[0].includes('PacketSize=1000'));
  assert.ok(sup.packets[0].includes('hwbreak+'));
  assert.ok(sup.packets[0].includes('QStartNoAckMode+'));
  assert.ok(sup.packets[0].includes('qXfer:features:read+'));
  assert.ok(sup.packets[0].includes('qXfer:memory-map:read+'));
  assert.ok(sup.packets[0].includes('vContSupported+'));

  // qXfer:features:read:target.xml 分片拼装验证 17 个核心寄存器
  let xml = '';
  let offset = 0;
  while (true) {
    const r = await h.send(`qXfer:features:read:target.xml:${offset.toString(16)},80`);
    const chunk = r.packets[0];
    xml += chunk.slice(1);
    if (chunk[0] === 'l') break;
    assert.equal(chunk[0], 'm');
    offset += chunk.length - 1;
  }
  assert.equal(xml, buildArmMProfileTargetXml());
  assert.ok(xml.includes('org.gnu.gdb.arm.m-profile'));
  assert.ok(xml.includes('name="xpsr" bitsize="32" regnum="16"'));

  // qXfer:memory-map:read 验证 F407 1MB Flash + 128KB SRAM + 64KB CCM
  const memMapRes = await h.send('qXfer:memory-map:read::0,1000');
  assert.equal(memMapRes.packets[0][0], 'l');
  const memMapXml = memMapRes.packets[0].slice(1);
  assert.equal(memMapXml, buildBoardMemoryMapXml(BOARD_SPECS.robomaster_board_c));
  assert.ok(memMapXml.includes('type="flash" start="0x8000000" length="0x100000"'));
  assert.ok(memMapXml.includes('type="ram" start="0x20000000" length="0x20000"'));
  assert.ok(memMapXml.includes('type="ram" start="0x10000000" length="0x10000"'));

  // 另校验 Board A (2MB Flash) 与 DM-MC02 (AXI SRAM + DTCM) memory-map
  const boardAMap = buildBoardMemoryMapXml(BOARD_SPECS.robomaster_board_a);
  assert.ok(boardAMap.includes('type="flash" start="0x8000000" length="0x200000"'));
  const h7Map = buildBoardMemoryMapXml(BOARD_SPECS.dm_mc02);
  assert.ok(h7Map.includes('type="ram" start="0x24000000" length="0x50000"'));
  assert.ok(h7Map.includes('type="ram" start="0x20000000" length="0x20000"'));

  // g / G / p / P 寄存器读写
  const gRes = await h.send('g');
  assert.equal(gRes.packets[0].length, 17 * 8);
  assert.equal(gRes.packets[0].slice(0, 8), '00001111'); // r0 = 0x11110000 LE
  assert.equal(gRes.packets[0].slice(15 * 8, 16 * 8), '00010008'); // pc = 0x08000100 LE

  assert.equal((await h.send('p0')).packets[0], '00001111');
  assert.equal((await h.send('p11')).packets[0], 'f0ff0120'); // msp (17 = 0x11)
  assert.equal((await h.send('p14')).packets[0], '01000002'); // special (20 = 0x14)
  assert.equal((await h.send('P0=78563412')).packets[0], 'OK');
  assert.equal(target.regs.get(0), 0x12345678);

  // 非 4 字节对齐内存 m / M / X 读写，验证邻近字节不损坏
  assert.equal((await h.send('m20000001,5')).packets[0], '2030405060');
  assert.equal((await h.send('M20000001,3:aabbcc')).packets[0], 'OK');
  assert.equal((await h.send('m20000000,8')).packets[0], '10aabbcc50607080');

  // X 二进制写入包含转义特殊字符 ($, #, }, *) 到非对齐地址 0x20000003
  // encodeRspPacket 会自动执行一次 RSP 特殊字节转义与校验和计算
  const xHeader = encoder.encode('X20000003,4:');
  const xRawBytes = new Uint8Array([0x24, 0x23, 0x7d, 0x2a]);
  const xPayload = new Uint8Array(xHeader.byteLength + xRawBytes.byteLength);
  xPayload.set(xHeader, 0);
  xPayload.set(xRawBytes, xHeader.byteLength);
  const xRes = await h.send(xPayload);
  assert.equal(xRes.packets[0], 'OK');
  assert.equal((await h.send('m20000002,6')).packets[0], 'bb24237d2a80');

  // SVD 外设共享读写接口复用同一 SWD 串行锁
  await h.server.writeTargetU32(0x20000008, 0xcafebabe);
  assert.equal(await h.server.readTargetU32(0x20000008), 0xcafebabe);
  const svdBytes = await h.server.readTargetMemory(0x20000009, 2);
  assert.deepEqual(svdBytes, new Uint8Array([0xba, 0xfe]));

  // FPB v1 硬件断点：低半字 (0x40000001) 与高半字 (0x80000001)，Z0 Flash 自动降级为 FPB
  assert.equal((await h.send('Z0,08000100,2')).packets[0], 'OK');
  assert.equal(target.fpComp[0], 0x48000101); // REPLACE=01 (lower), addr=0x08000100, EN=1
  assert.equal((await h.send('Z1,08000102,2')).packets[0], 'OK');
  assert.equal(target.fpComp[1], 0x88000101); // REPLACE=10 (upper), addr=0x08000102, EN=1

  // 填满剩余 4 个 FPB 槽位后第 7 个返回 E01
  for (let i = 0; i < 4; i++) {
    assert.equal((await h.send(`Z1,${(0x08000200 + i * 4).toString(16)},2`)).packets[0], 'OK');
  }
  assert.equal((await h.send('Z1,08000300,2')).packets[0], 'E01');

  // 删除一个断点并确认对应 FP_COMP 清零
  assert.equal((await h.send('z0,08000100,2')).packets[0], 'OK');
  assert.equal(target.fpComp[0], 0);

  // DWT 观察点 Z2 (write=6), Z3 (read=5), Z4 (access=7) & 删除
  assert.equal((await h.send('Z2,20000010,4')).packets[0], 'OK');
  assert.equal(target.dwtComp[0], 0x20000010);
  assert.equal(target.dwtMask[0], 2); // log2(4) = 2
  assert.equal(target.dwtFunction[0], 0x6);

  assert.equal((await h.send('Z3,20000020,2')).packets[0], 'OK');
  assert.equal(target.dwtFunction[1], 0x5);
  assert.equal(target.dwtMask[1], 1);

  assert.equal((await h.send('Z4,20000030,1')).packets[0], 'OK');
  assert.equal(target.dwtFunction[2], 0x7);
  assert.equal(target.dwtMask[2], 0);

  assert.equal((await h.send('z3,20000020,2')).packets[0], 'OK');
  assert.equal(target.dwtFunction[1], 0);

  // 屏蔽中断单步：必须先 C_HALT|C_MASKINTS -> C_STEP|C_MASKINTS -> 清 C_MASKINTS
  target.dhcsrWrites.length = 0;
  const stepRes = await h.send('vCont;s');
  assert.equal(stepRes.packets[0], 'T05thread:01;');
  assert.equal(target.regs.get(15), 0x08000102);
  assert.deepEqual(target.dhcsrWrites, [
    (DHCSR_DBGKEY | DHCSR_C_DEBUGEN | DHCSR_C_HALT | DHCSR_C_MASKINTS) >>> 0,
    (DHCSR_DBGKEY | DHCSR_C_DEBUGEN | DHCSR_C_STEP | DHCSR_C_MASKINTS) >>> 0,
    (DHCSR_DBGKEY | DHCSR_C_DEBUGEN | DHCSR_C_HALT) >>> 0,
  ]);

  // 异步运行 + 硬件断点命中推送 T05hwbreak:;thread:01; + onHalted 回调
  const contRes = await h.send('vCont;c');
  assert.equal(contRes.packets.length, 0);
  assert.equal(h.server.isRunning, true);

  target.triggerHardwareBreakpointHit(0x08000102);
  await new Promise((r) => setTimeout(r, 45));
  const asyncHit = parseRspStream(h.takeRaw());
  assert.deepEqual(asyncHit.packets, ['T05hwbreak:;thread:01;']);
  assert.equal(h.server.isRunning, false);
  assert.equal(h.halts[h.halts.length - 1]?.reason, 'hwbreak');

  // 运行中 Ctrl-C (0x03) 停核并回报 S02
  await h.send('c');
  assert.equal(h.server.isRunning, true);
  h.server.feedBytes(new Uint8Array([0x03]));
  await h.server.flush();
  assert.deepEqual(parseRspStream(h.takeRaw()).packets, ['S02']);
  assert.equal(h.server.isRunning, false);

  // monitor 命令：reset halt / fault / regs
  const monResetHalt = await h.send(`qRcmd,${Buffer.from('reset halt').toString('hex')}`);
  assert.equal(monResetHalt.packets.length, 2);
  assert.equal(monResetHalt.packets[0][0], 'O');
  assert.ok(Buffer.from(monResetHalt.packets[0].slice(1), 'hex').toString('utf8').includes('reset and halted'));
  assert.equal(monResetHalt.packets[1], 'OK');
  assert.equal(target.aircrResets, 1);
  assert.equal(target.demcr & DEMCR_VC_CORERESET, 0, 'resetHalt 完成后必须清除 VC_CORERESET');
  assert.equal(target.regs.get(15), target.resetEntryPc);

  const monFault = await h.send(`qRcmd,${Buffer.from('fault').toString('hex')}`);
  const faultText = Buffer.from(monFault.packets[0].slice(1), 'hex').toString('utf8');
  assert.ok(faultText.includes('deadbeef'));
  assert.ok(faultText.includes('HFSR.FORCED'));

  const monRegs = await h.send(`qRcmd,${Buffer.from('regs').toString('hex')}`);
  const regsText = Buffer.from(monRegs.packets[0].slice(1), 'hex').toString('utf8');
  assert.ok(regsText.includes('xpsr ='));
  assert.ok(regsText.includes('primask=0x01'));

  // Detach (D) 清理全部硬件断点与观察点
  assert.equal((await h.send('D')).packets[0], 'OK');
  for (let i = 0; i < 6; i++) {
    assert.equal(target.fpComp[i], 0, `Detach 后 FP_COMP${i} 必须清零`);
  }
  for (let i = 0; i < 4; i++) {
    assert.equal(target.dwtFunction[i], 0, `Detach 后 DWT_FUNCTION${i} 必须清零`);
  }
});

// ==================== 3. STM32H723 (FPB v2) & DBGMCU 宽容回退 ====================

test('STM32H723 (FPB v2): 全地址硬件断点编码、H7 DBGMCU 冻结与写失败宽容忽略', async () => {
  const target = new MockCortexMSwdTarget({ fpbRev: 1, fpbNumCode: 8, dwtNumComp: 4 });
  const hw = new CortexMHardwareDebug(target, 'dm_mc02');

  const info = await hw.attach();
  assert.equal(info.fpbRev, 1);
  assert.equal(info.fpbNumCode, 8);
  assert.ok(target.dbgmcuWrites.has(CORTEX_M_DEBUG_REGS.DBGMCU_H7_APB3FZ1));
  assert.ok(target.dbgmcuWrites.has(CORTEX_M_DEBUG_REGS.DBGMCU_H7_APB1LFZ1));
  assert.ok(target.dbgmcuWrites.has(CORTEX_M_DEBUG_REGS.DBGMCU_H7_APB2FZ1));

  // FPB v2 支持任意 32 位地址编码 (addr & ~1) | 1
  const s0 = await hw.addHardwareBreakpoint(0x08001234);
  const s1 = await hw.addHardwareBreakpoint(0x20000402);
  assert.equal(s0, 0);
  assert.equal(s1, 1);
  assert.equal(target.fpComp[0], 0x08001235);
  assert.equal(target.fpComp[1], 0x20000403);

  await hw.clearAllBreakpoints();
  assert.equal(target.fpComp[0], 0);
  assert.equal(target.fpComp[1], 0);

  // DBGMCU 写入失败时必须宽容忽略，绝不中断停核
  const faultyTarget = new MockCortexMSwdTarget({
    fpbRev: 1,
    fpbNumCode: 8,
    dwtNumComp: 4,
    failDbgmcuWrites: true,
  });
  const faultyHw = new CortexMHardwareDebug(faultyTarget, 'dm_mc02');
  await assert.doesNotReject(() => faultyHw.attach());
});

// ==================== 4. 探针适配器映射校验 ====================

test('ST-Link 与 CMSIS-DAP 调试传输适配器正确映射底层读写方法', async () => {
  const calls: string[] = [];
  const fakeStLink = {
    probeName: 'ST-LINK/V3',
    async readU32(addr: number) {
      calls.push(`stlink.readU32:${addr.toString(16)}`);
      return 0x1234;
    },
    async writeU32(addr: number, val: number) {
      calls.push(`stlink.writeU32:${addr.toString(16)}=${val.toString(16)}`);
    },
    async readMem32(addr: number, len: number) {
      calls.push(`stlink.readMem32:${addr.toString(16)}:${len}`);
      return new Uint8Array(len);
    },
    async writeMem32(addr: number, data: Uint8Array) {
      calls.push(`stlink.writeMem32:${addr.toString(16)}:${data.byteLength}`);
    },
    async close() {
      calls.push('stlink.close');
    },
  } as unknown as WebUsbStLinkDriver;

  const fakeDap = {
    probeName: 'CMSIS-DAP v2',
    async readMemU32(addr: number) {
      calls.push(`dap.readMemU32:${addr.toString(16)}`);
      return 0x5678;
    },
    async writeMemU32(addr: number, val: number) {
      calls.push(`dap.writeMemU32:${addr.toString(16)}=${val.toString(16)}`);
    },
    async readMem32Block(addr: number, len: number) {
      calls.push(`dap.readMem32Block:${addr.toString(16)}:${len}`);
      return new Uint8Array(len);
    },
    async writeMem32Block(addr: number, data: Uint8Array) {
      calls.push(`dap.writeMem32Block:${addr.toString(16)}:${data.byteLength}`);
    },
    async close() {
      calls.push('dap.close');
    },
  } as unknown as WebHidCmsisDapDriver;

  const stTransport = createStLinkDebugTransport(fakeStLink);
  assert.equal(stTransport.probeName, 'ST-LINK/V3');
  assert.equal(await stTransport.readU32(0xe000edf0), 0x1234);
  await stTransport.writeU32(0xe000edf0, 0xa05f0003);
  await stTransport.readMem32(0x20000000, 8);
  await stTransport.writeMem32(0x20000000, new Uint8Array(4));
  await stTransport.close?.();

  const dapTransport = createCmsisDapDebugTransport(fakeDap);
  assert.equal(dapTransport.probeName, 'CMSIS-DAP v2');
  assert.equal(await dapTransport.readU32(0xe000edf0), 0x5678);
  await dapTransport.writeU32(0xe000edf0, 0xa05f0001);
  await dapTransport.readMem32(0x20000000, 12);
  await dapTransport.writeMem32(0x20000000, new Uint8Array(8));
  await dapTransport.close?.();

  assert.deepEqual(calls, [
    'stlink.readU32:e000edf0',
    'stlink.writeU32:e000edf0=a05f0003',
    'stlink.readMem32:20000000:8',
    'stlink.writeMem32:20000000:4',
    'stlink.close',
    'dap.readMemU32:e000edf0',
    'dap.writeMemU32:e000edf0=a05f0001',
    'dap.readMem32Block:20000000:12',
    'dap.writeMem32Block:20000000:8',
    'dap.close',
  ]);
});

// ==================== 5. compiler-pipeline Debug 模式与默认 -g ====================

test('compiler-pipeline: 默认给用户源码补 -g，debug: true 降级优化为 -Og 且不影响 SDK 标志', async () => {
  assert.deepEqual(applyUserDebugFlags(['-O2', '-Wall'], false), ['-O2', '-Wall', '-g']);
  assert.deepEqual(applyUserDebugFlags(['-O2', '-g2'], false), ['-O2', '-g2']);
  assert.deepEqual(applyUserDebugFlags(['-Os', '-Wall'], true), ['-Og', '-Wall', '-g']);
  assert.deepEqual(applyUserDebugFlags(['-O3', '-g0'], true), ['-Og', '-g']);

  const scheduler = new PyodideConfigScheduler();
  const baseInput = {
    board: 'robomaster_board_c' as const,
    boardDts: '/ {};',
    boardDefconfig: 'CONFIG_ARM=y\n',
    prjConf: '',
  };
  const fp = await computeConfigFingerprint(baseInput);
  scheduler.seedBaseline(fp, {
    zephyrDts: '/ {};',
    devicetreeGeneratedH: '#define DT_OK 1\n',
    dotConfig: 'CONFIG_ARM=y\n',
    autoconfH: '#define CONFIG_ARM 1\n',
    kconfigValues: { CONFIG_ARM: true },
  });

  const pipeline = new MamboCompilerPipeline({
    toolchain: {
      async runClang() {
        return { exitCode: 0, stdout: '', stderr: '', files: {} };
      },
      async runLld() {
        return { exitCode: 0, stdout: '', stderr: '', files: {} };
      },
      async runObjcopy() {
        return { exitCode: 0, stdout: '', stderr: '', files: {} };
      },
      async runSize() {
        return { exitCode: 0, stdout: '', stderr: '', files: {} };
      },
    },
    codegen: scheduler,
    objectCache: new ObjectCache({ forceMemory: true }),
    manifests: {
      robomaster_board_c: {
        board: 'robomaster_board_c',
        tier1Archives: [],
        commonFlags: ['-O2'],
        commonDefines: ['__ZEPHYR__'],
        includeDirs: ['include'],
        linkerScriptPath: 'linker.cmd',
        sources: [{ path: 'kernel/init.c', whenAll: ['CONFIG_ARM'] }],
      },
      robomaster_board_a: {
        board: 'robomaster_board_a',
        tier1Archives: [],
        commonFlags: [],
        commonDefines: [],
        includeDirs: [],
        linkerScriptPath: 'linker.cmd',
        sources: [],
      },
      dm_mc02: {
        board: 'dm_mc02',
        tier1Archives: [],
        commonFlags: [],
        commonDefines: [],
        includeDirs: [],
        linkerScriptPath: 'linker.cmd',
        sources: [],
      },
    },
  });

  const baseProject = {
    board: 'robomaster_board_c' as const,
    dryRun: true,
    sdkFiles: {
      'mambo/boards/dji/robomaster_board_c/robomaster_board_c.dts': '/ {};',
      'mambo/boards/dji/robomaster_board_c/robomaster_board_c_defconfig': 'CONFIG_ARM=y\n',
      'kernel/init.c': 'void kinit(void) {}\n',
      'linker.cmd': 'SECTIONS {}',
    },
    appFiles: {
      'src/main.c': 'int main(void) { return 0; }\n',
    },
  };

  // 普通构建：user 源码自带 -g 且保留 -O2；SDK 源码不追加 -g
  const normal = await pipeline.build(baseProject);
  const normalUser = normal.compileCommands.find((c) => c.file === 'src/main.c')!;
  const normalSdk = normal.compileCommands.find((c) => c.file === 'kernel/init.c')!;
  assert.ok(normalUser.arguments.includes('-O2'));
  assert.ok(normalUser.arguments.includes('-g'));
  assert.ok(normalSdk.arguments.includes('-O2'));
  assert.ok(!normalSdk.arguments.includes('-g'));

  // Debug 构建：user 源码 -O2 -> -Og 并附带 -g；SDK 源码仍保持 -O2
  const dbg = await pipeline.build({ ...baseProject, debug: true });
  const dbgUser = dbg.compileCommands.find((c) => c.file === 'src/main.c')!;
  const dbgSdk = dbg.compileCommands.find((c) => c.file === 'kernel/init.c')!;
  assert.ok(dbgUser.arguments.includes('-Og'));
  assert.ok(!dbgUser.arguments.includes('-O2'));
  assert.ok(dbgUser.arguments.includes('-g'));
  assert.ok(dbgSdk.arguments.includes('-O2'));
  assert.ok(dbg.buildOutputs[BUILD_OUTPUT_PATHS.westTrace]);
});

// ==================== 6. gdb-wasm-host 资产加载测试 ====================

test('gdb-wasm-host: loadGdbWasmAssets 流式解压校验 wasm 魔数并加载 gdb.js 工厂', async () => {
  const fakeWasm = new Uint8Array([0x00, 0x61, 0x73, 0x6d, 0x01, 0x00, 0x00, 0x00]);
  const compressedStream = new Blob([fakeWasm]).stream().pipeThrough(new CompressionStream('gzip'));
  const gzWasm = new Uint8Array(await new Response(compressedStream).arrayBuffer());
  const fakeJs = '#!/usr/bin/env node\nvar createGdb = async function(arg) { return { arg }; };\n';

  const mockFetch = (async (input: string | URL | Request) => {
    const url = String(input);
    if (url.endsWith('.wasm.gz')) {
      return new Response(gzWasm, { status: 200, headers: { 'content-type': 'application/octet-stream' } });
    }
    if (url.endsWith('gdb.js')) {
      return new Response(fakeJs, { status: 200, headers: { 'content-type': 'application/javascript' } });
    }
    return new Response('not found', { status: 404 });
  }) as typeof fetch;

  const phases: string[] = [];
  const assets = await loadGdbWasmAssets({
    wasmGzUrl: 'https://example.local/gdb.wasm.gz',
    gdbJsUrl: 'https://example.local/gdb.js',
    fetchImpl: mockFetch,
    onProgress: (p) => phases.push(p.phase),
  });
  assert.deepEqual(assets.wasm, fakeWasm);
  assert.equal(typeof assets.createGdb, 'function');
  assert.ok(phases.includes('wasm') && phases.includes('js') && phases.includes('ready'));
});

// ==================== 7. 真实 arm-none-eabi-gdb-wasm 端到端集成测试 ====================

const GDB_WASM_PKG_DIR = '/tmp/gdb-poc/node_modules/arm-none-eabi-gdb-wasm';
const GDB_JS_PATH = `${GDB_WASM_PKG_DIR}/dist/gdb.js`;
const GDB_WASM_PATH = `${GDB_WASM_PKG_DIR}/dist/gdb.wasm`;

test('集成测试: 真实 arm-none-eabi-gdb-wasm + CortexMRspServer (target remote -> 读寄存器 -> 硬件断点 -> 单步 -> 退出)', async (t) => {
  if (!hasWasmJspi()) {
    t.skip('当前 Node 进程未启用 WebAssembly JSPI (--experimental-wasm-jspi --experimental-wasm-exnref)');
    return;
  }
  if (!existsSync(GDB_JS_PATH) || !existsSync(GDB_WASM_PATH)) {
    t.skip(`未检测到 ${GDB_WASM_PKG_DIR}，跳过真实 gdb.wasm 集成测试`);
    return;
  }

  const require = createRequire(import.meta.url);
  const createGdb = require(GDB_JS_PATH) as CreateGdbFactory;
  const wasmBytes = await readFile(GDB_WASM_PATH);

  const target = new MockCortexMSwdTarget({ fpbRev: 0, fpbNumCode: 6, dwtNumComp: 4 });
  target.regs.set(0, 0x12345678);
  target.regs.set(13, 0x2001ff00);
  target.regs.set(15, 0x08000100);
  target.regs.set(16, 0x01000000);
  // 在 Flash 0x08000100 放入合法 Thumb NOP 指令 (0xbf00)，供 GDB 反汇编/检查 PC
  target.seedMemory(0x08000100, new Uint8Array([0x00, 0xbf, 0x00, 0xbf, 0x00, 0xbf, 0x00, 0xbf]));

  let stdoutAll = '';
  let stderrAll = '';
  const lineWaiters: Array<{ pattern: RegExp; resolve: (line: string) => void }> = [];
  let pendingLine = '';

  const pushStdout = (chunk: string) => {
    stdoutAll += chunk;
    pendingLine += chunk;
    const parts = pendingLine.split(/\r?\n/);
    pendingLine = parts.pop() ?? '';
    for (const line of parts) {
      for (let i = lineWaiters.length - 1; i >= 0; i--) {
        if (lineWaiters[i].pattern.test(line)) {
          const [w] = lineWaiters.splice(i, 1);
          w.resolve(line);
        }
      }
    }
  };

  const waitForLine = (pattern: RegExp, timeoutMs = 10000): Promise<string> => {
    const existing = stdoutAll.split(/\r?\n/).find((l) => pattern.test(l));
    if (existing) return Promise.resolve(existing);
    return new Promise<string>((resolve, reject) => {
      const waiter = { pattern, resolve: (line: string) => { clearTimeout(timer); resolve(line); } };
      const timer = setTimeout(() => {
        const idx = lineWaiters.indexOf(waiter);
        if (idx >= 0) lineWaiters.splice(idx, 1);
        reject(new Error(`等待 GDB MI 输出超时 (${pattern})\nSTDOUT:\n${stdoutAll}\nSTDERR:\n${stderrAll}`));
      }, timeoutMs);
      lineWaiters.push(waiter);
    });
  };

  let session!: Awaited<ReturnType<typeof startArmGdbSession>>;
  const rspServer = new CortexMRspServer({
    transport: target,
    board: 'robomaster_board_c',
    pollIntervalMs: 20,
    onReply: (bytes) => {
      session.remote(bytes);
    },
  });
  await rspServer.attach();

  session = await startArmGdbSession({
    createGdb,
    wasm: wasmBytes,
    args: ['-nx', '--interpreter=mi3'],
    onStdout: pushStdout,
    onStderr: (text) => {
      stderrAll += text;
    },
    onRemote: (bytes) => {
      rspServer.feedBytes(bytes);
    },
  });

  try {
    // 1. 等待 GDB MI3 就绪
    await waitForLine(/^\(gdb\)/);

    // 2. target remote /dev/remote
    session.stdin('1-target-select remote /dev/remote\n');
    const connLine = await waitForLine(/^1\^connected/);
    assert.ok(connLine.startsWith('1^connected'));
    assert.ok(!stderrAll.includes('Truncated register'), `不应出现 Truncated register 报错: ${stderrAll}`);

    // 3. 查询寄存器名称表并读取 r0, sp, pc, xpsr（兼容 ARM GDB 17 内部 xpsr 寄存器编号 25）
    session.stdin('20-data-list-register-names\n');
    const namesLine = await waitForLine(/^20\^done/);
    const nameMatches = Array.from(namesLine.matchAll(/"([^"]*)"/g), (m) => m[1]);
    const r0Idx = nameMatches.indexOf('r0');
    const spIdx = nameMatches.indexOf('sp');
    const pcIdx = nameMatches.indexOf('pc');
    const xpsrIdx = nameMatches.indexOf('xpsr');
    assert.ok(r0Idx >= 0 && spIdx >= 0 && pcIdx >= 0 && xpsrIdx >= 0, `缺少核心寄存器名: ${namesLine}`);

    session.stdin(`2-data-list-register-values x ${r0Idx} ${spIdx} ${pcIdx} ${xpsrIdx}\n`);
    const regsLine = await waitForLine(/^2\^done/);
    assert.ok(regsLine.includes(`{number="${r0Idx}",value="0x12345678"}`), `r0 不匹配: ${regsLine}`);
    assert.ok(regsLine.includes(`{number="${spIdx}",value="0x2001ff00"}`), `sp 不匹配: ${regsLine}`);
    assert.ok(regsLine.includes(`{number="${pcIdx}",value="0x8000100"}`), `pc 不匹配: ${regsLine}`);
    assert.ok(regsLine.includes(`{number="${xpsrIdx}",value="0x1000000"}`), `xpsr 不匹配: ${regsLine}`);

    // 4. 设置硬件断点 @ 0x08000104 (Flash)
    session.stdin('3-break-insert -h *0x08000104\n');
    const bkptLine = await waitForLine(/^3\^done/);
    assert.ok(bkptLine.includes('bkpt='), `设置硬件断点失败: ${bkptLine}`);

    // 5. 执行指令级单步（触发 GDB 下发 Z1 硬件断点并单步执行）
    target.dhcsrWrites.length = 0;
    target.fpCompWrites.length = 0;
    session.stdin('4-exec-step-instruction\n');
    await waitForLine(/^4\^running/);
    const stoppedLine = await waitForLine(/^\*stopped,reason="end-stepping-range"/);
    assert.ok(stoppedLine.includes('0x08000102'), `单步后 PC 应推进到 0x08000102: ${stoppedLine}`);
    assert.ok(
      target.fpCompWrites.includes(0x48000105),
      `真实 GDB 必须通过 Z1 向 FPB v1 写入 0x08000104 硬件断点 (0x48000105)，实测: ${target.fpCompWrites.map((v) => v.toString(16)).join(',')}`
    );
    assert.ok(
      target.dhcsrWrites.includes((DHCSR_DBGKEY | DHCSR_C_DEBUGEN | DHCSR_C_STEP | DHCSR_C_MASKINTS) >>> 0),
      '真实 GDB 单步必须触发屏蔽中断单步 DHCSR 序列'
    );

    // 6. 验证 monitor fault / reset halt 经由真实 GDB 转发
    session.stdin('5-interpreter-exec console "monitor reset halt"\n');
    await waitForLine(/^5\^done/);
    assert.equal(target.aircrResets, 1);

    // 7. 优雅退出
    session.stdin('6-gdb-exit\n');
    const exitCode = await session.exited;
    assert.equal(exitCode, 0);
  } finally {
    session.terminate();
    await rspServer.dispose();
  }
});

// ==================== 6. Zephyr RTOS 多线程视图 (qXfer:threads / qThreadExtraInfo / 休眠上下文恢复) ====================

test('Zephyr RTOS 多线程视图: 枚举链表、qXfer:threads:read、Hg 休眠线程寄存器还原 (基本/FPU 栈帧) 与 monitor threads', async () => {
  const target = new MockCortexMSwdTarget({ fpbRev: 0, fpbNumCode: 6, dwtNumComp: 4 });
  const sram = new Uint8Array(0x8000);
  const sramView = new DataView(sram.buffer);
  const SRAM_BASE = 0x20000000;
  const writeU32 = (addr: number, val: number) => sramView.setUint32(addr - SRAM_BASE, val >>> 0, true);
  const writeI8 = (addr: number, val: number) => sramView.setInt8(addr - SRAM_BASE, val);
  const writeU8 = (addr: number, val: number) => sram[addr - SRAM_BASE] = val & 0xff;
  const writeStr = (addr: number, text: string) => {
    for (let i = 0; i < text.length; i++) sram[addr - SRAM_BASE + i] = text.charCodeAt(i);
    sram[addr - SRAM_BASE + text.length] = 0;
  };

  const KERNEL_ADDR = 0x20000100;
  const TH_IMU = 0x20001000;  // 当前运行线程
  const TH_MAIN = 0x20001200; // 休眠线程 (基础 32B ESF + xPSR bit9 对齐填充)
  const TH_IDLE = 0x20001400; // 就绪线程 (FPU 扩展 0x68 ESF)
  const STACK_IMU = 0x20002000;
  const STACK_MAIN = 0x20003000;
  const STACK_IDLE = 0x20004000;

  // _kernel: cpu.current (+0x8)=TH_IMU, cpu.idle_thread (+0xc)=TH_IDLE, _kernel.threads (+0x28)=TH_MAIN -> TH_IMU -> TH_IDLE
  writeU32(KERNEL_ADDR + 0x8, TH_IMU);
  writeU32(KERNEL_ADDR + 0xc, TH_IDLE);
  writeU32(KERNEL_ADDR + 0x28, TH_MAIN);

  // 设置硬件当前 SP 处于 IMU 栈内
  target.regs.set(13, STACK_IMU + 2048 - 320);
  target.regs.set(15, 0x08002222);

  const offsetsH = `
#define ___cpu_t_current_OFFSET 0x8
#define ___cpu_t_idle_thread_OFFSET 0xc
#define ___kernel_t_threads_OFFSET 0x28
#define ___thread_base_t_prio_OFFSET 0xe
#define ___thread_base_t_thread_state_OFFSET 0x10
#define ___thread_t_callee_saved_OFFSET 0x40
#define ___thread_t_next_thread_OFFSET 0x88
#define ___thread_t_name_OFFSET 0x8c
#define ___thread_t_stack_info_OFFSET 0xac
#define ___thread_t_arch_OFFSET 0xc0
#define ___thread_arch_t_mode_exc_return_OFFSET 0x0
`;
  const dotConfig = `
CONFIG_THREAD_NAME=y
CONFIG_THREAD_MAX_NAME_LEN=32
CONFIG_THREAD_STACK_INFO=y
CONFIG_FPU_SHARING=y
`;

  // TH_IMU (running, prio=-14)
  writeI8(TH_IMU + 0xe, -14);
  writeU8(TH_IMU + 0x10, 0x00);
  writeU32(TH_IMU + 0x88, TH_IDLE);
  writeStr(TH_IMU + 0x8c, 'imu_thread');
  writeU32(TH_IMU + 0xac, STACK_IMU);
  writeU32(TH_IMU + 0xb0, 2048);

  // TH_MAIN (pending, prio=0, basic ESF + bit9 pad)
  const MAIN_PSP = STACK_MAIN + 1024 - 160;
  writeI8(TH_MAIN + 0xe, 0);
  writeU8(TH_MAIN + 0x10, 0x02); // PENDING
  writeU32(TH_MAIN + 0x88, TH_IMU);
  writeStr(TH_MAIN + 0x8c, 'main');
  writeU32(TH_MAIN + 0xac, STACK_MAIN);
  writeU32(TH_MAIN + 0xb0, 1024);
  writeU8(TH_MAIN + 0xc0, 0xfd); // bit4=1 => basic 32B ESF
  // callee_saved: r4..r11, psp
  for (let i = 0; i < 8; i++) writeU32(TH_MAIN + 0x40 + i * 4, 0x44000000 + i);
  writeU32(TH_MAIN + 0x40 + 32, MAIN_PSP);
  // ESF @ MAIN_PSP: r0, r1, r2, r3, r12, lr, pc, xpsr (bit9=1)
  writeU32(MAIN_PSP + 0, 0xaaaa0000);
  writeU32(MAIN_PSP + 4, 0xaaaa0001);
  writeU32(MAIN_PSP + 8, 0xaaaa0002);
  writeU32(MAIN_PSP + 12, 0xaaaa0003);
  writeU32(MAIN_PSP + 16, 0xaaaa0012);
  writeU32(MAIN_PSP + 20, 0x08003001); // LR
  writeU32(MAIN_PSP + 24, 0x08003100); // PC
  writeU32(MAIN_PSP + 28, 0x01000200); // xPSR with bit9 align pad

  // TH_IDLE (ready, prio=15, FPU extended ESF 0x68)
  const IDLE_PSP = STACK_IDLE + 512 - 192;
  writeI8(TH_IDLE + 0xe, 15);
  writeU8(TH_IDLE + 0x10, 0x80); // READY
  writeU32(TH_IDLE + 0x88, 0);
  writeStr(TH_IDLE + 0x8c, 'idle');
  writeU32(TH_IDLE + 0xac, STACK_IDLE);
  writeU32(TH_IDLE + 0xb0, 512);
  writeU8(TH_IDLE + 0xc0, 0xed); // bit4=0 => FPU extended 0x68 ESF
  writeU32(TH_IDLE + 0x40 + 32, IDLE_PSP);
  writeU32(IDLE_PSP + 24, 0x08004444); // PC
  writeU32(IDLE_PSP + 28, 0x01000000); // xPSR (no bit9 pad)

  target.seedMemory(SRAM_BASE, sram);

  let replyLog = '';
  const server = new CortexMRspServer({
    transport: target,
    board: 'robomaster_board_c',
    pollIntervalMs: 10,
    onReply: (bytes) => {
      replyLog += decoder.decode(bytes);
    },
    zephyrRtos: {
      symbols: [{ name: '_kernel', address: KERNEL_ADDR, size: 128, type: 'object' }],
      offsetsH,
      dotConfig,
    },
  });

  const send = async (payload: string) => {
    replyLog = '';
    server.feedBytes(encodeRspPacket(payload));
    await server.flush();
    return parseRspStream(replyLog).packets;
  };

  await server.attach();

  // 1) qSupported 声明 qXfer:threads:read+
  const sup = await send('qSupported:multiprocess+');
  assert.ok(sup[0].includes('qXfer:threads:read+'));

  // 2) qfThreadInfo 返回 3 个线程，且 qC 指向当前运行线程 imu_thread
  const qf = await send('qfThreadInfo');
  assert.ok(qf[0].startsWith('m'));
  const tids = qf[0].slice(1).split(',');
  assert.equal(tids.length, 3);
  const qc = await send('qC');
  const curTidHex = qc[0].slice(2);
  assert.equal(curTidHex, tids[0], '当前运行线程应排首位并与 qC 一致');

  // 3) qXfer:threads:read XML 包含全部 3 个线程名、状态、优先级与栈使用
  const xmlRes = await send('qXfer:threads:read::0,1000');
  assert.equal(xmlRes[0][0], 'l');
  const xml = xmlRes[0].slice(1);
  assert.ok(xml.includes('name="imu_thread"'));
  assert.ok(xml.includes('RUNNING, prio=-14, stack=320/2048B'));
  assert.ok(xml.includes('name="main"'));
  assert.ok(xml.includes('PENDING, prio=0, stack=160/1024B'));
  assert.ok(xml.includes('name="idle"'));

  // 4) 切到休眠线程 main (tids[1])，读取 g 寄存器应还原 callee_saved + ESF 且 SP 含 32B + 4B 对齐修正
  const mainTidHex = tids[1];
  const idleTidHex = tids[2];
  assert.equal((await send(`Hg${mainTidHex}`))[0], 'OK');
  const mainRegsHex = (await send('g'))[0];
  assert.equal(mainRegsHex.length, 17 * 8);
  const readReg = (idx: number) => {
    const h = mainRegsHex.slice(idx * 8, idx * 8 + 8);
    return (
      (parseInt(h.slice(0, 2), 16) |
        (parseInt(h.slice(2, 4), 16) << 8) |
        (parseInt(h.slice(4, 6), 16) << 16) |
        (parseInt(h.slice(6, 8), 16) << 24)) >>>
      0
    );
  };
  assert.equal(readReg(0), 0xaaaa0000);
  assert.equal(readReg(4), 0x44000000);
  assert.equal(readReg(11), 0x44000007);
  assert.equal(readReg(13), (MAIN_PSP + 0x20 + 4) >>> 0, '基础 ESF + xPSR[9] 应自动 +0x24 还原真实 SP');
  assert.equal(readReg(14), 0x08003001);
  assert.equal(readReg(15), 0x08003100);
  // 写非当前线程寄存器应安全拒绝
  assert.equal((await send('P0=11223344'))[0], 'E01');

  // 5) 切到 FPU 线程 idle (tids[2])，SP 应自动 +0x68 跳过 FPU 扩展栈帧
  assert.equal((await send(`Hg${idleTidHex}`))[0], 'OK');
  const idleSpHex = (await send('pd'))[0];
  const idleSp =
    (parseInt(idleSpHex.slice(0, 2), 16) |
      (parseInt(idleSpHex.slice(2, 4), 16) << 8) |
      (parseInt(idleSpHex.slice(4, 6), 16) << 16) |
      (parseInt(idleSpHex.slice(6, 8), 16) << 24)) >>>
    0;
  assert.equal(idleSp, (IDLE_PSP + 0x68) >>> 0);

  // 6) monitor threads 输出完整线程表
  const monHex = Buffer.from('threads', 'utf8').toString('hex');
  const monRes = await send(`qRcmd,${monHex}`);
  const monText = Buffer.from(monRes[0].slice(1), 'hex').toString('utf8');
  assert.ok(monText.includes('imu_thread') && monText.includes('main') && monText.includes('idle'));

  await server.dispose();
});
