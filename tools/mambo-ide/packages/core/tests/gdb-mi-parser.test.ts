// SPDX-License-Identifier: Apache-2.0
import assert from 'node:assert/strict';
import { createRequire } from 'node:module';
import path from 'node:path';
import test from 'node:test';
import { fileURLToPath } from 'node:url';
import esbuild from 'esbuild';
import {
  escapeMiString,
  extractCEvaluatableExpression,
  miArray,
  miGet,
  miListItems,
  miNumber,
  miString,
  miTuple,
  parseMiLine,
  quoteMiString,
} from '../../vscode-ext/src/gdb-mi-parser.ts';

test('parseMiLine: 解析基础 Result Record（带与不带 token）', () => {
  const done = parseMiLine('12^done');
  assert.ok(done && done.kind === 'result');
  assert.equal(done.token, 12);
  assert.equal(done.resultClass, 'done');
  assert.deepEqual(done.results, {});

  const running = parseMiLine('^running');
  assert.ok(running && running.kind === 'result');
  assert.equal(running.token, undefined);
  assert.equal(running.resultClass, 'running');

  const connected = parseMiLine('3^connected,addr="0x08000180",func="Reset_Handler"');
  assert.ok(connected && connected.kind === 'result');
  assert.equal(connected.token, 3);
  assert.equal(connected.resultClass, 'connected');
  assert.equal(miString(connected.results.addr), '0x08000180');
  assert.equal(miString(connected.results.func), 'Reset_Handler');

  const err = parseMiLine('99^error,msg="Cannot insert hardware breakpoint 2.\\nCould not insert hardware breakpoints:\\nYou may have requested too many hardware breakpoints/watchpoints."');
  assert.ok(err && err.kind === 'result');
  assert.equal(err.token, 99);
  assert.equal(err.resultClass, 'error');
  assert.equal(
    miString(err.results.msg),
    'Cannot insert hardware breakpoint 2.\nCould not insert hardware breakpoints:\nYou may have requested too many hardware breakpoints/watchpoints.'
  );

  const exit = parseMiLine('100^exit');
  assert.ok(exit && exit.kind === 'result');
  assert.equal(exit.resultClass, 'exit');
});

test('parseMiLine: 识别 (gdb) 提示符、空行与非 MI 文本', () => {
  const p1 = parseMiLine('(gdb)');
  assert.deepEqual(p1, { kind: 'prompt', raw: '(gdb)' });

  const p2 = parseMiLine('(gdb) \r\n');
  assert.deepEqual(p2, { kind: 'prompt', raw: '(gdb) ' });

  assert.equal(parseMiLine(''), null);
  assert.equal(parseMiLine('   \t\r\n'), null);
  assert.equal(parseMiLine('plain stdout line without MI prefix'), null);
  assert.equal(parseMiLine('12345'), null);
});

test('parseMiLine: 解析混合 Stream Record（console / target / log）', () => {
  const c = parseMiLine('~"Reading symbols from /build/zephyr/zephyr.elf...\\n"');
  assert.ok(c && c.kind === 'stream');
  assert.equal(c.streamType, 'console');
  assert.equal(c.text, 'Reading symbols from /build/zephyr/zephyr.elf...\n');

  const t = parseMiLine('@"BMI088 init OK: gyro=[0.01, -0.02, 0.00]\\r\\n"');
  assert.ok(t && t.kind === 'stream');
  assert.equal(t.streamType, 'target');
  assert.equal(t.text, 'BMI088 init OK: gyro=[0.01, -0.02, 0.00]\r\n');

  const l = parseMiLine('&"warning: Remote failure reply: E01\\n"');
  assert.ok(l && l.kind === 'stream');
  assert.equal(l.streamType, 'log');
  assert.equal(l.text, 'warning: Remote failure reply: E01\n');
});

test('parseMiLine: 解析复杂 *stopped 断点命中异步记录', () => {
  const line =
    '*stopped,reason="breakpoint-hit",disp="keep",bkptno="1",' +
    'frame={addr="0x08004a2c",func="chassis_control_loop",' +
    'args=[{name="dt",value="0.00100000005"},{name="cmd",value="0x20001420 <g_cmd>"}],' +
    'file="samples/chassis/mecanum/src/main.c",' +
    'fullname="/workspace/samples/chassis/mecanum/src/main.c",' +
    'line="128",arch="armv7e-m"},thread-id="1",stopped-threads="all"';

  const rec = parseMiLine(line);
  assert.ok(rec && rec.kind === 'exec');
  assert.equal(rec.asyncClass, 'stopped');
  assert.equal(miString(rec.results.reason), 'breakpoint-hit');
  assert.equal(miNumber(rec.results.bkptno), 1);
  assert.equal(miNumber(rec.results['thread-id']), 1);

  assert.equal(miString(miGet(rec.results, 'frame', 'func')), 'chassis_control_loop');
  assert.equal(miNumber(miGet(rec.results, 'frame', 'line')), 128);
  assert.equal(miNumber(miGet(rec.results, 'frame', 'addr')), 0x08004a2c);
  assert.equal(miString(miGet(rec.results, 'frame', 'file')), 'samples/chassis/mecanum/src/main.c');
  assert.equal(
    miString(miGet(rec.results, 'frame', 'fullname')),
    '/workspace/samples/chassis/mecanum/src/main.c'
  );

  const args = miArray(miGet(rec.results, 'frame', 'args'));
  assert.equal(args.length, 2);
  assert.equal(miString(miTuple(args[0])?.name), 'dt');
  assert.equal(miString(miTuple(args[1])?.value), '0x20001420 <g_cmd>');
});

test('parseMiLine: 解析 Notify 与 Status 异步记录', () => {
  const n1 = parseMiLine('=thread-group-started,id="i1",pid="42000"');
  assert.ok(n1 && n1.kind === 'notify');
  assert.equal(n1.asyncClass, 'thread-group-started');
  assert.equal(miString(n1.results.id), 'i1');
  assert.equal(miNumber(n1.results.pid), 42000);

  const n2 = parseMiLine(
    '=breakpoint-modified,bkpt={number="2",type="hw breakpoint",disp="keep",enabled="y",' +
      'addr="0x08002010",func="main",file="template/src/main.c",' +
      'fullname="/workspace/template/src/main.c",line="24",times="3"}'
  );
  assert.ok(n2 && n2.kind === 'notify');
  assert.equal(n2.asyncClass, 'breakpoint-modified');
  assert.equal(miString(miGet(n2.results, 'bkpt', 'type')), 'hw breakpoint');
  assert.equal(miNumber(miGet(n2.results, 'bkpt', 'times')), 3);

  const st = parseMiLine('+download,{section=".text",section-size="16384",total-size="32768"}');
  assert.ok(st && st.kind === 'status');
  assert.equal(st.asyncClass, 'download');
  assert.equal(miString(st.results.section), '.text');
  assert.equal(miNumber(st.results['section-size']), 16384);
});

test('parseMiLine: 解析复杂嵌套 -stack-list-frames Keyed List', () => {
  const line =
    '15^done,stack=[' +
    'frame={level="0",addr="0x08003104",func="eskf_predict",file="lib/eskf/eskf.c",fullname="/workspace/lib/eskf/eskf.c",line="87",arch="armv7e-m"},' +
    'frame={level="1",addr="0x08002890",func="imu_task",file="samples/IMU/src/main.c",fullname="/workspace/samples/IMU/src/main.c",line="154",arch="armv7e-m"},' +
    'frame={level="2",addr="0x08001020",func="z_thread_entry",file="zephyr/lib/os/thread_entry.c",line="48"}' +
    ']';

  const rec = parseMiLine(line);
  assert.ok(rec && rec.kind === 'result');
  assert.equal(rec.token, 15);
  assert.equal(rec.resultClass, 'done');

  const rawList = miArray(rec.results.stack);
  assert.equal(rawList.length, 3);
  // Keyed List 保留每个元素对应的键，不丢弃重复键
  assert.ok(miTuple(rawList[0])?.frame);

  // 使用 miListItems(..., 'frame') 便捷解包
  const frames = miListItems(rec.results.stack, 'frame');
  assert.equal(frames.length, 3);
  assert.equal(miString(miTuple(frames[0])?.func), 'eskf_predict');
  assert.equal(miNumber(miTuple(frames[0])?.level), 0);
  assert.equal(miString(miTuple(frames[1])?.func), 'imu_task');
  assert.equal(miNumber(miTuple(frames[1])?.line), 154);
  assert.equal(miString(miTuple(frames[2])?.func), 'z_thread_entry');
  assert.equal(miString(miTuple(frames[2])?.fullname), undefined);
});

test('parseMiLine: 解析复杂嵌套 -var-list-children（C 结构体/数组/指针）', () => {
  const line =
    '22^done,numchild="3",children=[' +
    'child={name="var1.gyro",exp="gyro",numchild="3",value="[3]",type="float [3]",thread-id="1"},' +
    'child={name="var1.temp_c",exp="temp_c",numchild="0",value="36.25",type="float",thread-id="1"},' +
    'child={name="var1.raw_cfg",exp="raw_cfg",numchild="2",value="{odr = 1000, range = 2000}",type="struct bmi088_cfg",thread-id="1"}' +
    '],has_more="0"';

  const rec = parseMiLine(line);
  assert.ok(rec && rec.kind === 'result');
  assert.equal(miNumber(rec.results.numchild), 3);
  assert.equal(miString(rec.results.has_more), '0');

  const children = miListItems(rec.results.children, 'child');
  assert.equal(children.length, 3);

  const c0 = miTuple(children[0]);
  assert.equal(miString(c0?.name), 'var1.gyro');
  assert.equal(miString(c0?.exp), 'gyro');
  assert.equal(miNumber(c0?.numchild), 3);
  assert.equal(miString(c0?.type), 'float [3]');

  const c1 = miTuple(children[1]);
  assert.equal(miString(c1?.value), '36.25');

  const c2 = miTuple(children[2]);
  assert.equal(miString(c2?.value), '{odr = 1000, range = 2000}');
  assert.equal(miString(c2?.type), 'struct bmi088_cfg');
});

test('parseMiLine: 解析寄存器名列表与寄存器值列表', () => {
  const namesRec = parseMiLine('30^done,register-names=["r0","r1","r2","","sp","lr","pc","xpsr"]');
  assert.ok(namesRec && namesRec.kind === 'result');
  const names = miArray(namesRec.results['register-names']).map(miString);
  assert.deepEqual(names, ['r0', 'r1', 'r2', '', 'sp', 'lr', 'pc', 'xpsr']);

  const valsRec = parseMiLine(
    '31^done,register-values=[{number="0",value="0x20000100"},{number="6",value="0x08001234"},{number="7",value="0x61000000"}]'
  );
  assert.ok(valsRec && valsRec.kind === 'result');
  const vals = miArray(valsRec.results['register-values']);
  assert.equal(vals.length, 3);
  assert.equal(miNumber(miTuple(vals[0])?.number), 0);
  assert.equal(miString(miTuple(vals[1])?.value), '0x08001234');
});

test('parseMiLine: 完整 C-string 转义与八进制 / UTF-8 字节序列解码', () => {
  // 标准转义
  const s1 = parseMiLine('~"line1\\nline2\\r\\n\\t\\"quoted\\" \\\\ \'single\' \\b\\f\\v\\a\\e"');
  assert.ok(s1 && s1.kind === 'stream');
  assert.equal(s1.text, 'line1\nline2\r\n\t"quoted" \\ \'single\' \b\f\v\x07\x1b');

  // 单字节八进制转义（\042 = '"', \101 = 'A', \012 = '\n', \0 = NUL）
  const s2 = parseMiLine('~"\\101\\102\\103\\042\\012\\0"');
  assert.ok(s2 && s2.kind === 'stream');
  assert.equal(s2.text, 'ABC"\n\0');

  // UTF-8 多字节八进制转义："中文" = E4 B8 AD E6 96 87 = \344\270\255\346\226\207
  const s3 = parseMiLine('4^done,value="\\344\\270\\255\\346\\226\\207 OK"');
  assert.ok(s3 && s3.kind === 'result');
  assert.equal(miString(s3.results.value), '中文 OK');

  // 非合法 UTF-8 单字节八进制回退按单字节码点（\377 = 0xFF, \200 = 0x80）
  const s4 = parseMiLine('5^done,raw="\\377\\200"');
  assert.ok(s4 && s4.kind === 'result');
  assert.equal(miString(s4.results.raw), '\xff\x80');

  // 十六进制转义 \x41 = 'A'
  const s5 = parseMiLine('6^done,hex="\\x41\\x42"');
  assert.ok(s5 && s5.kind === 'result');
  assert.equal(miString(s5.results.hex), 'AB');
});

test('parseMiLine: 空列表、空元组、重复键与畸形输入容错不崩溃', () => {
  const emptyContainers = parseMiLine('7^done,vars=[],empty={},nested=[{},[],{a=[],b={}}]');
  assert.ok(emptyContainers && emptyContainers.kind === 'result');
  assert.deepEqual(miArray(emptyContainers.results.vars), []);
  assert.deepEqual(miTuple(emptyContainers.results.empty), {});
  assert.equal(miArray(emptyContainers.results.nested).length, 3);

  // 同级重复键不覆盖，自动转为数组保留
  const dupKeys = parseMiLine('8^done,bkpt={number="1",addr="0x08001000"},bkpt={number="1.1",addr="0x08001010"}');
  assert.ok(dupKeys && dupKeys.kind === 'result');
  const bkpts = miArray(dupKeys.results.bkpt);
  assert.equal(bkpts.length, 2);
  assert.equal(miString(miTuple(bkpts[0])?.number), '1');
  assert.equal(miString(miTuple(bkpts[1])?.number), '1.1');

  // 畸形/截断行绝不抛异常或陷入死循环
  const malformedInputs = [
    '^done,msg="unterminated string',
    '^done,msg="trailing backslash\\',
    '^done,stack=[frame={level="0",func="main"',
    '^done,broken={=123,???,a="ok"}',
    '~"unterminated console stream',
    '~not-a-string',
    '42^',
    '*',
    '=',
    '+',
  ];
  for (const bad of malformedInputs) {
    assert.doesNotThrow(() => {
      parseMiLine(bad);
    }, `should not throw for malformed line: ${bad}`);
  }
});

test('辅助函数: miString / miNumber / miTuple / miArray / miListItems / escapeMiString', () => {
  assert.equal(miString('abc'), 'abc');
  assert.equal(miString(['a']), undefined);
  assert.equal(miString({ a: '1' }), undefined);
  assert.equal(miString(undefined), undefined);

  assert.equal(miNumber('42'), 42);
  assert.equal(miNumber('-7'), -7);
  assert.equal(miNumber('0x20000000'), 0x20000000);
  assert.equal(miNumber('not-a-num'), undefined);
  assert.equal(miNumber(''), undefined);

  assert.deepEqual(miArray(undefined), []);
  assert.deepEqual(miArray('scalar'), []);
  assert.equal(miTuple(['x']), undefined);
  assert.equal(miTuple(undefined), undefined);

  // miListItems 对单值自动兼容包装
  const single = miListItems({ number: '1' });
  assert.equal(single.length, 1);

  // escapeMiString / quoteMiString 往返一致
  const raw = 'p "hello\\world"\tline1\nline2\r';
  const quoted = quoteMiString(raw);
  assert.equal(quoted, `"${escapeMiString(raw)}"`);
  const parsed = parseMiLine(`1^done,expr=${quoted}`);
  assert.ok(parsed && parsed.kind === 'result');
  assert.equal(miString(parsed.results.expr), raw);
});

// ============================================================================
// MamboGdbDebugAdapter 端到端 DAP 协议冒烟与回归测试
// ============================================================================

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const mamboIdeRoot = path.resolve(__dirname, '../../..');

function createMockVscode(options?: { warningResponse?: string; plotter?: Record<string, unknown> }) {
  const warnings: string[] = [];
  const mockVscode = {
    FileType: { Unknown: 0, File: 1, Directory: 2, SymbolicLink: 64 },
    FileChangeType: { Changed: 1, Created: 2, Deleted: 3 },
    FileSystemError: {
      FileNotFound: (u: unknown) => Object.assign(new Error(`FileNotFound: ${String(u)}`), { code: 'FileNotFound' }),
      FileExists: (u: unknown) => Object.assign(new Error(`FileExists: ${String(u)}`), { code: 'FileExists' }),
      NoPermissions: (m: string) => Object.assign(new Error(`NoPermissions: ${m}`), { code: 'NoPermissions' }),
    },
    EventEmitter: class MockEventEmitter<T> {
      private listeners: Array<(e: T) => void> = [];
      event = (listener: (e: T) => void) => {
        this.listeners.push(listener);
        return { dispose: () => {} };
      };
      fire(e: T) {
        for (const l of this.listeners) l(e);
      }
      dispose() {
        this.listeners = [];
      }
    },
    Disposable: class MockDisposable {
      private readonly fn: () => void;
      constructor(fn: () => void) {
        this.fn = fn;
      }
      dispose() {
        this.fn();
      }
    },
    DebugAdapterInlineImplementation: class MockInlineImpl {
      readonly implementation: unknown;
      constructor(impl: unknown) {
        this.implementation = impl;
      }
    },
    Uri: {
      parse(raw: string) {
        const m = /^([^:]+):(.*)$/.exec(raw);
        const scheme = m ? m[1] : 'mambo-fs';
        const p = m ? m[2] : raw;
        return { scheme, path: p, toString: () => `${scheme}:${p}` };
      },
    },
    extensions: {
      getExtension(id: string) {
        if (id === 'captainkaz.serial-plotter-vscode' && options?.plotter) {
          return { isActive: true, exports: options.plotter };
        }
        return undefined;
      },
    },
    window: {
      async showWarningMessage(msg: string) {
        warnings.push(msg);
        return options?.warningResponse;
      },
    },
  };
  return { mockVscode, warnings };
}

function loadVscodeExtModule<T>(entryRelPath: string, mockVscode: Record<string, unknown>): T {
  const entryAbs = path.resolve(mamboIdeRoot, entryRelPath);
  const result = esbuild.buildSync({
    entryPoints: [entryAbs],
    bundle: true,
    platform: 'node',
    format: 'cjs',
    target: 'node20',
    write: false,
    external: ['vscode'],
  });
  const code = result.outputFiles[0].text;
  const nodeRequire = createRequire(import.meta.url);
  const customRequire = (id: string) => {
    if (id === 'vscode') return mockVscode;
    return nodeRequire(id);
  };
  const mod = { exports: {} as T };
  const fn = new Function('require', 'module', 'exports', '__filename', '__dirname', code);
  fn(customRequire, mod, mod.exports, entryAbs, path.dirname(entryAbs));
  return mod.exports;
}

test('MamboGdbDebugAdapter: 完整 DAP 生命周期（门禁、断点、栈帧映射、无限展开结构体、内存读写与优雅退出）', async () => {
  let plotterSuspended = 0;
  let plotterResumed = 0;
  const { mockVscode, warnings } = createMockVscode({
    warningResponse: '已断开动力电，继续启动调试',
    plotter: {
      suspendHardwareProbe: async () => {
        plotterSuspended++;
      },
      resumeHardwareProbe: async () => {
        plotterResumed++;
      },
      loadElf: async () => {},
    },
  });

  const fsMod = loadVscodeExtModule<typeof import('../../vscode-ext/src/mambo-fs-provider.ts')>(
    'packages/vscode-ext/src/mambo-fs-provider.ts',
    mockVscode
  );
  const arbiterMod = loadVscodeExtModule<typeof import('../../vscode-ext/src/hardware-arbiter.ts')>(
    'packages/vscode-ext/src/hardware-arbiter.ts',
    mockVscode
  );
  const dapMod = loadVscodeExtModule<typeof import('../../vscode-ext/src/gdb-debug-adapter.ts')>(
    'packages/vscode-ext/src/gdb-debug-adapter.ts',
    mockVscode
  );

  const fs = new fsMod.MamboFsProvider();
  await fs.writeTextFile('samples/chassis/mecanum/src/main.c', 'int main(void) { return 0; }\n');
  await fs.writeFile(fs.toUri('build/zephyr/zephyr.elf'), new Uint8Array([0x7f, 0x45, 0x4c, 0x46]), {
    create: true,
    overwrite: true,
  });
  const arbiter = new arbiterMod.HardwareArbiter(() => undefined);

  // 模拟目标内存（4 words）与虚拟 GDB/MI 响应机
  const targetMem = new Uint8Array(16);
  const memView = new DataView(targetMem.buffer);
  memView.setUint32(0, 0x12345678, true);
  memView.setUint32(4, 0xdeadbeef, true);
  let rspDisposed = false;
  const miLog: string[] = [];
  let gdbStdout: ((t: string) => void) | null = null;
  let resolveGdbExit!: () => void;
  const gdbExited = new Promise<void>((r) => {
    resolveGdbExit = r;
  });

  const stoppedReasons: string[] = [];
  const stateChanges: boolean[] = [];

  const factory = new dapMod.MamboDebugAdapterFactory({
    fs,
    arbiter,
    getDefaults: () => ({
      app: 'samples/chassis/mecanum',
      board: 'robomaster_board_c',
      runner: 'stlink',
    }),
    hasJspi: () => true,
    openRspSession: async () => ({
      feedBytes: () => {},
      readTargetMemory: async (addr, length) => {
        const off = addr - 0x20000000;
        return targetMem.slice(off, off + length);
      },
      writeTargetU32: async (addr, value) => {
        const off = addr - 0x20000000;
        memView.setUint32(off, value >>> 0, true);
      },
      dispose: async () => {
        rspDisposed = true;
      },
    }),
    startGdb: async (opts) => {
      assert.deepEqual(opts.args, ['-nx', '--interpreter=mi3', '/build/zephyr/zephyr.elf']);
      assert.ok(opts.files['/build/zephyr/zephyr.elf']);
      gdbStdout = opts.onStdout;
      return {
        exited: gdbExited,
        remote: () => {},
        terminate: () => resolveGdbExit(),
        stdin: (raw) => {
          const line = raw.trim();
          miLog.push(line);
          const m = /^(\d+)(.+)$/.exec(line);
          if (!m || !gdbStdout) return;
          const tok = m[1];
          const cmd = m[2];
          if (cmd.startsWith('-break-insert -h samples/chassis/mecanum/src/main.c:12')) {
            gdbStdout(
              `${tok}^done,bkpt={number="2",type="hw breakpoint",addr="0x08001234",file="samples/chassis/mecanum/src/main.c",fullname="/workspace/samples/chassis/mecanum/src/main.c",line="12"}\n`
            );
          } else if (cmd.startsWith('-break-insert')) {
            gdbStdout(`${tok}^done,bkpt={number="1",addr="0x08001000",line="1"}\n`);
          } else if (cmd === '-exec-continue') {
            gdbStdout(`${tok}^running\n*running,thread-id="all"\n`);
            gdbStdout(
              '*stopped,reason="breakpoint-hit",bkptno="2",frame={addr="0x08001234",func="main",file="samples/chassis/mecanum/src/main.c",fullname="/workspace/samples/chassis/mecanum/src/main.c",line="12"},thread-id="1",stopped-threads="all"\n'
            );
          } else if (cmd === '-thread-info') {
            gdbStdout(`${tok}^done,threads=[{id="1",target-id="Cortex-M4"}],current-thread-id="1"\n`);
          } else if (cmd.startsWith('-stack-list-frames')) {
            gdbStdout(
              `${tok}^done,stack=[frame={level="0",addr="0x08001234",func="main",file="samples/chassis/mecanum/src/main.c",fullname="/workspace/samples/chassis/mecanum/src/main.c",line="12"}]\n`
            );
          } else if (cmd === '-stack-list-variables --all-values') {
            gdbStdout(
              `${tok}^done,variables=[{name="g_bmi088_diag",type="struct bmi088_diag",value="{gyro = {0.1, 0.2, 0.3}}"},{name="loop_cnt",type="uint32_t",value="42"}]\n`
            );
          } else if (cmd.startsWith('-var-create - * "g_bmi088_diag"')) {
            gdbStdout(`${tok}^done,name="var1",numchild="1",value="{...}",type="struct bmi088_diag"\n`);
          } else if (cmd === '-var-list-children --all-values var1.gyro') {
            gdbStdout(
              `${tok}^done,numchild="3",children=[child={name="var1.gyro.0",exp="0",numchild="0",value="0.1",type="float"}]\n`
            );
          } else if (cmd === '-var-list-children --all-values var1') {
            gdbStdout(
              `${tok}^done,numchild="1",children=[child={name="var1.gyro",exp="gyro",numchild="3",value="[3]",type="float [3]"}]\n`
            );
          } else if (cmd === '-data-list-register-names') {
            gdbStdout(`${tok}^done,register-names=["r0","r1","","pc","xpsr"]\n`);
          } else if (cmd === '-data-list-register-values x') {
            gdbStdout(
              `${tok}^done,register-values=[{number="0",value="0x20000100"},{number="3",value="0x08001234"},{number="4",value="0x61000000"}]\n`
            );
          } else if (cmd.startsWith('-var-create - * "loop_cnt"')) {
            gdbStdout(`${tok}^done,name="var2",numchild="0",value="42",type="uint32_t"\n`);
          } else if (cmd.startsWith('-var-assign var2 "99"')) {
            gdbStdout(`${tok}^done,value="99"\n`);
          } else if (cmd.startsWith('-interpreter-exec console')) {
            gdbStdout('~"console ok\\n"\n');
            gdbStdout(`${tok}^done\n`);
          } else {
            gdbStdout(`${tok}^done\n`);
          }
        },
      };
    },
    onTargetStopped: (r) => stoppedReasons.push(r),
    onSessionStateChange: (active) => stateChanges.push(active),
  });

  const descriptor = factory.createDebugAdapterDescriptor({} as never) as unknown as {
    implementation: InstanceType<typeof dapMod.MamboGdbDebugAdapter>;
  };
  const adapter = descriptor.implementation;

  const events: Array<{ event: string; body?: Record<string, unknown> }> = [];
  const pendingResponses = new Map<number, (resp: Record<string, unknown>) => void>();
  adapter.onDidSendMessage((rawMsg) => {
    const msg = rawMsg as Record<string, unknown>;
    if (msg.type === 'event') {
      events.push({ event: String(msg.event), body: msg.body as Record<string, unknown> | undefined });
    } else if (msg.type === 'response') {
      const resolver = pendingResponses.get(Number(msg.request_seq));
      if (resolver) {
        pendingResponses.delete(Number(msg.request_seq));
        resolver(msg);
      }
    }
  });

  let reqSeq = 1;
  const sendDap = (command: string, args?: Record<string, unknown>) => {
    const seq = reqSeq++;
    return new Promise<Record<string, unknown>>((resolve) => {
      pendingResponses.set(seq, resolve);
      adapter.handleMessage({ seq, type: 'request', command, arguments: args } as never);
    });
  };

  // 1. initialize
  const initResp = await sendDap('initialize');
  assert.equal(initResp.success, true);
  assert.equal((initResp.body as Record<string, unknown>).supportsReadMemoryRequest, true);
  assert.ok(events.some((e) => e.event === 'initialized'));

  // 2. launch（验证模态安全提示框 + 暂停示波器 + MI 初始化序列）
  const launchResp = await sendDap('launch', {});
  assert.equal(launchResp.success, true);
  assert.equal(warnings.length, 1);
  assert.match(warnings[0], /24V/);
  assert.equal(plotterSuspended, 1);
  assert.deepEqual(stateChanges, [true]);
  assert.ok(miLog.some((l) => l.endsWith('-gdb-set mi-async on')));
  assert.ok(miLog.some((l) => l.endsWith('-target-select remote /dev/remote')));
  assert.ok(miLog.some((l) => l.includes('monitor reset halt')));
  assert.ok(miLog.some((l) => l.endsWith('-break-insert -t -h main')));

  // 3. setBreakpoints（mambo-fs:/... -> 相对路径 + 强制 -h 硬件断点）
  const bpResp = await sendDap('setBreakpoints', {
    source: { path: 'mambo-fs:/samples/chassis/mecanum/src/main.c' },
    breakpoints: [{ line: 12 }],
  });
  assert.equal(bpResp.success, true);
  const bps = (bpResp.body as { breakpoints: Array<Record<string, unknown>> }).breakpoints;
  assert.equal(bps.length, 1);
  assert.equal(bps[0].verified, true);
  assert.equal(bps[0].id, 2);
  assert.equal(bps[0].line, 12);

  // 4. configurationDone -> -exec-continue -> 命中硬件断点触发 stopped
  const cfgResp = await sendDap('configurationDone');
  assert.equal(cfgResp.success, true);
  assert.ok(stoppedReasons.includes('breakpoint-hit'));

  // 5. threads & stackTrace（验证 fullname 映射回 mambo-fs:/...）
  const thResp = await sendDap('threads');
  assert.equal((thResp.body as { threads: unknown[] }).threads.length, 1);

  const stResp = await sendDap('stackTrace', { threadId: 1 });
  const frames = (stResp.body as { stackFrames: Array<Record<string, unknown>> }).stackFrames;
  assert.equal(frames.length, 1);
  assert.equal((frames[0].source as { path: string }).path, 'mambo-fs:/samples/chassis/mecanum/src/main.c');

  // 6. scopes & variables（两层结构体无限递归展开 + Cortex-M Registers）
  const scResp = await sendDap('scopes', { frameId: frames[0].id });
  const scopes = (scResp.body as { scopes: Array<{ name: string; variablesReference: number }> }).scopes;
  assert.deepEqual(
    scopes.map((s) => s.name),
    ['Locals', 'Registers']
  );

  const localsResp = await sendDap('variables', { variablesReference: scopes[0].variablesReference });
  const locals = (localsResp.body as { variables: Array<{ name: string; variablesReference: number }> }).variables;
  const diagVar = locals.find((v) => v.name === 'g_bmi088_diag');
  assert.ok(diagVar && diagVar.variablesReference > 0);

  const lv1Resp = await sendDap('variables', { variablesReference: diagVar.variablesReference });
  const lv1 = (lv1Resp.body as { variables: Array<{ name: string; variablesReference: number }> }).variables;
  assert.equal(lv1[0].name, 'gyro');
  assert.ok(lv1[0].variablesReference > 0);

  const lv2Resp = await sendDap('variables', { variablesReference: lv1[0].variablesReference });
  const lv2 = (lv2Resp.body as { variables: Array<{ name: string; value: string; evaluateName: string }> }).variables;
  assert.equal(lv2[0].name, '0');
  assert.equal(lv2[0].value, '0.1');
  assert.equal(lv2[0].evaluateName, 'g_bmi088_diag.gyro[0]');

  const regsResp = await sendDap('variables', { variablesReference: scopes[1].variablesReference });
  const regs = (regsResp.body as { variables: Array<{ name: string; value: string }> }).variables;
  assert.deepEqual(
    regs.map((r) => r.name),
    ['r0', 'pc', 'xpsr']
  );

  // 7. setVariable (-var-assign)
  const setVarResp = await sendDap('setVariable', {
    variablesReference: scopes[0].variablesReference,
    name: 'loop_cnt',
    value: '99',
  });
  assert.equal(setVarResp.success, true);
  assert.equal((setVarResp.body as { value: string }).value, '99');

  // 8. evaluate (REPL console command)
  const evalResp = await sendDap('evaluate', { context: 'repl', expression: 'info reg' });
  assert.equal(evalResp.success, true);

  // 9. 公共内存 API 与 DAP readMemory / writeMemory（含非对齐写入）
  assert.equal(await adapter.readMemoryU32(0x20000000), 0x12345678);
  await adapter.writeMemoryU32(0x20000004, 0xcafebabe);
  assert.equal(await adapter.readMemoryU32(0x20000004), 0xcafebabe);

  const rmResp = await sendDap('readMemory', { memoryReference: '0x20000000', count: 4 });
  assert.equal(rmResp.success, true);
  assert.equal((rmResp.body as { address: string }).address, '0x20000000');

  // 非对齐单字节修改 0x20000001 = 0xAA -> 0x1234AA78
  const wmResp = await sendDap('writeMemory', {
    memoryReference: '0x20000001',
    data: Buffer.from([0xaa]).toString('base64'),
  });
  assert.equal(wmResp.success, true);
  assert.equal(await adapter.readMemoryU32(0x20000000), 0x1234aa78);

  // 10. disconnect 优雅退出（detach + exit + rsp.dispose + 恢复 RTT 示波器）
  const discResp = await sendDap('disconnect');
  assert.equal(discResp.success, true);
  assert.equal(rspDisposed, true);
  assert.equal(plotterResumed, 1);
  assert.deepEqual(stateChanges, [true, false]);
  assert.ok(miLog.some((l) => l.endsWith('-target-detach')));
  assert.ok(miLog.some((l) => l.endsWith('-gdb-exit')));
});

test('MamboGdbDebugAdapter: 不支持 JSPI 时拒绝启动并给出中文提示', async () => {
  const { mockVscode } = createMockVscode();
  const fsMod = loadVscodeExtModule<typeof import('../../vscode-ext/src/mambo-fs-provider.ts')>(
    'packages/vscode-ext/src/mambo-fs-provider.ts',
    mockVscode
  );
  const arbiterMod = loadVscodeExtModule<typeof import('../../vscode-ext/src/hardware-arbiter.ts')>(
    'packages/vscode-ext/src/hardware-arbiter.ts',
    mockVscode
  );
  const dapMod = loadVscodeExtModule<typeof import('../../vscode-ext/src/gdb-debug-adapter.ts')>(
    'packages/vscode-ext/src/gdb-debug-adapter.ts',
    mockVscode
  );

  const adapter = new dapMod.MamboGdbDebugAdapter({
    fs: new fsMod.MamboFsProvider(),
    arbiter: new arbiterMod.HardwareArbiter(() => undefined),
    getDefaults: () => ({ app: 'template', board: 'robomaster_board_c', runner: 'stlink' }),
    hasJspi: () => false,
    openRspSession: async () => {
      throw new Error('should not be called');
    },
    startGdb: async () => {
      throw new Error('should not be called');
    },
  });

  const resp = await new Promise<Record<string, unknown>>((resolve) => {
    adapter.onDidSendMessage((m) => {
      const msg = m as Record<string, unknown>;
      if (msg.type === 'response' && msg.command === 'launch') resolve(msg);
    });
    adapter.handleMessage({ seq: 1, type: 'request', command: 'launch', arguments: {} } as never);
  });

  assert.equal(resp.success, false);
  assert.match(String(resp.message), /Chrome 137\+/);
});

test('MamboGdbDebugAdapter: 缺失的 Zephyr 内核文件分配 sourceReference 并经 DAP source 按需返回只读源码', async () => {
  const { mockVscode } = createMockVscode();
  const fsMod = loadVscodeExtModule<typeof import('../../vscode-ext/src/mambo-fs-provider.ts')>(
    'packages/vscode-ext/src/mambo-fs-provider.ts',
    mockVscode
  );
  const arbiterMod = loadVscodeExtModule<typeof import('../../vscode-ext/src/hardware-arbiter.ts')>(
    'packages/vscode-ext/src/hardware-arbiter.ts',
    mockVscode
  );
  const dapMod = loadVscodeExtModule<typeof import('../../vscode-ext/src/gdb-debug-adapter.ts')>(
    'packages/vscode-ext/src/gdb-debug-adapter.ts',
    mockVscode
  );

  const fs = new fsMod.MamboFsProvider();
  const fetchedPaths: string[] = [];
  const adapter = new dapMod.MamboGdbDebugAdapter({
    fs,
    arbiter: new arbiterMod.HardwareArbiter(() => undefined),
    getDefaults: () => ({ app: 'samples/motor/dji_m3508_demo', board: 'robomaster_board_c', runner: 'stlink' }),
    hasJspi: () => true,
    openRspSession: async () => {
      throw new Error('unused');
    },
    startGdb: async () => {
      throw new Error('unused');
    },
    resolveExternalSource: async (_board, rawPath) => {
      fetchedPaths.push(rawPath);
      if (rawPath.includes('cortex_m_systick.c')) {
        return {
          content: 'void sys_clock_isr(void) {\n  /* Zephyr SysTick */\n}\n',
          origin: 'Zephyr RTOS @ 6085aadeb3 (只读)',
          mimeType: 'text/x-csrc',
        };
      }
      return null;
    },
  });

  // 1. 不在 mambo-fs 中的 Zephyr 内核文件应分配 sourceReference > 0、保留后缀 path 供语法上色，且为 normal 自动聚焦
  const srcHit = adapter.toVscodeSource(
    'zephyr/drivers/timer/cortex_m_systick.c',
    '/workspace/zephyr/drivers/timer/cortex_m_systick.c'
  );
  assert.ok(srcHit);
  assert.equal(srcHit.name, 'cortex_m_systick.c');
  assert.equal(srcHit.path, 'zephyr/drivers/timer/cortex_m_systick.c');
  assert.equal(srcHit.presentationHint, 'normal');
  assert.ok(typeof srcHit.sourceReference === 'number' && srcHit.sourceReference > 0);

  const srcMiss = adapter.toVscodeSource('unknown/vendor.c', '/workspace/unknown/vendor.c');
  assert.ok(srcMiss && typeof srcMiss.sourceReference === 'number' && srcMiss.sourceReference > 0);

  const sendSource = (sourceReference: number) =>
    new Promise<Record<string, unknown>>((resolve) => {
      const sub = adapter.onDidSendMessage((m) => {
        const msg = m as Record<string, unknown>;
        if (msg.type === 'response' && msg.command === 'source') {
          sub.dispose();
          resolve(msg);
        }
      });
      adapter.handleMessage({
        seq: sourceReference + 100,
        type: 'request',
        command: 'source',
        arguments: { sourceReference },
      } as never);
    });

  // 2. 命中外部解析器：返回真实只读源码
  const hitResp = await sendSource(srcHit.sourceReference);
  assert.equal(hitResp.success, true);
  assert.match(String((hitResp.body as { content: string }).content), /Zephyr SysTick/);
  assert.deepEqual(fetchedPaths, ['/workspace/zephyr/drivers/timer/cortex_m_systick.c']);

  // 3. 离线或未命中：返回中文占位提示而非红叉报错
  const missResp = await sendSource(srcMiss.sourceReference);
  assert.equal(missResp.success, true);
  assert.match(String((missResp.body as { content: string }).content), /Open Disassembly View/);
});

test('extractCEvaluatableExpression: 提取结构体成员、指针箭头与数组下标链并忽略 C 关键字', () => {
  const line = '  float v = motors[idx]->pid.out + INS.q[0] + count;';
  // 光标在 out 上 -> 提取 motors[idx]->pid.out
  const hitOut = extractCEvaluatableExpression(line, line.indexOf('out') + 1);
  assert.ok(hitOut);
  assert.equal(hitOut.expression, 'motors[idx]->pid.out');

  // 光标在 pid 上 -> 提取 motors[idx]->pid
  const hitPid = extractCEvaluatableExpression(line, line.indexOf('pid') + 1);
  assert.ok(hitPid);
  assert.equal(hitPid.expression, 'motors[idx]->pid');

  // 光标在 INS.q 的 q 上 -> 提取 INS.q
  const hitQ = extractCEvaluatableExpression(line, line.indexOf('.q') + 1);
  assert.ok(hitQ);
  assert.equal(hitQ.expression, 'INS.q');

  // 光标在普通变量 count 上 -> 提取 count
  const hitCount = extractCEvaluatableExpression(line, line.indexOf('count') + 2);
  assert.ok(hitCount);
  assert.equal(hitCount.expression, 'count');

  // 光标在 C 关键字 float 或数字 0 上 -> 返回 null
  assert.equal(extractCEvaluatableExpression(line, line.indexOf('float') + 1), null);
  assert.equal(extractCEvaluatableExpression(line, line.indexOf('[0]') + 1), null);
});
