// SPDX-License-Identifier: Apache-2.0
import assert from 'node:assert/strict';
import { createRequire } from 'node:module';
import path from 'node:path';
import test from 'node:test';
import { fileURLToPath } from 'node:url';
import esbuild from 'esbuild';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const repoRoot = path.resolve(__dirname, '../../..');

// 轻量 vscode mock（仅用于 Node 单元测试加载真实 vscode-ext 源码）
interface MockUri {
  scheme: string;
  path: string;
  toString(): string;
}

const openedUris: MockUri[] = [];
let mockWarningDecision: string | undefined = '已断开动力电，继续烧录';
const mockWarningLog: string[] = [];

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
  Uri: {
    parse(raw: string): MockUri {
      const m = /^([^:]+):(.*)$/.exec(raw);
      const scheme = m ? m[1] : 'mambo-fs';
      const p = m ? m[2] : raw;
      return { scheme, path: p, toString: () => `${scheme}:${p}` };
    },
  },
  extensions: {
    getExtension() {
      return undefined;
    },
  },
  commands: {
    async executeCommand(cmd: string, uri?: MockUri) {
      if (cmd === 'vscode.open' && uri) openedUris.push(uri);
    },
  },
  ProgressLocation: { Notification: 15, Window: 10 },
  window: {
    async showInputBox() {
      return undefined;
    },
    async showWarningMessage(msg: string) {
      mockWarningLog.push(msg);
      return mockWarningDecision;
    },
    async withProgress<T>(_opts: unknown, task: (p: { report(v: unknown): void }) => Promise<T>): Promise<T> {
      return task({ report() {} });
    },
  },
};

function loadBundledModule<T>(entryRelPath: string): T {
  const entryAbs = path.resolve(repoRoot, entryRelPath);
  const result = esbuild.buildSync({
    entryPoints: [entryAbs],
    bundle: true,
    platform: 'node',
    format: 'cjs',
    target: 'node20',
    write: false,
    external: ['vscode'],
    alias: {
      'sql.js': path.resolve(repoRoot, 'packages/vscode-ext/src/just-bash-stubs/sql-js.ts'),
    },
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

const westMod = loadBundledModule<typeof import('../../vscode-ext/src/west-terminal.ts')>(
  'packages/vscode-ext/src/west-terminal.ts'
);
const fsMod = loadBundledModule<typeof import('../../vscode-ext/src/mambo-fs-provider.ts')>(
  'packages/vscode-ext/src/mambo-fs-provider.ts'
);
const adapterMod = loadBundledModule<typeof import('../../vscode-ext/src/default-core-adapter.ts')>(
  'packages/vscode-ext/src/default-core-adapter.ts'
);
const arbiterMod = loadBundledModule<typeof import('../../vscode-ext/src/hardware-arbiter.ts')>(
  'packages/vscode-ext/src/hardware-arbiter.ts'
);
const repoMod = loadBundledModule<typeof import('../../vscode-ext/src/repo-workspace-manager.ts')>(
  'packages/vscode-ext/src/repo-workspace-manager.ts'
);
const coreMod = await import('../src/index.ts');

const {
  MamboWestTerminal,
  MamboJustBashFs,
  detectTerminalLocale,
  buildWelcomeBanner,
  parseSwdSpeedKhz,
  parseTraceDurationMs,
} = westMod;
const { MamboFsProvider } = fsMod;
const { resolveLlvmBinutilName } = adapterMod;
const { HardwareArbiter } = arbiterMod;
const { RepoWorkspaceManager, compareWestManifestWithSdk, parseRepoSpec, parseWestYml } = repoMod;
const { applyDeterministicConfigMerge, decodeMsdkContainer, parseCMakeLists } = coreMod;

function createFixture(coreAdapter?: Record<string, unknown>) {
  const fs = new MamboFsProvider();
  const secrets = new Map<string, string>();
  const ctx = {
    secrets: {
      async get(k: string) {
        return secrets.get(k);
      },
      async store(k: string, v: string) {
        secrets.set(k, v);
      },
      async delete(k: string) {
        secrets.delete(k);
      },
    },
  };
  const arbiter = new HardwareArbiter(() => coreAdapter as never);
  const terminal = new MamboWestTerminal(
    ctx as never,
    fs,
    arbiter,
    () => coreAdapter as never,
    () => ({ app: 'template', board: 'robomaster_board_c', runner: 'stlink' })
  );
  return { fs, arbiter, terminal, secrets };
}

test('resolveLlvmBinutilName: 支持短名 / llvm-* / arm-zephyr-eabi-* / arm-none-eabi-* 映射', () => {
  assert.equal(resolveLlvmBinutilName('objdump'), 'llvm-objdump');
  assert.equal(resolveLlvmBinutilName('llvm-objdump'), 'llvm-objdump');
  assert.equal(resolveLlvmBinutilName('arm-zephyr-eabi-objdump'), 'llvm-objdump');
  assert.equal(resolveLlvmBinutilName('arm-none-eabi-objdump'), 'llvm-objdump');
  assert.equal(resolveLlvmBinutilName('arm-zephyr-eabi-readelf'), 'llvm-readelf');
  assert.equal(resolveLlvmBinutilName('arm-none-eabi-readobj'), 'llvm-readobj');
  assert.equal(resolveLlvmBinutilName('arm-zephyr-eabi-addr2line'), 'llvm-addr2line');
  assert.equal(resolveLlvmBinutilName('symbolizer'), 'llvm-symbolizer');
  assert.equal(resolveLlvmBinutilName('nm'), 'llvm-nm');
  assert.equal(resolveLlvmBinutilName('size'), 'llvm-size');
  assert.equal(resolveLlvmBinutilName('objcopy'), 'llvm-objcopy');
  assert.equal(resolveLlvmBinutilName('strip'), 'llvm-strip');
  assert.equal(resolveLlvmBinutilName('ar'), 'llvm-ar');
  assert.equal(resolveLlvmBinutilName('ranlib'), 'llvm-ranlib');
  assert.equal(resolveLlvmBinutilName('c++filt'), 'llvm-cxxfilt');
  assert.equal(resolveLlvmBinutilName('arm-zephyr-eabi-c++filt'), 'llvm-cxxfilt');
  assert.equal(resolveLlvmBinutilName('cxxfilt'), 'llvm-cxxfilt');
});

test('MamboJustBashFs: 文本/二进制零拷贝读写与目录/stat/cp/mv/rm', async () => {
  const fs = new MamboFsProvider();
  const bfs = new MamboJustBashFs(fs);

  assert.equal(bfs.resolvePath('/template/src', '../prj.conf'), '/template/prj.conf');
  assert.equal(bfs.resolvePath('/', 'build/zephyr'), '/build/zephyr');

  await bfs.mkdir('/build/zephyr', { recursive: true });
  assert.equal(await bfs.exists('/build/zephyr'), true);
  assert.equal((await bfs.stat('/build/zephyr')).isDirectory, true);

  const rawBin = new Uint8Array([0x00, 0x00, 0x02, 0x20, 0x01, 0x01, 0x00, 0x08]);
  await bfs.writeFile('/build/zephyr/zephyr.bin', rawBin);
  assert.deepEqual(await bfs.readFileBuffer('/build/zephyr/zephyr.bin'), rawBin);

  await bfs.writeFile('/notes.txt', 'hello\n');
  await bfs.appendFile('/notes.txt', 'world\n');
  assert.equal(await bfs.readFile('/notes.txt'), 'hello\nworld\n');

  await bfs.cp('/notes.txt', '/notes-copy.txt');
  await bfs.mv('/notes-copy.txt', '/notes-moved.txt');
  assert.equal(await bfs.readFile('/notes-moved.txt'), 'hello\nworld\n');
  assert.equal(await bfs.exists('/notes-copy.txt'), false);

  const entries = await bfs.readdirWithFileTypes('/');
  assert.ok(entries.some((e) => e.name === 'build' && e.isDirectory));
  assert.ok(entries.some((e) => e.name === 'notes.txt' && e.isFile));

  await bfs.rm('/notes-moved.txt');
  assert.equal(await bfs.exists('/notes-moved.txt'), false);
  await assert.rejects(() => bfs.readFile('/missing.txt'), /ENOENT/);
  await assert.rejects(() => bfs.mkdir('/build/zephyr'), /EEXIST/);
});

test('just-bash: 真管道、重定向、控制流、git log、west boards/clean 与 help', async () => {
  const { fs, terminal } = createFixture();
  await fs.writeTextFile('template/src/main.c', '// SPDX-License-Identifier: Apache-2.0\nint main(void) {\n  int motor_a = 1;\n  int motor_b = 2;\n  return motor_a + motor_b;\n}\n');

  const pipeRes = await terminal.runCommand('cat template/src/main.c | grep motor | wc -l', false);
  assert.equal(pipeRes.exitCode, 0);
  assert.equal(pipeRes.output.trim(), '3');

  const redirRes = await terminal.runCommand('echo line1 > out.txt && echo line2 >> out.txt && cat out.txt', false);
  assert.equal(redirRes.exitCode, 0);
  assert.equal(redirRes.output.trim(), 'line1\nline2');

  const loopRes = await terminal.runCommand('for i in a b c; do echo "item-$i"; done', false);
  assert.equal(loopRes.exitCode, 0);
  assert.equal(loopRes.output.trim(), 'item-a\nitem-b\nitem-c');

  const cdRes = await terminal.runCommand('cd template/src && pwd', false);
  assert.equal(cdRes.exitCode, 0);
  assert.equal(cdRes.output.trim(), '/template/src');
  // 跨命令 cwd 持久化验证
  const persistRes = await terminal.runCommand('pwd', false);
  assert.equal(persistRes.exitCode, 0);
  assert.equal(persistRes.output.trim(), '/template/src');
  const backRes = await terminal.runCommand('cd / && pwd', false);
  assert.equal(backRes.output.trim(), '/');

  // git add / commit / log
  await terminal.runCommand('git add .', false);
  const commitRes = await terminal.runCommand('git commit -m "feat: initial"', false);
  assert.equal(commitRes.exitCode, 0);
  const logRes = await terminal.runCommand('git log --oneline', false);
  assert.equal(logRes.exitCode, 0);
  assert.ok(logRes.output.includes('feat: initial'));

  // west boards / clean
  const boardsRes = await terminal.runCommand('west boards', false);
  assert.equal(boardsRes.exitCode, 0);
  assert.ok(boardsRes.output.includes('robomaster_board_c'));
  assert.ok(boardsRes.output.includes('dm_mc02'));
  assert.ok(boardsRes.output.includes('robomaster_board_a'));

  await fs.writeFile(fs.toUri('build/zephyr/zephyr.bin'), new Uint8Array([1, 2, 3]), {
    create: true,
    overwrite: true,
  });
  const cleanRes = await terminal.runCommand('west clean', false);
  assert.equal(cleanRes.exitCode, 0);
  assert.equal(fs.hasDirectory('build'), false);

  // help
  const helpRes = await terminal.runCommand('help', false);
  assert.equal(helpRes.exitCode, 0);
  assert.ok(helpRes.output.includes('Mambo Web Shell'));
  assert.ok(helpRes.output.includes('just-bash'));
  assert.ok(helpRes.output.includes('binutils'));
});

test('xxd 与 hexdump: 查看 ARM Cortex-M 向量表与管道 stdin', async () => {
  const { fs, terminal } = createFixture();
  const vec = new Uint8Array(16);
  const dv = new DataView(vec.buffer);
  dv.setUint32(0, 0x20020000, true);
  dv.setUint32(4, 0x08000101, true);
  dv.setUint32(8, 0x41424344, true); // "DCBA"
  await fs.writeFile(fs.toUri('build/zephyr/zephyr.bin'), vec, { create: true, overwrite: true });

  const hd = await terminal.runCommand('hexdump -C -n 16 build/zephyr/zephyr.bin', false);
  assert.equal(hd.exitCode, 0);
  assert.ok(hd.output.includes('00 00 02 20 01 01 00 08'));
  // 0x20 是 ASCII 空格，0x44 0x43 0x42 0x41 是小端 "DCBA"
  assert.ok(hd.output.includes('|... ....DCBA....|'));

  const xxd = await terminal.runCommand('xxd -l 8 build/zephyr/zephyr.bin', false);
  assert.equal(xxd.exitCode, 0);
  assert.ok(xxd.output.includes('00000000: 0000 0220 0101 0008'));

  const xxdPipe = await terminal.runCommand('cat build/zephyr/zephyr.bin | xxd -p -l 4', false);
  assert.equal(xxdPipe.exitCode, 0);
  assert.equal(xxdPipe.output.trim(), '00000220');
});

test('binutils 路由: extraFiles 挂载 (-S 源码)、管道组合、产物回写与未注入降级', async () => {
  const elf = new Uint8Array([0x7f, 0x45, 0x4c, 0x46, 1, 1, 1, 0]);
  const outBin = new Uint8Array([0x00, 0x00, 0x02, 0x20]);
  const calls: Array<{ tool: string; args: string[]; keys: string[] }> = [];

  const mockCore = {
    async runBinutil(tool: string, args: string[], extraFiles: Record<string, Uint8Array> = {}) {
      calls.push({ tool, args, keys: Object.keys(extraFiles).sort() });
      if (tool === 'llvm-objdump') {
        return {
          exitCode: 0,
          stdout: '08000100 <Reset_Handler>:\n08000104 <main>:\n  nop\n',
          stderr: '',
          outputFiles: { ...extraFiles },
        };
      }
      if (tool === 'llvm-objcopy') {
        return {
          exitCode: 0,
          stdout: '',
          stderr: '',
          outputFiles: { ...extraFiles, 'build/zephyr/out.bin': outBin },
        };
      }
      return { exitCode: 0, stdout: `${tool} ok\n`, stderr: '', outputFiles: {} };
    },
  };

  const { fs, terminal } = createFixture(mockCore);
  await fs.writeFile(fs.toUri('build/zephyr/zephyr.elf'), elf, { create: true, overwrite: true });
  await fs.writeTextFile('template/src/main.c', 'int main(void) { return 0; }\n');

  const dumpRes = await terminal.runCommand(
    'arm-zephyr-eabi-objdump -d -S build/zephyr/zephyr.elf | grep main',
    false
  );
  assert.equal(dumpRes.exitCode, 0);
  assert.ok(dumpRes.output.includes('<main>'));
  assert.equal(calls[0].tool, 'llvm-objdump');
  assert.ok(calls[0].keys.includes('build/zephyr/zephyr.elf'));
  assert.ok(calls[0].keys.includes('template/src/main.c'));

  // 在子目录执行 objcopy 并验证输出回写与输入文件不重复污染
  await terminal.runCommand('cd build/zephyr', false);
  const copyRes = await terminal.runCommand('arm-none-eabi-objcopy -O binary zephyr.elf out.bin', false);
  assert.equal(copyRes.exitCode, 0);
  assert.equal(calls[1].tool, 'llvm-objcopy');
  assert.deepEqual(calls[1].args, ['-O', 'binary', 'build/zephyr/zephyr.elf', 'build/zephyr/out.bin']);
  assert.deepEqual(fs.readFile(fs.toUri('build/zephyr/out.bin')), outBin);

  // 未注入 runBinutil 时友好提示
  const noCore = createFixture();
  const missRes = await noCore.terminal.runCommand('readelf -h build/zephyr/zephyr.elf', false);
  assert.equal(missRes.exitCode, 1);
  assert.ok(missRes.output.includes('core.runBinutil'));
});

test('沙盒边界拦截命令、code 打开文件与 python3 引导', async () => {
  const { fs, terminal } = createFixture();
  await fs.writeTextFile('template/src/main.c', 'int main(void) {}\n');

  const blocked = [
    'apt', 'apt-get', 'sudo', 'su', 'systemctl', 'docker', 'ssh',
    'vim', 'vi', 'nano', 'cmake', 'ninja', 'make',
    'gcc', 'arm-zephyr-eabi-gcc', 'gdb', 'openocd', 'jlink',
  ];
  for (const cmd of blocked) {
    const res = await terminal.runCommand(cmd, false);
    assert.equal(res.exitCode, 1, `${cmd} 应返回非零退出码`);
    assert.ok(res.output.includes('[沙盒边界]'), `${cmd} 应输出中文沙盒边界提示`);
  }

  openedUris.length = 0;
  const codeRes = await terminal.runCommand('code template/src/main.c', false);
  assert.equal(codeRes.exitCode, 0);
  assert.equal(openedUris.length, 1);
  assert.equal(openedUris[0].toString(), 'mambo-fs:/template/src/main.c');

  const pyRes = await terminal.runCommand('python3 -c "print(1)"', false);
  assert.equal(pyRes.exitCode, 1);
  assert.ok(pyRes.output.includes('Pyodide'));
});

test('Tab 自动补全: 命令名、west 子命令、板卡名、烧录器与文件路径', async () => {
  const { fs, terminal } = createFixture();
  await fs.writeTextFile('build/zephyr/zephyr.elf', 'elf');
  await fs.writeTextFile('README_TEST.md', 'hi');

  assert.deepEqual(terminal.getCompletions('objd').candidates, ['objdump']);
  assert.deepEqual(terminal.getCompletions('west b').candidates, ['boards', 'build']);
  assert.deepEqual(terminal.getCompletions('west build -b robo').candidates, [
    'robomaster_board_a',
    'robomaster_board_c',
  ]);
  assert.deepEqual(terminal.getCompletions('west build -b dm').candidates, ['dm_mc02']);
  assert.deepEqual(terminal.getCompletions('west flash -r s').candidates, ['stlink']);
  assert.deepEqual(terminal.getCompletions('cat build/zep').candidates, ['build/zephyr/']);
  assert.deepEqual(terminal.getCompletions('cat READ').candidates, ['README_TEST.md']);
  // 管道第二段同样支持命令补全
  assert.deepEqual(terminal.getCompletions('cat a | hexd').candidates, ['hexdump']);
});

test('ARES 字符画 Logo 与浏览器语言自适应双语欢迎语', () => {
  assert.equal(detectTerminalLocale('zh-CN'), 'zh');
  assert.equal(detectTerminalLocale('zh_TW.UTF-8'), 'zh');
  assert.equal(detectTerminalLocale('en-US'), 'en');
  assert.equal(detectTerminalLocale('fr-FR'), 'en');

  const stripAnsi = (s: string) => s.replace(/\x1b\[[0-9;]*m/g, '');
  const zhLines = buildWelcomeBanner('zh').map(stripAnsi);
  const enLines = buildWelcomeBanner('en').map(stripAnsi);

  const expectedLogo = [
    '    ___   _____    ______  _____',
    '   /   / /____ \\  /_____/ / ___/',
    '  / /| /  ___/ /  _____   \\_ \\ ',
    ' / / | /  \\  \\   /____/ ___/ / ',
    '/___/|_/   \\_________/ /____/  ',
  ];
  assert.deepEqual(zhLines.slice(0, 5), expectedLogo);
  assert.deepEqual(enLines.slice(0, 5), expectedLogo);
  assert.ok(zhLines.some((l) => l.includes('输入 help 查看支持的命令')));
  assert.ok(enLines.some((l) => l.includes("Type 'help' to view supported commands")));

  const { terminal } = createFixture();
  const written: string[] = [];
  terminal.onDidWrite((chunk) => written.push(chunk));
  terminal.open();
  const joined = stripAnsi(written.join(''));
  assert.ok(joined.includes('/___/|_/   \\_________/ /____/'));
  assert.ok(joined.includes('help'));
});

test('开放多仓库: parseRepoSpec / parseWestYml / SDK 版本比对 / 自动前缀剥离路由', () => {
  assert.deepEqual(parseRepoSpec('CaptainKAZ/infantry-2026@dev'), {
    owner: 'CaptainKAZ',
    name: 'infantry-2026',
    repo: 'CaptainKAZ/infantry-2026',
    ref: 'dev',
  });
  assert.equal(parseRepoSpec('https://github.com/org/sentry.git/tree/main')?.repo, 'org/sentry');
  assert.equal(parseRepoSpec('https://github.com/org/sentry.git/tree/main')?.ref, 'main');

  const manifest = parseWestYml(`
manifest:
  self:
    west-commands: scripts/west-commands.yml
  remotes:
    - name: upstream
      url-base: https://github.com/ttwards
  projects:
    - name: mambo
      remote: upstream
      revision: deadbeef12345678
`);
  assert.equal(manifest.selfWestCommands, 'scripts/west-commands.yml');
  assert.equal(manifest.projects.length, 1);
  assert.equal(manifest.projects[0].name, 'mambo');

  const cmp = compareWestManifestWithSdk(manifest, {
    board: 'robomaster_board_c',
    mamboCommit: 'cafebabe87654321',
    tier1Archives: ['libc.a'],
    sourceCount: 10,
    pythonFileCount: 5,
    prewarmedObjectCount: 5,
    linkerScript: 'sdk/build/zephyr/linker.cmd',
    linkerFlags: [],
  });
  assert.equal(cmp.aligned, false);
  assert.ok(cmp.notes[0].includes('west update --project mambo'));

  const mgr = new RepoWorkspaceManager();
  mgr.registerRepo({
    id: 'org/infantry@main',
    repo: 'org/infantry',
    ref: 'main',
    mountPrefix: 'apps/infantry',
    defaultBranch: 'main',
    isPrivate: false,
    fileCount: 12,
    source: 'github',
  });
  const routes = mgr.resolveRepoForDirtyFiles(
    [
      { path: 'apps/infantry/src/gimbal.c', status: 'modified' },
      { path: 'drivers/motor/dji.c', status: 'modified' },
    ],
    'ttwards/Mambo',
    'master'
  );
  assert.equal(routes.length, 2);
  const infantryRoute = routes.find((r) => r.repo === 'org/infantry');
  assert.ok(infantryRoute);
  assert.equal(infantryRoute.files[0].repoRelativePath, 'src/gimbal.c');
  const mamboRoute = routes.find((r) => r.repo === 'ttwards/Mambo');
  assert.ok(mamboRoute);
  assert.equal(mamboRoute.files[0].repoRelativePath, 'drivers/motor/dji.c');
});

test('CMake 递归解析、MSDK 容器解包与确定性配置增量合并', async () => {
  const virtualFiles: Record<string, string> = {
    'CMakeLists.txt': `
      project(infantry)
      target_compile_definitions(app PRIVATE ROBOT_ID=1 USE_GIMBAL)
      target_compile_options(app PRIVATE -Wall)
      target_include_directories(app PRIVATE inc)
      target_sources(app PRIVATE src/main.c)
      add_subdirectory(chassis)
    `,
    'chassis/CMakeLists.txt': `
      target_sources(app PRIVATE mecanum.c)
      target_include_directories(app PRIVATE .)
    `,
  };
  const parsed = parseCMakeLists(virtualFiles['CMakeLists.txt'], {
    availableFiles: Object.keys(virtualFiles),
    readFile: (p) => virtualFiles[p],
  });
  assert.deepEqual(parsed.sources, ['src/main.c', 'chassis/mecanum.c']);
  assert.deepEqual(parsed.includeDirs, ['inc', 'chassis']);
  assert.deepEqual(parsed.defines, ['-DROBOT_ID=1', '-DUSE_GIMBAL']);
  assert.deepEqual(parsed.compileOptions, ['-Wall']);
  assert.deepEqual(parsed.subdirectories, ['chassis']);

  const payload = new Uint8Array([1, 2, 3, 4]);
  const header = new TextEncoder().encode(
    JSON.stringify({ schemaVersion: 1, entries: [{ name: 'libc.a', offset: 0, size: 4 }] })
  );
  const container = new Uint8Array(12 + header.length + payload.length);
  container.set([0x4d, 0x53, 0x44, 0x4b], 0);
  new DataView(container.buffer).setUint32(4, 1, true);
  new DataView(container.buffer).setUint32(8, header.length, true);
  container.set(header, 12);
  container.set(payload, 12 + header.length);
  const decoded = await decodeMsdkContainer(container);
  assert.equal(decoded.length, 1);
  assert.equal(decoded[0].name, 'libc.a');
  assert.deepEqual(decoded[0].bytes, payload);

  const merged = applyDeterministicConfigMerge(
    {
      dotConfig: 'CONFIG_FOO=y\nCONFIG_BAR=1\n',
      autoconfH: '#define CONFIG_FOO 1\n#define CONFIG_BAR 1\n',
      zephyrDts: '/ { };\n',
      devicetreeGeneratedH: '/* base */\n',
      kconfigValues: { CONFIG_FOO: true, CONFIG_BAR: 1 },
    },
    {
      board: 'robomaster_board_c',
      boardDts: '',
      boardDefconfig: '',
      prjConf: 'CONFIG_FOO=n\nCONFIG_BAZ=y\n',
      appOverlay: '&usart1 { status = "okay"; };',
    }
  );
  assert.ok(merged.dotConfig.includes('# CONFIG_FOO is not set'));
  assert.ok(merged.dotConfig.includes('CONFIG_BAZ=y'));
  assert.ok(merged.autoconfH.includes('/* #undef CONFIG_FOO */'));
  assert.ok(merged.autoconfH.includes('#define CONFIG_BAZ 1'));
  assert.ok(merged.zephyrDts.includes('&usart1'));
  assert.equal(merged.kconfigValues.CONFIG_FOO, false);
  assert.equal(merged.kconfigValues.CONFIG_BAZ, true);
});

test('west inspect / which / topdir / list / config / status', async () => {
  const { fs, terminal } = createFixture();
  await fs.writeTextFile('build/west-trace.json', JSON.stringify({
    board: 'robomaster_board_c',
    appRootPath: 'template',
    dryRun: true,
    configMode: 'fast-path-cache',
    configFingerprint: 'abcdef1234567890',
    unitCount: 5,
    userUnitCount: 1,
    sdkUnitCount: 4,
    effectiveConcurrency: 8,
    compiledCount: 0,
    cachedCount: 0,
    success: true,
    cmake: { sources: ['src/main.c'], subdirectories: [] },
    linkerCommand: ['ld.lld', '-T', 'linker.cmd'],
  }));
  await fs.writeTextFile('sdk/python/zephyr/scripts/west_commands/build.py', '# build cmd\n');
  await fs.writeTextFile('west.yml', 'manifest:\n  projects:\n    - name: zephyr\n      revision: abcdef\n');

  const top = await terminal.runCommand('west topdir', false);
  assert.equal(top.exitCode, 0);
  assert.equal(top.output.trim(), '/');

  const whichRes = await terminal.runCommand('west which build', false);
  assert.equal(whichRes.exitCode, 0);
  assert.ok(whichRes.output.includes('sdk/python/zephyr/scripts/west_commands/build.py'));

  const inspectBuild = await terminal.runCommand('west inspect build', false);
  assert.equal(inspectBuild.exitCode, 0);
  assert.ok(inspectBuild.output.includes('fast-path-cache'));

  const inspectPy = await terminal.runCommand('west inspect python', false);
  assert.equal(inspectPy.exitCode, 0);
  assert.ok(inspectPy.output.includes('build.py'));

  const listRes = await terminal.runCommand('west list', false);
  assert.equal(listRes.exitCode, 0);
  assert.ok(listRes.output.includes('zephyr'));

  const cfgRes = await terminal.runCommand('west config', false);
  assert.equal(cfgRes.exitCode, 0);
  assert.ok(cfgRes.output.includes('python.pyodide='));
});

test('runCommand 无重复 $ 提示符，且 west flash / rtt / fault-dump 全链路打通', async () => {
  const flashed: Array<Record<string, unknown>> = [];
  let buildCalls = 0;
  let faultRunner: string | undefined;
  const mockBin = new Uint8Array([0x00, 0x00, 0x02, 0x20, 0x01, 0x01, 0x00, 0x08]);
  const mockElf = new Uint8Array([0x7f, 0x45, 0x4c, 0x46]);

  const { terminal } = createFixture({
    async buildFirmware(opts: Record<string, unknown>) {
      buildCalls++;
      return {
        success: true,
        board: opts.board,
        app: opts.app,
        binBytes: mockBin,
        elfBytes: mockElf,
        durationMs: 12,
        diagnostics: [],
        stdout: 'auto built ok',
      };
    },
    async flashFirmware(opts: Record<string, unknown>) {
      flashed.push(opts);
      return {
        success: true,
        runner: opts.runner,
        board: opts.board,
        bytesWritten: mockBin.byteLength,
        verified: true,
        resetIssued: true,
        durationMs: 8,
        message: `flashed ${opts.runner}`,
      };
    },
    async readFaultRegisters(runner?: string) {
      faultRunner = runner;
      return { source: 'swd', cfsr: 1 << 25, hfsr: 1 << 30 };
    },
  });

  const chunks: string[] = [];
  terminal.onDidWrite((s: string) => chunks.push(s));

  // 1. 回显检查：绝不应出现 "$ west flash" 双美元符
  const flashRes = await terminal.runCommand('west flash -b dm_mc02 -r cmsis-dap', false);
  const rawEcho = chunks.join('').replace(/\x1b\[[0-9;]*m/g, '');
  assert.ok(!rawEcho.includes('$ $ '), `发现重复美元符提示符: ${rawEcho}`);
  assert.equal(flashRes.exitCode, 0);
  assert.equal(buildCalls, 1, '无固件时 west flash 应自动触发一次构建');
  assert.equal(flashed.length, 1);
  assert.equal(flashed[0].board, 'dm_mc02');
  assert.equal(flashed[0].runner, 'cmsis-dap');

  // 2. west fault-dump 透传 -r
  const faultRes = await terminal.runCommand('west fault-dump -r cmsis-dap', false);
  assert.equal(faultRes.exitCode, 0);
  assert.equal(faultRunner, 'cmsis-dap');
  assert.ok(faultRes.output.includes('CFSR=0x02000000'));

  // 3. west rtt 不报 usage 错误
  const rttRes = await terminal.runCommand('west rtt -b robomaster_board_c', false);
  assert.equal(rttRes.exitCode, 0);
  assert.ok(rttRes.output.includes('ARES Plotter'));
});

test('方向键 ↑/↓ 可调出快捷面板注入命令，且支持 SS3 与 ←/Backspace 行内编辑', async () => {
  const { terminal } = createFixture();
  const writes: string[] = [];
  terminal.onDidWrite((s: string) => writes.push(s));

  // 模拟快捷面板点击执行命令
  const r1 = await terminal.runCommand('west boards', false);
  assert.equal(r1.exitCode, 0);
  writes.length = 0;

  // 1. 按 ↑ (\x1b[A) 应立即调出 "west boards"
  terminal.handleInput('\x1b[A');
  const afterUp = writes.join('').replace(/\x1b\[[0-9;]*[A-Za-z]/g, '');
  assert.ok(afterUp.includes('west boards'), `未调出历史命令: ${afterUp}`);

  // 2. 按 ← 移动光标并删除 "s" 改成 "board" 再补回 "s"（验证粘包与行中编辑）
  writes.length = 0;
  terminal.handleInput('\x1b[D\x7f\x1b[Cs');
  const edited = writes.join('').replace(/\x1b\[[0-9;]*[A-Za-z]/g, '');
  assert.ok(edited.includes('west boards'), `行内编辑异常: ${edited}`);

  // 3. Ctrl+C 清空后，用 SS3 序列 \x1bOA 同样可调出
  terminal.handleInput('\x03');
  writes.length = 0;
  terminal.handleInput('\x1bOA');
  const afterSs3 = writes.join('').replace(/\x1b\[[0-9;]*[A-Za-z]/g, '');
  assert.ok(afterSs3.includes('west boards'), `SS3 上键未调出历史命令: ${afterSs3}`);

  // 4. 下键恢复空草稿行
  writes.length = 0;
  terminal.handleInput('\x1bOB');
  const afterDown = writes.join('').replace(/\x1b\[[0-9;]*[A-Za-z]/g, '');
  assert.ok(!afterDown.includes('west boards'), `下键未恢复空行: ${afterDown}`);
});

test('parseSwdSpeedKhz 与 parseTraceDurationMs 单位解析与非法值拦截', () => {
  assert.equal(parseSwdSpeedKhz('4M'), 4000);
  assert.equal(parseSwdSpeedKhz('4MHz'), 4000);
  assert.equal(parseSwdSpeedKhz('1.8M'), 1800);
  assert.equal(parseSwdSpeedKhz('950k'), 950);
  assert.equal(parseSwdSpeedKhz('480kHz'), 480);
  assert.equal(parseSwdSpeedKhz('480'), 480);
  assert.equal(parseSwdSpeedKhz('1800'), 1800);
  assert.equal(parseSwdSpeedKhz('1800000'), 1800);
  assert.equal(parseSwdSpeedKhz('auto'), 0);
  assert.equal(parseSwdSpeedKhz('0'), 0);
  assert.equal(parseSwdSpeedKhz(''), undefined);
  assert.equal(parseSwdSpeedKhz('abc'), undefined);
  assert.equal(parseSwdSpeedKhz('-480'), undefined);
  assert.equal(parseSwdSpeedKhz('4G'), undefined);

  assert.equal(parseTraceDurationMs('3'), 3000);
  assert.equal(parseTraceDurationMs('3s'), 3000);
  assert.equal(parseTraceDurationMs('3.5s'), 3500);
  assert.equal(parseTraceDurationMs('3000ms'), 3000);
  assert.equal(parseTraceDurationMs('500ms'), 500);
  assert.equal(parseTraceDurationMs('50ms'), undefined);
  assert.equal(parseTraceDurationMs('500s'), undefined);
  assert.equal(parseTraceDurationMs('abc'), undefined);
});

test('west build (--opt / --opt-all / -Os)、west flash (--speed / --no-verify / --no-reset)、west fault-dump 与 west trace --duration 3s', async () => {
  const buildCalls: Array<Record<string, unknown>> = [];
  const flashCalls: Array<Record<string, unknown>> = [];
  const faultCalls: Array<{ runner?: string; swdSpeedKhz?: number }> = [];
  const traceCalls: Array<Record<string, unknown>> = [];
  const mockBin = new Uint8Array([0x00, 0x00, 0x02, 0x20, 0x01, 0x01, 0x00, 0x08]);
  const mockElf = new Uint8Array([0x7f, 0x45, 0x4c, 0x46]);

  const { fs, terminal } = createFixture({
    async buildFirmware(opts: Record<string, unknown>) {
      buildCalls.push(opts);
      return {
        success: true,
        board: opts.board,
        app: opts.app,
        binBytes: mockBin,
        elfBytes: mockElf,
        durationMs: 10,
        diagnostics: [],
        stdout: 'ok',
      };
    },
    async flashFirmware(opts: Record<string, unknown>) {
      flashCalls.push(opts);
      return {
        success: true,
        runner: opts.runner,
        board: opts.board,
        bytesWritten: mockBin.byteLength,
        verified: opts.verify !== false,
        resetIssued: opts.reset !== false,
        durationMs: 6,
        message: 'flashed ok',
      };
    },
    async readFaultRegisters(runner?: string, swdSpeedKhz?: number) {
      faultCalls.push({ runner, swdSpeedKhz });
      return { source: 'swd', cfsr: 0, hfsr: 0 };
    },
  });

  await fs.writeTextFile('template/CMakeLists.txt', 'project(template)\n');
  terminal.setPerfettoTraceHost({
    async openPanel() {},
    async startCapture(opts) {
      traceCalls.push(opts ?? {});
      return { mode: opts?.mode ?? 'swd-kernel', durationMs: opts?.durationMs ?? 3000, sampleCount: 10 };
    },
  });

  // 1. west build --opt O0 --opt-all 与简写 -Os
  const b1 = await terminal.runCommand('west build -b robomaster_board_c --opt O0 --opt-all template', false);
  assert.equal(b1.exitCode, 0);
  assert.equal(buildCalls[0].optLevel, 'O0');
  assert.equal(buildCalls[0].optAll, true);

  const b2 = await terminal.runCommand('west build -Os template', false);
  assert.equal(b2.exitCode, 0);
  assert.equal(buildCalls[1].optLevel, 'Os');
  assert.equal(buildCalls[1].optAll, false);

  const bBad = await terminal.runCommand('west build --opt O9 template', false);
  assert.equal(bBad.exitCode, 1);
  assert.ok(bBad.output.includes('无效的优化等级'));

  // 2. west flash --speed 950k --no-verify --no-reset 与非法频率拦截
  const f1 = await terminal.runCommand('west flash -r stlink --speed 950k --no-verify --no-reset', false);
  assert.equal(f1.exitCode, 0);
  assert.equal(flashCalls[0].swdSpeedKhz, 950);
  assert.equal(flashCalls[0].verify, false);
  assert.equal(flashCalls[0].reset, false);

  const fBad = await terminal.runCommand('west flash --speed badfreq', false);
  assert.equal(fBad.exitCode, 1);
  assert.ok(fBad.output.includes('无效的 SWD 频率参数'));

  // 3. west fault-dump --speed 480k 透传
  const fdRes = await terminal.runCommand('west fault-dump -r cmsis-dap --speed 480k', false);
  assert.equal(fdRes.exitCode, 0);
  assert.deepEqual(faultCalls[0], { runner: 'cmsis-dap', swdSpeedKhz: 480 });

  // 4. west trace --duration 3s / 500ms
  const t1 = await terminal.runCommand('west trace --mode ring --duration 3s --app template', false);
  assert.equal(t1.exitCode, 0);
  assert.equal(traceCalls[0].durationMs, 3000);

  const t2 = await terminal.runCommand('west trace --duration 500ms --app template', false);
  assert.equal(t2.exitCode, 0);
  assert.equal(traceCalls[1].durationMs, 500);

  const tBad = await terminal.runCommand('west trace --duration 10ms --app template', false);
  assert.equal(tBad.exitCode, 1);
  assert.ok(tBad.output.includes('无效的录制时长'));

  // 5. Tab 补全覆盖新选项
  assert.ok(terminal.getCompletions('west flash --speed 1').candidates.includes('1.8M'));
  assert.ok(terminal.getCompletions('west flash --no-').candidates.includes('--no-verify'));
  assert.ok(terminal.getCompletions('west flash --no-').candidates.includes('--no-reset'));
  assert.ok(terminal.getCompletions('west build --opt O').candidates.includes('Og'));
  assert.ok(terminal.getCompletions('west build --opt-').candidates.includes('--opt-all'));
});

test('west flash 二次断电确认模态框：取消时拦截烧录，确认或前置作用域内正常放行', async () => {
  let flashCount = 0;
  const mockBin = new Uint8Array([0x00, 0x00, 0x02, 0x20, 0x01, 0x01, 0x00, 0x08]);
  const { fs, arbiter, terminal } = createFixture({
    async buildFirmware(opts: Record<string, unknown>) {
      return {
        success: true,
        board: opts.board,
        binBytes: mockBin,
        elfBytes: new Uint8Array([0x7f, 0x45, 0x4c, 0x46]),
        flashUsedBytes: 1024,
        flashTotalBytes: 1048576,
        ramUsedBytes: 512,
        ramTotalBytes: 131072,
        durationMs: 10,
        compiledUnits: 1,
        cachedUnits: 0,
        warnings: [],
        errors: [],
      };
    },
    async flashFirmware(board: string, runner: string) {
      flashCount++;
      return {
        success: true,
        board,
        runner,
        bytesWritten: mockBin.byteLength,
        verified: true,
        resetIssued: true,
        durationMs: 20,
        message: 'flashed ok',
      };
    },
  });

  fs.writeFile(fs.toUri('build/zephyr/zephyr.bin'), mockBin, { create: true, overwrite: true });

  // 1) 用户在断电确认弹窗点取消 -> 绝不执行物理烧录
  mockWarningLog.length = 0;
  mockWarningDecision = undefined;
  const cancelled = await terminal.runCommand('west flash -b robomaster_board_c -r stlink', false);
  assert.equal(cancelled.exitCode, 1);
  assert.equal(flashCount, 0);
  assert.ok(mockWarningLog.some((m) => m.includes('24V 动力电')));
  assert.ok(cancelled.output.includes('用户取消烧录'));

  // 2) 用户点击「已断开动力电，继续烧录」-> 正常放行
  mockWarningLog.length = 0;
  mockWarningDecision = '已断开动力电，继续烧录';
  const confirmed = await terminal.runCommand('west flash -b robomaster_board_c -r stlink', false);
  assert.equal(confirmed.exitCode, 0);
  assert.equal(flashCount, 1);
  assert.equal(mockWarningLog.length, 1);

  // 3) 已通过前置门禁作用域（如 Web GDB Launch）内 -> 免重复弹窗直接放行
  mockWarningLog.length = 0;
  mockWarningDecision = undefined;
  const scoped = await arbiter.withPowerDisconnectedConfirmed(() =>
    terminal.runCommand('west flash -b robomaster_board_c -r stlink', false)
  );
  assert.equal(scoped.exitCode, 0);
  assert.equal(flashCount, 2);
  assert.equal(mockWarningLog.length, 0);

  // 恢复默认测试决策
  mockWarningDecision = '已断开动力电，继续烧录';
});
