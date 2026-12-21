// SPDX-License-Identifier: Apache-2.0

import assert from 'node:assert/strict';
import fs from 'node:fs';
import { createRequire } from 'node:module';
import path from 'node:path';
import test from 'node:test';
import { fileURLToPath } from 'node:url';
import esbuild from 'esbuild';
import { MAMBO_CLI_TOOLS } from '../../cli/src/tool-catalog.ts';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const ideRoot = path.resolve(__dirname, '../../..');
const extRoot = path.resolve(__dirname, '..');
const packageJsonPath = path.join(extRoot, 'package.json');
const extensionSourcePath = path.join(extRoot, 'src', 'extension.ts');

// ==================== 内存构造最小合法 ARM ELF32（零磁盘二进制文件） ====================

function buildMinimalElf32(symbols: Array<{ name: string; addr: number; size: number; shndx: number; type: number }>): Uint8Array {
  const enc = new TextEncoder();
  const shstrtabChunks: number[] = [0];
  const addStr = (table: number[], s: string): number => {
    const off = table.length;
    for (const b of enc.encode(s)) table.push(b);
    table.push(0);
    return off;
  };

  const nameText = addStr(shstrtabChunks, '.text');
  const nameData = addStr(shstrtabChunks, '.data');
  const nameSymtab = addStr(shstrtabChunks, '.symtab');
  const nameStrtab = addStr(shstrtabChunks, '.strtab');
  const nameShstrtab = addStr(shstrtabChunks, '.shstrtab');

  const strtabChunks: number[] = [0];
  const symEntries: Array<{ stName: number; stValue: number; stSize: number; stInfo: number; stShndx: number }> = [
    { stName: 0, stValue: 0, stSize: 0, stInfo: 0, stShndx: 0 },
  ];
  for (const s of symbols) {
    symEntries.push({
      stName: addStr(strtabChunks, s.name),
      stValue: s.addr >>> 0,
      stSize: s.size >>> 0,
      stInfo: (1 << 4) | (s.type & 0x0f), // STB_GLOBAL
      stShndx: s.shndx,
    });
  }

  const textBytes = new Uint8Array(64);
  const dataBytes = new Uint8Array(32);
  const symtabBytes = new Uint8Array(symEntries.length * 16);
  const symView = new DataView(symtabBytes.buffer);
  for (let i = 0; i < symEntries.length; i++) {
    const e = symEntries[i];
    const base = i * 16;
    symView.setUint32(base + 0, e.stName, true);
    symView.setUint32(base + 4, e.stValue, true);
    symView.setUint32(base + 8, e.stSize, true);
    symtabBytes[base + 12] = e.stInfo;
    symtabBytes[base + 13] = 0;
    symView.setUint16(base + 14, e.stShndx, true);
  }

  const strtabBytes = new Uint8Array(strtabChunks);
  const shstrtabBytes = new Uint8Array(shstrtabChunks);

  const align4 = (n: number) => (n + 3) & ~3;
  const ehdrSize = 52;
  const offText = align4(ehdrSize);
  const offData = align4(offText + textBytes.byteLength);
  const offSymtab = align4(offData + dataBytes.byteLength);
  const offStrtab = align4(offSymtab + symtabBytes.byteLength);
  const offShstrtab = align4(offStrtab + strtabBytes.byteLength);
  const offShdrs = align4(offShstrtab + shstrtabBytes.byteLength);
  const shnum = 6; // null, .text, .data, .symtab, .strtab, .shstrtab
  const totalSize = offShdrs + shnum * 40;

  const out = new Uint8Array(totalSize);
  const dv = new DataView(out.buffer);

  // ELF32 Header (ARM LE)
  out.set([0x7f, 0x45, 0x4c, 0x46, 1, 1, 1, 0], 0);
  dv.setUint16(16, 2, true); // ET_EXEC
  dv.setUint16(18, 40, true); // EM_ARM
  dv.setUint32(20, 1, true); // EV_CURRENT
  dv.setUint32(24, 0x08000000, true); // e_entry
  dv.setUint32(32, offShdrs, true); // e_shoff
  dv.setUint16(40, ehdrSize, true); // e_ehsize
  dv.setUint16(46, 40, true); // e_shentsize
  dv.setUint16(48, shnum, true); // e_shnum
  dv.setUint16(50, 5, true); // e_shstrndx

  out.set(textBytes, offText);
  out.set(dataBytes, offData);
  out.set(symtabBytes, offSymtab);
  out.set(strtabBytes, offStrtab);
  out.set(shstrtabBytes, offShstrtab);

  const writeShdr = (
    idx: number,
    shName: number,
    shType: number,
    shFlags: number,
    shAddr: number,
    shOffset: number,
    shSize: number,
    shLink = 0,
    shInfo = 0,
    shEntsize = 0
  ) => {
    const b = offShdrs + idx * 40;
    dv.setUint32(b + 0, shName, true);
    dv.setUint32(b + 4, shType, true);
    dv.setUint32(b + 8, shFlags, true);
    dv.setUint32(b + 12, shAddr >>> 0, true);
    dv.setUint32(b + 16, shOffset, true);
    dv.setUint32(b + 20, shSize, true);
    dv.setUint32(b + 24, shLink, true);
    dv.setUint32(b + 28, shInfo, true);
    dv.setUint32(b + 32, 4, true);
    dv.setUint32(b + 36, shEntsize, true);
  };

  writeShdr(0, 0, 0, 0, 0, 0, 0);
  writeShdr(1, nameText, 1 /* SHT_PROGBITS */, 0x6 /* ALLOC|EXEC */, 0x08000000, offText, textBytes.byteLength);
  writeShdr(2, nameData, 1 /* SHT_PROGBITS */, 0x3 /* ALLOC|WRITE */, 0x20000100, offData, dataBytes.byteLength);
  writeShdr(3, nameSymtab, 2 /* SHT_SYMTAB */, 0, 0, offSymtab, symtabBytes.byteLength, 4, 1, 16);
  writeShdr(4, nameStrtab, 3 /* SHT_STRTAB */, 0, 0, offStrtab, strtabBytes.byteLength);
  writeShdr(5, nameShstrtab, 3 /* SHT_STRTAB */, 0, 0, offShstrtab, shstrtabBytes.byteLength);

  return out;
}

// ==================== 完整可控 vscode 宿主 Mock ====================

interface MockUri {
  scheme: string;
  path: string;
  fsPath: string;
  toString(): string;
}

function makeUri(raw: string): MockUri {
  const m = /^([^:]+):(.*)$/.exec(raw);
  const scheme = m ? m[1] : 'file';
  const p = m ? m[2] : raw;
  return {
    scheme,
    path: p,
    fsPath: p,
    toString: () => `${scheme}:${p}`,
  };
}

class MockEventEmitter<T> {
  private readonly listeners = new Set<(e: T) => void>();
  readonly event = (listener: (e: T) => void) => {
    this.listeners.add(listener);
    return {
      dispose: () => {
        this.listeners.delete(listener);
      },
    };
  };
  fire(data: T): void {
    for (const l of [...this.listeners]) {
      l(data);
    }
  }
  dispose(): void {
    this.listeners.clear();
  }
}

class MockDisposable {
  private readonly fn?: () => void;
  constructor(fn?: () => void) {
    this.fn = fn;
  }
  static from(...items: Array<{ dispose(): unknown }>): MockDisposable {
    return new MockDisposable(() => {
      for (const item of items) {
        item?.dispose?.();
      }
    });
  }
  dispose(): void {
    this.fn?.();
  }
}

class MockPosition {
  readonly line: number;
  readonly character: number;
  constructor(line: number, character: number) {
    this.line = line;
    this.character = character;
  }
}

class MockRange {
  readonly start: MockPosition;
  readonly end: MockPosition;
  constructor(a: number | MockPosition, b: number | MockPosition, c?: number, d?: number) {
    if (typeof a === 'number' && typeof b === 'number') {
      this.start = new MockPosition(a, b);
      this.end = new MockPosition(c ?? a, d ?? b);
    } else {
      this.start = a as MockPosition;
      this.end = b as MockPosition;
    }
  }
}

class MockLocation {
  readonly uri: MockUri;
  readonly range: MockRange | MockPosition;
  constructor(uri: MockUri, range: MockRange | MockPosition) {
    this.uri = uri;
    this.range = range;
  }
}

class MockDiagnostic {
  readonly range: MockRange;
  readonly message: string;
  readonly severity: number;
  source?: string;
  relatedInformation?: unknown[];
  constructor(range: MockRange, message: string, severity: number) {
    this.range = range;
    this.message = message;
    this.severity = severity;
  }
}

class MockMarkdownString {
  isTrusted = false;
  value: string;
  constructor(value = '') {
    this.value = value;
  }
  appendCodeblock(code: string): this {
    this.value += `\n\`\`\`\n${code}\n\`\`\`\n`;
    return this;
  }
  appendMarkdown(md: string): this {
    this.value += md;
    return this;
  }
}

function createVscodeHarness() {
  const registeredCommands = new Map<string, (...args: unknown[]) => unknown>();
  const registeredWebviewViews = new Map<string, unknown>();
  const registeredTreeViews = new Map<string, unknown>();
  const contextValues = new Map<string, unknown>();
  const warningPrompts: Array<{ message: string; items: string[] }> = [];
  const infoMessages: string[] = [];
  let nextWarningChoice: string | undefined;
  let nextInfoChoice: string | undefined;

  const mockVscode = {
    EventEmitter: MockEventEmitter,
    Disposable: MockDisposable,
    Position: MockPosition,
    Range: MockRange,
    Location: MockLocation,
    Diagnostic: MockDiagnostic,
    DiagnosticSeverity: { Error: 0, Warning: 1, Information: 2, Hint: 3 },
    FileType: { Unknown: 0, File: 1, Directory: 2, SymbolicLink: 64 },
    FileChangeType: { Changed: 1, Created: 2, Deleted: 3 },
    FilePermission: { Readonly: 1 },
    ViewColumn: { Active: -1, Beside: -2, One: 1, Two: 2 },
    StatusBarAlignment: { Left: 1, Right: 2 },
    TreeItemCollapsibleState: { None: 0, Collapsed: 1, Expanded: 2 },
    MarkdownString: MockMarkdownString,
    Hover: class {
      readonly contents: unknown;
      readonly range?: unknown;
      constructor(contents: unknown, range?: unknown) {
        this.contents = contents;
        this.range = range;
      }
    },
    ThemeColor: class {
      readonly id: string;
      constructor(id: string) {
        this.id = id;
      }
    },
    ThemeIcon: class {
      readonly id: string;
      constructor(id: string) {
        this.id = id;
      }
    },
    TreeItem: class {
      label: string;
      collapsibleState?: number;
      constructor(label: string, collapsibleState?: number) {
        this.label = label;
        this.collapsibleState = collapsibleState;
      }
    },
    FileDecoration: class {
      propagate?: boolean;
      badge?: string;
      tooltip?: string;
      color?: unknown;
      constructor(badge?: string, tooltip?: string, color?: unknown) {
        this.badge = badge;
        this.tooltip = tooltip;
        this.color = color;
      }
    },
    FileSystemError: {
      FileNotFound: (uri?: unknown) => new Error(`FileNotFound: ${String(uri)}`),
      FileExists: (uri?: unknown) => new Error(`FileExists: ${String(uri)}`),
      FileIsADirectory: (uri?: unknown) => new Error(`FileIsADirectory: ${String(uri)}`),
      FileNotADirectory: (uri?: unknown) => new Error(`FileNotADirectory: ${String(uri)}`),
      NoPermissions: (msg?: unknown) => new Error(`NoPermissions: ${String(msg)}`),
    },
    Uri: {
      parse: (raw: string) => makeUri(raw),
      file: (fsPath: string) => makeUri(`file://${fsPath.startsWith('/') ? '' : '/'}${fsPath}`),
      joinPath: (base: MockUri, ...parts: string[]) => {
        const joined = path.posix.join(base.path || '/', ...parts);
        return makeUri(`${base.scheme}:${joined}`);
      },
    },
    env: {
      language: 'zh-cn',
      clipboard: {
        text: '',
        async readText() {
          return this.text;
        },
        async writeText(val: string) {
          this.text = val;
        },
      },
    },
    extensions: {
      getExtension: () => undefined,
    },
    commands: {
      registerCommand(id: string, cb: (...args: unknown[]) => unknown) {
        registeredCommands.set(id, cb);
        return new MockDisposable(() => {
          registeredCommands.delete(id);
        });
      },
      async executeCommand(id: string, ...args: unknown[]) {
        if (id === 'setContext' && typeof args[0] === 'string') {
          contextValues.set(args[0], args[1]);
          return undefined;
        }
        const fn = registeredCommands.get(id);
        return fn ? fn(...args) : undefined;
      },
    },
    workspace: {
      workspaceFolders: [],
      textDocuments: [],
      getConfiguration: () => ({
        get: <T>(_key: string, def?: T) => def,
      }),
      registerFileSystemProvider: () => new MockDisposable(),
      onDidSaveTextDocument: () => new MockDisposable(),
      onDidOpenTextDocument: () => new MockDisposable(),
      async openTextDocument(arg: unknown) {
        const content =
          arg && typeof arg === 'object' && 'content' in arg
            ? String((arg as { content?: string }).content ?? '')
            : '';
        return {
          uri: typeof arg === 'object' && arg && 'scheme' in arg ? arg : makeUri('untitled:doc'),
          getText: () => content,
          lineCount: content.split('\n').length,
          lineAt: (n: number) => ({ text: content.split('\n')[n] ?? '' }),
        };
      },
    },
    languages: {
      createDiagnosticCollection(name: string) {
        const map = new Map<string, unknown[]>();
        return {
          name,
          set: (uri: MockUri, diags: unknown[]) => map.set(uri.toString(), diags),
          delete: (uri: MockUri) => map.delete(uri.toString()),
          clear: () => map.clear(),
          dispose: () => map.clear(),
        };
      },
      getDiagnostics: () => [],
    },
    window: {
      activeTextEditor: undefined as unknown,
      terminals: [] as unknown[],
      createTerminal(opts: { name?: string }) {
        return {
          name: opts.name ?? 'Mambo West',
          show: () => {},
          dispose: () => {},
        };
      },
      onDidCloseTerminal: () => new MockDisposable(),
      onDidChangeActiveTextEditor: () => new MockDisposable(),
      registerWebviewViewProvider(viewType: string, provider: unknown) {
        registeredWebviewViews.set(viewType, provider);
        return new MockDisposable(() => {
          registeredWebviewViews.delete(viewType);
        });
      },
      createTreeView(viewType: string, opts: unknown) {
        registeredTreeViews.set(viewType, opts);
        return {
          description: '',
          onDidExpandElement: () => new MockDisposable(),
          onDidCollapseElement: () => new MockDisposable(),
          onDidChangeVisibility: () => new MockDisposable(),
          dispose: () => {
            registeredTreeViews.delete(viewType);
          },
        };
      },
      createStatusBarItem() {
        return {
          text: '',
          tooltip: '',
          command: '',
          backgroundColor: undefined,
          show: () => {},
          dispose: () => {},
        };
      },
      setStatusBarMessage: () => new MockDisposable(),
      async showInformationMessage(message: string, ...rest: unknown[]) {
        infoMessages.push(message);
        const buttons = rest.filter((x): x is string => typeof x === 'string');
        if (nextInfoChoice !== undefined) {
          const v = nextInfoChoice;
          nextInfoChoice = undefined;
          return v;
        }
        return buttons[0];
      },
      async showWarningMessage(message: string, ...rest: unknown[]) {
        const items = rest.filter((x): x is string => typeof x === 'string');
        warningPrompts.push({ message, items });
        return nextWarningChoice;
      },
      async showErrorMessage(message: string) {
        infoMessages.push(`ERR:${message}`);
        return undefined;
      },
      async showQuickPick() {
        return undefined;
      },
      async showInputBox() {
        return undefined;
      },
      async showTextDocument() {
        return undefined;
      },
    },
    debug: {
      registerDebugAdapterDescriptorFactory: () => new MockDisposable(),
      registerDebugConfigurationProvider: () => new MockDisposable(),
      onDidTerminateDebugSession: () => new MockDisposable(),
    },
  };

  return {
    mockVscode,
    registeredCommands,
    registeredWebviewViews,
    registeredTreeViews,
    contextValues,
    warningPrompts,
    infoMessages,
    setNextWarningChoice(v: string | undefined) {
      nextWarningChoice = v;
    },
    setNextInfoChoice(v: string | undefined) {
      nextInfoChoice = v;
    },
  };
}

function loadBundledModule<T>(entryRelPath: string, mockVscode: unknown): T {
  const entryAbs = path.resolve(ideRoot, entryRelPath);
  const result = esbuild.buildSync({
    entryPoints: [entryAbs],
    bundle: true,
    platform: 'node',
    format: 'cjs',
    target: 'node22',
    write: false,
    external: ['vscode'],
    alias: {
      'sql.js': path.resolve(ideRoot, 'packages/vscode-ext/src/just-bash-stubs/sql-js.ts'),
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

// ==================== 测试 1：三处 MCP 35 工具清单 100% 对齐 ====================

test('1. 三处 MCP 工具清单 (MAMBO_MCP_TOOLS / MAMBO_CLI_TOOLS / package.json) 精确为 35 项且名称、顺序、安全等级 100% 一致', () => {
  const harness = createVscodeHarness();
  const agentBridgeMod = loadBundledModule<typeof import('../src/agent-bridge.ts')>(
    'packages/vscode-ext/src/agent-bridge.ts',
    harness.mockVscode
  );
  const pkg = JSON.parse(fs.readFileSync(packageJsonPath, 'utf8')) as {
    contributes: {
      languageModelTools: Array<{ name: string; displayName: string; modelDescription: string }>;
    };
  };

  const extTools = agentBridgeMod.MAMBO_MCP_TOOLS;
  const cliTools = MAMBO_CLI_TOOLS;
  const pkgTools = pkg.contributes.languageModelTools;

  assert.equal(extTools.length, 35, 'MAMBO_MCP_TOOLS 必须精确为 35 个工具');
  assert.equal(cliTools.length, 35, 'MAMBO_CLI_TOOLS 必须精确为 35 个工具');
  assert.equal(pkgTools.length, 35, 'package.json#languageModelTools 必须精确为 35 个工具');

  const seenNames = new Set<string>();
  for (let i = 0; i < 35; i++) {
    const ext = extTools[i];
    const cli = cliTools[i];
    const lm = pkgTools[i];

    assert.ok(!seenNames.has(ext.name), `MCP 工具名重复: ${ext.name}`);
    seenNames.add(ext.name);

    assert.equal(
      cli.name,
      ext.name,
      `第 ${i + 1} 项工具名称不一致: CLI="${cli.name}" vs EXT="${ext.name}"`
    );
    assert.equal(
      lm.name,
      ext.name,
      `第 ${i + 1} 项工具名称不一致: package.json="${lm.name}" vs EXT="${ext.name}"`
    );
    assert.equal(
      cli.safetyLevel,
      ext.safetyLevel,
      `工具 "${ext.name}" 安全等级不一致: CLI=${cli.safetyLevel} vs EXT=${ext.safetyLevel}`
    );
  }

  // 确认 7 个新增 MCP 工具均存在且 mambo_live_watch 为 Level 2 物理安全强门禁
  const requiredNewTools: Array<[string, 0 | 1 | 2]> = [
    ['mambo_lsp_query', 0],
    ['mambo_build_analyze', 0],
    ['mambo_dts_pinout', 0],
    ['mambo_kconfig_edit', 0],
    ['mambo_live_watch', 2],
    ['mambo_probe_manage', 0],
    ['mambo_repro_bundle', 0],
  ];
  for (const [name, level] of requiredNewTools) {
    const hit = extTools.find((t) => t.name === name);
    assert.ok(hit, `缺少新增 MCP 工具: ${name}`);
    assert.equal(hit.safetyLevel, level, `工具 ${name} 安全等级应为 Level ${level}`);
  }
});

// ==================== 测试 2：package.json 全部命令/视图在 extension.ts 注册 ====================

test('2. package.json 声明的全部命令与 5 个视图均在 extension.ts 源码中存在注册', () => {
  const pkg = JSON.parse(fs.readFileSync(packageJsonPath, 'utf8')) as {
    contributes: {
      commands: Array<{ command: string }>;
      views: Record<string, Array<{ id: string }>>;
    };
  };
  const src = fs.readFileSync(extensionSourcePath, 'utf8');

  assert.ok(pkg.contributes.commands.length >= 38, 'package.json 应声明至少 38 个命令');
  for (const cmd of pkg.contributes.commands) {
    const hasLiteral = src.includes(`'${cmd.command}'`) || src.includes(`"${cmd.command}"`);
    assert.ok(hasLiteral, `extension.ts 缺少命令注册: ${cmd.command}`);
  }

  const allViewIds = Object.values(pkg.contributes.views).flatMap((list) => list.map((v) => v.id));
  assert.deepEqual(
    allViewIds.sort(),
    ['mambo.hexMemory', 'mambo.liveWatch', 'mambo.peripherals', 'mambo.registers', 'mambo.rtosThreads', 'mambo.sidebar'],
    'package.json 应声明全部 6 个核心视图'
  );
  assert.ok(
    src.includes('registerWebviewViewProvider(MamboSidebarViewProvider.viewType'),
    'extension.ts 必须注册 mambo.sidebar 视图'
  );
  assert.ok(
    src.includes('registerWebviewViewProvider(MamboLiveWatchViewProvider.viewType'),
    'extension.ts 必须注册 mambo.liveWatch 视图'
  );
  assert.ok(
    src.includes('registerWebviewViewProvider(MamboHexMemoryPanel.viewType'),
    'extension.ts 必须注册下边栏 mambo.hexMemory 视图'
  );
  assert.ok(
    src.includes('registerWebviewViewProvider(MamboRtosThreadsViewProvider.viewType'),
    'extension.ts 必须注册下边栏 mambo.rtosThreads 视图'
  );
  assert.ok(
    src.includes('registerWebviewViewProvider(MamboRegistersViewProvider.viewType'),
    'extension.ts 必须注册侧边栏 mambo.registers 视图'
  );
  assert.ok(
    src.includes('createTreeView(SvdPeripheralViewProvider.viewType'),
    'extension.ts 必须注册 mambo.peripherals 视图'
  );
  // 确认三处硬件写入（SVD / Live Watch / Hex Memory）全部走 enforceHardwareWriteGate
  const writeGateCount = (src.match(/arbiter\.enforceHardwareWriteGate\(/g) ?? []).length;
  assert.ok(
    writeGateCount >= 3,
    `SVD / Live Watch / Hex Memory 硬件写入必须全部走 arbiter.enforceHardwareWriteGate（当前匹配 ${writeGateCount} 处）`
  );
});

// ==================== 测试 3：sidebar-view.ts 全部 SIDEBAR_ACTIONS 均被处理 ====================

test('3. sidebar-view.ts 全部 27 个 SIDEBAR_ACTIONS 均在 extension.ts 的 runAction() 中完整处理', () => {
  const harness = createVscodeHarness();
  const sidebarMod = loadBundledModule<typeof import('../src/sidebar-view.ts')>(
    'packages/vscode-ext/src/sidebar-view.ts',
    harness.mockVscode
  );
  const src = fs.readFileSync(extensionSourcePath, 'utf8');

  assert.equal(sidebarMod.SIDEBAR_ACTIONS.length, 27, 'SIDEBAR_ACTIONS 应为 14 legacy + 13 extra = 27 项');
  for (const action of sidebarMod.SIDEBAR_ACTIONS) {
    const re = new RegExp(`case\\s+['"]${action}['"]\\s*:`);
    assert.ok(re.test(src), `extension.ts 的 runAction() 缺少对 SidebarAction "${action}" 的处理分支`);
  }

  // 校验 West Terminal 全部新回调均已接线
  for (const hookName of [
    'onCreateAppRepo',
    'onOpenBuildAnalyzer',
    'onOpenPinoutInspector',
    'onOpenMenuconfig',
    'onOpenTargetConsole',
    'onManageProbes',
    'onReproBundle',
    'onFormatFile',
    'onManageOverrides',
  ]) {
    assert.ok(src.includes(`${hookName}:`), `extension.ts 缺少 West Terminal 回调接线: ${hookName}`);
  }
});

// ==================== 测试 4：端到端激活 extension.ts 并验证全部 7 个新 MCP 工具 ====================

test('4. 端到端激活 extension.ts：全量命令/视图注册 + 7 个新 MCP 工具真实调用（含 Live Watch Level 2 拦截与放行）', async () => {
  const harness = createVscodeHarness();
  const extMod = loadBundledModule<typeof import('../src/extension.ts')>(
    'packages/vscode-ext/src/extension.ts',
    harness.mockVscode
  );

  // 屏蔽网络 fetch 与 WebSocket，确保单测完全离线确定性
  const origFetch = globalThis.fetch;
  const origWebSocket = (globalThis as { WebSocket?: unknown }).WebSocket;
  const origBroadcastChannel = (globalThis as { BroadcastChannel?: unknown }).BroadcastChannel;
  (globalThis as { fetch?: unknown }).fetch = undefined;
  (globalThis as { WebSocket?: unknown }).WebSocket = undefined;
  (globalThis as { BroadcastChannel?: unknown }).BroadcastChannel = undefined;

  const globalStateStore = new Map<string, unknown>();
  const subscriptions: Array<{ dispose(): void }> = [];
  const mockContext = {
    extensionUri: harness.mockVscode.Uri.parse('file:///mambo-ide/packages/vscode-ext'),
    subscriptions,
    secrets: {
      get: async () => undefined,
      store: async () => {},
    },
    globalState: {
      get: <T>(key: string) => globalStateStore.get(key) as T | undefined,
      update: async (key: string, val: unknown) => {
        globalStateStore.set(key, val);
      },
    },
  };

  try {
    const exportsObj = await extMod.activate(mockContext as never);
    assert.equal(exportsObj.toolCount, 35, 'activate 导出 toolCount 必须为 35');

    // 验证 package.json 全部 38 个命令均已真实注册
    const pkg = JSON.parse(fs.readFileSync(packageJsonPath, 'utf8')) as {
      contributes: { commands: Array<{ command: string }> };
    };
    for (const cmd of pkg.contributes.commands) {
      assert.ok(
        harness.registeredCommands.has(cmd.command),
        `激活后命令未注册到 VS Code: ${cmd.command}`
      );
    }
    assert.ok(harness.registeredWebviewViews.has('mambo.sidebar'), '激活后应注册 mambo.sidebar');
    assert.ok(harness.registeredWebviewViews.has('mambo.liveWatch'), '激活后应注册 mambo.liveWatch');
    assert.ok(harness.registeredTreeViews.has('mambo.peripherals'), '激活后应注册 mambo.peripherals');

    // 准备真实工作区源码、prj.conf、zephyr.dts、zephyr.map 与最小合法 ELF32
    await exportsObj.fs.writeTextFile(
      'apps/chassis/CMakeLists.txt',
      'cmake_minimum_required(VERSION 3.20.0)\nfind_package(Zephyr)\nproject(chassis)\ntarget_sources(app PRIVATE src/main.c)\n'
    );
    await exportsObj.fs.writeTextFile(
      'apps/chassis/src/main.c',
      [
        '#include <stdint.h>',
        'float g_yaw_angle = 1.25f;',
        'int chassis_step(int speed) {',
        '    return speed * 2;',
        '}',
        'int main(void) {',
        '    return chassis_step(10);',
        '}',
        '',
      ].join('\n')
    );
    await exportsObj.fs.writeTextFile(
      'apps/chassis/prj.conf',
      'CONFIG_LOG=y\nCONFIG_LOG_DEFAULT_LEVEL=2\n'
    );
    const sampleDts = [
      '/ {',
      '  soc {',
      '    pinctrl: pin-controller@40020000 {',
      '      spi1_sck_pa5: spi1_sck_pa5 { pinmux = <STM32_PINMUX(\'A\', 5, AF5)>; };',
      '      spi1_miso_pa6: spi1_miso_pa6 { pinmux = <STM32_PINMUX(\'A\', 6, AF5)>; };',
      '    };',
      '    spi1: spi@40013000 {',
      '      compatible = "st,stm32-spi";',
      '      status = "okay";',
      '      pinctrl-0 = <&spi1_sck_pa5 &spi1_miso_pa6>;',
      '      clock-frequency = <8000000>;',
      '    };',
      '  };',
      '};',
    ].join('\n');
    await exportsObj.fs.writeTextFile('build/zephyr/zephyr.dts', sampleDts);

    const elfBytes = buildMinimalElf32([
      { name: 'chassis_step', addr: 0x08000000, size: 32, shndx: 1, type: 2 },
      { name: 'g_yaw_angle', addr: 0x20000100, size: 4, shndx: 2, type: 1 },
    ]);
    await exportsObj.fs.writeFile(exportsObj.fs.toUri('build/zephyr/zephyr.elf'), elfBytes, {
      create: true,
      overwrite: true,
    });
    exportsObj.indexer.rebuildIndex();

    // 模拟 SRAM 内存、SWD 传输、探针列表与 Pyodide 热重生成
    const sramBase = 0x20000000;
    const sramMem = new Uint8Array(0x400);
    new DataView(sramMem.buffer).setFloat32(0x100, 1.25, true); // g_yaw_angle @ 0x20000100
    let swdOpenCount = 0;
    let swdCloseCount = 0;
    let regenCalled = 0;
    const preferredSerials: Record<string, string | undefined> = {};

    exportsObj.setCoreAdapter({
      getSdkOverlayBundle: async () => ({
        sdkFiles: {
          'sdk/build/zephyr/zephyr.dts': sampleDts,
          'sdk/build/zephyr/.config': 'CONFIG_LOG=y\nCONFIG_LOG_DEFAULT_LEVEL=2\n',
        },
        zephyrCommit: '0123456789abcdef0123456789abcdef01234567',
        includeDirs: [],
        defines: [],
      }),
      setPreferredProbeSerial: (kind, serial) => {
        preferredSerials[kind] = serial;
      },
      listConnectedProbes: async () => [
        {
          kind: 'stlink',
          vendorId: 0x0483,
          productId: 0x3748,
          serialNumber: 'ST-GIMBAL-001',
          productName: 'ST-LINK/V2',
        },
        {
          kind: 'cmsis-dap',
          vendorId: 0x0d28,
          productId: 0x0204,
          serialNumber: 'DAP-CHASSIS-002',
          productName: 'CMSIS-DAP v2',
        },
      ],
      regenerateConfigWithPyodide: async (_board, _app, prjConfText) => {
        regenCalled++;
        await exportsObj.fs.writeTextFile('build/zephyr/.config', prjConfText);
        return {
          engine: 'pyodide-real',
          durationMs: 12,
          warnings: [],
          dotConfig: prjConfText,
          autoconfH: '#define CONFIG_LOG 1\n#define CONFIG_LOG_DEFAULT_LEVEL 3\n',
          zephyrDts: sampleDts,
          devicetreeGeneratedH: '',
        };
      },
      openSwdTraceTransport: async () => {
        swdOpenCount++;
        return {
          probeName: 'Mock-STLink',
          readMemory: async (addr: number, length: number) => {
            const off = (addr >>> 0) - sramBase;
            assert.ok(off >= 0 && off + length <= sramMem.byteLength, `SWD 读越界: 0x${addr.toString(16)}`);
            return sramMem.slice(off, off + length);
          },
          readMem32: async (addr: number) => {
            const off = (addr >>> 0) - sramBase;
            return new DataView(sramMem.buffer).getUint32(off, true);
          },
          writeMem32: async (addr: number, value: number) => {
            const off = (addr >>> 0) - sramBase;
            new DataView(sramMem.buffer).setUint32(off, value >>> 0, true);
          },
          close: async () => {
            swdCloseCount++;
          },
        };
      },
    });

    const callJson = async (toolName: string, args: Record<string, unknown>) => {
      const res = await exportsObj.mcpRouter.invokeTool(toolName, args);
      const parsed = JSON.parse(res.content[0].text) as Record<string, unknown>;
      return { isError: Boolean(res.isError), data: parsed };
    };

    // 4.1 mambo_lsp_query
    const lspRes = await callJson('mambo_lsp_query', {
      action: 'documentSymbols',
      path: 'apps/chassis/src/main.c',
    });
    assert.equal(lspRes.isError, false);
    const docSyms = lspRes.data.documentSymbols as Array<{ name: string }>;
    assert.ok(docSyms.some((s) => s.name === 'chassis_step'), 'mambo_lsp_query 应解析出 chassis_step 函数');

    // 4.2 mambo_build_analyze
    const buildRes = await callJson('mambo_build_analyze', {
      board: 'robomaster_board_c',
      topN: 10,
    });
    assert.equal(buildRes.isError, false);
    assert.equal(buildRes.data.ok, true);
    const topSyms = buildRes.data.topSymbols as Array<{ name: string; size: number }>;
    assert.ok(topSyms.some((s) => s.name === 'chassis_step' && s.size === 32), 'mambo_build_analyze 应解析出 ELF 符号体积');

    // 4.3 mambo_dts_pinout（含删除 build/zephyr/zephyr.dts 后回退 sdk/generated/zephyr.dts）
    const pinRes1 = await callJson('mambo_dts_pinout', { board: 'robomaster_board_c' });
    assert.equal(pinRes1.isError, false);
    assert.equal(pinRes1.data.dtsPath, 'build/zephyr/zephyr.dts');
    const pins1 = pinRes1.data.pins as Array<{ pin: string }>;
    assert.ok(pins1.some((p) => p.pin === 'PA5'), 'mambo_dts_pinout 应提取出 PA5 引脚');

    await exportsObj.fs.delete(exportsObj.fs.toUri('build/zephyr/zephyr.dts'), { recursive: false });
    const pinRes2 = await callJson('mambo_dts_pinout', { board: 'robomaster_board_c' });
    assert.equal(pinRes2.isError, false);
    assert.equal(pinRes2.data.dtsPath, 'sdk/generated/zephyr.dts', '未构建时必须自动回退读 sdk/generated/zephyr.dts');

    // 4.4 mambo_kconfig_edit
    const kcSearch = await callJson('mambo_kconfig_edit', {
      action: 'search',
      app: 'apps/chassis',
      query: 'LOG_DEFAULT_LEVEL',
    });
    assert.equal(kcSearch.isError, false);
    assert.ok((kcSearch.data.totalMatches as number) >= 1, 'mambo_kconfig_edit search 应命中 CONFIG_LOG_DEFAULT_LEVEL');

    const kcApply = await callJson('mambo_kconfig_edit', {
      action: 'apply',
      app: 'apps/chassis',
      edits: { CONFIG_LOG_DEFAULT_LEVEL: 3 },
      regenerate: true,
    });
    assert.equal(kcApply.isError, false);
    assert.equal(regenCalled, 1, 'mambo_kconfig_edit apply 应触发 Pyodide 热重生成');
    assert.ok(
      exportsObj.fs.readTextFile('apps/chassis/prj.conf').includes('CONFIG_LOG_DEFAULT_LEVEL=3'),
      'prj.conf 应已原地更新'
    );

    // 4.5 mambo_live_watch：add + sample + Level 2 写拦截 + Level 2 写放行
    const lwAdd = await callJson('mambo_live_watch', {
      action: 'add',
      expression: 'g_yaw_angle',
      type: 'f32',
    });
    assert.equal(lwAdd.isError, false);
    assert.equal((lwAdd.data.entry as { address: number }).address, 0x20000100);

    const lwSample = await callJson('mambo_live_watch', { action: 'sample' });
    assert.equal(lwSample.isError, false);
    const samples = lwSample.data.samples as Array<{ expression: string; value: number }>;
    assert.equal(samples[0].expression, 'g_yaw_angle');
    assert.ok(Math.abs(samples[0].value - 1.25) < 1e-5, 'SWD 采样应精确读出 f32 值 1.25');
    assert.equal(swdCloseCount, swdOpenCount, '单次采样完成后必须立刻 close() 释放探针');

    // Level 2 门禁拦截测试：用户未点击确认按钮
    harness.setNextWarningChoice(undefined);
    const lwWriteBlocked = await callJson('mambo_live_watch', {
      action: 'write',
      expression: 'g_yaw_angle',
      type: 'f32',
      value: 9.5,
    });
    assert.equal(lwWriteBlocked.isError, true, '用户拒绝 Level 2 门禁时 mambo_live_watch write 必须返回错误');
    assert.equal(lwWriteBlocked.data.blocked, true, '响应必须标明 blocked: true');
    assert.ok(
      Math.abs(new DataView(sramMem.buffer).getFloat32(0x100, true) - 1.25) < 1e-5,
      '被门禁拦截后目标 SRAM 绝不可被改写'
    );

    // Level 2 门禁放行测试：用户显式点击确认断电按钮
    harness.setNextWarningChoice('我已断开动力电源并允许执行');
    const lwWriteAllowed = await callJson('mambo_live_watch', {
      action: 'write',
      expression: 'g_yaw_angle',
      type: 'f32',
      value: 3.5,
      powerDisconnectedConfirmed: true,
    });
    assert.equal(lwWriteAllowed.isError, false, '通过 Level 2 门禁后写入应成功');
    assert.ok(
      Math.abs(new DataView(sramMem.buffer).getFloat32(0x100, true) - 3.5) < 1e-5,
      '通过门禁后目标 SRAM 应被精确写入为 3.5'
    );
    assert.equal(swdCloseCount, swdOpenCount, '写回完成后必须立刻 close() 释放探针');

    // 4.6 mambo_probe_manage
    const probeList = await callJson('mambo_probe_manage', { action: 'list' });
    assert.equal(probeList.isError, false);
    const probes = probeList.data.probes as Array<{ id: string; serialNumber: string }>;
    assert.equal(probes.length, 2, '应枚举到 ST-Link 与 CMSIS-DAP 共 2 台探针');
    const stProbe = probes.find((p) => p.serialNumber === 'ST-GIMBAL-001')!;

    const probeAlias = await callJson('mambo_probe_manage', {
      action: 'alias',
      probeId: stProbe.id,
      alias: '云台-STLink',
    });
    assert.equal(probeAlias.isError, false);
    assert.ok(String(probeAlias.data.label).includes('云台-STLink'));

    const probeSelect = await callJson('mambo_probe_manage', {
      action: 'select',
      kind: 'stlink',
      probeId: stProbe.id,
    });
    assert.equal(probeSelect.isError, false);
    assert.equal(preferredSerials.stlink, 'ST-GIMBAL-001', '切换探针后必须同步 preferredSerial 到 adapter');
    assert.ok(globalStateStore.has('mambo.probeRegistry.v1'), 'ProbeRegistry 必须持久化至 context.globalState');

    // 4.7 mambo_repro_bundle：export + inspect + 篡改检测
    const reproExport = await callJson('mambo_repro_bundle', {
      action: 'export',
      title: '底盘电机异常复现',
    });
    assert.equal(reproExport.isError, false);
    assert.equal(reproExport.data.ok, true);
    const exportedBundle = reproExport.data.bundle as Record<string, unknown>;
    assert.equal(exportedBundle.schemaVersion, 1);

    const reproInspectOk = await callJson('mambo_repro_bundle', {
      action: 'inspect',
      bundleJson: JSON.stringify(exportedBundle),
    });
    assert.equal(reproInspectOk.isError, false);
    assert.equal((reproInspectOk.data.summary as { title: string }).title, '底盘电机异常复现');

    const tampered = { ...exportedBundle, title: '被恶意篡改的标题' };
    const reproInspectTampered = await callJson('mambo_repro_bundle', {
      action: 'inspect',
      bundleJson: JSON.stringify(tampered),
    });
    assert.equal(reproInspectTampered.isError, true, '被篡改的现场包必须被 SHA-256 校验拦截');
    assert.equal(reproInspectTampered.data.errorCode, 'CHECKSUM_MISMATCH');
  } finally {
    extMod.deactivate();
    for (const d of subscriptions) {
      try {
        d.dispose();
      } catch {
        // ignore
      }
    }
    (globalThis as { fetch?: unknown }).fetch = origFetch;
    (globalThis as { WebSocket?: unknown }).WebSocket = origWebSocket;
    (globalThis as { BroadcastChannel?: unknown }).BroadcastChannel = origBroadcastChannel;
  }
});
