// SPDX-License-Identifier: Apache-2.0

import assert from 'node:assert/strict';
import { createRequire } from 'node:module';
import path from 'node:path';
import test from 'node:test';
import { fileURLToPath } from 'node:url';
import vm from 'node:vm';
import esbuild from 'esbuild';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const ideRoot = path.resolve(__dirname, '../../..');

// ==================== 轻量可控 vscode Mock ====================

interface MockUri {
  scheme: string;
  path: string;
  toString(): string;
}

interface MockWebview {
  cspSource: string;
  html: string;
  options?: Record<string, unknown>;
  postedMessages: Array<Record<string, unknown>>;
  postMessage(msg: Record<string, unknown>): Promise<boolean>;
  onDidReceiveMessage(cb: (msg: Record<string, unknown>) => void): { dispose(): void };
  emitMessage(msg: Record<string, unknown>): void;
}

interface MockWebviewPanel {
  viewType: string;
  title: string;
  viewColumn: number;
  revealed: number;
  disposed: boolean;
  webview: MockWebview;
  reveal(column?: number): void;
  onDidDispose(cb: () => void): { dispose(): void };
  dispose(): void;
}

interface MockWebviewView {
  webview: MockWebview;
  disposed: boolean;
  onDidDispose(cb: () => void): { dispose(): void };
  dispose(): void;
}

function makeUri(raw: string): MockUri {
  const m = /^([^:]+):(.*)$/.exec(raw);
  const scheme = m ? m[1] : 'file';
  const p = m ? m[2] : raw;
  return {
    scheme,
    path: p,
    toString: () => `${scheme}:${p}`,
  };
}

function createMockWebview(): MockWebview {
  const msgListeners: Array<(msg: Record<string, unknown>) => void> = [];
  const postedMessages: Array<Record<string, unknown>> = [];
  return {
    cspSource: 'https://vscode-webview.local',
    html: '',
    postedMessages,
    async postMessage(msg: Record<string, unknown>) {
      postedMessages.push(msg);
      return true;
    },
    onDidReceiveMessage(cb: (msg: Record<string, unknown>) => void) {
      msgListeners.push(cb);
      return {
        dispose() {
          const idx = msgListeners.indexOf(cb);
          if (idx >= 0) msgListeners.splice(idx, 1);
        },
      };
    },
    emitMessage(msg: Record<string, unknown>) {
      for (const listener of [...msgListeners]) {
        listener(msg);
      }
    },
  };
}

function createMockWebviewView(): MockWebviewView {
  const disposeListeners: Array<() => void> = [];
  return {
    webview: createMockWebview(),
    disposed: false,
    onDidDispose(cb: () => void) {
      disposeListeners.push(cb);
      return {
        dispose() {
          const idx = disposeListeners.indexOf(cb);
          if (idx >= 0) disposeListeners.splice(idx, 1);
        },
      };
    },
    dispose() {
      if (this.disposed) return;
      this.disposed = true;
      for (const listener of [...disposeListeners]) {
        listener();
      }
    },
  };
}

const harness = {
  panels: [] as MockWebviewPanel[],
  quickPickCalls: [] as Array<{ items: unknown[]; options: unknown }>,
  nextQuickPickResult: undefined as unknown,
  nextSaveDialogResult: undefined as MockUri | undefined,
  savedFiles: new Map<string, Uint8Array>(),
  reset() {
    this.panels = [];
    this.quickPickCalls = [];
    this.nextQuickPickResult = undefined;
    this.nextSaveDialogResult = undefined;
    this.savedFiles.clear();
  },
};

const mockVscode = {
  ViewColumn: { Active: -1, Beside: -2, One: 1, Two: 2 },
  Uri: {
    file: (fsPath: string) => makeUri(`file://${fsPath.startsWith('/') ? '' : '/'}${fsPath}`),
    parse: (raw: string) => makeUri(raw),
  },
  extensions: {
    getExtension: () => undefined,
  },
  workspace: {
    fs: {
      async writeFile(uri: MockUri, content: Uint8Array): Promise<void> {
        harness.savedFiles.set(uri.toString(), new Uint8Array(content));
      },
    },
  },
  window: {
    createWebviewPanel(viewType: string, title: string, viewColumn: number): MockWebviewPanel {
      const disposeListeners: Array<() => void> = [];
      const panel: MockWebviewPanel = {
        viewType,
        title,
        viewColumn,
        revealed: 0,
        disposed: false,
        webview: createMockWebview(),
        reveal() {
          this.revealed += 1;
        },
        onDidDispose(cb: () => void) {
          disposeListeners.push(cb);
          return {
            dispose() {
              const idx = disposeListeners.indexOf(cb);
              if (idx >= 0) disposeListeners.splice(idx, 1);
            },
          };
        },
        dispose() {
          if (this.disposed) return;
          this.disposed = true;
          for (const listener of [...disposeListeners]) {
            listener();
          }
        },
      };
      harness.panels.push(panel);
      return panel;
    },
    async showQuickPick(items: unknown[], options?: unknown) {
      harness.quickPickCalls.push({ items, options });
      return harness.nextQuickPickResult;
    },
    async showSaveDialog() {
      return harness.nextSaveDialogResult;
    },
  },
};

function loadBundledModule<T>(entryRelPath: string): T {
  const entryAbs = path.resolve(ideRoot, entryRelPath);
  const result = esbuild.buildSync({
    entryPoints: [entryAbs],
    bundle: true,
    platform: 'node',
    format: 'cjs',
    target: 'node22',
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

const liveWatchMod = loadBundledModule<typeof import('../src/live-watch-view.ts')>(
  'packages/vscode-ext/src/live-watch-view.ts'
);
const hexMemoryMod = loadBundledModule<typeof import('../src/hex-memory-view.ts')>(
  'packages/vscode-ext/src/hex-memory-view.ts'
);
const buildAnalyzerMod = loadBundledModule<typeof import('../src/build-analyzer-view.ts')>(
  'packages/vscode-ext/src/build-analyzer-view.ts'
);
const pinoutMod = loadBundledModule<typeof import('../src/pinout-dts-view.ts')>(
  'packages/vscode-ext/src/pinout-dts-view.ts'
);
const menuconfigMod = loadBundledModule<typeof import('../src/kconfig-menuconfig-view.ts')>(
  'packages/vscode-ext/src/kconfig-menuconfig-view.ts'
);
const crashMod = loadBundledModule<typeof import('../src/crash-inspector-view.ts')>(
  'packages/vscode-ext/src/crash-inspector-view.ts'
);
const consoleMod = loadBundledModule<typeof import('../src/target-console-view.ts')>(
  'packages/vscode-ext/src/target-console-view.ts'
);
const arbiterMod = loadBundledModule<typeof import('../src/hardware-arbiter.ts')>(
  'packages/vscode-ext/src/hardware-arbiter.ts'
);
const rtosThreadsMod = loadBundledModule<typeof import('../src/rtos-threads-view.ts')>(
  'packages/vscode-ext/src/rtos-threads-view.ts'
);
const registersMod = loadBundledModule<typeof import('../src/registers-view.ts')>(
  'packages/vscode-ext/src/registers-view.ts'
);
const gdbAdapterMod = loadBundledModule<typeof import('../src/gdb-debug-adapter.ts')>(
  'packages/vscode-ext/src/gdb-debug-adapter.ts'
);
const gdbMiMod = loadBundledModule<typeof import('../src/gdb-mi-parser.ts')>(
  'packages/vscode-ext/src/gdb-mi-parser.ts'
);

function assertStrictWebviewHtmlSecurity(html: string, panelName: string): void {
  const cspMatch = /http-equiv="Content-Security-Policy"\s+content="([^"]+)"/.exec(html);
  assert.ok(cspMatch, `${panelName}: 必须包含 CSP meta 标签`);
  const csp = cspMatch[1];
  assert.ok(csp.includes("default-src 'none'"), `${panelName}: CSP 必须限制 default-src 'none'`);
  assert.ok(!csp.includes('unsafe-eval'), `${panelName}: CSP 绝不允许 unsafe-eval`);

  const nonceCspMatch = /script-src 'nonce-([A-Za-z0-9]+)'/.exec(csp);
  assert.ok(nonceCspMatch, `${panelName}: CSP 必须声明 script-src nonce`);
  const nonce = nonceCspMatch[1];
  assert.ok(
    html.includes(`<script nonce="${nonce}">`),
    `${panelName}: <script> 标签 nonce 必须与 CSP 一致`
  );

  // 解析 Webview 内联脚本并校验 JavaScript 语法 100% 合法
  const scriptMatch = new RegExp(`<script nonce="${nonce}">([\\s\\S]*?)</script>`).exec(html);
  assert.ok(scriptMatch && scriptMatch[1].trim().length > 0, `${panelName}: 应包含非空脚本块`);
  assert.doesNotThrow(
    () => new vm.Script(scriptMatch[1], { filename: `${panelName}-webview.js` }),
    `${panelName}: Webview 内联脚本必须通过 JS 语法校验`
  );

  assert.ok(!/\beval\s*\(/.test(html), `${panelName}: 禁止使用 eval()`);
  assert.ok(!/\bnew\s+Function\s*\(/.test(html), `${panelName}: 禁止使用 new Function()`);
  assert.ok(!html.includes('innerHTML'), `${panelName}: 禁止使用 innerHTML 防止 XSS 注入`);
  assert.ok(
    html.includes('var(--vscode-'),
    `${panelName}: 必须使用 VS Code 原生主题 CSS 变量`
  );
  assert.ok(
    /html\s*\{[^}]*height:\s*100%/.test(html),
    `${panelName}: 必须显式设置 html { height: 100%; } 防止 body 高度退化导致分栏溢出视口`
  );
  assert.ok(
    !html.includes('preserveAspectRatio="none"'),
    `${panelName}: 禁止使用 preserveAspectRatio="none" 导致 SVG 文字非等比拉伸撕扯`
  );
}

function latestState(webview: MockWebview): Record<string, unknown> {
  const found = [...webview.postedMessages].reverse().find((m) => m.type === 'state');
  assert.ok(found && found.state && typeof found.state === 'object', '应推送 state 消息');
  return found.state as Record<string, unknown>;
}

// ==================== 1. Live Watch 视图测试 ====================

test('1. Live Watch: CSP/XSS 安全、轮询频率、ELF 选符号、Sparkline 与 Level 2 安全写入', async () => {
  harness.reset();

  const writeCalls: Array<Record<string, unknown>> = [];
  const pollStates: Array<{ running: boolean; rateHz: number | "max" }> = [];

  const provider = new liveWatchMod.MamboLiveWatchViewProvider({
    getProbeName: () => 'ST-Link V3 (SWD)',
    resolveExpression: async (expr) => {
      if (expr === 'g_imu_hz') return { address: 0x20001000, size: 4, suggestedType: 'f32' };
      return undefined;
    },
    listElfSymbols: async () => [
      { name: 'motors[0].rpm', address: 0x20001020, size: 4, section: '.bss', type: 'object' },
    ],
    pollValues: async (entries) => ({
      probeName: 'ST-Link V3 (SWD)',
      values: entries.map((e, idx) => ({
        id: e.id,
        value: idx === 0 ? 1000.25 : 4200,
      })),
    }),
    writeValue: async (req) => {
      writeCalls.push({ ...req });
      if (req.value === 'CANCEL') {
        return { ok: false, cancelled: true };
      }
      return { ok: true, newValue: Number(req.value), message: 'Level 2 确认写入成功' };
    },
    onPollingStateChange: (running, rateHz) => pollStates.push({ running, rateHz }),
  });

  assert.equal(liveWatchMod.MamboLiveWatchViewProvider.viewType, 'mambo.liveWatch');

  const view = createMockWebviewView();
  provider.resolveWebviewView(view as unknown as import('vscode').WebviewView);

  assertStrictWebviewHtmlSecurity(view.webview.html, 'live-watch-view');
  assert.ok(view.webview.html.includes('1 Hz'));
  assert.ok(view.webview.html.includes('20 Hz'));
  assert.ok(view.webview.html.includes('从 ELF 选择符号'));
  assert.ok(view.webview.html.includes('Level 2 安全写入'));

  // 添加普通符号与含恶意 HTML 的表达式，确保安全存储
  view.webview.emitMessage({ type: 'addExpression', expression: 'g_imu_hz' });
  view.webview.emitMessage({ type: 'addExpression', expression: '<img src=x onerror=alert(1)>' });
  await new Promise((r) => setTimeout(r, 15));

  assert.equal(provider.getEntries().length, 2);
  const imuEntry = provider.getEntries()[0];
  assert.equal(imuEntry.address, 0x20001000);
  assert.equal(imuEntry.type, 'f32');

  // 切换采样率并轮询一次
  view.webview.emitMessage({ type: 'setRate', rateHz: 20 });
  assert.equal(provider.getSampleRateHz(), 20);
  await provider.pollOnce();
  assert.equal(provider.getEntries()[0].formattedValue, '1000.25');
  assert.deepEqual(provider.getEntries()[0].history, [1000.25]);

  // 通过 QuickPick 从 ELF 选择符号
  harness.nextQuickPickResult = {
    label: 'motors[0].rpm',
    symbol: { name: 'motors[0].rpm', address: 0x20001020, size: 4, section: '.bss' },
  };
  await provider.pickElfSymbol();
  assert.equal(harness.quickPickCalls.length, 1);
  assert.equal(provider.getEntries().length, 3);

  // Level 2 写入回调测试（确认成功 & 取消）
  const writeOk = await provider.requestWriteValue(imuEntry.id, '500.5');
  assert.equal(writeOk.ok, true);
  assert.equal(writeCalls.length, 1);
  assert.equal(writeCalls[0].expression, 'g_imu_hz');
  assert.equal(provider.getEntries()[0].formattedValue, '500.5');

  const writeCancel = await provider.requestWriteValue(imuEntry.id, 'CANCEL');
  assert.equal(writeCancel.cancelled, true);

  // 启动与停止轮询并清理
  view.webview.emitMessage({ type: 'togglePolling' });
  assert.equal(provider.isPolling(), true);
  view.webview.emitMessage({ type: 'togglePolling' });
  assert.equal(provider.isPolling(), false);
  assert.equal(pollStates.length, 2);

  provider.dispose();
});

// ==================== 2. Hex Memory 视图测试 ====================

test('2. Hex Memory: 预设段、多类型解码、变化字节高亮与安全门禁写入', async () => {
  harness.reset();

  const mem = new Uint8Array(256);
  const dv = new DataView(mem.buffer);
  dv.setFloat32(0, 3.5, true); // 0x40600000 -> 00 00 60 40
  mem[4] = 0x41; // 'A'

  const writeReqs: Array<{ address: number; valueType: string; bytes: Uint8Array }> = [];

  const panelCtrl = new hexMemoryMod.MamboHexMemoryPanel({
    getBoard: () => 'robomaster_board_c',
    readMemory: async (address, length) => ({
      address,
      bytes: mem.slice(0, length),
      probeName: 'Mock-STLink',
    }),
    resolveSymbol: async (q) => (q === 'g_pid' ? { name: 'g_pid', address: 0x20000100, size: 16 } : undefined),
    writeMemory: async (req) => {
      writeReqs.push({ address: req.address, valueType: req.valueType, bytes: req.rawBytes });
      mem.set(req.rawBytes, req.address - 0x20000000);
      return { ok: true, message: 'Level 2 内存写入完成' };
    },
  });

  assert.equal(hexMemoryMod.MamboHexMemoryPanel.viewType, 'mambo.hexMemory');

  await panelCtrl.openPanel({ addressOrSymbol: '0x20000000', length: 256 });
  assert.equal(harness.panels.length, 1);
  const panel = harness.panels[0];
  assertStrictWebviewHtmlSecurity(panel.webview.html, 'hex-memory-view');
  assert.ok(panel.webview.html.includes('写入目标内存 (Level 2)'));

  // 复用面板校验
  await panelCtrl.openPanel();
  assert.equal(harness.panels.length, 1);
  assert.equal(panel.revealed, 1);

  // 验证预设列表含 SRAM / CCM/DTCM / FLASH / RCC / CAN1 / TIM1 / SPI1
  const presets = hexMemoryMod.getDefaultMemoryPresets('robomaster_board_c').map((p) => p.label);
  for (const expected of ['SRAM', 'CCM/DTCM', 'FLASH', 'RCC', 'CAN1', 'TIM1', 'SPI1']) {
    assert.ok(presets.includes(expected), `应包含芯片段预设 ${expected}`);
  }

  // 解码检视验证
  const decoded0 = hexMemoryMod.decodeMemoryAtOffset(mem, 0, 0x20000000, true);
  assert.ok(decoded0);
  assert.equal(decoded0.f32, '3.5');
  assert.equal(decoded0.u32, String(0x40600000));
  const decoded4 = hexMemoryMod.decodeMemoryAtOffset(mem, 4, 0x20000000, true);
  assert.equal(decoded4?.ascii, "'A'");
  assert.equal(decoded4?.hex, '0x41');

  // 模拟单步写入并验证 changedOffsets 高亮
  const writeRes = await panelCtrl.writeAtOffset(4, 'u8', '66'); // 'B' = 0x42
  assert.equal(writeRes.ok, true);
  assert.equal(writeReqs.length, 1);
  assert.equal(writeReqs[0].address, 0x20000004);
  assert.deepEqual(Array.from(writeReqs[0].bytes), [0x42]);

  const st = latestState(panel.webview);
  assert.deepEqual(st.changedOffsets, [4]);

  // 符号跳转测试
  panel.webview.emitMessage({ type: 'readAddress', query: 'g_pid', length: 128 });
  await new Promise((r) => setTimeout(r, 15));
  const stSym = latestState(panel.webview);
  assert.equal(stSym.address, 0x20000100);
  assert.equal(stSym.activeSymbol, 'g_pid');

  panelCtrl.dispose();
});

// ==================== 3. Build Analyzer 视图测试 ====================

test('3. Build Analyzer: Squarified Treemap 算法、内存 Δ 胶囊、栈风险≥80% 与源码跳转', async () => {
  harness.reset();

  const openedLocations: Array<{ file: string; line?: number }> = [];
  const sampleReport = {
    app: 'samples/gimbal',
    board: 'robomaster_board_c' as const,
    boardDisplayName: 'DJI Board C (STM32F407IG)',
    regions: [
      { name: 'FLASH', kind: 'flash' as const, usedBytes: 184320, totalBytes: 1048576, deltaBytes: 1024 },
      { name: 'SRAM', kind: 'ram' as const, usedBytes: 65536, totalBytes: 131072, deltaBytes: -512 },
      { name: 'CCM', kind: 'ram' as const, usedBytes: 16384, totalBytes: 65536, deltaBytes: 0 },
    ],
    modules: [
      { path: 'samples/gimbal', flashBytes: 42000, ramBytes: 18000, flashDeltaBytes: 512 },
      { path: 'zephyr/kernel', flashBytes: 68000, ramBytes: 24000, flashDeltaBytes: 0 },
      { path: 'drivers/ares/motor', flashBytes: 34000, ramBytes: 12000, flashDeltaBytes: -128 },
    ],
    symbols: [
      {
        name: 'imu_eskf_update',
        section: '.text',
        region: 'flash' as const,
        modulePath: 'samples/gimbal',
        sizeBytes: 4860,
        deltaBytes: 256,
        file: 'samples/gimbal/src/imu.c',
        line: 88,
      },
    ],
    stacks: [
      {
        name: 'imu_thread',
        source: 'combined' as const,
        staticBytes: 1520,
        runtimeHighWaterBytes: 1720,
        stackSizeBytes: 2048,
      },
      {
        name: 'idle',
        source: 'runtime' as const,
        runtimeHighWaterBytes: 128,
        stackSizeBytes: 512,
      },
    ],
  };

  // 验证 Squarified Treemap 面积总和守恒且所有矩形在画布内
  const rects = buildAnalyzerMod.computeSquarifiedTreemap(
    [
      { id: '1', label: 'kernel', path: 'zephyr/kernel', value: 68000 },
      { id: '2', label: 'gimbal', path: 'samples/gimbal', value: 42000 },
      { id: '3', label: 'motor', path: 'drivers/motor', value: 34000 },
    ],
    1000,
    260
  );
  assert.equal(rects.length, 3);
  const sumArea = rects.reduce((acc, r) => acc + r.width * r.height, 0);
  assert.ok(Math.abs(sumArea - 260_000) < 1e-3, 'Treemap 总面积应等于画布面积');
  for (const r of rects) {
    assert.ok(r.x >= -1e-6 && r.y >= -1e-6 && r.x + r.width <= 1000.01 && r.y + r.height <= 260.01);
  }

  const panelCtrl = new buildAnalyzerMod.MamboBuildAnalyzerPanel({
    analyzeBuild: async () => sampleReport,
    openLocation: async (file, line) => {
      openedLocations.push({ file, line });
    },
  });

  assert.equal(buildAnalyzerMod.MamboBuildAnalyzerPanel.viewType, 'mambo.buildAnalyzer');
  await panelCtrl.openPanel();
  const panel = harness.panels[0];
  assertStrictWebviewHtmlSecurity(panel.webview.html, 'build-analyzer-view');
  assert.ok(panel.webview.html.includes('Squarified Treemap'));
  assert.ok(panel.webview.html.includes('栈水位与静态栈风险'));

  const st = latestState(panel.webview);
  const stacks = st.stacks as Array<{ name: string; highRisk: boolean; percent: number }>;
  assert.equal(stacks[0].name, 'imu_thread');
  assert.equal(stacks[0].highRisk, true);
  assert.ok(stacks[0].percent >= 80);
  assert.equal(stacks[1].highRisk, false);

  panel.webview.emitMessage({
    type: 'openLocation',
    file: 'samples/gimbal/src/imu.c',
    line: 88,
  });
  await new Promise((r) => setTimeout(r, 10));
  assert.deepEqual(openedLocations, [{ file: 'samples/gimbal/src/imu.c', line: 88 }]);

  panelCtrl.dispose();
});

// ==================== 4. Pinout & DTS 视图测试 ====================

test('4. Pinout & DTS: 引脚冲突检测、外设卡片、DMA 矩阵与 zephyr.dts 直跳', async () => {
  harness.reset();

  const dtsJumps: Array<{ file: string; line: number }> = [];
  const report = {
    board: 'robomaster_board_c' as const,
    boardDisplayName: 'DJI RoboMaster Board C',
    mcu: 'STM32F407IGH6',
    packageType: 'LQFP176',
    dtsPath: 'build/zephyr/zephyr.dts',
    pins: [
      {
        pin: 'PA5',
        port: 'PA',
        pinNumber: 5,
        peripheral: 'SPI1',
        signal: 'SCK',
        category: 'SPI' as const,
        deviceLabel: 'BMI088',
        dtsLine: 214,
      },
      {
        pin: 'PA5',
        port: 'PA',
        pinNumber: 5,
        peripheral: 'TIM2',
        signal: 'CH1',
        category: 'TIM' as const,
        dtsLine: 310,
      },
      {
        pin: 'PD0',
        port: 'PD',
        pinNumber: 0,
        peripheral: 'CAN1',
        signal: 'RX',
        category: 'CAN' as const,
        dtsLine: 182,
      },
    ],
    peripherals: [
      {
        id: 'spi1',
        name: 'SPI1',
        category: 'SPI' as const,
        targetDevice: 'BMI088',
        summary: '8 MHz, No DMA, PC4 EXTI4',
        params: [
          { key: 'Clock', value: '8 MHz' },
          { key: 'INT', value: 'PC4 EXTI4' },
        ],
        pins: ['PA5', 'PA6', 'PA7', 'PC4'],
        dmaSummary: 'No DMA',
        status: 'conflict' as const,
        dtsLine: 214,
      },
      {
        id: 'can1',
        name: 'CAN1',
        category: 'CAN' as const,
        summary: '1 Mbps Classic CAN',
        params: [{ key: 'Bitrate', value: '1 Mbps' }],
        pins: ['PD0', 'PD1'],
        status: 'okay' as const,
        dtsLine: 182,
      },
    ],
    dmaAllocations: [
      { controller: 'DMA2', stream: 'Stream 7', channel: 'Ch 4', peripheral: 'USART1_TX', direction: 'M2P' },
    ],
  };

  const conflicts = pinoutMod.detectPinConflicts(report);
  assert.equal(conflicts.length, 1);
  assert.equal(conflicts[0].pin, 'PA5');
  assert.deepEqual(conflicts[0].peripherals, ['SPI1', 'TIM2']);

  const panelCtrl = new pinoutMod.MamboPinoutInspectorPanel({
    parsePinout: async () => report,
    openDtsLocation: async (file, line) => {
      dtsJumps.push({ file, line });
    },
  });

  assert.equal(pinoutMod.MamboPinoutInspectorPanel.viewType, 'mambo.pinoutInspector');
  await panelCtrl.openPanel();
  const panel = harness.panels[0];
  assertStrictWebviewHtmlSecurity(panel.webview.html, 'pinout-dts-view');
  for (const cat of ['SPI', 'CAN', 'UART', 'I2C', 'TIM', 'ADC', 'GPIO']) {
    assert.ok(panel.webview.html.includes(`data-cat="${cat}"`), `应含分类筛选按钮 ${cat}`);
  }
  assert.ok(panel.webview.html.includes('DMA Stream / Channel'));

  panel.webview.emitMessage({ type: 'openDtsLocation', file: 'build/zephyr/zephyr.dts', line: 214 });
  await new Promise((r) => setTimeout(r, 10));
  assert.deepEqual(dtsJumps, [{ file: 'build/zephyr/zephyr.dts', line: 214 }]);

  panelCtrl.dispose();
});

// ==================== 5. Kconfig Menuconfig 视图测试 ====================

test('5. Kconfig Menuconfig: 分类树、编辑 diff、恢复默认与双引擎热重生成状态', async () => {
  harness.reset();

  const applyPayloads: Array<{ changes: Record<string, unknown>; appPath: string }> = [];
  let nextEngine: 'pyodide' | 'deterministic-merge' = 'pyodide';

  const panelCtrl = new menuconfigMod.MamboMenuconfigPanel({
    loadConfig: async () => ({
      appPath: 'samples/gimbal',
      prjConfPath: 'samples/gimbal/prj.conf',
      board: 'robomaster_board_c',
      symbols: [
        {
          name: 'CONFIG_MAIN_STACK_SIZE',
          prompt: '主线程栈大小',
          type: 'int',
          category: 'Zephyr Kernel',
          value: 2048,
          defaultValue: 1024,
          help: '设置 Zephyr main 线程栈字节数',
        },
        {
          name: 'CONFIG_SEGGER_SYSTEMVIEW',
          prompt: '启用 SEGGER SystemView 追踪',
          type: 'bool',
          category: 'Tracing & Logging',
          value: false,
          defaultValue: false,
          dependsOn: ['CONFIG_TRACING'],
          dependencyMet: true,
        },
      ],
    }),
    applyAndRegenerate: async (changes, appPath) => {
      applyPayloads.push({ changes, appPath });
      return {
        ok: true,
        engine: nextEngine,
        durationMs: nextEngine === 'pyodide' ? 318 : 14,
      };
    },
  });

  assert.equal(menuconfigMod.MamboMenuconfigPanel.viewType, 'mambo.menuconfig');
  await panelCtrl.openPanel();
  const panel = harness.panels[0];
  assertStrictWebviewHtmlSecurity(panel.webview.html, 'kconfig-menuconfig-view');
  assert.ok(panel.webview.html.includes('应用到 prj.conf 并热重生成'));

  // 修改两项配置
  panel.webview.emitMessage({ type: 'setValue', name: 'CONFIG_MAIN_STACK_SIZE', value: '4096' });
  panel.webview.emitMessage({ type: 'setValue', name: 'CONFIG_SEGGER_SYSTEMVIEW', value: true });
  await new Promise((r) => setTimeout(r, 15));

  assert.deepEqual(panelCtrl.getPendingChanges(), {
    CONFIG_MAIN_STACK_SIZE: 4096,
    CONFIG_SEGGER_SYSTEMVIEW: true,
  });

  // 应用并验证 Pyodide 真实重生成回显
  await panelCtrl.applyChanges();
  assert.equal(applyPayloads.length, 1);
  assert.equal(applyPayloads[0].appPath, 'samples/gimbal');
  const st1 = latestState(panel.webview);
  const lastRes1 = st1.lastApplyResult as { engineLabel: string; durationMs: number };
  assert.equal(lastRes1.engineLabel, 'Pyodide 真实重生成');
  assert.equal(lastRes1.durationMs, 318);
  assert.deepEqual(panelCtrl.getPendingChanges(), {});

  // 恢复默认并验证确定性增量合并回显
  nextEngine = 'deterministic-merge';
  panel.webview.emitMessage({ type: 'resetDefault', name: 'CONFIG_MAIN_STACK_SIZE' });
  await new Promise((r) => setTimeout(r, 10));
  assert.deepEqual(panelCtrl.getPendingChanges(), { CONFIG_MAIN_STACK_SIZE: 1024 });

  await panelCtrl.applyChanges();
  const st2 = latestState(panel.webview);
  const lastRes2 = st2.lastApplyResult as { engineLabel: string };
  assert.equal(lastRes2.engineLabel, '确定性增量合并');

  panelCtrl.dispose();
});

// ==================== 6. Crash Inspector 视图测试 ====================

test('6. Crash Inspector: Fault 位域自动解码、SWD 采集、JSON 导入、MD 导出与调用栈跳转', async () => {
  harness.reset();

  // 测试标准 Cortex-M CFSR / HFSR / DFSR / SHCSR 位域解码
  const bits = crashMod.decodeFaultRegisterBits({
    cfsr: (1 << 9) | (1 << 15) | (1 << 25), // PRECISERR | BFARVALID | DIVBYZERO
    hfsr: 1 << 30, // FORCED
    dfsr: 1 << 1, // BKPT
    shcsr: 1 << 1, // BUSFAULTACT
  });
  const bitNames = bits.map((b) => `${b.register}.${b.bitName}`);
  assert.ok(bitNames.includes('CFSR.PRECISERR'));
  assert.ok(bitNames.includes('CFSR.BFARVALID'));
  assert.ok(bitNames.includes('CFSR.DIVBYZERO'));
  assert.ok(bitNames.includes('HFSR.FORCED'));
  assert.ok(bitNames.includes('DFSR.BKPT'));
  assert.ok(bitNames.includes('SHCSR.BUSFAULTACT'));

  const openedFrames: Array<{ file: string; line: number }> = [];
  let exportedMd = '';

  const sampleCrash = {
    board: 'robomaster_board_c' as const,
    app: 'samples/gimbal',
    source: 'swd' as const,
    faultType: 'BusFault (PRECISERR) 升级 HardFault',
    severity: 'critical' as const,
    rootCauseZh: '空指针解引用导致精确数据总线错误（BFAR = 0x00000014）。',
    suggestions: ['检查 motor_dev 指针是否初始化前即被访问', '核对 CAN RX 回调空指针保护'],
    faultRegisters: {
      cfsr: (1 << 9) | (1 << 15),
      hfsr: 1 << 30,
      dfsr: 0,
      mmfar: 0,
      bfar: 0x00000014,
      shcsr: 0x00070002,
    },
    coreRegisters: {
      pc: 0x08004a2c,
      lr: 0x08004911,
      sp: 0x20003f40,
      xpsr: 0x61000000,
      r0: 0,
      r1: 0x14,
    },
    backtrace: [
      {
        index: 0,
        address: 0x08004a2c,
        symbol: 'dji_motor_set_torque',
        file: 'drivers/motor/dji/motor_dji.c',
        line: 162,
      },
    ],
  };

  const panelCtrl = new crashMod.MamboCrashInspectorPanel({
    captureHardwareCrash: async () => sampleCrash,
    exportMarkdownReport: async (md) => {
      exportedMd = md;
      return 'mambo-crash.md';
    },
    openSourceLocation: async (file, line) => {
      openedFrames.push({ file, line });
    },
  });

  assert.equal(crashMod.MamboCrashInspectorPanel.viewType, 'mambo.crashInspector');
  await panelCtrl.openPanel();
  const panel = harness.panels[0];
  assertStrictWebviewHtmlSecurity(panel.webview.html, 'crash-inspector-view');
  assert.ok(panel.webview.html.includes('采集硬件崩溃现场（SWD）'));
  assert.ok(panel.webview.html.includes('导出诊断报告 Markdown'));

  // 一键 SWD 采集
  await panelCtrl.captureFromSwd();
  const st = latestState(panel.webview);
  assert.equal((st.report as { faultType: string }).faultType, sampleCrash.faultType);

  // 导出 Markdown 报告验证
  await panelCtrl.exportMarkdown();
  assert.ok(exportedMd.includes('# Mambo Cortex-M 硬件崩溃诊断报告'));
  assert.ok(exportedMd.includes('CFSR.PRECISERR'));
  assert.ok(exportedMd.includes('dji_motor_set_torque'));

  // 点击 Backtrace 跳转源码
  panel.webview.emitMessage({
    type: 'openSource',
    file: 'drivers/motor/dji/motor_dji.c',
    line: 162,
  });
  await new Promise((r) => setTimeout(r, 10));
  assert.deepEqual(openedFrames, [{ file: 'drivers/motor/dji/motor_dji.c', line: 162 }]);

  // 导入离线 JSON 快照
  const imported = await panelCtrl.importJsonSnapshot(
    JSON.stringify({
      faultType: 'UsageFault (DIVBYZERO)',
      faultRegisters: { cfsr: 1 << 25 },
      coreRegisters: { pc: 0x08001234 },
      backtrace: [],
    })
  );
  assert.ok(imported);
  assert.equal(imported.source, 'json-import');
  assert.equal(imported.activeBits?.[0]?.bitName, 'DIVBYZERO');

  panelCtrl.dispose();
});

// ==================== 7. Target Console 视图测试 ====================

test('7. Target Console: Plotter USB 零抢占协同、安全 AnsiSpan 渲染与 Zephyr Shell 命令', async () => {
  harness.reset();

  let plotterConnected = true;
  let focusPlotterCalls = 0;
  let connectRttCalls = 0;
  let disconnectRttCalls = 0;
  const sentCmds: string[] = [];
  let exportedLog = '';

  const panelCtrl = new consoleMod.MamboTargetConsolePanel({
    getPlotterStatus: async () => ({ connected: plotterConnected, mode: 'rtt' }),
    focusPlotterTerminal: async () => {
      focusPlotterCalls += 1;
    },
    connectRtt: async () => {
      connectRttCalls += 1;
      return { ok: true, probeName: 'CMSIS-DAP' };
    },
    disconnectRtt: async () => {
      disconnectRttCalls += 1;
    },
    sendCommand: async (cmd) => {
      sentCmds.push(cmd);
      return { ok: true };
    },
    exportLog: async (content) => {
      exportedLog = content;
      return 'mambo.log';
    },
  });

  assert.equal(consoleMod.MamboTargetConsolePanel.viewType, 'mambo.targetConsole');
  await panelCtrl.openPanel();
  const panel = harness.panels[0];
  assertStrictWebviewHtmlSecurity(panel.webview.html, 'target-console-view');
  assert.ok(panel.webview.html.includes('切换/聚焦 ARES Stream Terminal'));

  // Plotter 正在占用 USB 时，connectRtt 绝不抢占探针
  const blocked = await panelCtrl.connectRtt();
  assert.equal(blocked, false);
  assert.equal(connectRttCalls, 0);

  // 点击聚焦 Plotter Stream Terminal
  panel.webview.emitMessage({ type: 'focusPlotterTerminal' });
  await new Promise((r) => setTimeout(r, 10));
  assert.equal(focusPlotterCalls, 1);

  // Plotter 释放后，连接非停核 SWD RTT
  plotterConnected = false;
  const connected = await panelCtrl.connectRtt();
  assert.equal(connected, true);
  assert.equal(connectRttCalls, 1);

  // XSS 与 CSS 注入防御测试
  assert.equal(consoleMod.sanitizeAnsiColor('#4ec9b0'), '#4ec9b0');
  assert.equal(consoleMod.sanitizeAnsiColor('red; background:url(javascript:alert(1))'), undefined);

  panelCtrl.appendLine({
    timestampMs: 1700000000000,
    level: 'ERR',
    module: 'imu',
    spans: [
      {
        text: '<script>alert("xss")</script> gyro timeout',
        fg: 'red; expression(alert(1))',
        bold: true,
      },
    ],
  });

  const stored = panelCtrl.getLines()[0];
  assert.equal(stored.spans[0].fg, undefined, '恶意 CSS 颜色字段必须被过滤');
  assert.equal(stored.spans[0].text, '<script>alert("xss")</script> gyro timeout');

  // ANSI SGR 转义码解析测试
  const parsed = consoleMod.parseAnsiTextToSpans('\x1b[1;31mERR\x1b[0m normal');
  assert.equal(parsed.length, 2);
  assert.equal(parsed[0].text, 'ERR');
  assert.equal(parsed[0].bold, true);
  assert.equal(parsed[0].fg, '#f14c4c');
  assert.equal(parsed[1].text, ' normal');

  // 发送 Zephyr Shell 命令并导出 .log
  panel.webview.emitMessage({ type: 'sendCommand', command: 'kernel stacks' });
  await new Promise((r) => setTimeout(r, 10));
  assert.deepEqual(sentCmds, ['kernel stacks']);

  await panelCtrl.exportLogFile();
  assert.ok(exportedLog.includes('[ERR] [imu] <script>alert("xss")</script> gyro timeout'));
  assert.ok(exportedLog.includes('uart:~$ kernel stacks'));

  // 断开与清理
  await panelCtrl.disconnectRtt();
  assert.equal(disconnectRttCalls, 1);
  panelCtrl.dispose();
});

test('8. Debug 视图归位与零自动抢占回归: Hex Memory 打开不碰硬件 / Pinout 忽略 disabled / package.json 视图归属', async () => {
  const { readFileSync } = await import('node:fs');
  const { resolve } = await import('node:path');
  const pkgPath = resolve(import.meta.dirname, '..', 'package.json');
  const pkg = JSON.parse(readFileSync(pkgPath, 'utf8'));

  // Mambo Control 侧边栏容器仅放 mambo.sidebar；Live Watch 与 Peripherals 归属 Run & Debug 窗口且仅在 mambo-gdb 调试时显现
  const mamboIdeViews = pkg.contributes.views['mambo-ide'];
  assert.deepEqual(
    mamboIdeViews.map((v: { id: string }) => v.id),
    ['mambo.sidebar'],
    'Mambo IDE 侧边栏不应直接挂载 Live Watch'
  );
  const debugViews = pkg.contributes.views.debug;
  const liveWatchView = debugViews.find((v: { id: string }) => v.id === 'mambo.liveWatch');
  const svdView = debugViews.find((v: { id: string }) => v.id === 'mambo.peripherals');
  assert.ok(liveWatchView, 'Live Watch 必须归属 debug 视图容器');
  assert.equal(liveWatchView.when, "debugType == 'mambo-gdb'");
  assert.ok(svdView, 'Peripherals (SVD) 必须归属 debug 视图容器');
  assert.equal(svdView.when, "debugType == 'mambo-gdb'");
  assert.ok(
    pkg.contributes.menus['debug/toolBar'].some(
      (m: { command: string; when?: string }) =>
        m.command === 'mambo.openHexMemory' && m.when === "debugType == 'mambo-gdb'"
    ),
    'Hex Memory 必须作为 Debug 工具栏功能入口'
  );

  // 打开 Hex Memory 面板绝不自动调用 readMemory 抢占 ST-Link / CMSIS-DAP
  harness.reset();
  let readCalls = 0;
  const hexCtrl = new hexMemoryMod.MamboHexMemoryPanel({
    getBoard: () => 'robomaster_board_c',
    isDebugSessionActive: () => false,
    readMemory: async (address, length) => {
      readCalls += 1;
      return { address, bytes: new Uint8Array(length) };
    },
  });
  await hexCtrl.openPanel();
  assert.equal(readCalls, 0, '未指定地址打开 Hex Memory 时绝不可自动读取硬件抢占探针');
  hexCtrl.dispose();

  // Pinout detectPinConflicts 必须严格过滤 disabled 节点，只检测 okay 引脚冲突
  const conflicts = pinoutMod.detectPinConflicts({
    board: 'robomaster_board_c',
    mcu: 'STM32F407IGH6',
    packageType: 'UFBGA176+25',
    packageKind: 'BGA',
    pins: [
      { pin: 'PA9', port: 'A', pinNumber: 9, packagePosition: 'E15', peripheral: 'USART1', signal: 'TX', category: 'UART', status: 'okay' },
      { pin: 'PA9', port: 'A', pinNumber: 9, packagePosition: 'E15', peripheral: 'TIM1', signal: 'CH2', category: 'TIM', status: 'disabled' },
      { pin: 'PH10', port: 'H', pinNumber: 10, packagePosition: 'L13', peripheral: 'PWM5', signal: 'CH1', category: 'TIM', status: 'okay' },
      { pin: 'PH10', port: 'H', pinNumber: 10, packagePosition: 'L13', peripheral: 'LED0', signal: 'GPIO', category: 'GPIO', status: 'implicit-okay' },
    ],
    peripherals: [],
    dmaAllocations: [],
  });
  assert.equal(conflicts.length, 1, 'disabled 的 TIM1 不得与 PA9 冲突，只有启用态 PH10 应报冲突');
  assert.equal(conflicts[0].pin, 'PH10');
  assert.equal(conflicts[0].packagePosition, 'L13');
});

test('Live Watch 200 Hz / Max serialize reads and reject stale completions', async () => {
  let active = 0, peak = 0, count = 0;
  const frames: number[][] = [];
  const p = new liveWatchMod.MamboLiveWatchViewProvider({
    initialEntries: [{ expression: 'rpm', address: 0x20000000 }, { expression: 'temp', address: 0x20000004 }],
    openPlot: async () => values => frames.push(values),
    pollValues: async entries => {
      peak = Math.max(peak, ++active);
      await new Promise(resolve => setTimeout(resolve, 3));
      active--;
      count++;
      return { values: entries.map(e => ({ id: e.id, value: count })), blocks: 1 };
    },
  });
  const view = createMockWebviewView();
  p.resolveWebviewView(view as never);
  assert.match(view.webview.html, /200 Hz/);
  await p.handleWebviewMessage({ type: 'speed', id: 'w2' });
  await p.handleWebviewMessage({ type: 'plot' });
  p.setSampleRate(200);
  p.startPolling();
  await p.handleWebviewMessage({ type: 'setRate', rateHz: 'max' });
  assert.equal(p.getSampleRateHz(), 'max');
  await new Promise(resolve => setTimeout(resolve, 115));
  p.stopPolling();
  const size = frames.length;
  await new Promise(resolve => setTimeout(resolve, 20));
  assert.equal(frames.length, size);
  assert.ok(size > 3 && frames.every(f => f.length === 1));
  assert.ok(p.getEntries()[1].history.length < size);
  assert.equal(peak, 1);
  p.dispose();
});

test('Live Watch ring wraps chronologically and preserves spikes', async () => {
  const { WatchCapture } = await import('../src/live-watch-capture.ts');
  const capture = new WatchCapture();
  for (let i = 0; i < 5000; i++) capture.append(i, i === 4900 ? 99 : 0);
  const rows = [...capture.points()];
  assert.equal(rows.length, 4096);
  assert.deepEqual(rows[0], [904, 0]);
  assert.ok(capture.trend().includes(99));
  assert.ok(capture.trend().length <= 64);
});

test('HardwareArbiter.flashAtomic 烧录期间必须实时触发探针占用/释放生命周期回调（含异常回滚）', async () => {
  const events: Array<{ flashing: boolean; runner: string }> = [];
  let shouldThrow = false;
  const arbiter = new arbiterMod.HardwareArbiter(() => ({
    flashFirmware: async (opts) => {
      assert.equal(events.length > 0 && events[events.length - 1].flashing, true, '烧录执行时必须已进入 flashing 占用态');
      if (shouldThrow) throw new Error('transfer error');
      return {
        success: true,
        runner: opts.runner,
        board: opts.board,
        bytesWritten: 1024,
        verified: true,
        resetIssued: true,
        durationMs: 10,
        message: 'ok',
      };
    },
  }));
  arbiter.setFlashLifecycleListener((flashing, runner) => {
    events.push({ flashing, runner });
  });

  const okRes = await arbiter.flashAtomic({
    board: 'robomaster_board_c',
    runner: 'stlink',
    initiator: 'user',
    powerDisconnectedConfirmed: true,
  });
  assert.equal(okRes.success, true);
  assert.deepEqual(events, [
    { flashing: true, runner: 'stlink' },
    { flashing: false, runner: 'stlink' },
  ]);

  events.length = 0;
  shouldThrow = true;
  const errRes = await arbiter.flashAtomic({
    board: 'dm_mc02',
    runner: 'cmsis-dap',
    initiator: 'user',
    powerDisconnectedConfirmed: true,
  });
  assert.equal(errRes.success, false);
  assert.deepEqual(events, [
    { flashing: true, runner: 'cmsis-dap' },
    { flashing: false, runner: 'cmsis-dap' },
  ]);
});

test('9. 下边栏 Hex Memory / RTOS Threads、侧边栏 Registers 单步高亮与格式切换、DAP 反汇编源码同步', async () => {
  const { readFileSync } = await import('node:fs');
  const { resolve } = await import('node:path');
  const pkgPath = resolve(import.meta.dirname, '..', 'package.json');
  const pkg = JSON.parse(readFileSync(pkgPath, 'utf8'));

  // 1) package.json 下边栏 panel 容器必须包含 Hex Memory 与 RTOS Threads 且仅在 Debug 显示
  const panelContainers = pkg.contributes.viewsContainers.panel as Array<{ id: string }>;
  assert.ok(panelContainers.some((c) => c.id === 'mambo-memory-panel'), '下边栏必须包含 Hex Memory 容器');
  assert.ok(panelContainers.some((c) => c.id === 'mambo-rtos-panel'), '下边栏必须包含 RTOS Threads 容器');
  assert.equal(pkg.contributes.views['mambo-memory-panel'][0].id, 'mambo.hexMemory');
  assert.equal(pkg.contributes.views['mambo-memory-panel'][0].when, "debugType == 'mambo-gdb'");
  assert.equal(pkg.contributes.views['mambo-rtos-panel'][0].id, 'mambo.rtosThreads');
  assert.equal(pkg.contributes.views['mambo-rtos-panel'][0].when, "debugType == 'mambo-gdb'");
  const regView = pkg.contributes.views.debug.find((v: { id: string }) => v.id === 'mambo.registers');
  assert.ok(regView && regView.when === "debugType == 'mambo-gdb'", 'Registers 视图必须归属 Debug 侧边栏');
  const toolBarEntries = pkg.contributes.menus['debug/toolBar'] as Array<{ command: string; group?: string }>;
  const toolBarCmds = toolBarEntries.map((m) => m.command);
  assert.ok(toolBarCmds.includes('mambo.openDisassemblyView'), 'Debug 工具栏必须提供一键同步反汇编入口');
  assert.ok(toolBarCmds.includes('mambo.openRtosThreads'), 'Debug 工具栏必须提供一键打开 RTOS 线程入口');
  for (const item of toolBarEntries) {
    const m = /^navigation@(\d+)$/.exec(item.group ?? '');
    assert.ok(m && Number(m[1]) >= 100, `debug/toolBar 自定义按钮 ${item.command} 必须排在原生 Stop(60) 之后 (>=100)，避免挤动 Continue/Pause`);
  }

  // 2) 下边栏 RTOS Threads 视图：CSP/布局安全、0xAA 峰值水位告警与点击栈地址跳 Hex Memory
  const inspected: Array<{ addr: string; len?: number }> = [];
  const rtosProvider = new rtosThreadsMod.MamboRtosThreadsViewProvider({
    isDebugSessionActive: () => true,
    fetchThreads: async () => [
      {
        tid: 1,
        addr: 0x20001000,
        name: 'imu_task',
        state: 'RUNNING',
        priority: 2,
        isCurrent: true,
        stackStart: 0x20002000,
        stackSize: 1024,
        stackUsed: 420,
        stackPeakUsed: 960,
        sp: 0x2000225c,
        pc: 0x08001234,
      },
      {
        tid: 2,
        addr: 0x20001100,
        name: 'idle',
        state: 'READY',
        priority: 15,
        isCurrent: false,
        stackStart: 0x20002800,
        stackSize: 512,
        stackUsed: 128,
      },
    ],
    inspectMemory: async (addr, len) => {
      inspected.push({ addr, len });
    },
  });
  const rtosView = createMockWebviewView();
  rtosProvider.resolveWebviewView(rtosView as never);
  assertStrictWebviewHtmlSecurity(rtosView.webview.html, 'rtos-threads-view');
  await rtosProvider.refresh(true);
  const rtosRows = rtosProvider.getThreads();
  assert.equal(rtosRows.length, 2);
  assert.equal(rtosRows[0].riskLevel, 'danger', '960/1024B (93.8%) 必须触发高危告警');
  assert.equal(rtosRows[0].freeBytes, 64);
  assert.equal(rtosRows[1].riskLevel, 'ok');
  await rtosProvider.handleWebviewMessage({ type: 'inspectMemory', address: '0x20002000', length: 512 });
  assert.deepEqual(inspected, [{ addr: '0x20002000', len: 512 }]);
  rtosProvider.dispose();

  // 3) 侧边栏 Registers 视图：单步变化高亮、HEX/DEC/UDEC/BIN 切换与 xPSR 标志位解码
  let step = 0;
  const regProvider = new registersMod.MamboRegistersViewProvider({
    isDebugSessionActive: () => true,
    readRegisters: async () => {
      step++;
      return [
        { name: 'r0', rawHex: step === 1 ? '0x00000001' : '0xFFFFFFFF', numericValue: step === 1 ? 1 : 0xffffffff, group: 'core' },
        { name: 'pc', rawHex: step === 1 ? '0x08001000' : '0x08001004', numericValue: step === 1 ? 0x08001000 : 0x08001004, group: 'core' },
        { name: 'xpsr', rawHex: '0x61000000', numericValue: 0x61000000, group: 'special' },
      ];
    },
  });
  const regWebview = createMockWebviewView();
  regProvider.resolveWebviewView(regWebview as never);
  assertStrictWebviewHtmlSecurity(regWebview.webview.html, 'registers-view');
  await regProvider.refresh();
  assert.equal(regProvider.getRows().some((r) => r.changed), false, '首次快照不应误标为变化');
  await regProvider.refresh();
  const rows2 = regProvider.getRows();
  assert.equal(rows2.find((r) => r.name === 'r0')?.changed, true, '单步后 r0 变化必须高亮');
  assert.equal(rows2.find((r) => r.name === 'xpsr')?.changed, false);
  assert.deepEqual(rows2.find((r) => r.name === 'xpsr')?.bitBadges, ['Z', 'C', 'T', 'Thread']);
  regProvider.setFormat('dec');
  assert.equal(regProvider.getRows().find((r) => r.name === 'r0')?.formatted, '-1');
  regProvider.setFormat('udec');
  assert.equal(regProvider.getRows().find((r) => r.name === 'r0')?.formatted, '4294967295');
  regProvider.setFormat('bin');
  assert.equal(regProvider.getRows().find((r) => r.name === 'r0')?.formatted, '11111111_11111111_11111111_11111111');
  regProvider.dispose();

  // 4) 下边栏 Hex Memory WebviewViewProvider 挂载与零自动抢占
  let memReads = 0;
  const bottomHex = new hexMemoryMod.MamboHexMemoryPanel({
    getBoard: () => 'robomaster_board_c',
    isDebugSessionActive: () => true,
    readMemory: async (address, length) => {
      memReads++;
      return { address, bytes: new Uint8Array(length) };
    },
  });
  const hexView = createMockWebviewView();
  bottomHex.resolveWebviewView(hexView as never);
  assertStrictWebviewHtmlSecurity(hexView.webview.html, 'hex-memory-bottom-view');
  assert.equal(memReads, 0, '挂载下边栏 Hex Memory 时不主动拉取硬件内存');
  bottomHex.dispose();

  // 5) DAP -data-disassemble -- 5 源码+机器码+汇编混合同步解析（同 C 行仅首条带 location/line）
  const miLine =
    '1^done,asm_insns=[src_and_asm_line={line="42",file="apps/template/src/main.c",fullname="/workspace/apps/template/src/main.c",line_asm_insn=[{address="0x08001000",func-name="main",offset="0",opcodes="00 b5",inst="push {lr}"},{address="0x08001002",func-name="main",offset="2",opcodes="4f f0 01 00",inst="mov.w r0, #1"}]},src_and_asm_line={line="43",file="apps/template/src/main.c",fullname="/workspace/apps/template/src/main.c",line_asm_insn=[{address="0x08001006",func-name="main",offset="6",opcodes="00 bd",inst="pop {pc}"}]}]';
  const parsedMi = gdbMiMod.parseMiLine(miLine);
  assert.ok(parsedMi && parsedMi.kind === 'result');
  const insns = gdbAdapterMod.parseMiDisassembleResult(
    parsedMi.results.asm_insns,
    (file) => (file ? { name: 'main.c', path: 'mambo-fs:/' + file } : undefined),
    64,
    true
  );
  assert.equal(insns.length, 3);
  assert.equal(insns[0].line, 42);
  assert.equal(insns[0].location?.path, 'mambo-fs:/apps/template/src/main.c');
  assert.equal(insns[0].instructionBytes, '00 b5');
  assert.equal(insns[0].symbol, 'main');
  assert.equal(insns[1].line, undefined, '同一 C 源码行的后续指令不得重复附带 line，避免 VS Code 重复插行');
  assert.equal(insns[1].instructionBytes, '4f f0 01 00');
  assert.equal(insns[1].symbol, 'main+2');
  assert.equal(insns[2].line, 43);
  assert.equal(insns[2].location?.path, 'mambo-fs:/apps/template/src/main.c');
});

test('10. Pinout BGA 回归护栏: 内联脚本绝不含被模板字符串吞掉的 (d+) 正则且 201 颗焊球全部真实渲染 + 画布拖拽/滚轮缩放接线', async () => {
  harness.reset();
  const { STM32_UFBGA176_PACKAGE } = await import('../../core/src/stm32-packages.ts');
  const panelCtrl = new pinoutMod.MamboPinoutInspectorPanel({
    getBoard: () => 'robomaster_board_c',
    analyze: async () => ({
      board: 'robomaster_board_c',
      mcu: 'STM32F407IGH6',
      packageType: 'UFBGA176+25',
      packageKind: 'BGA',
      packageSpec: STM32_UFBGA176_PACKAGE,
      pins: [
        { pin: 'PA9', port: 'A', pinNumber: 9, packagePosition: 'E15', peripheral: 'USART1', signal: 'TX', category: 'UART', status: 'okay' },
      ],
      peripherals: [],
      dmaAllocations: [],
    }),
  });
  await panelCtrl.openPanel({ autoParse: false });
  const html = harness.panels[0].webview.html;
  assertStrictWebviewHtmlSecurity(html, 'pinout-dts-bga-regression');
  assert.ok(!html.includes('(d+)'), '模板字符串不得吞掉 \\d 导致出现无效 (d+) 正则');
  assert.ok(html.includes('([0-9]+)'), 'BGA 球位解析应使用安全的 [0-9]+ 匹配列号');
  assert.match(html, /addEventListener\(\s*'mousedown'/, 'Pinout 画布应支持鼠标拖拽平移');
  assert.match(html, /addEventListener\(\s*'wheel'/, 'Pinout 画布应支持滚轮缩放');

  // 在轻量 DOM 沙盒中真实执行内联脚本并喂入 201 球 UFBGA176+25 数据，验证全部 201 颗球体真实挂载到 SVG
  const scriptMatch = /<script nonce="[A-Za-z0-9]+">([\s\S]*?)<\/script>/.exec(html);
  assert.ok(scriptMatch);

  type FakeNode = {
    tag: string;
    attrs: Record<string, string>;
    style: Record<string, string>;
    dataset: Record<string, string>;
    children: FakeNode[];
    className: string;
    classList: { add(c: string): void; remove(c: string): void; toggle(c: string, force?: boolean): void };
    textContent: string;
    value: string;
    disabled: boolean;
    scrollLeft: number;
    scrollTop: number;
    clientWidth: number;
    clientHeight: number;
    setAttribute(k: string, v: string): void;
    appendChild(child: FakeNode): FakeNode;
    addEventListener(evt: string, fn: (...a: unknown[]) => void): void;
    querySelector(sel: string): FakeNode | null;
    querySelectorAll(sel: string): FakeNode[];
  };
  const makeNode = (tag: string): FakeNode => {
    const classes = new Set<string>();
    const node: FakeNode = {
      tag,
      attrs: {},
      style: {},
      dataset: {},
      children: [],
      className: '',
      classList: {
        add: (c) => classes.add(c),
        remove: (c) => classes.delete(c),
        toggle: (c, f) => (f === undefined ? (classes.has(c) ? classes.delete(c) : classes.add(c)) : f ? classes.add(c) : classes.delete(c)),
      },
      textContent: '',
      value: '',
      disabled: false,
      scrollLeft: 0,
      scrollTop: 0,
      clientWidth: 800,
      clientHeight: 700,
      setAttribute(k, v) {
        this.attrs[k] = v;
        if (k === 'class') this.className = v;
      },
      appendChild(child) {
        this.children.push(child);
        return child;
      },
      addEventListener() {},
      querySelector(sel) {
        if (sel.includes('svg')) return this.children.find((c) => c.tag === 'svg') ?? null;
        return null;
      },
      querySelectorAll() {
        return [];
      },
    };
    return node;
  };

  const byId = new Map<string, FakeNode>();
  const getEl = (id: string) => {
    let el = byId.get(id);
    if (!el) {
      el = makeNode('div');
      byId.set(id, el);
    }
    return el;
  };
  const listeners = new Map<string, Array<(ev: unknown) => void>>();
  const sandbox = {
    acquireVsCodeApi: () => ({ postMessage() {} }),
    document: {
      getElementById: getEl,
      createElement: makeNode,
      createElementNS: (_ns: string, tag: string) => makeNode(tag),
      querySelectorAll: () => [],
    },
    window: {
      addEventListener: (evt: string, fn: (ev: unknown) => void) => {
        const list = listeners.get(evt) ?? [];
        list.push(fn);
        listeners.set(evt, list);
      },
    },
    Math,
    Map,
    Set,
    Array,
    Number,
    String,
    Boolean,
    Object,
  };
  vm.runInNewContext(scriptMatch[1], sandbox);
  const msgHandlers = listeners.get('message') ?? [];
  assert.ok(msgHandlers.length > 0);
  msgHandlers[0]({
    data: {
      type: 'state',
      state: {
        report: {
          board: 'robomaster_board_c',
          mcu: 'STM32F407IGH6',
          packageType: 'UFBGA176+25',
          packageKind: 'BGA',
          packageSpec: STM32_UFBGA176_PACKAGE,
          pins: [
            { pin: 'PA9', port: 'A', pinNumber: 9, packagePosition: 'E15', peripheral: 'USART1', signal: 'TX', category: 'UART', status: 'okay' },
          ],
          peripherals: [],
          dmaAllocations: [],
        },
        conflicts: [],
      },
    },
  });

  const stage = getEl('diagramStage');
  const svg = stage.children.find((c) => c.tag === 'svg');
  assert.ok(svg, '应成功渲染 BGA SVG');
  const pinGroups = svg.children.filter((c) => c.tag === 'g' && c.attrs.class === 'pin-node');
  assert.equal(pinGroups.length, 201, 'UFBGA176+25 必须精确渲染出全部 201 颗焊球！');
  panelCtrl.dispose();
});
