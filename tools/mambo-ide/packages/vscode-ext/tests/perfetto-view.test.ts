// SPDX-License-Identifier: Apache-2.0

import assert from 'node:assert/strict';
import { createRequire } from 'node:module';
import path from 'node:path';
import test from 'node:test';
import { fileURLToPath } from 'node:url';
import esbuild from 'esbuild';
import { encodePerfettoTrace } from '../../core/src/perfetto-encoder.ts';
import { MAMBO_TRACE_MAGIC, type SwdTraceTransport } from '../../core/src/swd-profiler.ts';
import { SYSVIEW_EVTID } from '../../core/src/sysview-decoder.ts';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const ideRoot = path.resolve(__dirname, '../../..');

// ==================== 轻量可控 vscode Mock ====================

interface MockUri {
  scheme: string;
  authority?: string;
  path: string;
  toString(): string;
}

interface MockWebviewPanel {
  viewType: string;
  title: string;
  viewColumn: number;
  revealed: number;
  disposed: boolean;
  webview: {
    cspSource: string;
    html: string;
    postedMessages: Array<Record<string, unknown>>;
    postMessage(msg: Record<string, unknown>): Promise<boolean>;
    onDidReceiveMessage(cb: (msg: Record<string, unknown>) => void): { dispose(): void };
    emitMessage(msg: Record<string, unknown>): void;
  };
  reveal(column?: number): void;
  onDidDispose(cb: () => void): { dispose(): void };
  dispose(): void;
}

function makeUri(raw: string): MockUri {
  try {
    const u = new URL(raw);
    return {
      scheme: u.protocol.replace(/:$/, ''),
      authority: u.host,
      path: u.pathname,
      toString: () => u.toString(),
    };
  } catch {
    const m = /^([^:]+):(.*)$/.exec(raw);
    const scheme = m ? m[1] : 'file';
    const p = m ? m[2] : raw;
    return {
      scheme,
      path: p,
      toString: () => `${scheme}:${p}`,
    };
  }
}

function joinUriPath(base: MockUri, ...segments: string[]): MockUri {
  const isHttp = base.scheme === 'http' || base.scheme === 'https';
  if (isHttp) {
    const baseUrl = new URL(base.toString().endsWith('/') ? base.toString() : `${base.toString()}/`);
    const rel = segments.join('/');
    const resolved = new URL(rel, baseUrl);
    return makeUri(resolved.toString());
  }
  const normalized = path.posix.normalize(path.posix.join(base.path || '/', ...segments));
  return {
    scheme: base.scheme,
    path: normalized,
    toString: () => `${base.scheme}://${normalized}`,
  };
}

interface MockVscodeHarness {
  panels: MockWebviewPanel[];
  quickPickCalls: Array<{ items: unknown[]; options: unknown }>;
  warningMessages: string[];
  errorMessages: string[];
  infoMessages: string[];
  savedFiles: Map<string, Uint8Array>;
  readableFiles: Map<string, Uint8Array>;
  nextQuickPickResult: unknown;
  nextOpenDialogResult: MockUri[] | undefined;
  nextSaveDialogResult: MockUri | undefined;
  plotterExtApi: Record<string, unknown> | undefined;
  reset(): void;
}

const harness: MockVscodeHarness = {
  panels: [],
  quickPickCalls: [],
  warningMessages: [],
  errorMessages: [],
  infoMessages: [],
  savedFiles: new Map(),
  readableFiles: new Map(),
  nextQuickPickResult: undefined,
  nextOpenDialogResult: undefined,
  nextSaveDialogResult: undefined,
  plotterExtApi: undefined,
  reset() {
    this.panels = [];
    this.quickPickCalls = [];
    this.warningMessages = [];
    this.errorMessages = [];
    this.infoMessages = [];
    this.savedFiles.clear();
    this.readableFiles.clear();
    this.nextQuickPickResult = undefined;
    this.nextOpenDialogResult = undefined;
    this.nextSaveDialogResult = undefined;
    this.plotterExtApi = undefined;
  },
};

const mockVscode = {
  ViewColumn: { Active: -1, Beside: -2, One: 1, Two: 2 },
  Uri: {
    parse: (raw: string) => makeUri(raw),
    file: (fsPath: string) => makeUri(`file://${fsPath.startsWith('/') ? '' : '/'}${fsPath}`),
    joinPath: (base: MockUri, ...parts: string[]) => joinUriPath(base, ...parts),
  },
  extensions: {
    getExtension(id: string) {
      if (id === 'captainkaz.serial-plotter-vscode' && harness.plotterExtApi) {
        return {
          id,
          isActive: true,
          exports: harness.plotterExtApi,
          activate: async () => harness.plotterExtApi,
        };
      }
      return undefined;
    },
  },
  workspace: {
    fs: {
      async readFile(uri: MockUri): Promise<Uint8Array> {
        const hit = harness.readableFiles.get(uri.toString()) ?? harness.readableFiles.get(uri.path);
        if (!hit) throw new Error(`FileNotFound: ${uri.toString()}`);
        return hit;
      },
      async writeFile(uri: MockUri, content: Uint8Array): Promise<void> {
        harness.savedFiles.set(uri.toString(), new Uint8Array(content));
      },
    },
  },
  window: {
    createWebviewPanel(viewType: string, title: string, viewColumn: number): MockWebviewPanel {
      const msgListeners: Array<(msg: Record<string, unknown>) => void> = [];
      const disposeListeners: Array<() => void> = [];
      const postedMessages: Array<Record<string, unknown>> = [];

      const panel: MockWebviewPanel = {
        viewType,
        title,
        viewColumn,
        revealed: 0,
        disposed: false,
        webview: {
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
        },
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
    async showWarningMessage(msg: string) {
      harness.warningMessages.push(msg);
      return undefined;
    },
    async showErrorMessage(msg: string) {
      harness.errorMessages.push(msg);
      return undefined;
    },
    async showInformationMessage(msg: string) {
      harness.infoMessages.push(msg);
      return undefined;
    },
    async showOpenDialog() {
      return harness.nextOpenDialogResult;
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

const perfettoMod = loadBundledModule<typeof import('../src/perfetto-view.ts')>(
  'packages/vscode-ext/src/perfetto-view.ts'
);
const arbiterMod = loadBundledModule<typeof import('../src/hardware-arbiter.ts')>(
  'packages/vscode-ext/src/hardware-arbiter.ts'
);

const {
  PerfettoTraceViewProvider,
  resolvePerfettoUiUrls,
  extractSvdInterruptNames,
  resolveWatchSymbols,
  buildSummaryViewModel,
} = perfettoMod;
const { HardwareArbiter } = arbiterMod;

// ==================== 构造测试用真实硬件/协议样本 ====================

function createBaseBuildState() {
  return {
    app: 'samples/gimbal',
    board: 'robomaster_board_c' as const,
    runner: 'stlink' as const,
    swdSpeedKhz: 0,
    flashVerify: true,
    flashReset: true,
    optLevel: 'default' as const,
    optAll: false,
    pristine: false,
    debug: false,
    verbose: false,
    tracing: false,
    extraOverlay: '',
    extraConf: '',
    authMode: 'prompt' as const,
    apps: ['samples/gimbal', 'samples/chassis'],
    workspaceMode: 'memory' as const,
    dirtyCount: 0,
  };
}

function createMockExtensionContext(uriStr = 'https://ttwards.github.io/Mambo/extensions/mambo-vscode') {
  return {
    extensionUri: makeUri(uriStr),
    subscriptions: [],
  } as unknown as import('vscode').ExtensionContext;
}

/**
 * 构造符合 include/ares/trace/mambo_trace.h 字节级布局的 Mode B 内存镜像
 */
function buildMamboRingMemory(baseAddr: number, cpuHz = 168_000_000): Map<number, Uint8Array> {
  const capacity = 16;
  const maxStrings = 4;
  const strLen = 24;
  const headerSize = 0x28;
  const stringsSize = maxStrings * strLen;
  const eventsSize = capacity * 16;
  const totalSize = headerSize + stringsSize + eventsSize;
  const buf = new Uint8Array(totalSize);
  const dv = new DataView(buf.buffer);

  dv.setUint32(0x00, MAMBO_TRACE_MAGIC, true);
  dv.setUint32(0x04, 1, true); // version
  dv.setUint32(0x08, cpuHz, true);
  dv.setUint32(0x0c, capacity, true);
  dv.setUint32(0x10, maxStrings, true);
  dv.setUint32(0x14, strLen, true);
  dv.setUint32(0x18, 3, true); // write_idx = 3 events
  dv.setUint32(0x1c, 0, true); // read_idx
  dv.setUint32(0x20, 0, true); // dropped
  dv.setUint32(0x24, 2, true); // str_count = 2

  const writeStr = (slot: number, text: string) => {
    const off = headerSize + slot * strLen;
    for (let i = 0; i < text.length && i < strLen - 1; i++) {
      buf[off + i] = text.charCodeAt(i);
    }
  };
  writeStr(0, 'imu_update');
  writeStr(1, 'g_imu_hz');

  const eventsOff = headerSize + stringsSize;
  // Event 0: BEGIN imu_update @ 16800 cycles
  dv.setUint32(eventsOff + 0, 16_800, true);
  dv.setUint16(eventsOff + 4, 1, true);
  dv.setUint16(eventsOff + 6, 0, true);
  dv.setUint32(eventsOff + 8, 0, true);
  dv.setUint32(eventsOff + 12, 0, true);

  // Event 1: END imu_update @ 33600 cycles
  dv.setUint32(eventsOff + 16, 33_600, true);
  dv.setUint16(eventsOff + 20, 2, true);
  dv.setUint16(eventsOff + 22, 0, true);
  dv.setUint32(eventsOff + 24, 0, true);
  dv.setUint32(eventsOff + 28, 0, true);

  // Event 2: COUNTER_F32 g_imu_hz = 1000.0 @ 50400 cycles
  dv.setUint32(eventsOff + 32, 50_400, true);
  dv.setUint16(eventsOff + 36, 5, true);
  dv.setUint16(eventsOff + 38, 1, true);
  dv.setFloat32(eventsOff + 40, 1000.0, true);
  dv.setUint32(eventsOff + 44, 0, true);

  const mem = new Map<number, Uint8Array>();
  mem.set(baseAddr >>> 0, buf);
  return mem;
}

function createFakeSwdTransport(
  regions: Map<number, Uint8Array>,
  opts?: { failAfterReads?: number; errorMessage?: string }
): SwdTraceTransport & { closedCount: number; readCount: number } {
  const regionList = Array.from(regions.entries()).map(([start, data]) => ({
    start: start >>> 0,
    end: (start + data.byteLength) >>> 0,
    data,
  }));

  const transport = {
    probeName: 'Mock-STLink-V3',
    closedCount: 0,
    readCount: 0,
    async readMemory(addr: number, length: number): Promise<Uint8Array> {
      transport.readCount += 1;
      if (opts?.failAfterReads !== undefined && transport.readCount >= opts.failAfterReads) {
        throw new Error(opts.errorMessage ?? 'NetworkError: USB device disconnected');
      }
      const start = addr >>> 0;
      const out = new Uint8Array(length);
      for (const r of regionList) {
        if (start >= r.start && start < r.end) {
          const copyLen = Math.min(length, r.end - start);
          out.set(r.data.subarray(start - r.start, start - r.start + copyLen), 0);
          return out;
        }
      }
      return out;
    },
    async readMem32(addr: number): Promise<number> {
      const bytes = await transport.readMemory(addr, 4);
      return new DataView(bytes.buffer, bytes.byteOffset, 4).getUint32(0, true);
    },
    async writeMem32(): Promise<void> {
      // no-op
    },
    async close(): Promise<void> {
      transport.closedCount += 1;
    },
  };
  return transport;
}

function encodeLeb128(value: number): number[] {
  const out: number[] = [];
  let v = value >>> 0;
  do {
    let b = v & 0x7f;
    v >>>= 7;
    if (v !== 0) b |= 0x80;
    out.push(b);
  } while (v !== 0);
  return out;
}

/**
 * 构造真实可被 SystemViewStreamDecoder / decodeSvdatFile 完整解码的 .SVDat 文件
 */
function buildValidSvdatBytes(): Uint8Array {
  const headerText = [
    ';',
    '; File          : mambo_test.SVDat',
    '; Target        : STM32F407IG',
    '; OS            : Zephyr',
    '; CPUFreq       : 168000000',
    '; TimestampFreq : 168000000',
    ';',
  ].join('\n') + '\n';
  const headerBytes = new TextEncoder().encode(headerText);

  const taskName = 'imu_task';
  const taskNameBytes = Array.from(new TextEncoder().encode(taskName));
  const payload: number[] = [
    // 10-byte sync
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    // TASK_INFO: id=1, prio=5, name="imu_task", delta=100
    SYSVIEW_EVTID.TASK_INFO,
    ...encodeLeb128(1),
    ...encodeLeb128(5),
    taskNameBytes.length,
    ...taskNameBytes,
    ...encodeLeb128(100),
    // TASK_START_EXEC: id=1, delta=500
    SYSVIEW_EVTID.TASK_START_EXEC,
    ...encodeLeb128(1),
    ...encodeLeb128(500),
    // ISR_ENTER: irq=37 (USART1), delta=200
    SYSVIEW_EVTID.ISR_ENTER,
    ...encodeLeb128(37),
    ...encodeLeb128(200),
    // ISR_EXIT: delta=150
    SYSVIEW_EVTID.ISR_EXIT,
    ...encodeLeb128(150),
    // IDLE: delta=300
    SYSVIEW_EVTID.IDLE,
    ...encodeLeb128(300),
  ];

  const merged = new Uint8Array(headerBytes.length + payload.length);
  merged.set(headerBytes, 0);
  merged.set(payload, headerBytes.length);
  return merged;
}

// ==================== 单元测试套件 ====================

test('1. 面板创建、同源 Perfetto URL 解析与 HTML CSP/iframe/控件渲染验证', async () => {
  harness.reset();

  // 验证同源路径计算与桌面端平滑回退
  const webUrls = resolvePerfettoUiUrls(
    makeUri('https://ttwards.github.io/Mambo/extensions/mambo-vscode') as unknown as import('vscode').Uri
  );
  assert.equal(webUrls.localUrl, 'https://ttwards.github.io/Mambo/perfetto/index.html');
  assert.equal(webUrls.localOrigin, 'https://ttwards.github.io');
  assert.equal(webUrls.fallbackUrl, 'https://ui.perfetto.dev');

  const desktopUrls = resolvePerfettoUiUrls(
    makeUri('file:///opt/vscode/extensions/mambo-vscode') as unknown as import('vscode').Uri
  );
  assert.equal(desktopUrls.localUrl, '');
  assert.equal(desktopUrls.localOrigin, '');
  assert.equal(desktopUrls.fallbackUrl, 'https://ui.perfetto.dev');

  const arbiter = new HardwareArbiter(() => undefined);
  const provider = new PerfettoTraceViewProvider({
    context: createMockExtensionContext(),
    arbiter,
    getCoreAdapter: () => undefined,
    getBuildState: createBaseBuildState,
    getApps: () => ['samples/gimbal', 'samples/chassis'],
  });

  await provider.openPanel();
  assert.equal(harness.panels.length, 1);
  const panel = harness.panels[0];
  assert.equal(panel.title, 'Mambo: Perfetto Trace Viewer');

  const html = panel.webview.html;
  // 验证 CSP 同时放行同源站点、ui.perfetto.dev、blob:、data:
  assert.match(html, /frame-src 'self' https:\/\/ttwards\.github\.io https:\/\/ui\.perfetto\.dev blob: data:/);
  assert.match(html, /connect-src 'self' https:\/\/ttwards\.github\.io https:\/\/ui\.perfetto\.dev blob: data:/);
  // 验证关键 UI 控件、三模切换、显式 App 占位、PING/PONG 握手与栈水位标红样式
  assert.ok(html.includes('id="appSelect"'));
  assert.ok(html.includes('-- 请选择 App --'));
  assert.ok(html.includes('Mode A: 零改动 SWD 追踪'));
  assert.ok(html.includes('Mode B: 纳秒埋点 (mambo_trace.h)'));
  assert.ok(html.includes('Mode C: SystemView RTT'));
  assert.ok(html.includes('id="perfettoFrame"'));
  assert.ok(html.includes("postMessage('PING', '*')"));
  assert.ok(html.includes("event.data === 'PONG'"));
  assert.ok(html.includes('本地离线 Perfetto'));
  assert.ok(html.includes('在线 ui.perfetto.dev'));
  assert.ok(html.includes('stack-warn'));
  assert.ok(html.includes('重新加载到 Perfetto'));

  // 再次调用 openPanel 应复用已有面板而非重复新建
  await provider.openPanel({ mode: 'mambo-ring' });
  assert.equal(harness.panels.length, 1);
  assert.equal(panel.revealed, 1);

  provider.dispose();
});

test('2. 显式 App 检查（绝不静默猜测）与模式切换', async () => {
  harness.reset();

  let transportOpenCount = 0;
  const adapter = {
    async openSwdTraceTransport() {
      transportOpenCount += 1;
      throw new Error('should not open probe when app selection is cancelled');
    },
  };

  const arbiter = new HardwareArbiter(() => adapter);
  const provider = new PerfettoTraceViewProvider({
    context: createMockExtensionContext(),
    arbiter,
    getCoreAdapter: () => adapter,
    getBuildState: createBaseBuildState,
    getApps: () => ['samples/gimbal', 'samples/chassis'],
    getLastBuiltElf: () => ({
      elfBytes: new Uint8Array([0x7f, 0x45, 0x4c, 0x46]),
      app: 'samples/gimbal',
      board: 'robomaster_board_c',
    }),
  });

  // 未传 app 且面板未选中，QuickPick 返回 undefined（用户取消）
  harness.nextQuickPickResult = undefined;
  const resCancelled = await provider.startCapture();
  assert.equal(resCancelled, undefined);
  assert.equal(harness.quickPickCalls.length, 1);
  assert.equal(transportOpenCount, 0);

  // 通过 Webview 消息显式切换模式与目标 App
  const panel = harness.panels[0];
  panel.webview.emitMessage({
    type: 'updateControls',
    app: 'samples/chassis',
    mode: 'sysview-rtt',
    durationMs: 3000,
    watchSymbols: 'g_imu_hz, g_eskf_roll',
  });
  panel.webview.emitMessage({ type: 'ready' });
  const latestStateMsg = [...panel.webview.postedMessages]
    .reverse()
    .find((m) => m.type === 'state') as { state: Record<string, unknown> } | undefined;
  assert.ok(latestStateMsg);
  assert.equal(latestStateMsg.state.selectedApp, 'samples/chassis');
  assert.equal(latestStateMsg.state.mode, 'sysview-rtt');
  assert.equal(latestStateMsg.state.durationMs, 3000);

  provider.dispose();
});

test('3. Mode B 录制完整流程、Plotter 仲裁与异常时 transport.close() 必定释放', async () => {
  harness.reset();

  const events: string[] = [];
  harness.plotterExtApi = {
    async suspendHardwareProbe() {
      events.push('plotter:suspend');
    },
    async resumeHardwareProbe() {
      events.push('plotter:resume');
    },
    async loadElf() {},
    async getStatus() {
      return { connected: true, mode: 'rtt' };
    },
    async getChannelStats() {
      return { imu_roll: { rms: 0.42 } };
    },
  };

  const ringAddr = 0x20001000;
  const watchAddr = 0x20002000;
  const regions = buildMamboRingMemory(ringAddr);
  const watchBuf = new Uint8Array(4);
  new DataView(watchBuf.buffer).setFloat32(0, 998.5, true);
  regions.set(watchAddr, watchBuf);

  const okTransport = createFakeSwdTransport(regions);
  let activeTransport = okTransport;

  const adapter = {
    async openSwdTraceTransport() {
      events.push('transport:open');
      return activeTransport;
    },
    async getSdkTraceMetadata() {
      return { cpuFreqHz: 168_000_000 };
    },
    async loadSvdText() {
      return `<device><peripherals><peripheral><interrupt><name>USART1</name><value>37</value></interrupt></peripheral></peripherals></device>`;
    },
    async queryElfSymbols() {
      return [
        { name: '__mambo_trace_ring', address: ringAddr, addressHex: '0x20001000', size: 1024, section: '.bss', type: 'object' as const },
        { name: 'g_imu_hz', address: watchAddr, addressHex: '0x20002000', size: 4, section: '.bss', type: 'object' as const },
      ];
    },
  };

  const probeStates: Array<'idle' | 'tracing' | 'released'> = [];
  const arbiter = new HardwareArbiter(() => adapter);
  const provider = new PerfettoTraceViewProvider({
    context: createMockExtensionContext(),
    arbiter,
    getCoreAdapter: () => adapter,
    getBuildState: createBaseBuildState,
    getApps: () => ['samples/gimbal'],
    getLastBuiltElf: (app) => ({
      elfBytes: new Uint8Array([0x7f, 0x45, 0x4c, 0x46]),
      app: app ?? 'samples/gimbal',
      board: 'robomaster_board_c',
    }),
    onProbeStateChange: (state) => {
      probeStates.push(state);
      events.push(`probe:${state}`);
    },
  });

  // 3a. 正常录制
  const result = await provider.startCapture({
    mode: 'mambo-ring',
    app: 'samples/gimbal',
    durationMs: 40,
    watchSymbols: ['g_imu_hz', 'missing_sym'],
  });

  assert.ok(result, '应返回有效 TraceCaptureResult');
  assert.equal(result.mode, 'mambo-ring');
  assert.ok(result.pftrace instanceof Uint8Array && result.pftrace.byteLength > 0);
  assert.ok(result.eventCount >= 3);
  assert.ok(result.notes.some((n) => n.includes('missing_sym')));
  assert.equal(okTransport.closedCount, 1, '录制结束后 transport.close() 必须调用');
  assert.deepEqual(probeStates, ['tracing', 'released']);
  assert.equal(events[0], 'plotter:suspend');
  assert.equal(events[events.length - 1], 'plotter:resume');
  assert.equal(provider.getLatestCapture()?.pftrace.byteLength, result.pftrace.byteLength);

  const panel = harness.panels[0];
  const loadTraceMsg = panel.webview.postedMessages.find((m) => m.type === 'loadTrace');
  assert.ok(loadTraceMsg, '录制完成后应向 Webview 推送 loadTrace');

  // 3b. 模拟录制中途 SWD 断线抛出异常 -> transport.close() 与 Plotter resume 仍必须执行
  const failingTransport = createFakeSwdTransport(new Map(), {
    failAfterReads: 1,
    errorMessage: 'NetworkError: ST-Link disconnected mid-capture',
  });
  activeTransport = failingTransport;
  const failRes = await provider.startCapture({
    mode: 'mambo-ring',
    app: 'samples/gimbal',
    durationMs: 40,
  });

  assert.equal(failRes, undefined);
  assert.equal(failingTransport.closedCount, 1, '异常退出时 transport.close() 必定释放');
  assert.deepEqual(probeStates, ['tracing', 'released', 'tracing', 'released']);
  assert.equal(
    events.filter((e) => e === 'plotter:resume').length,
    2,
    '异常退出时也必须恢复 Plotter 探针'
  );
  assert.ok(harness.errorMessages.some((m) => m.includes('断开') || m.includes('探针')));

  provider.dispose();
});

test('4. .SVDat 离线导入自动转 .pftrace 与 .pftrace 直接导入', async () => {
  harness.reset();

  const adapter = {
    async loadSvdText() {
      return '<device><peripherals><peripheral><interrupt><name>USART1</name><value>37</value></interrupt></peripheral></peripherals></device>';
    },
  };
  const arbiter = new HardwareArbiter(() => adapter);
  const provider = new PerfettoTraceViewProvider({
    context: createMockExtensionContext(),
    arbiter,
    getCoreAdapter: () => adapter,
    getBuildState: createBaseBuildState,
    getApps: () => ['samples/gimbal'],
  });

  await provider.openPanel();
  const panel = harness.panels[0];
  panel.webview.emitMessage({ type: 'ready' });

  // 通过 showOpenDialog 导入真实 .SVDat 文件
  const svdatUri = makeUri('mambo-fs:/traces/capture.SVDat');
  harness.readableFiles.set(svdatUri.toString(), buildValidSvdatBytes());
  harness.nextOpenDialogResult = [svdatUri];

  await provider.importTraceFile();

  const capture = provider.getLatestCapture();
  assert.ok(capture);
  assert.equal(capture.mode, 'sysview-rtt');
  assert.ok(capture.pftrace.byteLength > 0);
  assert.ok(capture.eventCount >= 4);
  assert.ok(capture.threads.some((t) => t.name === 'imu_task'));

  const loadMsgs = panel.webview.postedMessages.filter((m) => m.type === 'loadTrace');
  assert.equal(loadMsgs.length, 1);
  assert.match(String(loadMsgs[0].title), /capture\.SVDat/);

  // 通过 Webview 消息直接导入原始 .pftrace 字节
  const rawPftrace = encodePerfettoTrace({
    title: 'offline-raw',
    processes: [{ pid: 1, name: 'mambo' }],
  });
  panel.webview.emitMessage({
    type: 'importTraceBytes',
    fileName: 'offline.pftrace',
    bytes: rawPftrace,
  });
  await new Promise((r) => setTimeout(r, 10));

  assert.equal(provider.getLatestCapture()?.pftrace.byteLength, rawPftrace.byteLength);
  provider.dispose();
});

test('5. Plotter CSV 叠加合并无损拼接并重新 postMessage 给 Webview', async () => {
  harness.reset();

  const arbiter = new HardwareArbiter(() => undefined);
  const provider = new PerfettoTraceViewProvider({
    context: createMockExtensionContext(),
    arbiter,
    getCoreAdapter: () => undefined,
    getBuildState: createBaseBuildState,
    getApps: () => ['samples/gimbal'],
  });

  const baseTrace = encodePerfettoTrace({
    title: 'base-capture',
    processes: [{ pid: 1, name: 'zephyr' }],
    tracks: [{ uuid: 10n, name: 'main' }],
    slices: [{ trackUuid: 10n, tsNs: 1_000_000, durNs: 500_000, name: 'loop', phase: 'complete' }],
  });

  await provider.loadTraceBuffer(baseTrace, 'gimbal-trace');
  const panel = harness.panels[0];
  panel.webview.emitMessage({ type: 'ready' });
  const beforeLoadCount = panel.webview.postedMessages.filter((m) => m.type === 'loadTrace').length;

  // 无参数调用应通知 Webview 打开原生 CSV 文件选择器
  await provider.overlayPlotterCsv();
  assert.ok(
    panel.webview.postedMessages.some((m) => m.type === 'triggerCsvPicker'),
    '无参 overlayPlotterCsv 应触发 Webview 原生 <input type="file">'
  );

  // 传入真实 Plotter CSV 文本执行无损叠加合并
  const csv = [
    'time_ms,imu_roll,imu_pitch',
    '0,1.25,-0.5',
    '10,1.50,-0.4',
    '20,1.75,-0.3',
  ].join('\n');
  await provider.overlayPlotterCsv(csv, 'imu_log.csv');

  const latest = provider.getLatestCapture();
  assert.ok(latest);
  assert.ok(
    latest.pftrace.byteLength > baseTrace.byteLength,
    '叠加 Plotter Counter 后 .pftrace 长度必须严格增大'
  );
  // 校验原 trace 前缀字节 100% 无损保留
  assert.deepEqual(latest.pftrace.subarray(0, baseTrace.byteLength), baseTrace);
  assert.ok(latest.notes.some((n) => n.includes('imu_log.csv') && n.includes('imu_roll')));

  const loadMsgs = panel.webview.postedMessages.filter((m) => m.type === 'loadTrace');
  assert.ok(loadMsgs.length > beforeLoadCount, '叠加后应重新向 Webview 发送 loadTrace');
  const latestLoad = loadMsgs[loadMsgs.length - 1];
  assert.match(String(latestLoad.title), /\+ Plotter \(2ch\)/);
  assert.equal((latestLoad.bytes as Uint8Array).byteLength, latest.pftrace.byteLength);

  provider.dispose();
});

test('6. 状态摘要统计（>80% 栈水位标红）、SVD 中断提取、监视符号解析与导出触发', async () => {
  harness.reset();

  // SVD 中断名提取
  const irqMap = extractSvdInterruptNames(`
    <device>
      <peripherals>
        <peripheral>
          <interrupt><name>TIM2</name><value>28</value></interrupt>
          <interrupt><name>CAN1_RX0</name><value>0x14</value></interrupt>
        </peripheral>
      </peripherals>
    </device>
  `);
  assert.equal(irqMap[28 + 16], 'TIM2');
  assert.equal(irqMap[20 + 16], 'CAN1_RX0');
  assert.equal(irqMap[15], undefined, 'SVD NVIC 外部中断号 +16 后绝不应覆盖 Cortex-M 异常 15 (SysTick)');

  // 监视变量解析
  const resolved = resolveWatchSymbols(
    ['g_imu_hz', 'g_err_cnt', 'g_angle:i16', 'not_found'],
    [
      { name: 'g_imu_hz', address: 0x20000100, addressHex: '0x20000100', size: 4, section: '.bss', type: 'object' },
      { name: 'g_err_cnt', address: 0x20000104, addressHex: '0x20000104', size: 4, section: '.bss', type: 'object' },
      { name: 'g_angle', address: 0x20000108, addressHex: '0x20000108', size: 2, section: '.bss', type: 'object' },
    ]
  );
  assert.equal(resolved.specs.length, 3);
  assert.equal(resolved.specs[0].type, 'f32');
  assert.equal(resolved.specs[1].type, 'i32');
  assert.equal(resolved.specs[2].type, 'i16');
  assert.deepEqual(resolved.unresolved, ['not_found']);

  // 栈水位超过 80% 警告判定
  const summary = buildSummaryViewModel(
    {
      mode: 'swd-kernel',
      durationMs: 5000,
      sampleCount: 1200,
      eventCount: 1500,
      droppedCount: 2,
      sampleRateHz: 240,
      threads: [
        {
          addressHex: '0x20000800',
          name: 'eskf_thread',
          priority: 2,
          state: 'RUNNING',
          cpuPercent: 45.2,
          stackSize: 2048,
          stackUsedBytes: 1740,
          stackPeakPercent: 85.0,
        },
        {
          addressHex: '0x20000900',
          name: 'idle',
          priority: 15,
          state: 'READY',
          cpuPercent: 54.8,
          stackSize: 512,
          stackUsedBytes: 128,
          stackPeakPercent: 25.0,
        },
      ],
      hotspots: [{ symbol: 'arm_mat_mult_f32', samples: 320, percent: 26.7 }],
      irqs: [{ irqNum: 28 + 16, name: '', samples: 500 }],
      notes: ['ok'],
    },
    'demo',
    'demo.pftrace',
    4096,
    irqMap
  );
  assert.equal(summary.highRiskStackCount, 1);
  assert.equal(summary.threads[0].name, 'eskf_thread');
  assert.equal(summary.threads[0].highRisk, true);
  assert.equal(summary.threads[1].highRisk, false);
  assert.equal(summary.irqs[0].name, 'TIM2');
  assert.equal(summary.hotspots[0].name, 'arm_mat_mult_f32');

  // 导出 .pftrace 到磁盘 & 读取 Plotter 实时通道统计
  harness.plotterExtApi = {
    async suspendHardwareProbe() {},
    async resumeHardwareProbe() {},
    async loadElf() {},
    async getStatus() {
      return { connected: true, mode: 'rtt' };
    },
    async getChannelStats() {
      return { yaw: { min: -1, max: 1 } };
    },
  };
  const arbiter = new HardwareArbiter(() => undefined);
  const provider = new PerfettoTraceViewProvider({
    context: createMockExtensionContext(),
    arbiter,
    getCoreAdapter: () => undefined,
    getBuildState: createBaseBuildState,
    getApps: () => ['samples/gimbal'],
  });

  const sampleBytes = new Uint8Array([0x0a, 0x02, 0x08, 0x01]);
  await provider.loadTraceBuffer(sampleBytes, 'export-test');
  const panel = harness.panels[0];

  const saveUri = makeUri('mambo-fs:/exports/export-test.pftrace');
  harness.nextSaveDialogResult = saveUri;
  panel.webview.emitMessage({ type: 'saveTraceToDisk' });
  panel.webview.emitMessage({ type: 'refreshPlotterStats' });
  await new Promise((r) => setTimeout(r, 20));

  assert.deepEqual(harness.savedFiles.get(saveUri.toString()), sampleBytes);
  const stateMsg = [...panel.webview.postedMessages]
    .reverse()
    .find((m) => m.type === 'state') as { state: { plotterOnline: boolean; plotterStats?: { available?: boolean } } } | undefined;
  assert.equal(stateMsg?.state.plotterOnline, true);
  assert.equal(stateMsg?.state.plotterStats?.available, true);

  provider.dispose();
});

test('7. stopCapture 提前中止录制并释放探针，以及 Webview ready 前缓存的轨迹补发', async () => {
  harness.reset();

  const ringAddr = 0x20001000;
  const regions = buildMamboRingMemory(ringAddr);
  const transport = createFakeSwdTransport(regions);
  const adapter = {
    async openSwdTraceTransport() {
      return transport;
    },
    async getSdkTraceMetadata() {
      return { cpuFreqHz: 168_000_000 };
    },
    async queryElfSymbols() {
      return [
        { name: '__mambo_trace_ring', address: ringAddr, addressHex: '0x20001000', size: 1024, section: '.bss', type: 'object' as const },
      ];
    },
  };

  const arbiter = new HardwareArbiter(() => adapter);
  const provider = new PerfettoTraceViewProvider({
    context: createMockExtensionContext(),
    arbiter,
    getCoreAdapter: () => adapter,
    getBuildState: createBaseBuildState,
    getApps: () => ['samples/gimbal'],
    getLastBuiltElf: (app) => ({
      elfBytes: new Uint8Array([0x7f, 0x45, 0x4c, 0x46]),
      app: app ?? 'samples/gimbal',
      board: 'robomaster_board_c',
    }),
  });

  // 7a. 在 Webview ready 之前调用 loadTraceBuffer -> ready 后应再次补发保证不丢失
  const earlyBytes = new Uint8Array([0x0a, 0x02, 0x08, 0x01]);
  await provider.loadTraceBuffer(earlyBytes, 'early-trace');
  const panel = harness.panels[0];
  const beforeReadyLoads = panel.webview.postedMessages.filter((m) => m.type === 'loadTrace').length;
  assert.equal(beforeReadyLoads, 1);

  panel.webview.emitMessage({ type: 'ready' });
  const afterReadyLoads = panel.webview.postedMessages.filter((m) => m.type === 'loadTrace').length;
  assert.equal(afterReadyLoads, 2, 'Webview ready 后应补发待投递轨迹，防止初始化竞态丢失');

  // 7b. 启动长时录制后调用 stopCapture() 立即提前结束并释放探针
  const t0 = Date.now();
  const capturePromise = provider.startCapture({
    mode: 'mambo-ring',
    app: 'samples/gimbal',
    durationMs: 5000,
  });
  setTimeout(() => provider.stopCapture(), 30);
  const res = await capturePromise;
  const elapsed = Date.now() - t0;

  assert.ok(res);
  assert.ok(elapsed < 1500, `stopCapture 应尽快中止长时录制，实际耗时 ${elapsed}ms`);
  assert.equal(transport.closedCount, 1);

  provider.dispose();
});

test('8. Perfetto 二次注入重载机制与 SWD 频率透传 openSwdTraceTransport', async () => {
  harness.reset();

  const ringAddr = 0x20001000;
  const regions = buildMamboRingMemory(ringAddr);
  const transport = createFakeSwdTransport(regions);
  const openCalls: Array<{ runner: string; board: string; swdSpeedKhz?: number }> = [];

  const adapter = {
    async openSwdTraceTransport(runner: string, board: string, swdSpeedKhz?: number) {
      openCalls.push({ runner, board, swdSpeedKhz });
      return transport;
    },
    async getSdkTraceMetadata() {
      return { cpuFreqHz: 168_000_000 };
    },
    async queryElfSymbols() {
      return [
        { name: '__mambo_trace_ring', address: ringAddr, addressHex: '0x20001000', size: 1024, section: '.bss', type: 'object' as const },
      ];
    },
  };

  const arbiter = new HardwareArbiter(() => adapter as never);
  const provider = new PerfettoTraceViewProvider({
    context: createMockExtensionContext(),
    arbiter,
    getCoreAdapter: () => adapter as never,
    getBuildState: () => ({ ...createBaseBuildState(), swdSpeedKhz: 950 }),
    getApps: () => ['samples/gimbal'],
    getLastBuiltElf: (app) => ({
      elfBytes: new Uint8Array([0x7f, 0x45, 0x4c, 0x46]),
      app: app ?? 'samples/gimbal',
      board: 'robomaster_board_c',
    }),
  });

  await provider.startCapture({
    mode: 'mambo-ring',
    app: 'samples/gimbal',
    durationMs: 30,
  });

  assert.equal(openCalls.length, 1);
  assert.deepEqual(openCalls[0], {
    runner: 'stlink',
    board: 'robomaster_board_c',
    swdSpeedKhz: 950,
  });

  const html = harness.panels[0].webview.html;
  assert.ok(html.includes('hasInjectedOnce'), 'Webview 脚本应跟踪首次注入状态以触发二次重载');
  assert.ok(html.includes('frameReloadSeq'), 'Webview 脚本应维护 iframe 重载序号');
  assert.ok(html.includes('&_r='), 'Webview 脚本应在重载 iframe 时附加 _r 查询参数');
  assert.ok(html.includes('reloadPerfettoFrameAndHandshake'), 'Webview 脚本应提供 iframe 重载握手逻辑');

  provider.dispose();
});

test('9. Perfetto 录制前固件/ELF 一致性检查：取消时阻断硬件打开，确认刷机后采用新 ELF 继续录制', async () => {
  harness.reset();

  const ringAddr = 0x20001000;
  const regions = buildMamboRingMemory(ringAddr);
  let openCount = 0;
  const seenElfLengths: number[] = [];

  const adapter = {
    async openSwdTraceTransport() {
      openCount++;
      return createFakeSwdTransport(regions);
    },
    async getSdkTraceMetadata() {
      return { cpuFreqHz: 168_000_000 };
    },
    async queryElfSymbols(elfBytes: Uint8Array) {
      seenElfLengths.push(elfBytes.byteLength);
      return [
        { name: '__mambo_trace_ring', address: ringAddr, addressHex: '0x20001000', size: 1024, section: '.bss', type: 'object' as const },
      ];
    },
  };

  let allowProceed = false;
  const syncedElf = new Uint8Array([0x7f, 0x45, 0x4c, 0x46, 1, 2, 3, 4]);
  const arbiter = new HardwareArbiter(() => adapter as never);
  const provider = new PerfettoTraceViewProvider({
    context: createMockExtensionContext(),
    arbiter,
    getCoreAdapter: () => adapter as never,
    getBuildState: createBaseBuildState,
    getApps: () => ['samples/gimbal'],
    ensureTargetFirmwareSynced: async () =>
      allowProceed ? { proceed: true, elfBytes: syncedElf } : { proceed: false },
  });

  // 1) 用户取消刷机确认时，绝不打开 SWD 硬件探针
  const cancelledRes = await provider.startCapture({
    mode: 'mambo-ring',
    app: 'samples/gimbal',
    durationMs: 30,
  });
  assert.equal(cancelledRes, undefined);
  assert.equal(openCount, 0, '取消固件一致性确认时绝不可触碰 SWD 硬件');

  // 2) 用户选择编译并烧录后，直接采用刷新返回的最新 ELF 继续录制
  allowProceed = true;
  const okRes = await provider.startCapture({
    mode: 'mambo-ring',
    app: 'samples/gimbal',
    durationMs: 30,
  });
  assert.ok(okRes);
  assert.equal(openCount, 1);
  assert.deepEqual(seenElfLengths, [syncedElf.byteLength]);

  provider.dispose();
});

test('10. 打开 Perfetto 时若 Plotter 未连接，绝不可调用 getChannelStats() 以防唤醒弹出 Plotter 页面', async () => {
  harness.reset();

  let statusCalls = 0;
  let channelStatsCalls = 0;
  let hwConnected = false;

  harness.plotterExtApi = {
    async getStatus() {
      statusCalls++;
      return { connected: hwConnected, hardwareConnected: hwConnected, openedProbeCount: hwConnected ? 1 : 0 };
    },
    async getChannelStats() {
      channelStatsCalls++;
      return { channels: ['ch0'] };
    },
  };

  const arbiter = new HardwareArbiter(() => undefined);
  const provider = new PerfettoTraceViewProvider({
    context: createMockExtensionContext(),
    arbiter,
    getCoreAdapter: () => undefined,
    getBuildState: createBaseBuildState,
    getApps: () => ['samples/gimbal'],
  });

  await provider.openPanel();
  const panel = harness.panels[0];
  panel.webview.emitMessage({ type: 'ready' });
  await new Promise((r) => setTimeout(r, 20));

  assert.equal(statusCalls, 1, 'ready 时只应静默查询 Plotter getStatus()');
  assert.equal(channelStatsCalls, 0, 'Plotter 未连接时绝不可调用 getChannelStats()');

  // 确认连接后再手动刷新 Plotter 状态，此时才允许读取通道统计
  hwConnected = true;
  panel.webview.emitMessage({ type: 'refreshPlotterStats' });
  await new Promise((r) => setTimeout(r, 20));
  assert.equal(statusCalls, 2);
  assert.equal(channelStatsCalls, 1, 'Plotter 已连接后应正常查询通道统计');

  provider.dispose();
});
