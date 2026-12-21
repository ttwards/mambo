// SPDX-License-Identifier: Apache-2.0

import * as vscode from 'vscode';
import { HardwareArbiter, classifyUsbError } from './hardware-arbiter';
import type {
  ElfSymbolEntry,
  FlashRunnerId,
  MamboCoreAdapter,
  SidebarBuildState,
  SupportedBoardId,
} from './types';
import {
  mergePlotterCountersIntoTrace,
  parsePlotterCsvToCounters,
  type PlotterCsvSeries,
} from '../../core/src/perfetto-encoder.ts';
import { decodeSvdatFile } from '../../core/src/sysview-decoder.ts';
import {
  runSwdTraceCapture,
  type SwdElfSymbol,
  type SwdTraceTransport,
  type SwdWatchSymbolSpec,
  type TraceCaptureMode,
  type TraceCaptureOptions,
  type TraceCaptureProgress,
  type TraceCaptureResult,
} from '../../core/src/swd-profiler.ts';
import { parseSvdNumber } from '../../core/src/svd-parser.ts';

export interface PerfettoViewDeps {
  context: vscode.ExtensionContext;
  arbiter: HardwareArbiter;
  getCoreAdapter: () => MamboCoreAdapter | undefined;
  getBuildState: () => SidebarBuildState;
  getApps: () => string[];
  getLastBuiltElf?: (app?: string) => { elfBytes: Uint8Array; app: string; board: SupportedBoardId } | undefined;
  buildAppIfNeeded?: (
    app: string,
    board: SupportedBoardId
  ) => Promise<{ elfBytes: Uint8Array; app: string; board: SupportedBoardId } | undefined>;
  /** 录制前确认板内固件与手头 ELF 一致（按需弹窗询问是否先编译并烧录，Mode C 自动启用 --tracing） */
  ensureTargetFirmwareSynced?: (opts: {
    app: string;
    board: SupportedBoardId;
    mode: TraceCaptureMode;
  }) => Promise<{ proceed: boolean; elfBytes?: Uint8Array }>;
  onProbeStateChange?: (state: 'idle' | 'tracing' | 'released', detail?: string) => void;
}

interface PerfettoCapableCoreAdapter extends MamboCoreAdapter {
  openSwdTraceTransport?(
    runner: FlashRunnerId,
    board: SupportedBoardId,
    swdSpeedKhz?: number
  ): Promise<SwdTraceTransport>;
  getSdkTraceMetadata?(
    board: SupportedBoardId,
    tracing?: boolean
  ): Promise<{ dotConfig?: string; offsetsH?: string; cpuFreqHz?: number }>;
  hasTracingSdk?(board: SupportedBoardId): Promise<boolean>;
}

export interface ThreadStackSummaryItem {
  name: string;
  cpuPercent?: number;
  stackSize?: number;
  stackUsed?: number;
  stackPercent?: number;
  highRisk: boolean;
}

export interface HotspotSummaryItem {
  name: string;
  samples: number;
  percent: number;
}

export interface IrqSummaryItem {
  irqNumber: number;
  name: string;
  count: number;
  percent?: number;
}

export interface TraceSummaryViewModel {
  title: string;
  fileName: string;
  mode?: string;
  byteLength: number;
  durationMs: number;
  sampleRateHz: number;
  eventCount: number;
  droppedCount: number;
  threadCount: number;
  threads: ThreadStackSummaryItem[];
  hotspots: HotspotSummaryItem[];
  irqs: IrqSummaryItem[];
  notes: string[];
  highRiskStackCount: number;
  plotterOverlay?: {
    fileName: string;
    channels: string[];
    sampleCount: number;
  };
}

interface PendingTracePayload {
  bytes: Uint8Array;
  title: string;
  fileName: string;
  summary: TraceSummaryViewModel;
}

const DEFAULT_FALLBACK_PERFETTO_URL = 'https://ui.perfetto.dev';
const STACK_WARN_THRESHOLD_PERCENT = 80;
const PROGRESS_THROTTLE_MS = 120;

const DEFAULT_BOARD_CPU_FREQ_HZ: Record<SupportedBoardId, number> = {
  robomaster_board_c: 168_000_000,
  robomaster_board_a: 180_000_000,
  dm_mc02: 480_000_000,
};

function makeNonce(): string {
  const chars = 'ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789';
  let out = '';
  for (let i = 0; i < 24; i++) {
    out += chars.charAt(Math.floor(Math.random() * chars.length));
  }
  return out;
}

function asRecord(value: unknown): Record<string, unknown> | undefined {
  return value && typeof value === 'object' && !Array.isArray(value)
    ? (value as Record<string, unknown>)
    : undefined;
}

function asNumber(value: unknown): number | undefined {
  return typeof value === 'number' && Number.isFinite(value) ? value : undefined;
}

/**
 * 与 extension.ts 中 `assetsBaseUri = Uri.joinPath(extensionUri, '..', '..', 'assets')` 保持 100% 一致：
 * 构造同源离线 Perfetto UI 地址 `<site-root>/perfetto/index.html`；
 * 非 http(s) 协议（如桌面端 file://）自动置空本地候选，平滑回退至 https://ui.perfetto.dev。
 */
export function resolvePerfettoUiUrls(extensionUri: vscode.Uri): {
  localUrl: string;
  localOrigin: string;
  fallbackUrl: string;
} {
  let localUrl = '';
  let localOrigin = '';
  try {
    const localUri = vscode.Uri.joinPath(extensionUri, '..', '..', 'perfetto', 'index.html');
    const raw = localUri.toString();
    if (raw.startsWith('http://') || raw.startsWith('https://')) {
      localUrl = raw;
      localOrigin = new URL(raw).origin;
    }
  } catch {
    localUrl = '';
    localOrigin = '';
  }
  return {
    localUrl,
    localOrigin,
    fallbackUrl: DEFAULT_FALLBACK_PERFETTO_URL,
  };
}

/**
 * 构建允许同源离线 Perfetto 与 https://ui.perfetto.dev 双源零拦截的 Webview CSP。
 */
export function buildPerfettoCsp(cspSource: string, nonce: string, localOrigin: string): string {
  const originList = Array.from(
    new Set(["'self'", localOrigin, DEFAULT_FALLBACK_PERFETTO_URL, 'blob:', 'data:'].filter(Boolean))
  ).join(' ');
  return [
    "default-src 'none'",
    `style-src ${cspSource} 'unsafe-inline'`,
    `script-src 'nonce-${nonce}'`,
    `connect-src ${originList}`,
    `frame-src ${originList}`,
    `img-src ${cspSource} data: blob:`,
  ].join('; ');
}

/**
 * 轻量扫描 CMSIS-SVD XML 提取外设 `<interrupt><name>...</name><value>...</value></interrupt>` 映射。
 * 现有 svd-parser.ts 出于性能考虑跳过 interrupt 节点，此处零依赖提取供 IRQ 名称标注使用。
 */
export function extractSvdInterruptNames(svdXml: string): Record<number, string> {
  const map: Record<number, string> = {};
  if (!svdXml) return map;
  const blockRe = /<interrupt\b[^>]*>([\s\S]*?)<\/interrupt>/gi;
  let match: RegExpExecArray | null;
  while ((match = blockRe.exec(svdXml)) !== null) {
    const body = match[1];
    const nameMatch = /<name>\s*([^<]+?)\s*<\/name>/i.exec(body);
    const valMatch = /<value>\s*([^<]+?)\s*<\/value>/i.exec(body);
    if (!nameMatch || !valMatch) continue;
    const irqNum = parseSvdNumber(valMatch[1]);
    const irqName = nameMatch[1].trim();
    if (Number.isFinite(irqNum) && irqNum >= 0 && irqName) {
      // CMSIS-SVD <interrupt><value> 为 NVIC 外部中断号 (0..239)，
      // 映射到 Cortex-M 异常向量号 (SCB->ICSR.VECTACTIVE / SystemView I#n) 须 +16，绝不覆盖 15=SysTick
      map[irqNum + 16] = irqName;
    }
  }
  return map;
}

export function splitWatchSymbolInput(raw: string): string[] {
  return raw
    .split(/[\s,;]+/)
    .map((s) => s.trim())
    .filter(Boolean);
}

/**
 * 将用户输入的监视变量（如 `g_imu_hz,g_eskf_roll:f32,g_loop_cnt:i32`）匹配 ELF 符号表生成 SwdWatchSymbolSpec。
 */
export function resolveWatchSymbols(
  rawList: readonly string[],
  elfSymbols: readonly ElfSymbolEntry[]
): { specs: SwdWatchSymbolSpec[]; unresolved: string[] } {
  const byName = new Map<string, ElfSymbolEntry>();
  for (const sym of elfSymbols) {
    if (!sym.name || !Number.isFinite(sym.address) || sym.address <= 0) continue;
    if (!byName.has(sym.name) || sym.type === 'object') {
      byName.set(sym.name, sym);
    }
  }

  const specs: SwdWatchSymbolSpec[] = [];
  const unresolved: string[] = [];
  const seen = new Set<string>();

  for (const item of rawList) {
    const trimmed = item.trim();
    if (!trimmed) continue;
    const colonIdx = trimmed.lastIndexOf(':');
    let symName = trimmed;
    let explicitType: string | undefined;
    if (colonIdx > 0) {
      const candidateType = trimmed.slice(colonIdx + 1).trim().toLowerCase();
      if (['f32', 'float', 'i32', 'int32', 'u32', 'uint32', 'i16', 'u16'].includes(candidateType)) {
        symName = trimmed.slice(0, colonIdx).trim();
        explicitType = candidateType;
      }
    }
    if (!symName || seen.has(symName)) continue;
    seen.add(symName);

    const entry = byName.get(symName);
    if (!entry) {
      unresolved.push(symName);
      continue;
    }

    const inferredType = normalizeWatchScalarType(explicitType, entry.size, symName);
    specs.push({
      name: entry.name,
      address: entry.address >>> 0,
      type: inferredType,
    });
  }

  return { specs, unresolved };
}

function normalizeWatchScalarType(
  explicit: string | undefined,
  size: number,
  name: string
): NonNullable<SwdWatchSymbolSpec['type']> {
  if (explicit === 'float' || explicit === 'f32') return 'f32';
  if (explicit === 'int32' || explicit === 'i32') return 'i32';
  if (explicit === 'uint32' || explicit === 'u32') return 'u32';
  if (explicit === 'i16' || explicit === 'u16') {
    return explicit;
  }
  if (size === 2) return 'i16';
  const lower = name.toLowerCase();
  if (/(cnt|count|idx|flag|state|err|mode|tick|seq|mask|status)$/.test(lower)) {
    return 'i32';
  }
  return 'f32';
}

export function isSvdatFile(fileName: string, bytes: Uint8Array): boolean {
  if (/\.svdat$/i.test(fileName.trim())) return true;
  if (bytes.byteLength >= 16) {
    const headLen = Math.min(bytes.byteLength, 256);
    let text = '';
    for (let i = 0; i < headLen; i++) {
      text += String.fromCharCode(bytes[i]);
    }
    if (text.includes('SEGGER SystemView') || text.includes('SystemView')) {
      return true;
    }
  }
  return false;
}

export function sanitizeTraceFileName(title: string, ext = '.pftrace'): string {
  const base = title
    .trim()
    .replace(/\.(pftrace|perfetto-trace|svdat)$/i, '')
    .replace(/[^a-zA-Z0-9._-]+/g, '-')
    .replace(/^-+|-+$/g, '')
    .slice(0, 80);
  return `${base || 'mambo-trace'}${ext}`;
}

function normalizeIncomingBytes(raw: unknown): Uint8Array | undefined {
  if (raw instanceof Uint8Array) return raw;
  if (raw instanceof ArrayBuffer) return new Uint8Array(raw);
  if (ArrayBuffer.isView(raw)) {
    return new Uint8Array(raw.buffer, raw.byteOffset, raw.byteLength);
  }
  if (Array.isArray(raw)) {
    return Uint8Array.from(raw as number[]);
  }
  if (typeof raw === 'string' && raw.length > 0) {
    // 兼容 base64 字符串传递
    if (typeof Buffer !== 'undefined') {
      return new Uint8Array(Buffer.from(raw, 'base64'));
    }
    const bin = atob(raw);
    const out = new Uint8Array(bin.length);
    for (let i = 0; i < bin.length; i++) out[i] = bin.charCodeAt(i);
    return out;
  }
  return undefined;
}

/**
 * 将 TraceCaptureResult（或部分摘要）归一化为 Webview 诊断抽屉与遥测芯片视图模型。
 */
export function buildSummaryViewModel(
  capture: Partial<TraceCaptureResult> | undefined,
  title: string,
  fileName: string,
  byteLength: number,
  irqNames: Record<number, string> = {},
  plotterOverlay?: TraceSummaryViewModel['plotterOverlay']
): TraceSummaryViewModel {
  const root = asRecord(capture);
  const stats = asRecord(root?.stats) ?? asRecord(root?.summary);
  const pick = (key: string): unknown => root?.[key] ?? stats?.[key];

  const durationMs = asNumber(pick('durationMs')) ?? 0;
  const eventCount =
    asNumber(pick('eventCount')) ??
    asNumber(pick('sampleCount')) ??
    asNumber(pick('events')) ??
    asNumber(pick('samples')) ??
    0;
  const droppedCount =
    asNumber(pick('droppedCount')) ??
    asNumber(pick('droppedEvents')) ??
    asNumber(pick('dropped')) ??
    0;
  const sampleRateHz =
    asNumber(pick('sampleRateHz')) ??
    asNumber(pick('effectiveRateHz')) ??
    asNumber(pick('rateHz')) ??
    (durationMs > 0 && eventCount > 0 ? Math.round((eventCount * 1000) / durationMs) : 0);

  const threads: ThreadStackSummaryItem[] = [];
  const rawThreads = pick('threads') ?? pick('threadStats') ?? pick('threadStacks');
  if (Array.isArray(rawThreads)) {
    for (const item of rawThreads) {
      const t = asRecord(item);
      if (!t) continue;
      const name = String(t.name ?? t.threadName ?? t.label ?? `tid-${t.tid ?? threads.length}`);
      const cpuPercent = asNumber(t.cpuPercent);
      const stackSize = asNumber(t.stackSize ?? t.stackSizeBytes ?? t.stackTotal);
      const stackUsed = asNumber(t.stackUsedBytes ?? t.stackUsed ?? t.stackHighWaterBytes ?? t.stackHighWater);
      let stackPercent = asNumber(t.stackPeakPercent ?? t.stackPercent ?? t.stackUsagePercent ?? t.usagePercent);
      if (stackPercent === undefined && stackSize && stackSize > 0 && stackUsed !== undefined) {
        stackPercent = Math.round((stackUsed / stackSize) * 1000) / 10;
      }
      const highRisk = stackPercent !== undefined && stackPercent >= STACK_WARN_THRESHOLD_PERCENT;
      threads.push({ name, cpuPercent, stackSize, stackUsed, stackPercent, highRisk });
    }
  }
  threads.sort((a, b) => (b.stackPercent ?? -1) - (a.stackPercent ?? -1));

  const threadCount = asNumber(pick('threadCount')) ?? threads.length;

  const hotspots: HotspotSummaryItem[] = [];
  const rawHotspots =
    pick('hotspots') ?? pick('topFunctions') ?? pick('topHotspots') ?? pick('hotFunctions');
  if (Array.isArray(rawHotspots)) {
    for (const item of rawHotspots) {
      const h = asRecord(item);
      if (!h) continue;
      const name = String(h.symbol ?? h.name ?? h.fn ?? h.functionName ?? '<unknown>');
      const samples = asNumber(h.samples ?? h.count ?? h.hits) ?? 0;
      const pct =
        asNumber(h.percent ?? h.pct) ??
        (asNumber(h.ratio) !== undefined ? Math.round(asNumber(h.ratio)! * 1000) / 10 : 0);
      hotspots.push({ name, samples, percent: pct });
    }
  }

  const irqs: IrqSummaryItem[] = [];
  const rawIrqs = pick('irqs') ?? pick('irqStats') ?? pick('interrupts');
  if (Array.isArray(rawIrqs)) {
    for (const item of rawIrqs) {
      const q = asRecord(item);
      if (!q) continue;
      const irqNumber = asNumber(q.irqNum ?? q.irqNumber ?? q.irq ?? q.number ?? q.id) ?? 0;
      const rawName = typeof q.name === 'string' && q.name.trim() ? q.name.trim() : undefined;
      const name = rawName ?? irqNames[irqNumber] ?? `IRQ #${irqNumber}`;
      const count = asNumber(q.samples ?? q.count ?? q.hits) ?? 0;
      const percent = asNumber(q.percent ?? q.pct);
      irqs.push({ irqNumber, name, count, percent });
    }
  } else if (rawIrqs && typeof rawIrqs === 'object') {
    for (const [k, v] of Object.entries(rawIrqs as Record<string, unknown>)) {
      const irqNumber = Number(k);
      const count = asNumber(v);
      if (!Number.isFinite(irqNumber) || count === undefined) continue;
      irqs.push({
        irqNumber,
        name: irqNames[irqNumber] ?? `IRQ #${irqNumber}`,
        count,
      });
    }
  }
  irqs.sort((a, b) => b.count - a.count);

  const notes: string[] = [];
  const rawNotes = pick('notes') ?? pick('warnings');
  if (Array.isArray(rawNotes)) {
    for (const n of rawNotes) {
      if (typeof n === 'string' && n.trim()) notes.push(n.trim());
    }
  }

  const highRiskStackCount = threads.filter((t) => t.highRisk).length;

  return {
    title,
    fileName,
    mode: typeof root?.mode === 'string' ? root.mode : undefined,
    byteLength,
    durationMs,
    sampleRateHz,
    eventCount,
    droppedCount,
    threadCount,
    threads,
    hotspots,
    irqs,
    notes,
    highRiskStackCount,
    plotterOverlay,
  };
}

/**
 * VS Code 原生 Editor Tab：`Mambo: Perfetto Trace Viewer`
 * - 自动探测同源离线 `perfetto/index.html`，不可用时无缝回退至 `https://ui.perfetto.dev`
 * - 完整实现 Perfetto 官方 `PING / PONG` 握手注入协议与缓存投递队列
 * - 支持 Mode A (零改动 SWD) / Mode B (mambo_trace.h 纳秒埋点) / Mode C (SystemView RTT)
 * - 严守硬件探针仲裁与异常必释放，支持离线 `.pftrace` / `.SVDat` 导入与 ARES Plotter CSV 叠加
 */
export class PerfettoTraceViewProvider implements vscode.Disposable {
  static readonly viewType = 'mambo.perfettoTrace';

  private panel: vscode.WebviewPanel | undefined;
  private webviewReady = false;
  private pendingTrace: PendingTracePayload | undefined;

  private selectedApp = '';
  private selectedMode: TraceCaptureMode = 'swd-kernel';
  private selectedDurationMs = 5000;
  private watchSymbolsText = '';

  private capturing = false;
  private activeAbortController: AbortController | undefined;
  private latestCapture: TraceCaptureResult | undefined;
  private latestTraceBytes: Uint8Array | undefined;
  private latestTraceTitle = '';
  private latestFileName = 'mambo-trace.pftrace';
  private latestSummary: TraceSummaryViewModel | undefined;
  private latestIrqNames: Record<number, string> = {};
  private latestPlotterStats: unknown;

  private readonly disposables: vscode.Disposable[] = [];

  constructor(private readonly deps: PerfettoViewDeps) {}

  async openPanel(initialOptions?: { mode?: TraceCaptureMode; app?: string }): Promise<void> {
    if (initialOptions?.mode) {
      this.selectedMode = initialOptions.mode;
    }
    // 严格遵守约定：仅在调用方显式传入非空 app 时预选，绝不私自推断或猜测目标 App
    if (typeof initialOptions?.app === 'string' && initialOptions.app.trim()) {
      this.selectedApp = initialOptions.app.trim();
    }

    if (this.panel) {
      this.panel.reveal(vscode.ViewColumn.One, false);
      this.pushUiState();
      this.flushPendingTrace();
      return;
    }

    this.webviewReady = false;
    const panel = vscode.window.createWebviewPanel(
      PerfettoTraceViewProvider.viewType,
      'Mambo: Perfetto Trace Viewer',
      vscode.ViewColumn.One,
      {
        enableScripts: true,
        retainContextWhenHidden: true,
      }
    );
    this.panel = panel;

    panel.webview.html = this.renderHtml(panel.webview);

    const msgDisp = panel.webview.onDidReceiveMessage((msg: Record<string, unknown>) => {
      void this.handleWebviewMessage(msg);
    });
    const disposeDisp = panel.onDidDispose(() => {
      if (this.capturing) {
        this.stopCapture();
      }
      this.panel = undefined;
      this.webviewReady = false;
      msgDisp.dispose();
      disposeDisp.dispose();
    });

    this.disposables.push(msgDisp, disposeDisp);
    this.pushUiState();
  }

  async startCapture(opts?: {
    mode?: TraceCaptureMode;
    app?: string;
    durationMs?: number;
    watchSymbols?: string[];
  }): Promise<TraceCaptureResult | undefined> {
    if (this.capturing) {
      void vscode.window.showWarningMessage('Mambo Perfetto: 正在录制中，请先停止当前采集任务。');
      return undefined;
    }

    await this.openPanel({ mode: opts?.mode, app: opts?.app });

    const mode: TraceCaptureMode = opts?.mode ?? this.selectedMode;
    this.selectedMode = mode;

    const durationMs =
      opts?.durationMs !== undefined ? Math.max(0, Math.floor(opts.durationMs)) : this.selectedDurationMs;
    this.selectedDurationMs = durationMs;

    const watchSymbolNames = opts?.watchSymbols
      ? opts.watchSymbols.map((s) => s.trim()).filter(Boolean)
      : splitWatchSymbolInput(this.watchSymbolsText);
    if (opts?.watchSymbols) {
      this.watchSymbolsText = watchSymbolNames.join(', ');
    }

    // 显式确定目标 App：未传入且面板未选时强制弹窗由用户明确选择，绝不静默推断
    let targetApp = (opts?.app ?? '').trim() || this.selectedApp.trim();
    if (!targetApp) {
      const picked = await this.promptExplicitAppSelection();
      if (!picked) {
        this.postNotice('warning', '已取消录制：请先显式选择目标 App。');
        return undefined;
      }
      targetApp = picked;
      this.selectedApp = targetApp;
      this.pushUiState();
    }

    const buildState = this.deps.getBuildState();
    const board = buildState.board;
    const runner = buildState.runner;

    // 录制前确认板内固件与当前手头 ELF 一致，避免拿着新 ELF 符号地址误读旧固件 SRAM
    let syncedElfBytes: Uint8Array | undefined;
    if (this.deps.ensureTargetFirmwareSynced) {
      this.postStatus('building', '正在核验板内固件与 ELF 一致性...');
      const syncRes = await this.deps.ensureTargetFirmwareSynced({
        app: targetApp,
        board,
        mode,
      });
      if (!syncRes.proceed) {
        this.postStatus('idle', '空闲');
        this.postNotice('warning', '已取消录制：未确认板内固件与当前 ELF 一致。');
        return undefined;
      }
      if (syncRes.elfBytes && syncRes.elfBytes.byteLength > 0) {
        syncedElfBytes = syncRes.elfBytes;
      }
    }

    // 获取与目标 App + Board 匹配的 ELF（缺失时尝试按需构建）
    let built = syncedElfBytes
      ? { elfBytes: syncedElfBytes, app: targetApp, board }
      : this.deps.getLastBuiltElf?.(targetApp);
    if (built && (built.app !== targetApp || built.board !== board)) {
      built = undefined;
    }
    if (!built?.elfBytes && this.deps.buildAppIfNeeded) {
      this.postStatus('building', `正在构建 ${targetApp} (${board}) 以获取符号表...`);
      try {
        built = await this.deps.buildAppIfNeeded(targetApp, board);
      } catch (err) {
        const msg = err instanceof Error ? err.message : String(err);
        this.postNotice('error', `前置构建失败：${msg}`);
        void vscode.window.showErrorMessage(`Mambo Perfetto: 构建 ${targetApp} 失败：${msg}`);
        return undefined;
      }
    }

    if (!built?.elfBytes || built.elfBytes.byteLength === 0) {
      const tip = `未找到 ${targetApp} (${board}) 的 zephyr.elf，请先执行 West Build 构建目标应用后再开始追踪。`;
      this.postNotice('warning', tip);
      void vscode.window.showWarningMessage(`Mambo Perfetto: ${tip}`);
      return undefined;
    }

    const adapter = this.deps.getCoreAdapter() as PerfettoCapableCoreAdapter | undefined;
    if (!adapter?.openSwdTraceTransport) {
      const tip = '当前运行时未启用 SWD 实时追踪适配器 (openSwdTraceTransport)，无法连接物理探针。';
      this.postNotice('error', tip);
      void vscode.window.showErrorMessage(`Mambo Perfetto: ${tip}`);
      return undefined;
    }

    const plotter = this.deps.arbiter.getPlotterApi();
    let probeSuspended = false;
    let transport: SwdTraceTransport | undefined;

    this.capturing = true;
    const abortController = new AbortController();
    this.activeAbortController = abortController;
    this.pushUiState();
    this.postStatus('connecting', `正在暂停示波器并连接 ${runner} (${board})...`);

    try {
      if (plotter?.suspendHardwareProbe) {
        await plotter.suspendHardwareProbe();
        probeSuspended = true;
      }

      const swdSpeedKhz =
        typeof buildState.swdSpeedKhz === 'number' && buildState.swdSpeedKhz > 0
          ? buildState.swdSpeedKhz
          : undefined;
      this.deps.onProbeStateChange?.('tracing', `Perfetto ${mode} (${board} / ${runner})`);
      transport = await adapter.openSwdTraceTransport(runner, board, swdSpeedKhz);

      const [traceMeta, svdXml, elfSymbols] = await Promise.all([
        adapter.getSdkTraceMetadata?.(board, mode === 'sysview-rtt').catch(() => undefined),
        adapter.loadSvdText?.(board).catch(() => null),
        adapter.queryElfSymbols
          ? adapter.queryElfSymbols(built.elfBytes).catch(() => [] as ElfSymbolEntry[])
          : Promise.resolve([] as ElfSymbolEntry[]),
      ]);

      const irqNames = svdXml ? extractSvdInterruptNames(svdXml) : {};
      this.latestIrqNames = irqNames;

      const swdSymbols: SwdElfSymbol[] = elfSymbols.map((s) => ({
        name: s.name,
        address: s.address >>> 0,
        size: s.size >>> 0,
        type: s.type,
      }));
      const resolvedWatch = resolveWatchSymbols(watchSymbolNames, elfSymbols);
      const cpuFreqHz = traceMeta?.cpuFreqHz ?? DEFAULT_BOARD_CPU_FREQ_HZ[board];

      let lastProgressAt = 0;
      const emitProgress = (progress: TraceCaptureProgress) => {
        const now = Date.now();
        if (now - lastProgressAt < PROGRESS_THROTTLE_MS) return;
        lastProgressAt = now;
        this.postToWebview({
          type: 'progress',
          progress,
        });
      };

      this.postStatus(
        'capturing',
        durationMs > 0
          ? `正在录制 ${mode} (${(durationMs / 1000).toFixed(1)}s)...`
          : `正在录制 ${mode}（手动停止模式）...`
      );

      const title = `${targetApp} [${mode}] (${board})`;
      const captureOptions: TraceCaptureOptions = {
        mode,
        transport,
        board,
        title,
        durationMs: durationMs > 0 ? durationMs : 300_000,
        cpuFreqHz,
        symbols: swdSymbols,
        dotConfig: traceMeta?.dotConfig,
        offsetsH: traceMeta?.offsetsH,
        isrNameMap: irqNames,
        watchSymbols: resolvedWatch.specs,
        signal: abortController.signal,
        onProgress: emitProgress,
      };

      const result = await runSwdTraceCapture(captureOptions);

      const traceBytes = result.pftrace;
      const extraNotes: string[] = [];
      if (resolvedWatch.unresolved.length > 0) {
        extraNotes.push(
          `未在 ELF 符号表中找到监视变量（已忽略）：${resolvedWatch.unresolved.join(', ')}`
        );
      }

      const mergedResult = this.attachNotesToCapture(result, extraNotes);
      this.latestCapture = mergedResult;

      await this.loadTraceBuffer(traceBytes, result.title || title, mergedResult);
      this.postStatus('ready', `录制完成：${(traceBytes.byteLength / 1024).toFixed(1)} KB`);
      return mergedResult;
    } catch (err) {
      const classified = classifyUsbError(err);
      const detail =
        classified.suggestions.length > 0
          ? `${classified.headline}；建议：${classified.suggestions[0]}`
          : classified.headline;
      this.postStatus('error', detail);
      this.postNotice('error', detail);
      void vscode.window.showErrorMessage(`Mambo Perfetto: ${detail}`);
      return undefined;
    } finally {
      this.capturing = false;
      this.activeAbortController = undefined;

      if (transport) {
        try {
          await transport.close();
        } catch {
          // 忽略关闭阶段二次异常，确保流程继续释放状态与探针
        }
      }

      this.deps.onProbeStateChange?.('released', 'Perfetto 追踪会话结束，SWD 探针已释放');

      if (probeSuspended && plotter?.resumeHardwareProbe) {
        try {
          await plotter.resumeHardwareProbe();
        } catch {
          // 恢复示波器失败不影响已采集轨迹
        }
      }

      this.pushUiState();
    }
  }

  stopCapture(): void {
    if (!this.activeAbortController) return;
    this.postStatus('stopping', '正在停止录制并生成 .pftrace...');
    this.activeAbortController.abort();
  }

  async loadTraceBuffer(
    bytes: Uint8Array,
    title: string,
    summary?: Partial<TraceCaptureResult>
  ): Promise<void> {
    if (!this.panel) {
      await this.openPanel();
    }

    const cleanBytes = new Uint8Array(bytes);
    const fileName = sanitizeTraceFileName(title, '.pftrace');
    this.latestTraceBytes = cleanBytes;
    this.latestTraceTitle = title;
    this.latestFileName = fileName;

    if (summary) {
      const prev = this.latestCapture;
      this.latestCapture = {
        mode: summary.mode ?? prev?.mode ?? this.selectedMode,
        title: summary.title ?? title,
        durationMs: summary.durationMs ?? prev?.durationMs ?? 0,
        sampleCount: summary.sampleCount ?? prev?.sampleCount ?? 0,
        eventCount: summary.eventCount ?? prev?.eventCount ?? 0,
        droppedCount: summary.droppedCount ?? prev?.droppedCount ?? 0,
        sampleRateHz: summary.sampleRateHz ?? prev?.sampleRateHz ?? 0,
        pftrace: cleanBytes,
        threads: summary.threads ?? prev?.threads ?? [],
        hotspots: summary.hotspots ?? prev?.hotspots ?? [],
        irqs: summary.irqs ?? prev?.irqs ?? [],
        notes: summary.notes ?? prev?.notes ?? [],
      };
    } else if (!this.latestCapture) {
      this.latestCapture = {
        mode: this.selectedMode,
        title,
        durationMs: 0,
        sampleCount: 0,
        eventCount: 0,
        droppedCount: 0,
        sampleRateHz: 0,
        pftrace: cleanBytes,
        threads: [],
        hotspots: [],
        irqs: [],
        notes: [],
      };
    } else {
      this.latestCapture = {
        ...this.latestCapture,
        title,
        pftrace: cleanBytes,
      };
    }

    const summaryVm = buildSummaryViewModel(
      summary ?? this.latestCapture,
      title,
      fileName,
      cleanBytes.byteLength,
      this.latestIrqNames,
      this.latestSummary?.plotterOverlay
    );
    this.latestSummary = summaryVm;

    this.pendingTrace = {
      bytes: cleanBytes,
      title,
      fileName,
      summary: summaryVm,
    };

    this.flushPendingTrace();
    this.pushUiState();
  }

  async importTraceFile(): Promise<void> {
    await this.openPanel();

    if (
      typeof vscode.window.showOpenDialog === 'function' &&
      typeof vscode.workspace?.fs?.readFile === 'function'
    ) {
      try {
        const picked = await vscode.window.showOpenDialog({
          canSelectMany: false,
          openLabel: '导入轨迹文件 (.pftrace / .SVDat)',
          filters: {
            'Trace Files': ['pftrace', 'perfetto-trace', 'SVDat', 'svdat', 'bin'],
          },
        });
        if (!picked || picked.length === 0) return;
        const uri = picked[0];
        const raw = await vscode.workspace.fs.readFile(uri);
        const bytes = new Uint8Array(raw);
        const fileName = (uri.path || uri.toString()).split('/').pop() || 'imported.pftrace';
        await this.handleImportedTraceBytes(bytes, fileName);
        return;
      } catch {
        // 浏览器受限场景下平滑回退至 Webview 原生 <input type="file">
      }
    }

    this.postToWebview({ type: 'triggerTracePicker' });
  }

  async overlayPlotterCsv(csvText?: string, fileName?: string): Promise<void> {
    await this.openPanel();

    if (typeof csvText !== 'string') {
      // 优先使用 Webview 原生 <input type="file" accept=".csv,.txt">，桌面与浏览器 100% 通用
      this.postToWebview({ type: 'triggerCsvPicker' });
      return;
    }

    const csvLabel = fileName?.trim() || 'plotter.csv';
    try {
      const parsedSeries: PlotterCsvSeries[] = parsePlotterCsvToCounters(csvText);
      const validSeries = parsedSeries.filter(
        (s) => s.timestampsNs.length > 0 && s.values.length > 0
      );
      const channelNames = validSeries.map((s) => s.name);
      const sampleCount = validSeries.reduce(
        (acc, s) => acc + Math.min(s.timestampsNs.length, s.values.length),
        0
      );

      if (channelNames.length === 0 || sampleCount === 0) {
        const tip = `未能从 ${csvLabel} 解析出有效数值通道，请确认 CSV 包含时间列与数值列。`;
        this.postNotice('warning', tip);
        void vscode.window.showWarningMessage(`Mambo Perfetto: ${tip}`);
        return;
      }

      const baseBytes = this.latestTraceBytes ?? new Uint8Array(0);
      const mergedBytes = mergePlotterCountersIntoTrace(baseBytes, validSeries, {
        groupName: 'ARES Plotter',
      });

      const baseTitle = this.latestTraceTitle || csvLabel.replace(/\.[^.]+$/, '');
      const nextTitle = baseTitle.includes('+ Plotter')
        ? baseTitle
        : `${baseTitle} + Plotter (${channelNames.length}ch)`;

      const overlayNote = `已叠加 ARES Plotter CSV (${csvLabel})：${channelNames.length} 个通道 [${channelNames.slice(0, 6).join(', ')}${channelNames.length > 6 ? '...' : ''}]，共 ${sampleCount} 采样点`;
      const updatedCapture = this.attachNotesToCapture(this.latestCapture, [overlayNote]);
      updatedCapture.pftrace = mergedBytes;
      this.latestCapture = updatedCapture;

      this.latestSummary = buildSummaryViewModel(
        updatedCapture,
        nextTitle,
        sanitizeTraceFileName(nextTitle, '.pftrace'),
        mergedBytes.byteLength,
        this.latestIrqNames,
        {
          fileName: csvLabel,
          channels: channelNames,
          sampleCount,
        }
      );

      await this.loadTraceBuffer(mergedBytes, nextTitle, updatedCapture);
      this.postStatus('ready', overlayNote);
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err);
      this.postNotice('error', `叠加 Plotter CSV 失败：${msg}`);
      void vscode.window.showErrorMessage(`Mambo Perfetto: 叠加 Plotter CSV 失败：${msg}`);
    }
  }

  getLatestCapture(): TraceCaptureResult | undefined {
    return this.latestCapture;
  }

  dispose(): void {
    if (this.capturing) {
      this.stopCapture();
    }
    this.panel?.dispose();
    this.panel = undefined;
    this.webviewReady = false;
    while (this.disposables.length > 0) {
      this.disposables.pop()?.dispose();
    }
  }

  // ==================== 内部逻辑 ====================

  private async promptExplicitAppSelection(): Promise<string | undefined> {
    const apps = this.deps.getApps().filter(Boolean);
    if (apps.length === 0) {
      void vscode.window.showWarningMessage(
        'Mambo Perfetto: 当前工作区未检测到可用 App（包含 CMakeLists.txt 的目录）。'
      );
      return undefined;
    }

    const currentBuildApp = this.deps.getBuildState().app;
    const picked = await vscode.window.showQuickPick(
      apps.map((appPath) => ({
        label: appPath,
        description: appPath === currentBuildApp ? '侧边栏当前配置（请显式确认）' : '工作区应用',
      })),
      {
        title: 'Mambo Perfetto: 请显式选择要录制的目标 App',
        placeHolder: '选择目标 App 后开始 SWD 性能追踪（按 Esc 取消）',
      }
    );

    return picked?.label;
  }

  private async handleImportedTraceBytes(bytes: Uint8Array, fileName: string): Promise<void> {
    if (bytes.byteLength === 0) {
      this.postNotice('warning', `导入文件 ${fileName} 为空。`);
      return;
    }

    if (isSvdatFile(fileName, bytes)) {
      this.postStatus('decoding', `正在解析 SEGGER SystemView 文件 ${fileName}...`);
      try {
        const board = this.deps.getBuildState().board;
        const adapter = this.deps.getCoreAdapter();
        const svdXml = await adapter?.loadSvdText?.(board).catch(() => null);
        const irqNames = svdXml ? extractSvdInterruptNames(svdXml) : this.latestIrqNames;
        this.latestIrqNames = irqNames;

        const title = `${fileName} (SystemView)`;
        const { decoded, pftrace: pftraceBytes } = decodeSvdatFile(bytes, {
          title,
          isrNameMap: irqNames,
        });
        if (!pftraceBytes || pftraceBytes.byteLength === 0) {
          throw new Error('decodeSvdatFile 未返回有效的 .pftrace 字节数据');
        }

        const durationMs = Math.round((decoded.durationNs / 1_000_000) * 100) / 100;
        const sampleRateHz =
          durationMs > 0 ? Math.round((decoded.eventCount * 1000) / durationMs) : 0;
        const note = `已由 SystemView (${fileName}) 离线转换为 Perfetto 轨迹（${decoded.eventCount} 事件，${(pftraceBytes.byteLength / 1024).toFixed(1)} KB）`;
        const summaryPartial = this.attachNotesToCapture(
          {
            mode: 'sysview-rtt',
            title,
            durationMs,
            sampleCount: decoded.eventCount,
            eventCount: decoded.eventCount,
            droppedCount: decoded.droppedEvents,
            sampleRateHz,
            pftrace: pftraceBytes,
            threads: decoded.tasks.map((t) => ({
              addressHex: `0x${(t.id >>> 0).toString(16).padStart(8, '0')}`,
              name: t.name,
              priority: t.priority,
              state: 'ACTIVE',
              cpuPercent: 0,
              stackSize: t.stackSize ?? 0,
              stackUsedBytes: 0,
              stackPeakPercent: 0,
            })),
            irqs: Object.entries(decoded.isrNames).map(([k, v]) => ({
              irqNum: Number.parseInt(k, 10),
              name: v,
              samples: 0,
            })),
          },
          [note]
        );
        await this.loadTraceBuffer(pftraceBytes, title, summaryPartial);
        this.postStatus('ready', note);
        return;
      } catch (err) {
        const msg = err instanceof Error ? err.message : String(err);
        this.postStatus('error', `解析 .SVDat 失败：${msg}`);
        this.postNotice('error', `解析 ${fileName} 失败：${msg}`);
        void vscode.window.showErrorMessage(`Mambo Perfetto: 解析 ${fileName} 失败：${msg}`);
        return;
      }
    }

    const note = `已导入离线 Perfetto 轨迹 ${fileName} (${(bytes.byteLength / 1024).toFixed(1)} KB)`;
    await this.loadTraceBuffer(bytes, fileName, {
      notes: [note],
    } as unknown as Partial<TraceCaptureResult>);
    this.postStatus('ready', note);
  }

  private async refreshPlotterStats(): Promise<void> {
    const plotter = this.deps.arbiter.getPlotterApi();
    if (!plotter) {
      this.latestPlotterStats = { available: false };
      this.pushUiState();
      return;
    }
    try {
      const status = (await plotter.getStatus?.().catch(() => undefined)) as
        | { connected?: boolean; hardwareConnected?: boolean; openedProbeCount?: number }
        | undefined;
      // 仅当 Plotter 已打开且确实存在活跃连接时才查询通道统计，
      // 防止未打开 Plotter 时调用 getChannelStats() 触发跨扩展 ensureLeaderReady() 自动弹出 3 个 Plotter 页面。
      const plotterActive = Boolean(
        status &&
          (status.hardwareConnected === true ||
            (typeof status.openedProbeCount === 'number' && status.openedProbeCount > 0) ||
            (status.hardwareConnected === undefined && status.connected === true))
      );
      const channelStats = plotterActive
        ? await plotter.getChannelStats?.().catch(() => undefined)
        : undefined;
      this.latestPlotterStats = {
        available: true,
        status,
        channelStats,
      };
    } catch {
      this.latestPlotterStats = { available: true, error: '读取 Plotter 实时通道统计失败' };
    }
    this.pushUiState();
  }

  private async handleWebviewMessage(msg: Record<string, unknown>): Promise<void> {
    const type = typeof msg.type === 'string' ? msg.type : '';
    switch (type) {
      case 'ready': {
        this.webviewReady = true;
        this.pushUiState();
        this.flushPendingTrace();
        void this.refreshPlotterStats();
        return;
      }
      case 'updateControls': {
        if (typeof msg.app === 'string') {
          this.selectedApp = msg.app.trim();
        }
        if (
          msg.mode === 'swd-kernel' ||
          msg.mode === 'mambo-ring' ||
          msg.mode === 'sysview-rtt'
        ) {
          this.selectedMode = msg.mode;
        }
        if (typeof msg.durationMs === 'number' && Number.isFinite(msg.durationMs) && msg.durationMs >= 0) {
          this.selectedDurationMs = Math.floor(msg.durationMs);
        }
        if (typeof msg.watchSymbols === 'string') {
          this.watchSymbolsText = msg.watchSymbols;
        }
        return;
      }
      case 'startCapture': {
        const mode =
          msg.mode === 'swd-kernel' || msg.mode === 'mambo-ring' || msg.mode === 'sysview-rtt'
            ? (msg.mode as TraceCaptureMode)
            : this.selectedMode;
        const app = typeof msg.app === 'string' ? msg.app.trim() : this.selectedApp;
        const durationMs =
          typeof msg.durationMs === 'number' && Number.isFinite(msg.durationMs)
            ? msg.durationMs
            : this.selectedDurationMs;
        const watchSymbols =
          typeof msg.watchSymbols === 'string'
            ? splitWatchSymbolInput(msg.watchSymbols)
            : splitWatchSymbolInput(this.watchSymbolsText);
        if (typeof msg.watchSymbols === 'string') {
          this.watchSymbolsText = msg.watchSymbols;
        }
        await this.startCapture({
          mode,
          app: app || undefined,
          durationMs,
          watchSymbols,
        });
        return;
      }
      case 'stopCapture': {
        this.stopCapture();
        return;
      }
      case 'importTraceBytes': {
        const fileName = typeof msg.fileName === 'string' ? msg.fileName : 'imported.pftrace';
        const bytes = normalizeIncomingBytes(msg.bytes);
        if (!bytes) {
          this.postNotice('error', `无法读取导入文件 ${fileName} 的二进制数据。`);
          return;
        }
        await this.handleImportedTraceBytes(bytes, fileName);
        return;
      }
      case 'overlayPlotterCsv': {
        const csvText = typeof msg.csvText === 'string' ? msg.csvText : undefined;
        const fileName = typeof msg.fileName === 'string' ? msg.fileName : undefined;
        await this.overlayPlotterCsv(csvText, fileName);
        return;
      }
      case 'saveTraceToDisk': {
        if (!this.latestTraceBytes || this.latestTraceBytes.byteLength === 0) return;
        if (
          typeof vscode.window.showSaveDialog === 'function' &&
          typeof vscode.workspace?.fs?.writeFile === 'function'
        ) {
          const uri = await vscode.window.showSaveDialog({
            defaultUri: vscode.Uri.parse(`mambo-fs:/${this.latestFileName}`),
            filters: { 'Perfetto Trace': ['pftrace'] },
          });
          if (uri) {
            await vscode.workspace.fs.writeFile(uri, this.latestTraceBytes);
            this.postStatus('ready', `已保存轨迹至 ${uri.path}`);
          }
        }
        return;
      }
      case 'refreshPlotterStats': {
        await this.refreshPlotterStats();
        return;
      }
      case 'reloadTrace': {
        if (this.latestTraceBytes && this.latestSummary) {
          this.pendingTrace = {
            bytes: this.latestTraceBytes,
            title: this.latestTraceTitle,
            fileName: this.latestFileName,
            summary: this.latestSummary,
          };
          this.flushPendingTrace();
        }
        return;
      }
      case 'traceInjected': {
        this.pendingTrace = undefined;
        return;
      }
      default:
        return;
    }
  }

  private attachNotesToCapture(
    capture: Partial<TraceCaptureResult> | undefined,
    extraNotes: string[]
  ): TraceCaptureResult {
    const existing = Array.isArray(capture?.notes)
      ? capture.notes.filter((x): x is string => typeof x === 'string')
      : [];
    const mergedNotes = Array.from(new Set([...existing, ...extraNotes.filter(Boolean)]));
    return {
      mode: capture?.mode ?? this.selectedMode,
      title: capture?.title ?? this.latestTraceTitle ?? 'Mambo Trace',
      durationMs: capture?.durationMs ?? 0,
      sampleCount: capture?.sampleCount ?? 0,
      eventCount: capture?.eventCount ?? 0,
      droppedCount: capture?.droppedCount ?? 0,
      sampleRateHz: capture?.sampleRateHz ?? 0,
      pftrace: capture?.pftrace ?? this.latestTraceBytes ?? new Uint8Array(0),
      threads: capture?.threads ?? [],
      hotspots: capture?.hotspots ?? [],
      irqs: capture?.irqs ?? [],
      notes: mergedNotes,
    };
  }

  private flushPendingTrace(): void {
    if (!this.panel || !this.pendingTrace) return;
    const payload = this.pendingTrace;
    this.postToWebview({
      type: 'loadTrace',
      title: payload.title,
      fileName: payload.fileName,
      bytes: payload.bytes,
      summary: payload.summary,
    });
    if (this.webviewReady) {
      this.pendingTrace = undefined;
    }
  }

  private pushUiState(): void {
    if (!this.panel) return;
    const buildState = this.deps.getBuildState();
    const apps = this.deps.getApps().filter(Boolean);
    const plotterOnline = Boolean(this.deps.arbiter.getPlotterApi());
    this.postToWebview({
      type: 'state',
      state: {
        apps,
        selectedApp: this.selectedApp,
        board: buildState.board,
        runner: buildState.runner,
        mode: this.selectedMode,
        durationMs: this.selectedDurationMs,
        watchSymbols: this.watchSymbolsText,
        capturing: this.capturing,
        hasTrace: Boolean(this.latestTraceBytes && this.latestTraceBytes.byteLength > 0),
        traceFileName: this.latestFileName,
        summary: this.latestSummary,
        plotterOnline,
        plotterStats: this.latestPlotterStats,
      },
    });
  }

  private postStatus(phase: string, message: string): void {
    this.postToWebview({ type: 'status', phase, message });
  }

  private postNotice(level: 'info' | 'warning' | 'error', message: string): void {
    this.postToWebview({ type: 'notice', level, message });
  }

  private postToWebview(payload: Record<string, unknown>): void {
    if (!this.panel) return;
    void this.panel.webview.postMessage(payload);
  }

  renderHtml(webview: vscode.Webview): string {
    const nonce = makeNonce();
    const urls = resolvePerfettoUiUrls(this.deps.context.extensionUri);
    const csp = buildPerfettoCsp(webview.cspSource, nonce, urls.localOrigin);
    const uiConfigJson = JSON.stringify({
      localPerfettoUrl: urls.localUrl,
      fallbackPerfettoUrl: urls.fallbackUrl,
      stackWarnThreshold: STACK_WARN_THRESHOLD_PERCENT,
    }).replace(/</g, '\\u003c');

    return `<!DOCTYPE html>
<html lang="zh-CN">
<head>
  <meta charset="UTF-8" />
  <meta http-equiv="Content-Security-Policy" content="${csp}" />
  <meta name="viewport" content="width=device-width, initial-scale=1.0" />
  <title>Mambo: Perfetto Trace Viewer</title>
  <style>
    * { box-sizing: border-box; }
    html, body {
      margin: 0;
      padding: 0;
      width: 100%;
      height: 100%;
      overflow: hidden;
      font-family: var(--vscode-font-family);
      font-size: var(--vscode-font-size, 12px);
      color: var(--vscode-foreground);
      background: var(--vscode-editor-background);
      display: flex;
      flex-direction: column;
    }
    .toolbar {
      display: flex;
      flex-direction: column;
      gap: 5px;
      padding: 6px 10px;
      background: var(--vscode-editorWidget-background, var(--vscode-sideBar-background));
      border-bottom: 1px solid var(--vscode-panel-border);
      flex-shrink: 0;
    }
    .bar-row {
      display: flex;
      flex-wrap: wrap;
      align-items: center;
      gap: 6px;
    }
    .field-group {
      display: inline-flex;
      align-items: center;
      gap: 4px;
    }
    .field-label {
      font-size: 11px;
      opacity: 0.8;
      white-space: nowrap;
    }
    select, input[type="text"] {
      height: 24px;
      padding: 2px 6px;
      font-size: 12px;
      background: var(--vscode-input-background);
      color: var(--vscode-input-foreground);
      border: 1px solid var(--vscode-input-border, var(--vscode-panel-border));
      border-radius: 3px;
    }
    select.needs-selection {
      border-color: var(--vscode-editorWarning-foreground, #cca700);
    }
    #appSelect { min-width: 150px; max-width: 220px; }
    #modeSelect { min-width: 195px; }
    #durationSelect { width: 88px; }
    #watchSymbolsInput { width: 190px; }
    button {
      height: 24px;
      padding: 0 9px;
      border: none;
      border-radius: 3px;
      cursor: pointer;
      font-size: 12px;
      font-weight: 500;
      white-space: nowrap;
      background: var(--vscode-button-secondaryBackground);
      color: var(--vscode-button-secondaryForeground);
    }
    button:hover:not(:disabled) {
      background: var(--vscode-button-secondaryHoverBackground);
    }
    button:disabled {
      opacity: 0.45;
      cursor: not-allowed;
    }
    button.primary {
      background: var(--vscode-button-background);
      color: var(--vscode-button-foreground);
    }
    button.primary:hover:not(:disabled) {
      background: var(--vscode-button-hoverBackground);
    }
    button.danger {
      background: var(--vscode-errorForeground, #f14c4c);
      color: #ffffff;
    }
    .telemetry-row {
      justify-content: space-between;
      font-size: 11px;
    }
    .chips {
      display: flex;
      flex-wrap: wrap;
      align-items: center;
      gap: 6px;
    }
    .chip {
      display: inline-flex;
      align-items: center;
      gap: 4px;
      padding: 1px 7px;
      border-radius: 10px;
      background: var(--vscode-badge-background, rgba(128, 128, 128, 0.2));
      color: var(--vscode-badge-foreground, var(--vscode-foreground));
      font-variant-numeric: tabular-nums;
      white-space: nowrap;
    }
    .chip.subtle {
      background: transparent;
      border: 1px solid var(--vscode-panel-border);
      color: var(--vscode-foreground);
      opacity: 0.9;
    }
    .chip.warn {
      background: rgba(241, 76, 76, 0.18);
      border: 1px solid var(--vscode-errorForeground, #f14c4c);
      color: var(--vscode-errorForeground, #f14c4c);
      font-weight: 600;
    }
    .chip.ok {
      background: rgba(56, 161, 105, 0.16);
      border: 1px solid rgba(56, 161, 105, 0.55);
    }
    .notice-bar {
      display: none;
      padding: 4px 10px;
      font-size: 11.5px;
      border-bottom: 1px solid var(--vscode-panel-border);
      background: var(--vscode-editorWidget-background);
      flex-shrink: 0;
    }
    .notice-bar.visible { display: flex; align-items: center; justify-content: space-between; gap: 8px; }
    .notice-bar.warning { color: var(--vscode-editorWarning-foreground, #cca700); }
    .notice-bar.error { color: var(--vscode-errorForeground, #f14c4c); }
    .summary-drawer {
      display: none;
      max-height: 240px;
      overflow-y: auto;
      padding: 8px 10px;
      background: var(--vscode-sideBar-background, var(--vscode-editor-background));
      border-bottom: 1px solid var(--vscode-panel-border);
      flex-shrink: 0;
    }
    .summary-drawer.open { display: block; }
    .summary-grid {
      display: grid;
      grid-template-columns: repeat(auto-fit, minmax(250px, 1fr));
      gap: 10px;
    }
    .card {
      border: 1px solid var(--vscode-panel-border);
      border-radius: 4px;
      padding: 6px 8px;
      background: var(--vscode-editor-background);
    }
    .card h4 {
      margin: 0 0 6px 0;
      font-size: 11.5px;
      font-weight: 600;
      opacity: 0.9;
    }
    table {
      width: 100%;
      border-collapse: collapse;
      font-size: 11px;
      font-variant-numeric: tabular-nums;
    }
    th, td {
      text-align: left;
      padding: 2px 4px;
      border-bottom: 1px solid var(--vscode-panel-border);
    }
    tr.stack-warn {
      background: rgba(241, 76, 76, 0.16);
      color: var(--vscode-errorForeground, #f14c4c);
      font-weight: 600;
    }
    .notes-list {
      margin: 6px 0 0 0;
      padding-left: 16px;
      font-size: 11px;
      opacity: 0.9;
    }
    .viewer-wrap {
      position: relative;
      flex: 1;
      min-height: 0;
      width: 100%;
    }
    #perfettoFrame {
      width: 100%;
      height: 100%;
      border: none;
      display: block;
      background: var(--vscode-editor-background);
    }
    .drop-overlay {
      position: absolute;
      inset: 0;
      display: none;
      align-items: center;
      justify-content: center;
      background: rgba(14, 99, 156, 0.28);
      border: 2px dashed var(--vscode-focusBorder, #007acc);
      color: var(--vscode-foreground);
      font-size: 15px;
      font-weight: 600;
      pointer-events: none;
      z-index: 20;
    }
    .drop-overlay.active { display: flex; }
    .hidden-input { display: none; }
  </style>
</head>
<body>
  <div class="toolbar">
    <div class="bar-row">
      <label class="field-group">
        <span class="field-label">App</span>
        <select id="appSelect" title="请显式选择目标 App（绝不自动猜测）">
          <option value="">-- 请选择 App --</option>
        </select>
      </label>
      <label class="field-group">
        <span class="field-label">模式</span>
        <select id="modeSelect">
          <option value="swd-kernel">Mode A: 零改动 SWD 追踪</option>
          <option value="mambo-ring">Mode B: 纳秒埋点 (mambo_trace.h)</option>
          <option value="sysview-rtt">Mode C: SystemView RTT</option>
        </select>
      </label>
      <label class="field-group">
        <span class="field-label">时长</span>
        <select id="durationSelect">
          <option value="3000">3s</option>
          <option value="5000" selected>5s</option>
          <option value="10000">10s</option>
          <option value="0">手动停止</option>
        </select>
      </label>
      <label class="field-group" title="可选：逗号分隔 ELF 全局符号名，支持 :f32 / :i32 / :u32 后缀">
        <span class="field-label">监视</span>
        <input id="watchSymbolsInput" type="text" placeholder="g_imu_hz,g_eskf_roll" />
      </label>
      <button id="captureBtn" class="primary">开始录制</button>
      <button id="exportBtn" disabled>导出 .pftrace</button>
      <button id="importBtn">导入 .pftrace / .SVDat</button>
      <button id="overlayCsvBtn">叠加 Plotter CSV</button>
      <button id="reloadBtn" disabled title="重新向 Perfetto iframe 握手注入当前轨迹">重新加载到 Perfetto</button>
    </div>

    <div class="bar-row telemetry-row">
      <div class="chips">
        <span class="chip subtle" id="perfettoSourceChip">Perfetto: 探测中...</span>
        <span class="chip subtle" id="statusChip">空闲</span>
        <span class="chip" id="rateChip">0 Hz</span>
        <span class="chip" id="eventsChip">0 事件</span>
        <span class="chip" id="droppedChip">0 丢包</span>
        <span class="chip" id="threadsChip">0 线程</span>
        <span class="chip" id="durationChip">0.00 s</span>
      </div>
      <div class="chips">
        <span class="chip subtle" id="plotterChip" title="点击刷新 ARES Plotter 实时通道统计" style="cursor:pointer;">Plotter: 未连接</span>
        <button id="toggleSummaryBtn">诊断摘要 ▾</button>
      </div>
    </div>
  </div>

  <div id="noticeBar" class="notice-bar">
    <span id="noticeText"></span>
    <button id="noticeCloseBtn" style="height:20px;padding:0 6px;">关闭</button>
  </div>

  <div id="summaryDrawer" class="summary-drawer">
    <div class="summary-grid">
      <div class="card">
        <h4>线程栈水位表（&ge; 80% 标红警告）</h4>
        <table>
          <thead><tr><th>线程</th><th>已用 / 总计</th><th>水位</th></tr></thead>
          <tbody id="stackTableBody"><tr><td colspan="3">暂无数据</td></tr></tbody>
        </table>
      </div>
      <div class="card">
        <h4>Top 热点函数</h4>
        <table>
          <thead><tr><th>函数</th><th>采样</th><th>占比</th></tr></thead>
          <tbody id="hotspotTableBody"><tr><td colspan="3">暂无数据</td></tr></tbody>
        </table>
      </div>
      <div class="card">
        <h4>IRQ 中断统计</h4>
        <table>
          <thead><tr><th>IRQ</th><th>名称</th><th>次数</th></tr></thead>
          <tbody id="irqTableBody"><tr><td colspan="3">暂无数据</td></tr></tbody>
        </table>
      </div>
    </div>
    <ul id="notesList" class="notes-list"></ul>
    <div id="plotterStatsBox" style="margin-top:6px;font-size:11px;opacity:0.85;"></div>
  </div>

  <div class="viewer-wrap" id="viewerWrap">
    <iframe
      id="perfettoFrame"
      title="Perfetto Trace Viewer"
      allow="clipboard-read; clipboard-write"
      sandbox="allow-scripts allow-same-origin allow-downloads allow-popups allow-forms"
    ></iframe>
    <div id="dropOverlay" class="drop-overlay">松开鼠标以导入 .pftrace / .SVDat 或叠加 Plotter .csv</div>
  </div>

  <input id="traceFileInput" class="hidden-input" type="file" accept=".pftrace,.perfetto-trace,.SVDat,.svdat,.bin" />
  <input id="csvFileInput" class="hidden-input" type="file" accept=".csv,.txt" />

  <script nonce="${nonce}">
    (function () {
      const vscode = acquireVsCodeApi();
      const CONFIG = ${uiConfigJson};
      const PING_INTERVAL_MS = 200;
      const PING_TIMEOUT_MS = 15000;

      const els = {
        appSelect: document.getElementById('appSelect'),
        modeSelect: document.getElementById('modeSelect'),
        durationSelect: document.getElementById('durationSelect'),
        watchSymbolsInput: document.getElementById('watchSymbolsInput'),
        captureBtn: document.getElementById('captureBtn'),
        exportBtn: document.getElementById('exportBtn'),
        importBtn: document.getElementById('importBtn'),
        overlayCsvBtn: document.getElementById('overlayCsvBtn'),
        reloadBtn: document.getElementById('reloadBtn'),
        perfettoSourceChip: document.getElementById('perfettoSourceChip'),
        statusChip: document.getElementById('statusChip'),
        rateChip: document.getElementById('rateChip'),
        eventsChip: document.getElementById('eventsChip'),
        droppedChip: document.getElementById('droppedChip'),
        threadsChip: document.getElementById('threadsChip'),
        durationChip: document.getElementById('durationChip'),
        plotterChip: document.getElementById('plotterChip'),
        toggleSummaryBtn: document.getElementById('toggleSummaryBtn'),
        noticeBar: document.getElementById('noticeBar'),
        noticeText: document.getElementById('noticeText'),
        noticeCloseBtn: document.getElementById('noticeCloseBtn'),
        summaryDrawer: document.getElementById('summaryDrawer'),
        stackTableBody: document.getElementById('stackTableBody'),
        hotspotTableBody: document.getElementById('hotspotTableBody'),
        irqTableBody: document.getElementById('irqTableBody'),
        notesList: document.getElementById('notesList'),
        plotterStatsBox: document.getElementById('plotterStatsBox'),
        perfettoFrame: document.getElementById('perfettoFrame'),
        viewerWrap: document.getElementById('viewerWrap'),
        dropOverlay: document.getElementById('dropOverlay'),
        traceFileInput: document.getElementById('traceFileInput'),
        csvFileInput: document.getElementById('csvFileInput'),
      };

      let isCapturing = false;
      let currentTrace = null;
      let pendingTrace = null;
      let frameInitialized = false;
      let hasInjectedOnce = false;
      let frameReloadSeq = 0;
      let pingTimer = null;
      let pingStartedAt = 0;

      function toUint8Array(raw) {
        if (!raw) return null;
        if (raw instanceof Uint8Array) return raw;
        if (raw instanceof ArrayBuffer) return new Uint8Array(raw);
        if (ArrayBuffer.isView(raw)) return new Uint8Array(raw.buffer, raw.byteOffset, raw.byteLength);
        if (Array.isArray(raw)) return Uint8Array.from(raw);
        if (raw && Array.isArray(raw.data)) return Uint8Array.from(raw.data);
        if (typeof raw === 'string') {
          const bin = atob(raw);
          const arr = new Uint8Array(bin.length);
          for (let i = 0; i < bin.length; i++) arr[i] = bin.charCodeAt(i);
          return arr;
        }
        return null;
      }

      function showNotice(level, text) {
        els.noticeBar.className = 'notice-bar visible ' + (level || 'info');
        els.noticeText.textContent = text;
      }

      function hideNotice() {
        els.noticeBar.className = 'notice-bar';
        els.noticeText.textContent = '';
      }

      function setStatus(text, styleClass) {
        els.statusChip.textContent = text;
        els.statusChip.className = 'chip ' + (styleClass || 'subtle');
      }

      function clearPingTimer() {
        if (pingTimer) {
          clearInterval(pingTimer);
          pingTimer = null;
        }
      }

      function injectTraceToIframe(traceObj) {
        if (!els.perfettoFrame || !els.perfettoFrame.contentWindow || !traceObj) return;
        // 复制干净 ArrayBuffer，确保不会被 transfer/detach 破坏导出或二次重载
        const cleanCopy = new Uint8Array(traceObj.bytes).slice().buffer;
        els.perfettoFrame.contentWindow.postMessage(
          {
            perfetto: {
              buffer: cleanCopy,
              title: traceObj.title,
              fileName: traceObj.fileName,
            },
          },
          '*'
        );
        hasInjectedOnce = true;
        setStatus('已注入 Perfetto: ' + traceObj.title, 'ok');
        vscode.postMessage({ type: 'traceInjected' });
      }

      function buildPerfettoFrameSrc(useLocal, theme, reloadSeq) {
        if (useLocal) {
          const localUrl = CONFIG.localPerfettoUrl;
          const sep = localUrl.includes('?') ? '&' : '?';
          const reloadParam = reloadSeq > 0 ? '&_r=' + reloadSeq : '';
          return localUrl + sep + 'mamboTheme=' + theme + reloadParam + '#!/?mode=embedded';
        }
        const reloadParam = reloadSeq > 0 ? '?_r=' + reloadSeq : '';
        return CONFIG.fallbackPerfettoUrl + '/' + reloadParam + '#!/?mode=embedded';
      }

      function reloadPerfettoFrameAndHandshake() {
        if (!pendingTrace || !frameInitialized) return;
        clearPingTimer();
        hasInjectedOnce = false;
        frameReloadSeq += 1;
        const theme = detectVsCodeTheme();
        lastAppliedTheme = theme;
        setStatus('正在重载 Perfetto UI 以注入新轨迹...', 'subtle');
        els.perfettoFrame.src = buildPerfettoFrameSrc(isLocalPerfetto, theme, frameReloadSeq);
        startPingHandshake();
      }

      function startPingHandshake() {
        if (!pendingTrace) return;
        if (!frameInitialized) return;
        clearPingTimer();
        pingStartedAt = Date.now();
        setStatus('正在与 Perfetto UI 握手 (PING)...', 'subtle');

        const sendPing = () => {
          if (!pendingTrace) {
            clearPingTimer();
            return;
          }
          if (Date.now() - pingStartedAt >= PING_TIMEOUT_MS) {
            clearPingTimer();
            showNotice(
              'warning',
              '等待 Perfetto UI 响应超时（15s），请点击「重新加载到 Perfetto」或检查网络/本地 Perfetto 静态资源。'
            );
            setStatus('Perfetto 握手超时', 'warn');
            return;
          }
          if (els.perfettoFrame && els.perfettoFrame.contentWindow) {
            els.perfettoFrame.contentWindow.postMessage('PING', '*');
          }
        };

        sendPing();
        pingTimer = setInterval(sendPing, PING_INTERVAL_MS);
      }

      let isLocalPerfetto = false;
      let lastAppliedTheme = '';

      function detectVsCodeTheme() {
        const cls = document.body.classList;
        if (cls.contains('vscode-light') || cls.contains('vscode-high-contrast-light')) {
          return 'light';
        }
        return 'dark';
      }

      function syncPerfettoTheme() {
        if (!frameInitialized || !isLocalPerfetto) return;
        const theme = detectVsCodeTheme();
        if (theme === lastAppliedTheme) return;
        lastAppliedTheme = theme;
        try {
          els.perfettoFrame.contentWindow.postMessage({ type: 'mambo:setTheme', theme }, '*');
        } catch (_err) {
          // ignore cross-origin or unloaded frame
        }
      }

      if (typeof MutationObserver === 'function') {
        const themeObserver = new MutationObserver(() => {
          syncPerfettoTheme();
        });
        themeObserver.observe(document.body, { attributes: true, attributeFilter: ['class'] });
      }

      async function probeAndMountPerfetto() {
        const localUrl = CONFIG.localPerfettoUrl;
        let useLocal = false;
        if (localUrl) {
          try {
            let resp = await fetch(localUrl, { method: 'HEAD', cache: 'no-store' });
            if (resp.status === 405) {
              resp = await fetch(localUrl, { method: 'GET', cache: 'no-store' });
            }
            if (resp.ok) {
              const ct = (resp.headers.get('content-type') || '').toLowerCase();
              if (!ct || ct.includes('text/html') || ct.includes('application/xhtml')) {
                useLocal = true;
              }
            }
          } catch (_err) {
            useLocal = false;
          }
        }

        isLocalPerfetto = useLocal;
        const theme = detectVsCodeTheme();
        lastAppliedTheme = theme;
        if (useLocal) {
          els.perfettoSourceChip.textContent = '本地离线 Perfetto';
          els.perfettoSourceChip.className = 'chip ok';
          els.perfettoFrame.src = buildPerfettoFrameSrc(true, theme, 0);
        } else {
          els.perfettoSourceChip.textContent = '在线 ui.perfetto.dev';
          els.perfettoSourceChip.className = 'chip subtle';
          els.perfettoFrame.src = buildPerfettoFrameSrc(false, theme, 0);
        }
        frameInitialized = true;
        if (pendingTrace) {
          startPingHandshake();
        }
      }

      function escapeHtml(text) {
        return String(text)
          .replace(/&/g, '&amp;')
          .replace(/</g, '&lt;')
          .replace(/>/g, '&gt;')
          .replace(/"/g, '&quot;');
      }

      function renderSummary(summary, plotterStats) {
        if (summary) {
          els.rateChip.textContent = (summary.sampleRateHz || 0) + ' Hz';
          els.eventsChip.textContent = (summary.eventCount || 0) + ' 事件';
          els.droppedChip.textContent = (summary.droppedCount || 0) + ' 丢包';
          els.droppedChip.className = summary.droppedCount > 0 ? 'chip warn' : 'chip';
          els.threadsChip.textContent = (summary.threadCount || 0) + ' 线程';
          els.durationChip.textContent = ((summary.durationMs || 0) / 1000).toFixed(2) + ' s';

          if (summary.highRiskStackCount > 0) {
            els.toggleSummaryBtn.textContent = '诊断摘要 (⚠ ' + summary.highRiskStackCount + ') ▾';
          } else {
            els.toggleSummaryBtn.textContent = '诊断摘要 ▾';
          }

          if (Array.isArray(summary.threads) && summary.threads.length > 0) {
            els.stackTableBody.innerHTML = summary.threads
              .map((t) => {
                const usedText =
                  t.stackUsed !== undefined && t.stackSize !== undefined
                    ? t.stackUsed + ' / ' + t.stackSize + ' B'
                    : '-';
                const pctText =
                  t.stackPercent !== undefined
                    ? t.stackPercent.toFixed(1) + '%' + (t.highRisk ? ' ⚠' : '')
                    : '-';
                return (
                  '<tr class="' +
                  (t.highRisk ? 'stack-warn' : '') +
                  '"><td>' +
                  escapeHtml(t.name) +
                  '</td><td>' +
                  escapeHtml(usedText) +
                  '</td><td>' +
                  escapeHtml(pctText) +
                  '</td></tr>'
                );
              })
              .join('');
          } else {
            els.stackTableBody.innerHTML = '<tr><td colspan="3">暂无线程栈水位数据</td></tr>';
          }

          if (Array.isArray(summary.hotspots) && summary.hotspots.length > 0) {
            els.hotspotTableBody.innerHTML = summary.hotspots
              .slice(0, 12)
              .map(
                (h) =>
                  '<tr><td>' +
                  escapeHtml(h.name) +
                  '</td><td>' +
                  escapeHtml(h.samples) +
                  '</td><td>' +
                  escapeHtml((h.percent || 0).toFixed(1) + '%') +
                  '</td></tr>'
              )
              .join('');
          } else {
            els.hotspotTableBody.innerHTML = '<tr><td colspan="3">暂无热点统计数据</td></tr>';
          }

          if (Array.isArray(summary.irqs) && summary.irqs.length > 0) {
            els.irqTableBody.innerHTML = summary.irqs
              .slice(0, 12)
              .map(
                (q) =>
                  '<tr><td>#' +
                  escapeHtml(q.irqNumber) +
                  '</td><td>' +
                  escapeHtml(q.name) +
                  '</td><td>' +
                  escapeHtml(q.count) +
                  '</td></tr>'
              )
              .join('');
          } else {
            els.irqTableBody.innerHTML = '<tr><td colspan="3">暂无 IRQ 统计数据</td></tr>';
          }

          if (Array.isArray(summary.notes) && summary.notes.length > 0) {
            els.notesList.innerHTML = summary.notes
              .map((n) => '<li>' + escapeHtml(n) + '</li>')
              .join('');
          } else {
            els.notesList.innerHTML = '';
          }
        }

        if (plotterStats !== undefined) {
          if (plotterStats && plotterStats.available) {
            const connected = plotterStats.status && plotterStats.status.connected;
            els.plotterChip.textContent = connected ? 'Plotter: 在线 (已连接)' : 'Plotter: 扩展在线';
            els.plotterChip.className = connected ? 'chip ok' : 'chip subtle';
            if (plotterStats.channelStats) {
              els.plotterStatsBox.textContent =
                'ARES Plotter 实时通道统计：' + JSON.stringify(plotterStats.channelStats).slice(0, 400);
            } else {
              els.plotterStatsBox.textContent = '';
            }
          } else {
            els.plotterChip.textContent = 'Plotter: 未连接';
            els.plotterChip.className = 'chip subtle';
            els.plotterStatsBox.textContent = '';
          }
        }
      }

      function syncControlsToExtension() {
        vscode.postMessage({
          type: 'updateControls',
          app: els.appSelect.value,
          mode: els.modeSelect.value,
          durationMs: Number(els.durationSelect.value),
          watchSymbols: els.watchSymbolsInput.value,
        });
        els.appSelect.classList.toggle('needs-selection', !els.appSelect.value);
      }

      els.appSelect.addEventListener('change', syncControlsToExtension);
      els.modeSelect.addEventListener('change', syncControlsToExtension);
      els.durationSelect.addEventListener('change', syncControlsToExtension);
      els.watchSymbolsInput.addEventListener('change', syncControlsToExtension);

      els.captureBtn.addEventListener('click', () => {
        if (isCapturing) {
          vscode.postMessage({ type: 'stopCapture' });
          return;
        }
        hideNotice();
        if (!els.appSelect.value) {
          els.appSelect.classList.add('needs-selection');
          showNotice('warning', '请先在 App 下拉框或弹窗中显式选择目标 App。');
        }
        vscode.postMessage({
          type: 'startCapture',
          app: els.appSelect.value,
          mode: els.modeSelect.value,
          durationMs: Number(els.durationSelect.value),
          watchSymbols: els.watchSymbolsInput.value,
        });
      });

      els.exportBtn.addEventListener('click', () => {
        if (!currentTrace || !currentTrace.bytes || currentTrace.bytes.byteLength === 0) return;
        const blob = new Blob([currentTrace.bytes], { type: 'application/octet-stream' });
        const url = URL.createObjectURL(blob);
        const a = document.createElement('a');
        a.href = url;
        a.download = currentTrace.fileName || 'mambo-trace.pftrace';
        document.body.appendChild(a);
        a.click();
        a.remove();
        setTimeout(() => URL.revokeObjectURL(url), 5000);
        setStatus('已导出 ' + a.download, 'ok');
      });

      els.importBtn.addEventListener('click', () => {
        els.traceFileInput.value = '';
        els.traceFileInput.click();
      });

      els.overlayCsvBtn.addEventListener('click', () => {
        els.csvFileInput.value = '';
        els.csvFileInput.click();
      });

      els.reloadBtn.addEventListener('click', () => {
        if (!currentTrace) return;
        hideNotice();
        pendingTrace = currentTrace;
        if (frameInitialized) {
          reloadPerfettoFrameAndHandshake();
        }
      });

      els.toggleSummaryBtn.addEventListener('click', () => {
        els.summaryDrawer.classList.toggle('open');
      });

      els.plotterChip.addEventListener('click', () => {
        vscode.postMessage({ type: 'refreshPlotterStats' });
      });

      els.noticeCloseBtn.addEventListener('click', hideNotice);

      async function handleFileSelection(file) {
        if (!file) return;
        const lower = file.name.toLowerCase();
        if (lower.endsWith('.csv') || lower.endsWith('.txt')) {
          const csvText = await file.text();
          vscode.postMessage({ type: 'overlayPlotterCsv', fileName: file.name, csvText });
          return;
        }
        const buf = await file.arrayBuffer();
        vscode.postMessage({
          type: 'importTraceBytes',
          fileName: file.name,
          bytes: new Uint8Array(buf),
        });
      }

      els.traceFileInput.addEventListener('change', (evt) => {
        const file = evt.target.files && evt.target.files[0];
        void handleFileSelection(file);
      });

      els.csvFileInput.addEventListener('change', (evt) => {
        const file = evt.target.files && evt.target.files[0];
        void handleFileSelection(file);
      });

      // 支持直接拖放 .pftrace / .SVDat / .csv 到整个视图
      let dragDepth = 0;
      window.addEventListener('dragenter', (e) => {
        e.preventDefault();
        dragDepth++;
        els.dropOverlay.classList.add('active');
      });
      window.addEventListener('dragover', (e) => {
        e.preventDefault();
      });
      window.addEventListener('dragleave', (e) => {
        e.preventDefault();
        dragDepth = Math.max(0, dragDepth - 1);
        if (dragDepth === 0) els.dropOverlay.classList.remove('active');
      });
      window.addEventListener('drop', (e) => {
        e.preventDefault();
        dragDepth = 0;
        els.dropOverlay.classList.remove('active');
        const file = e.dataTransfer && e.dataTransfer.files && e.dataTransfer.files[0];
        if (file) void handleFileSelection(file);
      });

      window.addEventListener('message', (event) => {
        // 1. Perfetto iframe 官方 PING/PONG 握手响应
        if (event.data === 'PONG' && els.perfettoFrame && event.source === els.perfettoFrame.contentWindow) {
          clearPingTimer();
          if (pendingTrace) {
            const toSend = pendingTrace;
            pendingTrace = null;
            injectTraceToIframe(toSend);
          }
          return;
        }

        const msg = event.data;
        if (!msg || typeof msg !== 'object') return;

        // 1b. 同源 Perfetto 跟随 VS Code 主题刷新时，自动重新注入当前轨迹不丢波形
        if (msg.type === 'mambo:themeReloading' && els.perfettoFrame && event.source === els.perfettoFrame.contentWindow) {
          hasInjectedOnce = false;
          if (currentTrace && !pendingTrace) {
            pendingTrace = currentTrace;
            setTimeout(() => {
              if (pendingTrace) startPingHandshake();
            }, 350);
          }
          return;
        }

        if (msg.type === 'state' && msg.state) {
          const st = msg.state;
          const apps = Array.isArray(st.apps) ? st.apps : [];
          const existing = Array.from(els.appSelect.options).map((o) => o.value);
          const expected = [''].concat(apps);
          if (existing.length !== expected.length || existing.some((v, i) => v !== expected[i])) {
            els.appSelect.innerHTML = '';
            const placeholder = document.createElement('option');
            placeholder.value = '';
            placeholder.textContent = '-- 请选择 App --';
            els.appSelect.appendChild(placeholder);
            apps.forEach((a) => {
              const opt = document.createElement('option');
              opt.value = a;
              opt.textContent = a;
              els.appSelect.appendChild(opt);
            });
          }
          els.appSelect.value = st.selectedApp || '';
          els.appSelect.classList.toggle('needs-selection', !els.appSelect.value);
          if (st.mode) els.modeSelect.value = st.mode;
          if (typeof st.durationMs === 'number') els.durationSelect.value = String(st.durationMs);
          if (document.activeElement !== els.watchSymbolsInput && typeof st.watchSymbols === 'string') {
            els.watchSymbolsInput.value = st.watchSymbols;
          }

          isCapturing = Boolean(st.capturing);
          els.captureBtn.textContent = isCapturing ? '停止录制' : '开始录制';
          els.captureBtn.className = isCapturing ? 'danger' : 'primary';
          els.exportBtn.disabled = !st.hasTrace || !currentTrace;
          els.reloadBtn.disabled = !st.hasTrace || !currentTrace;

          renderSummary(st.summary, st.plotterStats);
          return;
        }

        if (msg.type === 'loadTrace') {
          const bytes = toUint8Array(msg.bytes);
          if (!bytes) return;
          currentTrace = {
            bytes,
            title: msg.title || 'Mambo Trace',
            fileName: msg.fileName || 'mambo-trace.pftrace',
          };
          pendingTrace = currentTrace;
          els.exportBtn.disabled = false;
          els.reloadBtn.disabled = false;
          if (msg.summary) {
            renderSummary(msg.summary, undefined);
            if (msg.summary.highRiskStackCount > 0) {
              els.summaryDrawer.classList.add('open');
            }
          }
          if (frameInitialized && hasInjectedOnce) {
            reloadPerfettoFrameAndHandshake();
          } else {
            startPingHandshake();
          }
          return;
        }

        if (msg.type === 'progress' && msg.progress) {
          const p = msg.progress;
          if (typeof p.sampleRateHz === 'number') els.rateChip.textContent = Math.round(p.sampleRateHz) + ' Hz';
          if (typeof p.eventCount === 'number') els.eventsChip.textContent = p.eventCount + ' 事件';
          if (typeof p.sampleCount === 'number' && typeof p.eventCount !== 'number') {
            els.eventsChip.textContent = p.sampleCount + ' 事件';
          }
          if (typeof p.droppedCount === 'number') {
            els.droppedChip.textContent = p.droppedCount + ' 丢包';
            els.droppedChip.className = p.droppedCount > 0 ? 'chip warn' : 'chip';
          }
          if (typeof p.threadCount === 'number') els.threadsChip.textContent = p.threadCount + ' 线程';
          if (typeof p.elapsedMs === 'number') {
            els.durationChip.textContent = (p.elapsedMs / 1000).toFixed(2) + ' s';
          }
          return;
        }

        if (msg.type === 'status') {
          const cls = msg.phase === 'error' ? 'warn' : msg.phase === 'ready' ? 'ok' : 'subtle';
          setStatus(msg.message || '', cls);
          return;
        }

        if (msg.type === 'notice') {
          showNotice(msg.level || 'info', msg.message || '');
          return;
        }

        if (msg.type === 'triggerTracePicker') {
          els.traceFileInput.value = '';
          els.traceFileInput.click();
          return;
        }

        if (msg.type === 'triggerCsvPicker') {
          els.csvFileInput.value = '';
          els.csvFileInput.click();
          return;
        }
      });

      void probeAndMountPerfetto();
      vscode.postMessage({ type: 'ready' });
    })();
  </script>
</body>
</html>`;
  }
}
