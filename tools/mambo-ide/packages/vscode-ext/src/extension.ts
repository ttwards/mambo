// SPDX-License-Identifier: Apache-2.0

import * as vscode from 'vscode';
import {
  LiveWatchEngine,
  ProbeRegistry,
  TargetConsoleBuffer,
  ZephyrTreeOverlay,
  analyzeDeviceTreePinout,
  analyzeFirmwareBuild,
  applyKconfigEditsToPrjConf,
  createReproBundle,
  decodeReproFromUrlParam,
  encodeReproToUrlParam,
  formatProbeLabel,
  getBoardMemoryPresets,
  inspectCortexMCrash,
  inspectCortexMCrashOffline,
  parseAndVerifyReproBundle,
  parseElf32,
  parseKconfigCatalog,
  readMemoryPage,
  resolveWatchExpression,
  summarizeReproBundle,
  writeMemoryBytes,
  type BuildAnalysisReport as CoreBuildAnalysisReport,
  type CrashInspectionReport,
  type CrashRegisterSnapshot,
  type KconfigEditValue,
  type LiveWatchValueType as CoreLiveWatchValueType,
  type PinoutAnalysisReport as CorePinoutAnalysisReport,
  type ProbeKind,
  type ReproCrashSnapshot,
  type SwdTraceTransport,
  type TreeSitterTreeLike,
  type TreemapNode,
} from '../../core/src/index.ts';
import {
  MAMBO_FS_SCHEME,
  MamboFsProvider,
  isSdkOverlayPath,
  normalizeMamboPath,
  parseDeepLinkParams,
  requestHostBridgeState,
  type ExtendedDeepLinkParams,
} from './mambo-fs-provider';
import { HardwareArbiter } from './hardware-arbiter';
import { GitHubAuthManager } from './github-auth';
import { MamboWestTerminal, type MamboWestTerminalOptions } from './west-terminal';
import { MamboSidebarViewProvider, type SidebarAction } from './sidebar-view';
import { CSymbolIndexer, type MamboLspQueryRequest } from './c-symbol-indexer';
import { MAMBO_MCP_TOOLS, MamboMcpRouter } from './agent-bridge';
import { DefaultMamboCoreAdapter } from './default-core-adapter';
import { MamboDebugAdapterFactory } from './gdb-debug-adapter';
import { extractCEvaluatableExpression } from './gdb-mi-parser';
import { SvdPeripheralViewProvider, type SvdTreeNode } from './svd-peripheral-view';
import { PerfettoTraceViewProvider } from './perfetto-view';
import {
  MamboLiveWatchViewProvider,
  type LiveWatchValueType as UiLiveWatchValueType,
} from './live-watch-view';
import { MamboHexMemoryPanel } from './hex-memory-view';
import { MamboRtosThreadsViewProvider } from './rtos-threads-view';
import { MamboRegistersViewProvider } from './registers-view';
import {
  MamboBuildAnalyzerPanel,
  type BuildAnalysisReport as UiBuildAnalysisReport,
  type BuildModuleUsage,
} from './build-analyzer-view';
import {
  MamboPinoutInspectorPanel,
  type PinPeripheralCategory,
  type PinoutDtsReport,
} from './pinout-dts-view';
import {
  MamboMenuconfigPanel,
  type KconfigSymbolItem,
  type KconfigValueType as UiKconfigValueType,
} from './kconfig-menuconfig-view';
import { MamboCrashInspectorPanel, type CrashReportData } from './crash-inspector-view';
import {
  MamboTargetConsolePanel,
  type TargetLogLevel as UiTargetLogLevel,
} from './target-console-view';
import {
  RepoWorkspaceManager,
  buildNewAppScaffoldFiles,
  compareWestManifestWithSdk,
  createGitHubAppRepo,
  importGitHubRepo,
  parseRepoSpec,
  parseWestYml,
  validateNewAppName,
} from './repo-workspace-manager';
import {
  SUPPORTED_BOARDS,
  type FlashRunnerId,
  type HardwareAuthMode,
  type MamboCoreAdapter,
  type SidebarBuildState,
  type SupportedBoardId,
} from './types';

const PROBE_REGISTRY_STORAGE_KEY = 'mambo.probeRegistry.v1';

export interface MamboExtensionExports {
  fs: MamboFsProvider;
  arbiter: HardwareArbiter;
  terminal: MamboWestTerminal;
  indexer: CSymbolIndexer;
  mcpRouter: MamboMcpRouter;
  perfettoView: PerfettoTraceViewProvider;
  zephyrOverlay: ZephyrTreeOverlay;
  liveWatchView: MamboLiveWatchViewProvider;
  probeRegistry: ProbeRegistry;
  toolCount: number;
  setCoreAdapter(adapter: MamboCoreAdapter): void;
}

let activeRouter: MamboMcpRouter | undefined;
let activeCleanup: (() => Promise<void> | void) | undefined;

function isSupportedBoard(value: unknown): value is SupportedBoardId {
  return value === 'robomaster_board_c' || value === 'dm_mc02' || value === 'robomaster_board_a';
}

function toUiWatchType(type: CoreLiveWatchValueType): UiLiveWatchValueType {
  if (type === 'i8') return 'u8';
  if (type === 'f64') return 'f32';
  return type;
}

function parseWatchScalarValue(
  raw: string | number | boolean,
  type: CoreLiveWatchValueType
): number | boolean {
  if (type === 'bool') {
    if (typeof raw === 'boolean') return raw;
    if (typeof raw === 'number') return raw !== 0;
    const s = String(raw).trim().toLowerCase();
    if (s === 'true' || s === '1' || s === 'on' || s === 'yes') return true;
    if (s === 'false' || s === '0' || s === 'off' || s === 'no') return false;
    throw new Error(`无效布尔值: "${raw}"`);
  }
  if (typeof raw === 'boolean') return raw ? 1 : 0;
  if (typeof raw === 'number') {
    if (!Number.isFinite(raw)) throw new Error(`无效数值: ${raw}`);
    return raw;
  }
  const s = String(raw).trim();
  if (!s) throw new Error('写入值不能为空');
  const num = /^0x[0-9a-f]+$/i.test(s) ? Number.parseInt(s.slice(2), 16) : Number(s);
  if (!Number.isFinite(num)) throw new Error(`无效数值: "${raw}"`);
  return num;
}

function mapCorePinCategory(category: string): PinPeripheralCategory {
  switch (category) {
    case 'SPI':
      return 'SPI';
    case 'CAN':
      return 'CAN';
    case 'UART':
      return 'UART';
    case 'I2C':
      return 'I2C';
    case 'TIM/PWM':
    case 'TIM':
      return 'TIM';
    case 'ADC':
      return 'ADC';
    case 'GPIO/Sensor':
    case 'GPIO':
      return 'GPIO';
    default:
      return 'OTHER';
  }
}

function decodeBase64ToBytes(b64: string): Uint8Array {
  const clean = b64.trim();
  if (typeof globalThis.atob === 'function') {
    const bin = globalThis.atob(clean);
    const out = new Uint8Array(bin.length);
    for (let i = 0; i < bin.length; i++) out[i] = bin.charCodeAt(i);
    return out;
  }
  return new Uint8Array(Buffer.from(clean, 'base64'));
}

function flattenTreemapModules(
  flashTree: TreemapNode,
  ramTree: TreemapNode
): BuildModuleUsage[] {
  const byPath = new Map<string, BuildModuleUsage>();
  const ensure = (path: string, name: string): BuildModuleUsage => {
    let rec = byPath.get(path);
    if (!rec) {
      rec = {
        id: path,
        path,
        label: name,
        flashBytes: 0,
        ramBytes: 0,
        category: path.split('/')[0] || 'other',
      };
      byPath.set(path, rec);
    }
    return rec;
  };
  const collectLeaves = (node: TreemapNode, kind: 'flash' | 'ram'): void => {
    const children = node.children ?? [];
    if (children.length === 0) {
      if (node.bytes > 0) {
        const rec = ensure(node.path, node.name);
        if (kind === 'flash') {
          rec.flashBytes += node.bytes;
          if (node.deltaBytes !== undefined) {
            rec.flashDeltaBytes = (rec.flashDeltaBytes ?? 0) + node.deltaBytes;
          }
        } else {
          rec.ramBytes += node.bytes;
          if (node.deltaBytes !== undefined) {
            rec.ramDeltaBytes = (rec.ramDeltaBytes ?? 0) + node.deltaBytes;
          }
        }
      }
      return;
    }
    for (const child of children) {
      // 取模块第一级/第二级分组聚合，保持 Treemap 层次清晰
      const grandChildren = child.children ?? [];
      if (grandChildren.length === 0 || child.path.split('/').length >= 3) {
        if (child.bytes > 0) {
          const rec = ensure(child.path, child.name);
          if (kind === 'flash') {
            rec.flashBytes += child.bytes;
            if (child.deltaBytes !== undefined) {
              rec.flashDeltaBytes = (rec.flashDeltaBytes ?? 0) + child.deltaBytes;
            }
          } else {
            rec.ramBytes += child.bytes;
            if (child.deltaBytes !== undefined) {
              rec.ramDeltaBytes = (rec.ramDeltaBytes ?? 0) + child.deltaBytes;
            }
          }
        }
      } else {
        collectLeaves(child, kind);
      }
    }
  };
  collectLeaves(flashTree, 'flash');
  collectLeaves(ramTree, 'ram');
  return Array.from(byPath.values()).sort(
    (a, b) => b.flashBytes + b.ramBytes - (a.flashBytes + a.ramBytes)
  );
}

export async function activate(context: vscode.ExtensionContext): Promise<MamboExtensionExports> {
  const cfg = vscode.workspace.getConfiguration('mambo');
  const deepLink = parseDeepLinkParams();

  let coreAdapter: MamboCoreAdapter | undefined;
  const getCoreAdapter = () => coreAdapter;

  const state: SidebarBuildState = {
    app: deepLink.app ?? 'template',
    board: deepLink.board ?? cfg.get<SupportedBoardId>('defaultBoard', 'robomaster_board_c'),
    runner: cfg.get<FlashRunnerId>('defaultRunner', 'stlink'),
    swdSpeedKhz: 0,
    flashVerify: true,
    flashReset: true,
    optLevel: 'default',
    optAll: false,
    pristine: false,
    debug: false,
    verbose: false,
    tracing: false,
    extraOverlay: '',
    extraConf: '',
    authMode: cfg.get<HardwareAuthMode>('agent.hardwareAuthMode', 'prompt'),
    apps: [],
    workspaceMode: 'memory',
    dirtyCount: 0,
    mountedRepos: [],
    activeProbeId: undefined,
    activeProbeLabel: undefined,
    offlineReady: false,
    sdkOverrideCount: 0,
  };

  const formatSwdSpeedArg = (khz: number): string =>
    khz >= 1000 ? `${Number((khz / 1000).toFixed(2))}M` : `${Math.round(khz)}k`;

  // 1. mambo-fs 虚拟文件系统（基于站点根路径解析同源 assets/workspace-seed.json.gz）
  const assetsBaseUri = vscode.Uri.joinPath(context.extensionUri, '..', '..', 'assets');
  const assetsBaseUrl = assetsBaseUri.toString().replace(/\/+$/, '') + '/';
  const configuredSeed = cfg.get<string>('workspace.seedUrl', '');
  const resolvedSeedUrl =
    configuredSeed && configuredSeed !== './workspace-seed.json.gz'
      ? configuredSeed
      : vscode.Uri.joinPath(assetsBaseUri, 'workspace-seed.json.gz').toString();

  const fs = new MamboFsProvider();
  await fs.initialize(resolvedSeedUrl);

  // 1.2 PR #5：挂载 Zephyr / HAL / sdk/generated 两级只读懒加载树与 SDK Override 管理器
  const zephyrOverlay = new ZephyrTreeOverlay();
  fs.attachZephyrOverlay(zephyrOverlay);

  // Default real @mambo/core adapter (can still be overridden by tests via setCoreAdapter)
  coreAdapter = new DefaultMamboCoreAdapter({ assetsBaseUrl, fs });

  // 1.3 PR #7：多探针序列号记忆与快速切换注册表（与 context.globalState 双向持久化）
  const probeRegistry = ProbeRegistry.fromJSON(
    context.globalState?.get(PROBE_REGISTRY_STORAGE_KEY)
  );
  let liveWatchViewRef: MamboLiveWatchViewProvider | undefined;

  const syncProbeSelectionToAdapterAndState = (): void => {
    const core = getCoreAdapter();
    core?.setPreferredProbeSerial?.('stlink', probeRegistry.getPreferredSerial('stlink'));
    core?.setPreferredProbeSerial?.('cmsis-dap', probeRegistry.getPreferredSerial('cmsis-dap'));
    const activeKind: ProbeKind | undefined =
      state.runner === 'stlink' || state.runner === 'cmsis-dap' ? state.runner : undefined;
    const active = activeKind ? probeRegistry.getActiveProbe(activeKind) : undefined;
    state.activeProbeId = active?.id;
    state.activeProbeLabel = active ? formatProbeLabel(active) : undefined;
  };
  const persistAndSyncProbes = async (): Promise<void> => {
    syncProbeSelectionToAdapterAndState();
    try {
      await Promise.resolve(
        context.globalState?.update(PROBE_REGISTRY_STORAGE_KEY, probeRegistry.toJSON())
      );
    } catch {
      // 忽略只读或精简 Mock 宿主持久化异常
    }
    sidebarRef?.pushState();
    liveWatchViewRef?.pushState();
  };
  syncProbeSelectionToAdapterAndState();

  state.apps = fs.listApps();
  if (!deepLink.app && state.apps.length > 0 && !state.apps.includes(state.app)) {
    state.app = state.apps[0];
  }
  state.workspaceMode = fs.getWorkspaceMode();
  state.dirtyCount = fs.getDirtyFiles().length;

  context.subscriptions.push(
    vscode.workspace.registerFileSystemProvider(MAMBO_FS_SCHEME, fs, {
      isCaseSensitive: true,
    })
  );

  // 2. 全局唯一硬件探针仲裁器
  const arbiter = new HardwareArbiter(getCoreAdapter);
  arbiter.setAuthMode(state.authMode);

  // 3. 开放式多仓库管理器 + 统一 GitHub 认证 + 原生 Pseudoterminal (`Mambo West`) + 按 App 隔离的最近构建 ELF 缓存
  const repoManager = new RepoWorkspaceManager();
  let sidebarRef: MamboSidebarViewProvider | undefined;
  let perfettoViewRef: PerfettoTraceViewProvider | undefined;
  let westTerminalOptionsRef: MamboWestTerminalOptions = {};
  const syncGitHubAuthState = async (): Promise<void> => {
    try {
      const resolved = await githubAuth.getToken({ allowVsCodeSession: true });
      state.githubLogin = resolved?.login;
      state.githubAuthSource = resolved?.source;
      sidebarRef?.pushState();
    } catch {
      // 忽略精简 Mock 宿主异常
    }
  };
  const githubAuth = new GitHubAuthManager(context, () => {
    void syncGitHubAuthState();
  });
  westTerminalOptionsRef.githubAuth = githubAuth;
  void syncGitHubAuthState();
  const lastBuiltElfByApp = new Map<
    string,
    { elfBytes: Uint8Array; app: string; board: SupportedBoardId; tracing?: boolean }
  >();
  let lastFlashedFirmware: {
    app: string;
    board: SupportedBoardId;
    tracing: boolean;
    elfFingerprint: string;
    dirtySnapshot: string;
    flashedAt: number;
  } | null = null;
  const computeElfFingerprint = (bytes?: Uint8Array): string => {
    if (!bytes || bytes.byteLength === 0) return '';
    // 快速轻量采样指纹（长度 + 首/中/尾字节混合 FNV-1a），微秒级判断 ELF 是否为同一构建产物
    let h = 0x811c9dc5 ^ bytes.byteLength;
    const step = Math.max(1, Math.floor(bytes.byteLength / 256));
    for (let i = 0; i < bytes.byteLength; i += step) {
      h = Math.imul(h ^ bytes[i], 0x01000193) >>> 0;
    }
    return `${bytes.byteLength}:${h.toString(16)}`;
  };
  const getWorkspaceDirtySnapshot = (): string => {
    const dirty = fs.getDirtyFiles();
    if (!dirty.length) return '';
    return dirty
      .map((item) => {
        try {
          const text = item.status === 'deleted' ? '' : fs.readTextFile(item.path);
          return `${item.path}:${item.status}:${text.length}:${text.slice(0, 24)}:${text.slice(-24)}`;
        } catch {
          return `${item.path}:${item.status}`;
        }
      })
      .sort()
      .join('|');
  };
  arbiter.setFlashCompletedListener((res, ctx) => {
    if (!res.success) return;
    const normApp = normalizeMamboPath(state.app);
    const elfBytes = ctx.elfBytes ?? lastBuiltElfByApp.get(normApp)?.elfBytes;
    const builtTracing = lastBuiltElfByApp.get(normApp)?.tracing ?? state.tracing;
    lastFlashedFirmware = {
      app: normApp,
      board: ctx.board,
      tracing: Boolean(builtTracing),
      elfFingerprint: computeElfFingerprint(elfBytes),
      dirtySnapshot: getWorkspaceDirtySnapshot(),
      flashedAt: Date.now(),
    };
  });
  const syncWorkspaceState = () => {
    state.apps = fs.listApps();
    if (state.apps.length > 0 && !state.apps.includes(state.app)) {
      state.app = state.apps[0];
    }
    state.workspaceMode = fs.getWorkspaceMode();
    state.dirtyCount = fs.getDirtyFiles().length;
    state.sdkOverrideCount = fs.listSdkOverrides().length;
    state.mountedRepos = repoManager.getMountedRepos().map((r) => ({
      repo: r.repo,
      ref: r.ref,
      mountPrefix: r.mountPrefix,
    }));
    indexer.rebuildIndex();
    sidebarRef?.pushState();
  };

  const buildDiagnostics = vscode.languages.createDiagnosticCollection('mambo-build');
  context.subscriptions.push(buildDiagnostics);

  const resolveDiagnosticUri = (rawFile: string, fallbackApp: string): vscode.Uri | undefined => {
    const cleaned = rawFile.replace(/\\/g, '/').trim();
    const candidates: string[] = [];
    if (cleaned) {
      const stripped = cleaned.replace(/^\/+/, '');
      if (stripped.startsWith('workspace/mambo/')) {
        candidates.push(stripped.slice('workspace/mambo/'.length));
      } else if (stripped.startsWith('workspace/')) {
        candidates.push(stripped.slice('workspace/'.length));
      }
      candidates.push(stripped);
    } else if (fallbackApp) {
      candidates.push(`${fallbackApp.replace(/^\/+|\/+$/g, '')}/src/main.c`);
    }
    for (const c of candidates) {
      if (fs.hasFile(c)) {
        return vscode.Uri.parse(`${MAMBO_FS_SCHEME}:/${c}`);
      }
    }
    if (candidates[0]) {
      return vscode.Uri.parse(`${MAMBO_FS_SCHEME}:/${candidates[0]}`);
    }
    return undefined;
  };

  const publishBuildDiagnostics = (res: import('./types').BuildArtifactResult): void => {
    buildDiagnostics.clear();
    if (!Array.isArray(res.diagnostics) || res.diagnostics.length === 0) return;
    const grouped = new Map<string, { uri: vscode.Uri; list: vscode.Diagnostic[] }>();
    for (const d of res.diagnostics) {
      const uri = resolveDiagnosticUri(d.file, res.app);
      if (!uri) continue;
      const line = Math.max(0, (d.line || 1) - 1);
      const col = Math.max(0, (d.column || 1) - 1);
      const range = new vscode.Range(line, col, line, col + 1);
      const sev =
        d.severity === 'error'
          ? vscode.DiagnosticSeverity.Error
          : d.severity === 'warning'
            ? vscode.DiagnosticSeverity.Warning
            : vscode.DiagnosticSeverity.Information;
      const diag = new vscode.Diagnostic(range, d.message, sev);
      diag.source = d.stage === 'link' ? 'mambo-lld' : 'mambo-west-build';
      if (Array.isArray(d.notes) && d.notes.length > 0 && typeof vscode.DiagnosticRelatedInformation === 'function') {
        const related: vscode.DiagnosticRelatedInformation[] = [];
        for (const n of d.notes) {
          const nUri = resolveDiagnosticUri(n.file, res.app);
          if (!nUri) continue;
          const nLine = Math.max(0, (n.line || 1) - 1);
          const nCol = Math.max(0, (n.column || 1) - 1);
          related.push(
            new vscode.DiagnosticRelatedInformation(
              new vscode.Location(nUri, new vscode.Range(nLine, nCol, nLine, nCol + 1)),
              n.message
            )
          );
        }
        if (related.length > 0) diag.relatedInformation = related;
      }
      const key = uri.toString();
      let bucket = grouped.get(key);
      if (!bucket) {
        bucket = { uri, list: [] };
        grouped.set(key, bucket);
      }
      bucket.list.push(diag);
    }
    for (const { uri, list } of grouped.values()) {
      buildDiagnostics.set(uri, list);
    }
  };

  const createWestTerminalPty = (): MamboWestTerminal => {
    const pty = new MamboWestTerminal(
      context,
      fs,
      arbiter,
      getCoreAdapter,
      () => ({
        app: state.app,
        board: state.board,
        runner: state.runner,
        tracing: state.tracing,
        swdSpeedKhz: state.swdSpeedKhz,
        flashVerify: state.flashVerify,
        flashReset: state.flashReset,
        optLevel: state.optLevel,
        optAll: state.optAll,
      }),
      repoManager,
      () => syncWorkspaceState()
    );
    pty.setPerfettoTraceHost(perfettoViewRef);
    pty.setTerminalOptions(westTerminalOptionsRef);
    pty.setStateHooks({
      onTracingFlagChange: (tracing) => {
        if (state.tracing !== tracing) {
          state.tracing = tracing;
          sidebarRef?.pushState();
        }
      },
      onBuildArtifact: (entry) => {
        lastBuiltElfByApp.set(entry.app, entry);
      },
      onBuildDiagnostics: (res) => {
        publishBuildDiagnostics(res);
        void indexer.refreshFromBuildOutputs().catch(() => undefined);
      },
      onCleanArtifacts: () => {
        lastBuiltElfByApp.clear();
        buildDiagnostics.clear();
      },
    });
    return pty;
  };

  let terminalSeq = 1;
  const terminal = createWestTerminalPty();
  let vsTerminal: vscode.Terminal | null = vscode.window.createTerminal({
    name: 'Mambo West',
    pty: terminal,
  });
  terminal.attachTerminal(vsTerminal);
  context.subscriptions.push(vsTerminal);

  const ensurePrimaryTerminal = (): void => {
    if (!vsTerminal) {
      vsTerminal = vscode.window.createTerminal({ name: 'Mambo West', pty: terminal });
      terminal.attachTerminal(vsTerminal);
    }
  };

  const openNewWestTerminal = (): vscode.Terminal => {
    const pty = createWestTerminalPty();
    terminalSeq += 1;
    const term = vscode.window.createTerminal({ name: `Mambo West #${terminalSeq}`, pty });
    pty.attachTerminal(term);
    term.show(false);
    return term;
  };

  // 若用户主动关闭主终端，不强行弹回；下次通过快捷面板或命令触发时按需重建，且保持 mcpRouter 引用不变
  context.subscriptions.push(
    vscode.window.onDidCloseTerminal((closed) => {
      if (closed === vsTerminal) {
        vsTerminal = null;
      }
    })
  );

  // 注册原生 Terminal Profile Provider：终端面板 "+" 下拉菜单与拆分终端可无限多开独立 Mambo West 终端
  if (typeof vscode.window.registerTerminalProfileProvider === 'function') {
    context.subscriptions.push(
      vscode.window.registerTerminalProfileProvider('mambo.westTerminal', {
        provideTerminalProfile: () => {
          const pty = createWestTerminalPty();
          terminalSeq += 1;
          return new vscode.TerminalProfile({
            name: `Mambo West #${terminalSeq}`,
            pty,
            iconPath: new vscode.ThemeIcon('terminal'),
          });
        },
      })
    );
  }

  // 4. 轻量 C/DT 符号索引器 + AST/LSP + .clang-format + 保存时 Wasm 诊断
  const indexer = new CSymbolIndexer(fs, getCoreAdapter, () => state.board);
  indexer.rebuildIndex();
  context.subscriptions.push(indexer);

  // PR #5: SDK Overlay 编辑器上下文键刷新（驱动 editor/title 与 explorer/context 菜单显示）
  const setContextSafe = (key: string, value: boolean): void => {
    if (typeof vscode.commands?.executeCommand !== 'function') return;
    void Promise.resolve(vscode.commands.executeCommand('setContext', key, value)).catch(() => undefined);
  };

  const refreshSdkOverlayContextKeys = (): void => {
    const activeUri = vscode.window.activeTextEditor?.document?.uri;
    const activePath =
      activeUri && activeUri.scheme === MAMBO_FS_SCHEME ? normalizeMamboPath(activeUri.path) : '';
    const isSdkFile = Boolean(activePath) && isSdkOverlayPath(activePath);
    const isUnlocked = isSdkFile && zephyrOverlay.isOverrideUnlocked(activePath);
    const overrides = fs.listSdkOverrides();
    const hasOverrides = overrides.length > 0;

    setContextSafe('mambo.isSdkOverlayFile', isSdkFile);
    setContextSafe('mambo.isSdkOverrideUnlocked', isUnlocked);
    setContextSafe('mambo.hasSdkOverrides', hasOverrides);

    state.sdkOverrideCount = overrides.length;
    sidebarRef?.pushState();
  };

  if (typeof vscode.window?.onDidChangeActiveTextEditor === 'function') {
    context.subscriptions.push(
      vscode.window.onDidChangeActiveTextEditor(() => {
        refreshSdkOverlayContextKeys();
      })
    );
  }
  context.subscriptions.push(
    fs.onDidChangeOverlayDecorations(() => {
      refreshSdkOverlayContextKeys();
    })
  );
  refreshSdkOverlayContextKeys();

  // PR #5: 幂等防并发按板卡挂载 Zephyr/HAL/sdk/generated 一级离线覆盖树
  let overlayMountGen = 0;
  let overlayMountedBoard: SupportedBoardId | undefined;
  let overlayMountInFlight: { board: SupportedBoardId; promise: Promise<void> } | null = null;

  const mountOverlayForBoard = async (board: SupportedBoardId, force = false): Promise<void> => {
    if (!force && overlayMountedBoard === board && zephyrOverlay.getBoard() === board) {
      return;
    }
    if (!force && overlayMountInFlight && overlayMountInFlight.board === board) {
      return overlayMountInFlight.promise;
    }
    const gen = ++overlayMountGen;
    const task = (async () => {
      try {
        const core = getCoreAdapter();
        if (!core?.getSdkOverlayBundle) return;
        const bundle = await core.getSdkOverlayBundle(board);
        if (gen !== overlayMountGen) return;
        zephyrOverlay.mountSdkSources(board, bundle.sdkFiles, bundle.zephyrCommit);
        overlayMountedBoard = board;
        fs.fireOverlayChanged(['zephyr', 'modules', 'sdk/generated']);
        indexer.rebuildIndex();
        refreshSdkOverlayContextKeys();
      } catch {
        // 离线或无预打包 SDK 时静默降级，不阻塞 IDE 启动
      } finally {
        if (overlayMountInFlight?.board === board && gen === overlayMountGen) {
          overlayMountInFlight = null;
        }
      }
    })();
    overlayMountInFlight = { board, promise: task };
    return task;
  };

  // 启动非阻塞挂载当前板卡 SDK Overlay 与后台加载 clang-format.wasm + web-tree-sitter
  void mountOverlayForBoard(state.board);
  void (async () => {
    try {
      const bytes = await getCoreAdapter()?.loadClangFormatWasmBytes?.();
      if (bytes && bytes.byteLength > 0) {
        await indexer.setClangFormatWasmBytes(bytes);
      }
    } catch {
      // Wasm 格式化器加载失败时静默降级至内置确定性格式化器
    }
  })();
  void (async () => {
    try {
      const assets = await getCoreAdapter()?.loadTreeSitterAssets?.();
      if (!assets?.jsUrl || !assets.coreWasmBytes?.byteLength || !assets.cWasmBytes?.byteLength) {
        return;
      }
      const wtsMod = (await import(assets.jsUrl)) as {
        Parser?: {
          init(opts?: { wasmBinary?: Uint8Array }): Promise<void>;
          new (): {
            setLanguage(lang: unknown): void;
            parse(input: string): TreeSitterTreeLike;
          };
        };
        Language?: { load(input: Uint8Array | string): Promise<unknown> };
        default?: {
          init?(opts?: { wasmBinary?: Uint8Array }): Promise<void>;
          Language?: { load(input: Uint8Array | string): Promise<unknown> };
          new (): {
            setLanguage(lang: unknown): void;
            parse(input: string): TreeSitterTreeLike;
          };
        };
      };
      const ParserCtor = wtsMod.Parser ?? wtsMod.default;
      const LanguageApi = wtsMod.Language ?? wtsMod.default?.Language;
      if (!ParserCtor || typeof ParserCtor.init !== 'function' || typeof LanguageApi?.load !== 'function') {
        return;
      }
      await ParserCtor.init({ wasmBinary: assets.coreWasmBytes });
      const cLang = await LanguageApi.load(assets.cWasmBytes);
      const parser = new ParserCtor();
      parser.setLanguage(cLang);
      indexer.setTreeSitterRuntime({
        parser,
        parseC: (source: string) => parser.parse(source),
      });
      const activeDoc = vscode.window.activeTextEditor?.document;
      if (activeDoc && activeDoc.uri.scheme === MAMBO_FS_SCHEME) {
        indexer.indexFileContent(normalizeMamboPath(activeDoc.uri.path), activeDoc.getText());
      }
    } catch {
      // web-tree-sitter 加载失败或离线不可用时静默保持零依赖确定性 C 解析引擎
    }
  })();

  // 顶层宿主 URL 与深度链接（?repo= / ?board= / ?app= / ?repro=）统一处理
  let hostOriginHref = '';
  const handledDeepLinkRepos = new Set<string>();
  const handledDeepLinkRepros = new Set<string>();
  let previewAndApplyReproRef: ((rawInput: string) => Promise<boolean>) | undefined;
  let svdViewRefForDeepLink: SvdPeripheralViewProvider | undefined;

  const applyDeepLinkIfNeeded = async (params: ExtendedDeepLinkParams): Promise<void> => {
    if (params.board && isSupportedBoard(params.board) && params.board !== state.board) {
      state.board = params.board;
      void svdViewRefForDeepLink?.loadForBoard(params.board);
      void mountOverlayForBoard(params.board);
      sidebarRef?.pushState();
    }
    if (params.app && (!params.repo || params.repo.toLowerCase() === 'ttwards/mambo')) {
      const normApp = normalizeMamboPath(params.app);
      if (normApp && state.app !== normApp) {
        state.app = normApp;
        sidebarRef?.pushState();
      }
    }
    if (params.repo && params.repo.toLowerCase() !== 'ttwards/mambo') {
      const repoKey = `${params.repo.toLowerCase()}@${params.ref ?? ''}`;
      if (!handledDeepLinkRepos.has(repoKey)) {
        handledDeepLinkRepos.add(repoKey);
        const resolvedAuth = await githubAuth.getToken({ requirePrivateRepo: true });
        let res = await importGitHubRepo({
          repoSpec: params.repo,
          ref: params.ref,
          token: resolvedAuth?.token,
          fs,
        });
        if (!res.ok && res.needsAuth) {
          const loginBtn = '登录 GitHub 并重试';
          const choice = await vscode.window.showWarningMessage(res.message, loginBtn);
          if (choice === loginBtn) {
            const logged = await githubAuth.interactiveLogin({
              reason: `导入私有仓库 ${params.repo}`,
              requirePrivateRepo: true,
            });
            if (logged?.token) {
              res = await importGitHubRepo({
                repoSpec: params.repo,
                ref: params.ref,
                token: logged.token,
                fs,
              });
            }
          }
        }
        if (res.ok && res.info) {
          repoManager.registerRepo(res.info);
          if (params.app) {
            state.app = res.info.mountPrefix ? `${res.info.mountPrefix}/${params.app}` : params.app;
          } else if (res.detectedApps.length > 0) {
            state.app = res.detectedApps[0];
          }
          syncWorkspaceState();
          if (res.info.westManifest) {
            const sdkMeta = getCoreAdapter()?.getSdkMetadata
              ? await getCoreAdapter()!.getSdkMetadata!(state.board).catch(() => undefined)
              : undefined;
            const cmp = compareWestManifestWithSdk(res.info.westManifest, sdkMeta);
            for (const n of cmp.notes) {
              void vscode.window.showInformationMessage(n);
            }
          }
          void vscode.window.showInformationMessage(res.message);
        } else if (!res.needsAuth) {
          void vscode.window.showWarningMessage(res.message);
        }
      }
    }
    if (params.repro && !handledDeepLinkRepros.has(params.repro)) {
      handledDeepLinkRepros.add(params.repro);
      if (previewAndApplyReproRef) {
        await previewAndApplyReproRef(params.repro);
      }
    }
  };

  if (deepLink.repo && deepLink.repo.toLowerCase() !== 'ttwards/mambo') {
    void applyDeepLinkIfNeeded(deepLink);
  }

  const buildWestCommand = (): string => {
    const parts = ['west', 'build', '-b', state.board];
    if (state.pristine) parts.push('--pristine');
    if (state.debug) parts.push('--debug');
    if (state.optLevel && state.optLevel !== 'default') {
      parts.push('--opt', state.optLevel);
      if (state.optAll) parts.push('--opt-all');
    }
    if (state.verbose) parts.push('-v');
    if (state.tracing) parts.push('--tracing');
    if (state.extraOverlay.trim()) parts.push('--extra-dtc-overlay', state.extraOverlay.trim());
    if (state.extraConf.trim()) parts.push('--extra-conf', state.extraConf.trim());
    parts.push(state.app);
    return parts.join(' ');
  };

  const buildFlashCommand = (): string => {
    const parts = ['west', 'flash', '--board', state.board, '-r', state.runner];
    if (state.swdSpeedKhz > 0) parts.push('--speed', formatSwdSpeedArg(state.swdSpeedKhz));
    if (!state.flashVerify) parts.push('--no-verify');
    if (!state.flashReset) parts.push('--no-reset');
    return parts.join(' ');
  };

  const runAction = async (action: SidebarAction | 'exportPatch' | (string & {})): Promise<void> => {
    ensurePrimaryTerminal();
    switch (action) {
      case 'build':
        await terminal.runCommand(buildWestCommand(), true);
        break;
      case 'dryRunBuild':
        await terminal.runCommand(`${buildWestCommand()} --dry-run`, true);
        break;
      case 'flash':
        await terminal.runCommand(buildFlashCommand(), true);
        break;
      case 'buildAndFlash': {
        const buildRes = await terminal.runCommand(buildWestCommand(), true);
        if (buildRes.exitCode === 0) {
          await terminal.runCommand(buildFlashCommand(), true);
        }
        break;
      }
      case 'debug': {
        await startWebGdbDebugging();
        break;
      }
      case 'openPlotter':
        await terminal.runCommand('west rtt', true);
        break;
      case 'openPerfettoTrace':
        await vscode.commands.executeCommand('mambo.openPerfettoTrace');
        break;
      case 'faultDump': {
        const parts = ['west', 'fault-dump', '-r', state.runner];
        if (state.swdSpeedKhz > 0) parts.push('--speed', formatSwdSpeedArg(state.swdSpeedKhz));
        await terminal.runCommand(parts.join(' '), true);
        break;
      }
      case 'releaseUsb': {
        const msg = await releaseAllUsbProbes();
        void vscode.window.showInformationMessage(msg);
        break;
      }
      case 'clearAssetCache':
        await vscode.commands.executeCommand('mambo.clearAssetCache');
        break;
      case 'precommit':
        await terminal.runCommand('pre-commit run --all-files', true);
        break;
      case 'createPr': {
        const mountedRepo = repoManager.findRepoForPath(state.app);
        const deepLinkRepo = deepLink.repo ? (parseRepoSpec(deepLink.repo)?.repo ?? deepLink.repo) : undefined;
        const repoArg = mountedRepo
          ? ` --repo ${mountedRepo.repo}`
          : deepLinkRepo
            ? ` --repo ${deepLinkRepo}`
            : '';
        await terminal.runCommand(`gh pr create${repoArg}`, true);
        break;
      }
      case 'importRepo': {
        const repoSpec = await vscode.window.showInputBox({
          prompt: '输入要挂载的外部兵种/驱动仓库（owner/repo、owner/repo@ref 或 GitHub URL）',
          placeHolder: '例如: CaptainKAZ/my-infantry-robot@main',
          ignoreFocusOut: true,
        });
        if (repoSpec?.trim()) {
          await terminal.runCommand(`west import ${repoSpec.trim()}`, true);
          syncWorkspaceState();
        }
        break;
      }
      case 'openLocalFolder': {
        try {
          const mounted = await fs.mountLocalDirectory();
          if (mounted.detectedApp) {
            state.app = mounted.detectedApp;
          }
          if (mounted.mountPrefix) {
            repoManager.registerRepo({
              id: `local:${mounted.mountPrefix}`,
              repo: mounted.name ?? mounted.mountPrefix,
              ref: 'local',
              mountPrefix: mounted.mountPrefix,
              defaultBranch: 'main',
              isPrivate: false,
              fileCount: mounted.fileCount,
              source: 'local-folder',
            });
          }
          syncWorkspaceState();
          void vscode.window.showInformationMessage(
            `已挂载本地文件夹 ${mounted.name ?? ''} -> /${mounted.mountPrefix}（${mounted.fileCount} 个文件）`
          );
        } catch (err) {
          void vscode.window.showWarningMessage(err instanceof Error ? err.message : String(err));
        }
        break;
      }
      case 'exportPatch': {
        const diff = fs.exportUnifiedDiff();
        const doc = await vscode.workspace.openTextDocument({ content: diff || '(no changes)', language: 'diff' });
        await vscode.window.showTextDocument(doc);
        break;
      }
      case 'openBuildAnalyzer':
        await vscode.commands.executeCommand('mambo.openBuildAnalyzer');
        break;
      case 'openPinoutInspector':
        await vscode.commands.executeCommand('mambo.openPinoutInspector');
        break;
      case 'openMenuconfig':
        await vscode.commands.executeCommand('mambo.openMenuconfig');
        break;
      case 'openHexMemory':
        await vscode.commands.executeCommand('mambo.openHexMemory');
        break;
      case 'openCrashInspector':
        await vscode.commands.executeCommand('mambo.openCrashInspector');
        break;
      case 'openTargetConsole':
        await vscode.commands.executeCommand('mambo.openTargetConsole');
        break;
      case 'selectProbe':
        await vscode.commands.executeCommand('mambo.selectProbe');
        break;
      case 'exportReproBundle':
        await vscode.commands.executeCommand('mambo.exportReproBundle');
        break;
      case 'importReproBundle':
        await vscode.commands.executeCommand('mambo.importReproBundle');
        break;
      case 'precacheOfflinePwa':
        await vscode.commands.executeCommand('mambo.precacheOfflinePwa');
        break;
      case 'exportSdkOverridePatch':
        await vscode.commands.executeCommand('mambo.exportSdkOverridePatch');
        break;
      case 'githubAuth':
        await vscode.commands.executeCommand('mambo.githubAuth');
        break;
      case 'createAppRepo':
        await vscode.commands.executeCommand('mambo.createAppRepo');
        break;
    }
    state.dirtyCount = fs.getDirtyFiles().length;
    state.sdkOverrideCount = fs.listSdkOverrides().length;
    sidebar.pushState();
  };

  // 4.5 Web GDB 内联调试适配器 (mambo-gdb) + CMSIS-SVD 外设寄存器树视图 (mambo.peripherals)
  //     + Perfetto 实时性能追踪面板 + 常驻底部状态栏 USB 探针占用/释放指示器
  let svdViewRef: SvdPeripheralViewProvider | undefined;
  let probeStatusItem: vscode.StatusBarItem | undefined;
  let debugSessionActive = false;
  let tracingSessionActive = false;
  let flashingSessionActive = false;
  let consoleRttActive = false;
  let swdTempSessionActive = false;
  let releaseGeneration = 0;
  let releaseAuxSwdProbesRef: (() => Promise<string[]>) | undefined;
  let hexMemoryPanelRef: MamboHexMemoryPanel | undefined;
  let rtosThreadsViewRef: MamboRtosThreadsViewProvider | undefined;
  let registersViewRef: MamboRegistersViewProvider | undefined;

  const isPlotterHardwareConnected = async (): Promise<boolean> => {
    const plotter = arbiter.getPlotterApi();
    if (!plotter?.getStatus) return false;
    try {
      const st = (await plotter.getStatus()) as
        | {
            connected?: boolean;
            hardwareConnected?: boolean;
            openedProbeCount?: number;
            transport?: string;
            probeConnected?: boolean;
          }
        | undefined;
      const isHardwareTransport =
        typeof st?.transport === 'string'
          ? st.transport.toLowerCase() !== 'sim' && st.transport.toLowerCase() !== 'none'
          : true;
      // 优先相信新版 Plotter 返回的精确 hardwareConnected / openedProbeCount 字段；
      // 兼容旧版 Plotter 硬编码 connected:true（缺少 hardwareConnected 字段且无 openedProbeCount 时不盲信）
      if (typeof st?.hardwareConnected === 'boolean') {
        return st.hardwareConnected && isHardwareTransport;
      }
      if (typeof st?.openedProbeCount === 'number') {
        return st.openedProbeCount > 0 && isHardwareTransport;
      }
      return Boolean(st?.probeConnected && isHardwareTransport);
    } catch {
      return false;
    }
  };

  const inspectOpenedWebProbes = async (): Promise<{
    authorizedCount: number;
    openedNames: string[];
  }> => {
    const openedNames: string[] = [];
    let authorizedCount = 0;
    const nav = globalThis.navigator as {
      usb?: { getDevices?(): Promise<Array<{ vendorId: number; productName?: string; opened: boolean; close(): Promise<void> }>> };
      hid?: { getDevices?(): Promise<Array<{ productName?: string; opened: boolean; close(): Promise<void> }>> };
    } | undefined;
    try {
      if (typeof nav?.usb?.getDevices === 'function') {
        const usbDevs = await nav.usb.getDevices();
        for (const d of usbDevs) {
          if (d.vendorId === 0x0483 || d.vendorId === 0x0d28 || d.vendorId === 0xc251) {
            authorizedCount++;
            if (d.opened) openedNames.push(d.productName || 'ST-Link (WebUSB)');
          }
        }
      }
      if (typeof nav?.hid?.getDevices === 'function') {
        const hidDevs = await nav.hid.getDevices();
        for (const d of hidDevs) {
          authorizedCount++;
          if (d.opened) openedNames.push(d.productName || 'CMSIS-DAP (WebHID)');
        }
      }
    } catch {
      // 非浏览器或无 WebUSB/WebHID 权限时忽略
    }
    return { authorizedCount, openedNames };
  };

  const updateProbeStatusBar = (
    mode: 'idle' | 'flashing' | 'debugging' | 'tracing' | 'rtt' | 'swd' | 'released',
    detail?: string,
    runnerOverride?: FlashRunnerId
  ): void => {
    const activeRunner = runnerOverride ?? state.runner;
    if (mode === 'debugging') {
      state.probeHolder = `Web GDB 占用中 (${activeRunner})`;
      state.probeBusy = true;
    } else if (mode === 'tracing') {
      state.probeHolder = `Perfetto 采集中 (${activeRunner})`;
      state.probeBusy = true;
    } else if (mode === 'flashing') {
      state.probeHolder = `正在烧录 (${activeRunner})...`;
      state.probeBusy = true;
    } else if (mode === 'rtt') {
      state.probeHolder = `RTT 控制台占用 (${activeRunner})`;
      state.probeBusy = true;
    } else if (mode === 'swd') {
      state.probeHolder = `SWD 读取中 (${activeRunner})...`;
      state.probeBusy = true;
    } else if (mode === 'released') {
      state.probeHolder = '已释放';
      state.probeBusy = false;
    } else {
      state.probeHolder = '空闲';
      state.probeBusy = false;
    }
    sidebarRef?.pushState();
    if (!probeStatusItem) return;
    if (mode === 'debugging') {
      probeStatusItem.text = `$(debug-alt) USB: Web GDB 占用中 (${activeRunner})`;
      probeStatusItem.tooltip =
        detail ?? 'Web GDB 正在独占硬件调试探针；点击可停止调试并彻底释放 USB 给其他工具。';
      probeStatusItem.backgroundColor = new vscode.ThemeColor('statusBarItem.warningBackground');
    } else if (mode === 'tracing') {
      probeStatusItem.text = `$(pulse) USB: Perfetto 采集中 (${activeRunner})`;
      probeStatusItem.tooltip =
        detail ?? 'Perfetto Trace 正在通过非停核 SWD 采集性能数据；点击可停止采集并彻底释放 USB 探针。';
      probeStatusItem.backgroundColor = new vscode.ThemeColor('statusBarItem.warningBackground');
    } else if (mode === 'flashing') {
      probeStatusItem.text = `$(sync~spin) USB: 正在烧录 (${activeRunner})...`;
      probeStatusItem.tooltip = detail ?? '正在通过 WebUSB/WebHID 烧录固件，完成后自动释放接口。';
      probeStatusItem.backgroundColor = new vscode.ThemeColor('statusBarItem.warningBackground');
    } else if (mode === 'rtt') {
      probeStatusItem.text = `$(terminal) USB: RTT 控制台占用 (${activeRunner})`;
      probeStatusItem.tooltip =
        detail ?? 'Target Console 正在通过非停核 SWD 轮询 RTT 日志；点击可停止并彻底释放 USB 探针。';
      probeStatusItem.backgroundColor = new vscode.ThemeColor('statusBarItem.warningBackground');
    } else if (mode === 'swd') {
      probeStatusItem.text = `$(sync~spin) USB: SWD 读取中 (${activeRunner})...`;
      probeStatusItem.tooltip = detail ?? '正在通过非停核 SWD 通道读取目标板状态，完成后自动释放接口。';
      probeStatusItem.backgroundColor = new vscode.ThemeColor('statusBarItem.warningBackground');
    } else if (mode === 'released') {
      probeStatusItem.text = '$(plug) USB: 探针已释放';
      probeStatusItem.tooltip =
        detail ?? '调试探针 USB 接口已释放，本地工具（OpenOCD / STM32CubeProgrammer）或其他网页现可直接使用。点击检查或再次释放。';
      probeStatusItem.backgroundColor = undefined;
    } else {
      probeStatusItem.text = '$(plug) USB: 探针空闲';
      probeStatusItem.tooltip =
        detail ?? '当前未占用 USB 调试探针；点击可查看实时占用状态、一键释放或启动 Web GDB 调试。';
      probeStatusItem.backgroundColor = undefined;
    }
  };

  const refreshProbeStatus = (detail?: string): void => {
    if (flashingSessionActive) {
      updateProbeStatusBar('flashing', detail);
    } else if (debugSessionActive) {
      updateProbeStatusBar('debugging', detail);
    } else if (tracingSessionActive) {
      updateProbeStatusBar('tracing', detail);
    } else if (consoleRttActive) {
      updateProbeStatusBar('rtt', detail);
    } else if (swdTempSessionActive) {
      updateProbeStatusBar('swd', detail);
    } else {
      updateProbeStatusBar('idle', detail);
    }
  };

  // 全链路烧录生命周期监听（覆盖 Build & Flash / West Flash / 终端 west flash / MCP / Debug 预烧录）
  arbiter.setFlashLifecycleListener((flashing, runner) => {
    flashingSessionActive = flashing;
    if (flashing) {
      updateProbeStatusBar(
        'flashing',
        `正在通过 ${runner} 烧录固件，完成后自动释放接口。`,
        runner
      );
    } else {
      refreshProbeStatus();
    }
  });

  if (typeof vscode.window.createStatusBarItem === 'function') {
    probeStatusItem = vscode.window.createStatusBarItem(vscode.StatusBarAlignment.Left, 50);
    probeStatusItem.command = 'mambo.releaseUsb';
    updateProbeStatusBar('idle');
    probeStatusItem.show();
    context.subscriptions.push(probeStatusItem);
  }

  const releaseAllUsbProbes = async (): Promise<string> => {
    releaseGeneration += 1;
    const actions: string[] = [];
    // 1. 若有活动 Web GDB 调试会话，先优雅停止
    const dbg = vscode.debug as {
      activeDebugSession?: vscode.DebugSession;
      stopDebugging?: (session?: vscode.DebugSession) => PromiseLike<void>;
    };
    if (debugSessionActive || dbg?.activeDebugSession?.type === 'mambo-gdb') {
      if (typeof dbg?.stopDebugging === 'function') {
        await Promise.resolve(dbg.stopDebugging(dbg.activeDebugSession)).catch(() => undefined);
      }
      debugFactory.getActiveAdapter()?.dispose();
      actions.push('已停止 Web GDB 会话');
    }
    // 1.5 若 Perfetto 正在实时采集，先优雅停止
    if (tracingSessionActive) {
      perfettoViewRef?.stopCapture();
      tracingSessionActive = false;
      actions.push('已停止 Perfetto 采集');
    }
    // 1.6 若 Live Watch / Target Console RTT / Hex Memory 持有探针或定时器，立即停止释放
    if (releaseAuxSwdProbesRef) {
      const releasedAux = await releaseAuxSwdProbesRef().catch(() => []);
      if (releasedAux.length > 0) {
        actions.push(...releasedAux);
      }
    }
    // 1.8 强制关闭 @mambo/core 登记的所有活跃 ST-Link / CMSIS-DAP 驱动并广播宿主页清理主线程 USB/HID 句柄
    let hostRemainingOpened = 0;
    const core = getCoreAdapter();
    if (core?.releaseAllProbes) {
      const coreRel = await core.releaseAllProbes().catch(() => undefined);
      if (coreRel) {
        if (coreRel.closedDrivers > 0) {
          actions.push(`关闭了 ${coreRel.closedDrivers} 个核心探针驱动`);
        }
        const hostClosed =
          coreRel.hostClosedHidSessions + coreRel.hostClosedUsb + coreRel.hostClosedHid;
        if (hostClosed > 0) {
          actions.push(`宿主页释放了 ${hostClosed} 个 USB/HID 会话`);
        }
        hostRemainingOpened = coreRel.hostRemainingOpened;
      }
    }
    // 2. 无条件通知 ARES Plotter 停止并清扫 iframe 内所有 WebUSB/WebHID 孤儿句柄
    const plotter = arbiter.getPlotterApi();
    const plotterHwActive = await isPlotterHardwareConnected();
    if (plotter?.suspendHardwareProbe) {
      await plotter.suspendHardwareProbe().catch(() => undefined);
      if (plotterHwActive) {
        actions.push('已断开 ARES Plotter 硬件探针');
      }
    }
    // 3. 兜底关闭 Worker 侧所有仍处于 opened 状态的 ST-Link / CMSIS-DAP WebUSB / WebHID 句柄
    //    （严格先逐个 releaseInterface 超时 400ms，再 device.close 超时 800ms，防止 WinUSB 接口残留）
    const withStepTimeout = <T>(p: Promise<T>, ms: number): Promise<T | undefined> =>
      Promise.race([
        p.catch(() => undefined),
        new Promise<undefined>((resolve) => setTimeout(() => resolve(undefined), ms)),
      ]);
    const nav = globalThis.navigator as {
      usb?: {
        getDevices?(): Promise<
          Array<{
            vendorId: number;
            productName?: string;
            opened: boolean;
            configuration?: { interfaces?: Array<{ interfaceNumber: number; claimed?: boolean }> } | null;
            releaseInterface?(iface: number): Promise<void>;
            close(): Promise<void>;
          }>
        >;
      };
      hid?: { getDevices?(): Promise<Array<{ productName?: string; opened: boolean; close(): Promise<void> }>> };
    } | undefined;
    let closedCount = 0;
    try {
      if (typeof nav?.usb?.getDevices === 'function') {
        for (const d of await nav.usb.getDevices()) {
          if (!d.opened) continue;
          const ifaces = d.configuration?.interfaces ?? [];
          for (const iface of ifaces) {
            if (iface.claimed !== false && typeof d.releaseInterface === 'function') {
              await withStepTimeout(d.releaseInterface(iface.interfaceNumber), 400);
            }
          }
          await withStepTimeout(d.close(), 800);
          closedCount++;
        }
      }
      if (typeof nav?.hid?.getDevices === 'function') {
        for (const d of await nav.hid.getDevices()) {
          if (!d.opened) continue;
          await withStepTimeout(d.close(), 800);
          closedCount++;
        }
      }
    } catch {
      // 忽略环境限制
    }
    if (closedCount > 0) {
      actions.push(`关闭了 ${closedCount} 个 Worker 侧 USB/HID 句柄`);
    }
    debugSessionActive = false;
    tracingSessionActive = false;
    flashingSessionActive = false;
    consoleRttActive = false;
    swdTempSessionActive = false;
    svdViewRef?.setDebugSessionActive(false);
    hexMemoryPanelRef?.setDebugSessionActive(false);
    rtosThreadsViewRef?.setDebugSessionActive(false);
    registersViewRef?.setDebugSessionActive(false);
    liveWatchViewRef?.pushState();
    const postReleaseProbe = await inspectOpenedWebProbes();
    const totalRemaining = postReleaseProbe.openedNames.length + hostRemainingOpened;
    updateProbeStatusBar(
      'released',
      totalRemaining === 0
        ? 'USB/HID 探针句柄已全部清零（剩余 0 个打开句柄），本地工具或其他网页现可直接使用。'
        : `已尝试释放，但检测到仍有 ${totalRemaining} 个句柄处于打开状态，请关闭其他占用页面或重新插拔探针。`
    );
    const summary =
      totalRemaining > 0
        ? `已执行全链路释放（${actions.join('，') || '无活动会话'}），但仍有 ${totalRemaining} 个底层 USB/HID 句柄未完全关闭，请检查是否被其他标签页占用或重新插拔探针。`
        : actions.length > 0
          ? `USB/HID 调试探针已彻底释放（${actions.join('，')}，剩余 0 句柄），其他网页或本地工具现可直接使用。`
          : '确认无活动占用：ST-Link / CMSIS-DAP USB/HID 接口当前已全部释放（剩余 0 句柄），其他网页或本地工具可直接使用。';
    return summary;
  };

  const debugFactory = new MamboDebugAdapterFactory({
    fs,
    arbiter,
    getDefaults: () => ({
      app: state.app,
      board: state.board,
      runner: state.runner,
      swdSpeedKhz: state.swdSpeedKhz,
    }),
    hasJspi: () => getCoreAdapter()?.hasGdbJspi?.() ?? false,
    ensureBuiltElf: async (opts) => {
      ensurePrimaryTerminal();
      const parts = ['west', 'build', '-b', opts.board];
      if (opts.debug) parts.push('--debug');
      if (state.optLevel && state.optLevel !== 'default') {
        parts.push('--opt', state.optLevel);
        if (state.optAll) parts.push('--opt-all');
      }
      if (state.extraOverlay.trim()) parts.push('--extra-dtc-overlay', state.extraOverlay.trim());
      if (state.extraConf.trim()) parts.push('--extra-conf', state.extraConf.trim());
      parts.push(opts.app);
      const buildRes = await terminal.runCommand(parts.join(' '), true);
      if (buildRes.exitCode !== 0) {
        throw new Error('调试前构建失败，请查看 Mambo West 终端错误输出。');
      }
      if (opts.flashBeforeDebug) {
        updateProbeStatusBar('flashing');
        try {
          const flashParts = ['west', 'flash', '--board', opts.board, '-r', opts.runner];
          if (state.swdSpeedKhz > 0) flashParts.push('--speed', formatSwdSpeedArg(state.swdSpeedKhz));
          // Web GDB Launch 前置门禁已弹出断电确认模态框，此处免重复弹出第二次
          const flashRes = await arbiter.withPowerDisconnectedConfirmed(() =>
            terminal.runCommand(flashParts.join(' '), true)
          );
          if (flashRes.exitCode !== 0) {
            const detail = (flashRes.output || '').trim().split(/\r?\n/).filter(Boolean).slice(-2).join(' | ');
            throw new Error(
              detail
                ? `调试前烧录失败: ${detail}`
                : '调试前烧录失败，请检查 ST-Link / CMSIS-DAP 连接与授权状态。'
            );
          }
        } finally {
          updateProbeStatusBar(debugSessionActive ? 'debugging' : 'idle');
        }
      }
      const elfPath = 'build/zephyr/zephyr.elf';
      const elfBytes = terminal.getLastBuild()?.elfBytes ?? fs.readBinaryFile(elfPath);
      if (elfBytes && elfBytes.byteLength > 0) {
        const normApp = normalizeMamboPath(opts.app);
        lastBuiltElfByApp.set(normApp, { elfBytes, app: normApp, board: opts.board });
      }
      return { elfBytes, elfPath };
    },
    openRspSession: async (opts) => {
      const core = getCoreAdapter();
      if (!core?.openGdbRspSession) {
        throw new Error('当前运行时未启用 @mambo/core Web GDB 硬件探针驱动。');
      }
      const swdSpeedKhz =
        opts.swdSpeedKhz && opts.swdSpeedKhz > 0
          ? opts.swdSpeedKhz
          : state.swdSpeedKhz > 0
            ? state.swdSpeedKhz
            : undefined;
      const session = await core.openGdbRspSession({ ...opts, swdSpeedKhz });
      debugSessionActive = true;
      updateProbeStatusBar('debugging');
      return session;
    },
    startGdb: async (opts) => {
      const core = getCoreAdapter();
      if (!core?.startGdbSession) {
        throw new Error('当前运行时未启用 arm-none-eabi-gdb-wasm 引擎。');
      }
      return core.startGdbSession(opts);
    },
    resolveExternalSource: async (board, rawPath) =>
      getCoreAdapter()?.resolveExternalSource?.(board, rawPath) ?? null,
    onTargetStopped: () => {
      void svdViewRef?.refreshAllExpanded();
      void registersViewRef?.refresh();
      if (rtosThreadsViewRef?.isOpen()) {
        void rtosThreadsViewRef.refresh(true);
      }
      if (hexMemoryPanelRef?.isOpen()) {
        void hexMemoryPanelRef.refresh();
      }
    },
    onSessionStateChange: (active) => {
      debugSessionActive = active;
      svdViewRef?.setDebugSessionActive(active);
      hexMemoryPanelRef?.setDebugSessionActive(active);
      rtosThreadsViewRef?.setDebugSessionActive(active);
      registersViewRef?.setDebugSessionActive(active);
      if (!active) {
        liveWatchViewRef?.stopPolling();
        hexMemoryPanelRef?.stopAutoTrack();
      }
      liveWatchViewRef?.pushState();
      if (active) {
        updateProbeStatusBar('debugging');
      } else {
        updateProbeStatusBar('released');
        void (async () => {
          const [plotterActive, probeState] = await Promise.all([
            isPlotterHardwareConnected(),
            inspectOpenedWebProbes(),
          ]);
          if (debugSessionActive || tracingSessionActive) return;
          if (plotterActive) {
            updateProbeStatusBar(
              'idle',
              `Web GDB 已退出，USB 探针已交还给 ARES Plotter RTT（当前打开句柄: ${probeState.openedNames.length}）。点击可彻底释放给本地工具。`
            );
            if (typeof vscode.window.setStatusBarMessage === 'function') {
              vscode.window.setStatusBarMessage(
                '$(plug) Mambo: Web GDB 已退出，USB 探针已交还给 ARES Plotter RTT',
                6000
              );
            }
          } else {
            updateProbeStatusBar(
              'released',
              `Web GDB 已退出，USB 探针已彻底释放（当前 ${probeState.openedNames.length} 个打开句柄，本地工具或其他网页现可直接使用）。`
            );
            if (typeof vscode.window.setStatusBarMessage === 'function') {
              vscode.window.setStatusBarMessage(
                '$(plug) Mambo: Web GDB 已退出，USB 探针已彻底释放',
                6000
              );
            }
          }
        })();
      }
    },
  });
  context.subscriptions.push(debugFactory);
  if (typeof vscode.debug?.registerDebugAdapterDescriptorFactory === 'function') {
    context.subscriptions.push(
      vscode.debug.registerDebugAdapterDescriptorFactory('mambo-gdb', debugFactory)
    );
  }
  if (typeof vscode.languages?.registerEvaluatableExpressionProvider === 'function') {
    context.subscriptions.push(
      vscode.languages.registerEvaluatableExpressionProvider([{ language: 'c' }, { language: 'cpp' }], {
        provideEvaluatableExpression(document, position) {
          const lineText = document.lineAt(position.line).text;
          const hit = extractCEvaluatableExpression(lineText, position.character);
          if (!hit) return undefined;
          return new vscode.EvaluatableExpression(
            new vscode.Range(position.line, hit.start, position.line, hit.end),
            hit.expression
          );
        },
      })
    );
  }

  // 注册 DebugConfigurationProvider：使 Run & Debug 面板蓝色「Run and Debug」按钮、F5 与 create launch.json 直接开箱可用
  const buildDefaultLaunchConfig = (request: 'launch' | 'attach' = 'launch'): vscode.DebugConfiguration =>
    request === 'attach'
      ? {
          type: 'mambo-gdb',
          name: `Mambo Web GDB: Attach (${state.board})`,
          request: 'attach',
          board: state.board,
          app: state.app,
          runner: state.runner,
          ...(state.swdSpeedKhz > 0 ? { swdSpeedKhz: state.swdSpeedKhz } : {}),
          elfPath: 'build/zephyr/zephyr.elf',
        }
      : {
          type: 'mambo-gdb',
          name: `Mambo Web GDB: Launch (${state.board})`,
          request: 'launch',
          board: state.board,
          app: state.app,
          runner: state.runner,
          ...(state.swdSpeedKhz > 0 ? { swdSpeedKhz: state.swdSpeedKhz } : {}),
          elfPath: 'build/zephyr/zephyr.elf',
          buildBeforeDebug: true,
          flashBeforeDebug: true,
          runToEntryPoint: 'main',
        };

  const debugConfigProvider: vscode.DebugConfigurationProvider = {
    provideDebugConfigurations: () => [
      buildDefaultLaunchConfig('launch'),
      buildDefaultLaunchConfig('attach'),
    ],
    resolveDebugConfiguration: async (_folder, config) => {
      // 点击 Run and Debug 蓝色按钮或按 F5 且无 launch.json 时，VS Code 传入空对象 {}：
      // 严禁私自自动推断 App，显式弹窗请用户确认/选择要调试的目标 App。
      if (!config || (!config.type && !config.request && !config.name)) {
        const apps = Array.from(new Set([state.app, ...fs.listApps()])).filter(Boolean);
        const picked = await vscode.window.showQuickPick(
          apps.map((appPath) => ({
            label: appPath,
            description: appPath === state.app ? '当前 Mambo Control 已选中' : '工作区应用 (CMakeLists.txt)',
          })),
          {
            title: `Mambo Web GDB: 选择要调试的目标应用 (${state.board} / ${state.runner})`,
            placeHolder: '请显式选择目标 App（按 Enter 确认，Esc 取消）',
          }
        );
        if (!picked) {
          return undefined;
        }
        if (picked.label !== state.app) {
          state.app = picked.label;
          sidebarRef?.pushState();
        }
        return buildDefaultLaunchConfig('launch');
      }
      const req: 'launch' | 'attach' = config.request === 'attach' ? 'attach' : 'launch';
      const base = buildDefaultLaunchConfig(req);
      return {
        ...base,
        ...config,
        type: 'mambo-gdb',
        request: req,
        board: config.board ?? state.board,
        app: config.app ?? state.app,
        runner: config.runner ?? state.runner,
        elfPath: config.elfPath ?? 'build/zephyr/zephyr.elf',
      };
    },
  };
  if (typeof vscode.debug?.registerDebugConfigurationProvider === 'function') {
    context.subscriptions.push(
      vscode.debug.registerDebugConfigurationProvider('mambo-gdb', debugConfigProvider)
    );
    const dynamicKind = (vscode as { DebugConfigurationProviderTriggerKind?: { Dynamic?: number } })
      .DebugConfigurationProviderTriggerKind?.Dynamic;
    if (typeof dynamicKind === 'number') {
      context.subscriptions.push(
        vscode.debug.registerDebugConfigurationProvider('mambo-gdb', debugConfigProvider, dynamicKind)
      );
    }
  }
  if (typeof vscode.debug?.onDidTerminateDebugSession === 'function') {
    context.subscriptions.push(
      vscode.debug.onDidTerminateDebugSession((session) => {
        if (session.type === 'mambo-gdb') {
          debugSessionActive = false;
          svdViewRef?.setDebugSessionActive(false);
          liveWatchViewRef?.stopPolling();
          hexMemoryPanelRef?.stopAutoTrack();
          hexMemoryPanelRef?.setDebugSessionActive(false);
          rtosThreadsViewRef?.setDebugSessionActive(false);
          registersViewRef?.setDebugSessionActive(false);
          liveWatchViewRef?.pushState();
          if (!tracingSessionActive) {
            void Promise.all([isPlotterHardwareConnected(), inspectOpenedWebProbes()]).then(
              ([plotterActive, probeState]) => {
                if (debugSessionActive || tracingSessionActive) return;
                if (plotterActive) {
                  updateProbeStatusBar(
                    'idle',
                    `Web GDB 已退出，USB 探针已交还给 ARES Plotter RTT（当前打开句柄: ${probeState.openedNames.length}）。`
                  );
                } else {
                  updateProbeStatusBar(
                    'released',
                    `Web GDB 已退出，USB 探针已彻底释放（当前 ${probeState.openedNames.length} 个打开句柄）。`
                  );
                }
              }
            );
          }
        }
      })
    );
  }

  const svdView = new SvdPeripheralViewProvider({
    getBoard: () => state.board,
    loadSvdText: async (board) => getCoreAdapter()?.loadSvdText?.(board) ?? null,
    readMemoryU32: async (address) => {
      const active = debugFactory.getActiveAdapter();
      if (active?.isActive()) {
        return active.readMemoryU32(address);
      }
      return null;
    },
    readMemoryBlock: async (address, length) => {
      const active = debugFactory.getActiveAdapter();
      if (active?.isActive()) {
        return active.readMemoryBlock(address, length);
      }
      return null;
    },
    writeMemoryU32: async (address, value, label) => {
      const active = debugFactory.getActiveAdapter();
      if (!active?.isActive()) return false;
      const gate = await arbiter.enforceHardwareWriteGate(
        `SVD 写入外设寄存器 ${label} (0x${(address >>> 0).toString(16)}) = 0x${(value >>> 0).toString(16)}`,
        'user'
      );
      if (!gate.allowed) return false;
      await active.writeMemoryU32(address, value);
      return true;
    },
  });
  svdViewRef = svdView;
  svdViewRefForDeepLink = svdView;
  context.subscriptions.push(svdView);
  if (typeof vscode.window.createTreeView === 'function') {
    const svdTreeView = vscode.window.createTreeView(SvdPeripheralViewProvider.viewType, {
      treeDataProvider: svdView,
      showCollapseAll: true,
    });
    context.subscriptions.push(svdTreeView, svdView.bindTreeView(svdTreeView));
  } else if (typeof vscode.window.registerTreeDataProvider === 'function') {
    context.subscriptions.push(
      vscode.window.registerTreeDataProvider(SvdPeripheralViewProvider.viewType, svdView)
    );
  }
  void svdView.loadForBoard(state.board);

  // 4.55 Perfetto 实时追踪视图提供器（严格显式 App/ELF 校验 + USB 探针状态栏联动）
  const getLastBuiltElf = (
    app?: string
  ): { elfBytes: Uint8Array; app: string; board: SupportedBoardId } | undefined => {
    const targetApp = app !== undefined ? normalizeMamboPath(app) : normalizeMamboPath(state.app);
    if (!targetApp) return undefined;
    const hit = lastBuiltElfByApp.get(targetApp);
    if (hit && hit.elfBytes.byteLength > 0) return hit;
    return terminal.getLastBuiltElf(targetApp);
  };

  const buildAppIfNeeded = async (
    app: string,
    board: SupportedBoardId
  ): Promise<{ elfBytes: Uint8Array; app: string; board: SupportedBoardId } | undefined> => {
    const normApp = normalizeMamboPath(app);
    if (!normApp) return undefined;
    const existing = getLastBuiltElf(normApp);
    if (existing && existing.board === board) return existing;

    const confirmBtn = '立即编译';
    const choice = await vscode.window.showInformationMessage(
      `尚未找到应用 "${normApp}" (${board}) 的已编译 ELF，是否立即执行 west build 编译？`,
      { modal: true },
      confirmBtn
    );
    if (choice !== confirmBtn) {
      return undefined;
    }

    ensurePrimaryTerminal();
    const parts = ['west', 'build', '-b', board];
    if (state.tracing) parts.push('--tracing');
    if (state.extraOverlay.trim()) parts.push('--extra-dtc-overlay', state.extraOverlay.trim());
    if (state.extraConf.trim()) parts.push('--extra-conf', state.extraConf.trim());
    parts.push(normApp);
    const buildRes = await terminal.runCommand(parts.join(' '), true);
    if (buildRes.exitCode !== 0) {
      void vscode.window.showErrorMessage(`应用 "${normApp}" 编译失败，请查看 Mambo West 终端输出。`);
      return undefined;
    }

    const built = getLastBuiltElf(normApp);
    if (built) return built;
    if (fs.hasFile('build/zephyr/zephyr.elf')) {
      const entry = {
        elfBytes: fs.readBinaryFile('build/zephyr/zephyr.elf'),
        app: normApp,
        board,
      };
      lastBuiltElfByApp.set(normApp, entry);
      return entry;
    }
    return undefined;
  };

  const ensureTargetFirmwareSynced = async (opts: {
    app: string;
    board: SupportedBoardId;
    toolLabel: string;
    requireTracing?: boolean;
    protectCrashContext?: boolean;
  }): Promise<{ proceed: boolean; elfBytes?: Uint8Array }> => {
    const normApp = normalizeMamboPath(opts.app);
    const currentBuilt = getLastBuiltElf(normApp);
    const matchingBuilt =
      currentBuilt && currentBuilt.app === normApp && currentBuilt.board === opts.board
        ? currentBuilt
        : undefined;
    const currentElfFp = computeElfFingerprint(matchingBuilt?.elfBytes);
    const currentDirty = getWorkspaceDirtySnapshot();

    const isSynced = Boolean(
      lastFlashedFirmware &&
        lastFlashedFirmware.app === normApp &&
        lastFlashedFirmware.board === opts.board &&
        (!opts.requireTracing || lastFlashedFirmware.tracing) &&
        lastFlashedFirmware.dirtySnapshot === currentDirty &&
        (!currentElfFp || !lastFlashedFirmware.elfFingerprint || lastFlashedFirmware.elfFingerprint === currentElfFp)
    );

    if (isSynced && matchingBuilt?.elfBytes) {
      return { proceed: true, elfBytes: matchingBuilt.elfBytes };
    }

    if (typeof vscode.window?.showInformationMessage !== 'function') {
      return { proceed: true, elfBytes: matchingBuilt?.elfBytes };
    }

    if (opts.protectCrashContext) {
      // 崩溃现场抓取绝不默认刷机，防止复位清除故障寄存器与栈帧
      if (matchingBuilt?.elfBytes && (!lastFlashedFirmware || lastFlashedFirmware.dirtySnapshot === currentDirty)) {
        return { proceed: true, elfBytes: matchingBuilt.elfBytes };
      }
      const directBtn = '直接抓取当前现场（推荐，不刷机）';
      const rebuildOnlyBtn = '仅重编本地 ELF 对齐符号（不刷机）';
      const choice = await vscode.window.showWarningMessage(
        `${opts.toolLabel}：检测到手头 zephyr.elf 缺失或源码已有改动，调用栈符号行号可能与板内运行固件不完全一致。注意：切勿在抓取前刷机（会复位清除崩溃现场寄存器）。`,
        { modal: true },
        directBtn,
        rebuildOnlyBtn
      );
      if (choice === directBtn) {
        return { proceed: true, elfBytes: matchingBuilt?.elfBytes };
      }
      if (choice === rebuildOnlyBtn) {
        ensurePrimaryTerminal();
        const parts = ['west', 'build', '-b', opts.board];
        if (state.debug) parts.push('--debug');
        if (state.tracing) parts.push('--tracing');
        if (state.extraOverlay.trim()) parts.push('--extra-dtc-overlay', state.extraOverlay.trim());
        if (state.extraConf.trim()) parts.push('--extra-conf', state.extraConf.trim());
        parts.push(normApp);
        const buildRes = await terminal.runCommand(parts.join(' '), true);
        if (buildRes.exitCode !== 0) {
          void vscode.window.showErrorMessage(`重编本地 ELF 失败，请查看 Mambo West 终端输出。`);
          return { proceed: false };
        }
        const refreshed = getLastBuiltElf(normApp);
        return { proceed: true, elfBytes: refreshed?.elfBytes ?? getCurrentElfBytes() };
      }
      return { proceed: false };
    }

    const reasons: string[] = [];
    if (!lastFlashedFirmware) {
      reasons.push('本会话尚未通过 IDE 烧录过该板卡');
    } else {
      if (lastFlashedFirmware.app !== normApp || lastFlashedFirmware.board !== opts.board) {
        reasons.push(`上次烧录为 ${lastFlashedFirmware.app} (${lastFlashedFirmware.board})，当前目标为 ${normApp} (${opts.board})`);
      }
      if (opts.requireTracing && !lastFlashedFirmware.tracing) {
        reasons.push('当前模式需要带 --tracing (SystemView SDK) 编译并刷入的固件');
      }
      if (lastFlashedFirmware.dirtySnapshot !== currentDirty) {
        reasons.push('烧录后工作区源码已有修改');
      } else if (currentElfFp && lastFlashedFirmware.elfFingerprint && lastFlashedFirmware.elfFingerprint !== currentElfFp) {
        reasons.push('本地已重新编译生成新 zephyr.elf，但尚未烧录到目标板');
      }
    }

    const buildFlashBtn = opts.requireTracing
      ? '编译(--tracing)并烧录后开始（推荐）'
      : '编译并烧录当前固件后开始（推荐）';
    const skipFlashBtn = '板内已是当前固件，直接开始';
    const choice = await vscode.window.showWarningMessage(
      `${opts.toolLabel} 依赖板内运行固件与手头 zephyr.elf 符号地址完全一致（${reasons.join('；') || '尚未确认固件同步'}）。是否先编译并烧录当前固件？`,
      { modal: true },
      buildFlashBtn,
      skipFlashBtn
    );

    if (choice === skipFlashBtn) {
      return { proceed: true, elfBytes: matchingBuilt?.elfBytes };
    }
    if (choice !== buildFlashBtn) {
      return { proceed: false };
    }

    ensurePrimaryTerminal();
    const buildParts = ['west', 'build', '-b', opts.board];
    if (state.debug) buildParts.push('--debug');
    if (state.optLevel && state.optLevel !== 'default') {
      buildParts.push('--opt', state.optLevel);
      if (state.optAll) buildParts.push('--opt-all');
    }
    if (opts.requireTracing || state.tracing) {
      buildParts.push('--tracing');
      if (opts.requireTracing && !state.tracing) {
        state.tracing = true;
        sidebarRef?.pushState();
      }
    }
    if (state.extraOverlay.trim()) buildParts.push('--extra-dtc-overlay', state.extraOverlay.trim());
    if (state.extraConf.trim()) buildParts.push('--extra-conf', state.extraConf.trim());
    buildParts.push(normApp);

    const buildRes = await terminal.runCommand(buildParts.join(' '), true);
    if (buildRes.exitCode !== 0) {
      void vscode.window.showErrorMessage(`应用 "${normApp}" 编译失败，请查看 Mambo West 终端输出。`);
      return { proceed: false };
    }

    const builtElf =
      terminal.getLastBuild()?.elfBytes ??
      (fs.hasFile('build/zephyr/zephyr.elf') ? fs.readBinaryFile('build/zephyr/zephyr.elf') : undefined);
    if (builtElf && builtElf.byteLength > 0) {
      lastBuiltElfByApp.set(normApp, {
        elfBytes: builtElf,
        app: normApp,
        board: opts.board,
        tracing: Boolean(opts.requireTracing || state.tracing),
      });
    }

    const flashParts = ['west', 'flash', '--board', opts.board, '-r', state.runner];
    if (state.swdSpeedKhz > 0) flashParts.push('--speed', formatSwdSpeedArg(state.swdSpeedKhz));
    if (!state.flashVerify) flashParts.push('--no-verify');
    if (!state.flashReset) flashParts.push('--no-reset');
    const flashRes = await terminal.runCommand(flashParts.join(' '), true);
    if (flashRes.exitCode !== 0) {
      void vscode.window.showErrorMessage(`固件烧录未完成，已中止启动 ${opts.toolLabel}。`);
      return { proceed: false };
    }

    return { proceed: true, elfBytes: builtElf ?? getLastBuiltElf(normApp)?.elfBytes };
  };

  const perfettoView = new PerfettoTraceViewProvider({
    context,
    arbiter,
    getCoreAdapter,
    getBuildState: () => ({
      ...state,
      apps: fs.listApps(),
      workspaceMode: fs.getWorkspaceMode(),
      dirtyCount: fs.getDirtyFiles().length,
    }),
    getApps: () => fs.listApps(),
    getLastBuiltElf,
    buildAppIfNeeded,
    ensureTargetFirmwareSynced: ({ app, board, mode }) =>
      ensureTargetFirmwareSynced({
        app,
        board,
        toolLabel:
          mode === 'sysview-rtt'
            ? 'Perfetto (Mode C: SystemView RTT)'
            : mode === 'mambo-ring'
              ? 'Perfetto (Mode B: 纳秒埋点)'
              : 'Perfetto (Mode A: 零改动 SWD 追踪)',
        requireTracing: mode === 'sysview-rtt',
      }),
    onProbeStateChange: (probeState, detail) => {
      if (probeState === 'tracing') {
        tracingSessionActive = true;
        updateProbeStatusBar('tracing', detail);
      } else if (probeState === 'released') {
        tracingSessionActive = false;
        updateProbeStatusBar('released', detail);
        void inspectOpenedWebProbes().then((latest) => {
          if (debugSessionActive || tracingSessionActive) return;
          if (latest.openedNames.length > 0) {
            updateProbeStatusBar(
              'idle',
              detail ??
                `Perfetto 已释放自身通道；当前仍检测到打开句柄: ${latest.openedNames.join(', ')}（${latest.openedNames.length} 个）。`
            );
          } else {
            updateProbeStatusBar(
              'released',
              detail ??
                `USB 探针已彻底释放（当前 0 个打开句柄，已授权设备 ${latest.authorizedCount} 台，本地工具和其他网页现可直接使用）。`
            );
          }
        });
      } else {
        tracingSessionActive = false;
        updateProbeStatusBar(debugSessionActive ? 'debugging' : 'idle', detail);
      }
    },
  });
  perfettoViewRef = perfettoView;
  terminal.setPerfettoTraceHost(perfettoView);
  context.subscriptions.push(perfettoView);

  // 4.6 确保 DAP 虚拟只读源码（scheme=debug，如按需拉取的 Zephyr .c/.h 文件）自动获得 C/C++ 语法高亮
  if (
    typeof vscode.workspace?.onDidOpenTextDocument === 'function' &&
    typeof vscode.languages?.setTextDocumentLanguage === 'function'
  ) {
    context.subscriptions.push(
      vscode.workspace.onDidOpenTextDocument((doc) => {
        if (doc.uri.scheme !== 'debug' || doc.languageId !== 'plaintext') return;
        const lower = (doc.fileName || doc.uri.path || '').toLowerCase();
        if (/\.(cpp|cc|cxx|hpp|hh|hxx)$/.test(lower)) {
          void Promise.resolve(vscode.languages.setTextDocumentLanguage(doc, 'cpp')).catch(() => undefined);
        } else if (/\.(c|h)$/.test(lower)) {
          void Promise.resolve(vscode.languages.setTextDocumentLanguage(doc, 'c')).catch(() => undefined);
        }
      })
    );
  }

  const startWebGdbDebugging = async (): Promise<void> => {
    const dbg = vscode.debug as { startDebugging?: (folder: vscode.WorkspaceFolder | undefined, config: vscode.DebugConfiguration) => PromiseLike<boolean> };
    if (typeof dbg?.startDebugging !== 'function') {
      void vscode.window.showWarningMessage('当前宿主环境不支持 vscode.debug.startDebugging。');
      return;
    }
    const folder = vscode.workspace.workspaceFolders?.[0];
    await dbg.startDebugging(folder, {
      type: 'mambo-gdb',
      name: `Mambo Web GDB (${state.board})`,
      request: 'launch',
      board: state.board,
      app: state.app,
      runner: state.runner,
      ...(state.swdSpeedKhz > 0 ? { swdSpeedKhz: state.swdSpeedKhz } : {}),
      elfPath: 'build/zephyr/zephyr.elf',
      buildBeforeDebug: true,
      flashBeforeDebug: true,
      runToEntryPoint: 'main',
    });
  };

  // ==================== 4.8 公共工作区定位 / ELF 符号 / 短生命周期 SWD 传输辅助 ====================
  const openWorkspaceLocation = async (rawFile: string, line?: number, col?: number): Promise<void> => {
    const cleaned = rawFile.replace(/\\/g, '/').trim().replace(/^\/+/, '');
    if (!cleaned) return;
    const candidates = [
      cleaned.startsWith('workspace/mambo/') ? cleaned.slice('workspace/mambo/'.length) : cleaned,
      cleaned.startsWith('workspace/') ? cleaned.slice('workspace/'.length) : cleaned,
      cleaned,
    ];
    let targetPath = normalizeMamboPath(candidates[0]);
    for (const c of candidates) {
      const norm = normalizeMamboPath(c);
      if (norm && (fs.hasFile(norm) || zephyrOverlay.stat(norm)?.type === 'file')) {
        targetPath = norm;
        break;
      }
    }
    if (!targetPath) return;
    const uri = fs.toUri(targetPath);
    const doc = await vscode.workspace.openTextDocument(uri);
    const zeroLine = Math.max(0, Math.floor((line ?? 1) - 1));
    const zeroCol = Math.max(0, Math.floor((col ?? 1) - 1));
    const pos = new vscode.Position(zeroLine, zeroCol);
    await vscode.window.showTextDocument(doc, { selection: new vscode.Range(pos, pos) });
  };

  const getCurrentElfBytes = (explicitApp?: string): Uint8Array | undefined => {
    const built = getLastBuiltElf(explicitApp);
    if (built?.elfBytes && built.elfBytes.byteLength > 0) return built.elfBytes;
    const last = terminal.getLastBuild();
    if (last?.elfBytes && last.elfBytes.byteLength > 0) return last.elfBytes;
    if (fs.hasFile('build/zephyr/zephyr.elf')) {
      const diskElf = fs.readBinaryFile('build/zephyr/zephyr.elf');
      if (diskElf.byteLength > 0) return diskElf;
    }
    return undefined;
  };

  const queryCurrentElfSymbols = async (
    filter?: string
  ): Promise<import('./types').ElfSymbolEntry[]> => {
    const elfBytes = getCurrentElfBytes();
    if (!elfBytes || elfBytes.byteLength === 0) return [];
    const core = getCoreAdapter();
    if (core?.queryElfSymbols) {
      try {
        const res = await core.queryElfSymbols(elfBytes, filter);
        if (Array.isArray(res) && res.length > 0) return res;
      } catch {
        // 回退至内置纯 TS ELF32 符号表解析
      }
    }
    try {
      const parsed = parseElf32(elfBytes);
      const q = filter?.trim().toLowerCase() ?? '';
      return parsed.symbols
        .filter((s) => s.address > 0 && s.name && !s.name.startsWith('$') && (!q || s.name.toLowerCase().includes(q)))
        .map((s) => ({
          name: s.name,
          address: s.address >>> 0,
          addressHex: `0x${(s.address >>> 0).toString(16).toUpperCase().padStart(8, '0')}`,
          size: s.size,
          section: s.sectionName || '.other',
          type: s.type,
        }));
    } catch {
      return [];
    }
  };

  const findSymbolSourceLocation = (
    symbolName?: string
  ): { file: string; line: number } | undefined => {
    if (!symbolName || symbolName.startsWith('<')) return undefined;
    const quick = indexer.lookup(symbolName);
    if (quick.length > 0) {
      return { file: quick[0].file, line: quick[0].line + 1 };
    }
    const wsHits = indexer.getLspEngine().searchWorkspaceSymbols(symbolName, 12);
    const exact = wsHits.find((h) => h.name === symbolName) ?? wsHits[0];
    if (exact) {
      return { file: exact.path, line: exact.line + 1 };
    }
    return undefined;
  };

  const createActiveGdbMemoryTransport = (): SwdTraceTransport | undefined => {
    const active = debugFactory.getActiveAdapter();
    if (!active?.isActive()) return undefined;
    return {
      probeName: `Web GDB (${state.runner})`,
      readMemory: async (addr: number, length: number) => {
        const block = await active.readMemoryBlock(addr >>> 0, length);
        if (!block) {
          throw new Error('当前 Web GDB 会话未返回内存数据');
        }
        return block;
      },
      readMem32: async (addr: number) => {
        const v = await active.readMemoryU32(addr >>> 0);
        if (v === null) {
          throw new Error('当前 Web GDB 会话读取 32-bit 内存失败');
        }
        return v >>> 0;
      },
      writeMem32: async (addr: number, value: number) => {
        await active.writeMemoryU32(addr >>> 0, value >>> 0);
      },
      close: async () => {
        // 复用活动 Web GDB 会话，绝不在此处关闭 GDB 底层探针
      },
    };
  };

  const withTemporarySwdTransport = async <T>(
    runner: FlashRunnerId,
    board: SupportedBoardId,
    fn: (transport: SwdTraceTransport) => Promise<T>
  ): Promise<T> => {
    // 若当前已处于 Web GDB Debug 调试态，直接复用 GDB 底层 SWD 通道，绝不另开第二条 WebUSB/WebHID 抢占探针
    const gdbTransport = createActiveGdbMemoryTransport();
    if (gdbTransport) {
      return fn(gdbTransport);
    }
    const core = getCoreAdapter();
    if (!core?.openSwdTraceTransport) {
      throw new Error('当前运行时未启用 @mambo/core 非停核 SWD 传输驱动。');
    }
    const startGen = releaseGeneration;
    const plotter = arbiter.getPlotterApi();
    let suspendedPlotter = false;
    if (plotter?.suspendHardwareProbe && (await isPlotterHardwareConnected())) {
      await plotter.suspendHardwareProbe().catch(() => undefined);
      suspendedPlotter = true;
    }
    const swdSpeedKhz = state.swdSpeedKhz > 0 ? state.swdSpeedKhz : undefined;
    swdTempSessionActive = true;
    updateProbeStatusBar('swd', undefined, runner);
    let transport: SwdTraceTransport | undefined;
    try {
      transport = await core.openSwdTraceTransport(runner, board, swdSpeedKhz);
      return await fn(transport);
    } finally {
      await transport?.close().catch(() => undefined);
      swdTempSessionActive = false;
      refreshProbeStatus();
      if (suspendedPlotter && startGen === releaseGeneration && plotter?.resumeHardwareProbe) {
        await plotter.resumeHardwareProbe().catch(() => undefined);
      }
    }
  };

  // ==================== 4.9 PR #6：7 大原生视图面板总装接入 ====================

  // ---- 4.9.1 Live Watch Debug 视图 (`mambo.liveWatch`) + LiveWatchEngine（严格复用活动 Web GDB 会话） ----
  const liveWatchEngine = new LiveWatchEngine();

  const releaseLiveWatchTransport = async (): Promise<boolean> => {
    liveWatchEngine.stopPolling();
    return false;
  };

  const syncUiEntriesToLiveWatchEngine = (
    entries: ReadonlyArray<{
      id: string;
      expression: string;
      address?: number;
      type: UiLiveWatchValueType;
    }>
  ): void => {
    const existingById = new Map(liveWatchEngine.listEntries().map(e => [e.id, e]));
    const keepIds = new Set<string>();
    for (const entry of entries) {
      if (entry.address === undefined || !Number.isFinite(entry.address)) continue;
      keepIds.add(entry.id);
      const existing = existingById.get(entry.id);
      if (existing) {
        if (existing.address !== (entry.address >>> 0) || existing.type !== entry.type) {
          liveWatchEngine.updateEntry(entry.id, {
            expression: entry.expression,
            address: entry.address >>> 0,
            type: entry.type,
          });
        }
      } else {
        liveWatchEngine.addEntry({
          id: entry.id,
          expression: entry.expression,
          address: entry.address >>> 0,
          type: entry.type,
        });
      }
    }
    for (const old of liveWatchEngine.listEntries()) {
      if (!keepIds.has(old.id)) {
        liveWatchEngine.removeEntry(old.id);
      }
    }
  };

  const resolveLiveWatchExpr = async (
    expression: string,
    preferredType?: CoreLiveWatchValueType
  ): Promise<{
    expression: string;
    address: number;
    size: number;
    type: CoreLiveWatchValueType;
  }> => {
    const syms = await queryCurrentElfSymbols();
    const resolved = resolveWatchExpression(expression, syms);
    return {
      expression: resolved.expression,
      address: resolved.address >>> 0,
      size: resolved.size,
      type: preferredType ?? resolved.type,
    };
  };

  const liveWatchView = new MamboLiveWatchViewProvider({
    getProbeName: () =>
      debugFactory.getActiveAdapter()?.isActive()
        ? `Web GDB (${state.runner})`
        : '需先启动 Debug (F5)',
    resolveExpression: async (expression, preferredType) => {
      const r = await resolveLiveWatchExpr(expression, preferredType);
      return {
        expression: r.expression,
        address: r.address,
        size: r.size,
        suggestedType: toUiWatchType(r.type),
      };
    },
    listElfSymbols: async () => {
      const syms = await queryCurrentElfSymbols();
      return syms
        .filter((s) => s.type === 'object' || s.section.includes('ram') || s.section.includes('bss') || s.section.includes('data') || s.address >= 0x10000000)
        .slice(0, 400);
    },
    openPlot: async () => {
      const api = await arbiter.ensurePlotterApi();
      if (!api?.openWorkbench || !api.ingestExternalStream) throw new Error('Plotter 接口不可用');
      if ((await api.getStatus?.())?.connected) throw new Error('请先断开 Plotter 的其他数据源');
      await api.openWorkbench({ viewColumn: 'beside', autoConnectRtt: false });
      const encoder = new TextEncoder();
      return (values) => api.ingestExternalStream!(encoder.encode(values.join(',') + '\n'), performance.now());
    },
    pollValues: async (entries, all) => {
      syncUiEntriesToLiveWatchEngine(all);
      if (liveWatchEngine.listEntries().length === 0) {
        return {
          values: entries.map((e) => ({
            id: e.id,
            error: e.address === undefined ? '未解析符号地址（请先执行 West Build）' : undefined,
          })),
          probeName: state.activeProbeLabel ?? state.runner,
          timestamp: Date.now(),
        };
      }
      const gdbTransport = createActiveGdbMemoryTransport();
      if (!gdbTransport) {
        throw new Error('Live Watch 为 Debug 模式专用视图：请先按 F5 启动 Web GDB 调试会话，面板将自动复用调试探针，不再单独抢占 ST-Link / CMSIS-DAP。');
      }
      let blocks = 0;
      const read = gdbTransport.readMemory;
      gdbTransport.readMemory = (address, length) => {
        blocks++;
        return read(address, length);
      };
      const samples = await liveWatchEngine.sampleOnce(gdbTransport, {
        entryIds: new Set(entries.map(e => e.id)),
        // Avoid filling multiple HID reports with holes.
        maxGapBytes: state.runner === 'cmsis-dap' ? 4 : undefined,
        maxClusterBytes: state.runner === 'cmsis-dap' ? 60 : undefined,
      });
      const byId = new Map(samples.map((s) => [s.id, s]));
      return {
        values: entries.map((e) => {
          const s = byId.get(e.id);
          if (!s) {
            return { id: e.id, error: '未解析地址' };
          }
          return {
            id: s.id,
            address: s.address,
            value: s.value,
            formattedValue: s.formatted,
            numericValue: typeof s.value === 'boolean' ? (s.value ? 1 : 0) : Number(s.value),
            rawHex: s.rawHex,
          };
        }),
        blocks,
        probeName: gdbTransport.probeName,
        timestamp: Date.now(),
      };
    },
    writeValue: async (req) => {
      const gate = await arbiter.enforceHardwareWriteGate(
        `通过 Live Watch 写入 MCU SRAM 变量 ${req.expression}`,
        'user'
      );
      if (!gate.allowed) {
        return { ok: false, cancelled: true, message: gate.reason };
      }
      let targetAddr = req.address;
      if (targetAddr === undefined) {
        const resolved = await resolveLiveWatchExpr(req.expression, req.type);
        targetAddr = resolved.address;
      }
      const parsedVal = parseWatchScalarValue(req.value, req.type);
      const existing = liveWatchEngine.listEntries().find((e) => e.id === req.id);
      if (!existing) {
        liveWatchEngine.addEntry({
          id: req.id,
          expression: req.expression,
          address: targetAddr >>> 0,
          type: req.type,
        });
      } else {
        liveWatchEngine.updateEntry(req.id, {
          expression: req.expression,
          address: targetAddr >>> 0,
          type: req.type,
        });
      }
      const execWrite = async (transport: SwdTraceTransport) => {
        const sample = await liveWatchEngine.writeEntryValue(transport, req.id, parsedVal, state.board);
        return {
          ok: true,
          newValue: sample.value,
          formattedValue: sample.formatted,
          message: `已通过 SWD 安全写入并回读验证 ${req.expression} = ${sample.formatted}`,
        };
      };
      const gdbTransport = createActiveGdbMemoryTransport();
      if (!gdbTransport) {
        return {
          ok: false,
          message: 'Live Watch 写入仅在 Web GDB Debug 会话期间可用，请先按 F5 启动调试。',
        };
      }
      return execWrite(gdbTransport);
    },
    onPollingStateChange: (running) => {
      if (!running) {
        void releaseLiveWatchTransport();
      }
    },
  });
  liveWatchViewRef = liveWatchView;
  context.subscriptions.push(liveWatchView);
  context.subscriptions.push(
    vscode.window.registerWebviewViewProvider(MamboLiveWatchViewProvider.viewType, liveWatchView)
  );

  // ---- 4.9.2 Hex Memory 面板（Debug 调试期专用，直接复用活动 Web GDB 会话，绝不单独抢占探针） ----
  let hexMemoryPanel: MamboHexMemoryPanel | undefined;
  const getHexMemoryPanel = (): MamboHexMemoryPanel => {
    if (!hexMemoryPanel) {
      hexMemoryPanel = new MamboHexMemoryPanel({
        getBoard: () => state.board,
        isDebugSessionActive: () => Boolean(debugFactory.getActiveAdapter()?.isActive() || debugSessionActive),
        onReleaseProbe: async () => {
          await releaseAllUsbProbes();
        },
        getPresets: (board) =>
          getBoardMemoryPresets(board ?? state.board).map((p) => ({
            id: p.id,
            label: p.label,
            address: p.address,
            description: p.description,
          })),
        listSymbols: async () => {
          const syms = await queryCurrentElfSymbols();
          return syms.slice(0, 400).map((s) => ({
            name: s.name,
            address: s.address,
            size: s.size,
          }));
        },
        resolveSymbol: async (query) => {
          const syms = await queryCurrentElfSymbols(query);
          const exact = syms.find((s) => s.name === query) ?? syms[0];
          return exact ? { name: exact.name, address: exact.address, size: exact.size } : undefined;
        },
        readMemory: async (address, length) => {
          const gdbTransport = createActiveGdbMemoryTransport();
          if (!gdbTransport) {
            throw new Error(
              'Hex Memory 为 Debug 模式专用功能：请先按 F5 启动 Web GDB 调试会话，面板将自动复用调试通道，不会单独抢占 ST-Link / CMSIS-DAP。'
            );
          }
          const page = await readMemoryPage(gdbTransport, address, length);
          return {
            address: page.baseAddress,
            bytes: page.bytes,
            board: state.board,
            probeName: gdbTransport.probeName,
            timestamp: page.timestampMs,
          };
        },
        writeMemory: async (req) => {
          const gdbTransport = createActiveGdbMemoryTransport();
          if (!gdbTransport) {
            return {
              ok: false,
              message: 'Hex Memory 写入仅在 Web GDB Debug 会话期间可用，请先按 F5 启动调试。',
            };
          }
          const addrHex = `0x${(req.address >>> 0).toString(16).toUpperCase().padStart(8, '0')}`;
          const gate = await arbiter.enforceHardwareWriteGate(
            `通过 Hex Memory 写入目标内存 ${addrHex} (${req.rawBytes.byteLength} B)`,
            'user'
          );
          if (!gate.allowed) {
            return { ok: false, cancelled: true, message: gate.reason };
          }
          const isPeripheralRange = (req.address >>> 0) >= 0x40000000 && (req.address >>> 0) < 0x60000000;
          await writeMemoryBytes(gdbTransport, req.address, req.rawBytes, {
            board: state.board,
            allowPeripheralWrite: isPeripheralRange,
            verify: true,
          });
          return {
            ok: true,
            message: `已通过 Web GDB 调试会话安全写入 ${addrHex} (${req.rawBytes.byteLength} B) 并回读校验通过`,
          };
        },
      });
      hexMemoryPanelRef = hexMemoryPanel;
      context.subscriptions.push(hexMemoryPanel);
    }
    return hexMemoryPanel;
  };
  // 立刻注册 Hex Memory 为下边栏 Debug 专属 WebviewViewProvider（进入 mambo-gdb Debug 时自动在下边栏出现 Tab）
  const hexMemoryBottomView = getHexMemoryPanel();
  hexMemoryBottomView.markViewProviderRegistered();
  if (typeof vscode.window.registerWebviewViewProvider === 'function') {
    context.subscriptions.push(
      vscode.window.registerWebviewViewProvider(MamboHexMemoryPanel.viewType, hexMemoryBottomView, {
        webviewOptions: { retainContextWhenHidden: true },
      })
    );
  }

  // ---- 4.9.2b 下边栏 Debug 专属 RTOS Threads 视图 (`mambo.rtosThreads`) ----
  const rtosThreadsView = new MamboRtosThreadsViewProvider({
    isDebugSessionActive: () => Boolean(debugFactory.getActiveAdapter()?.isActive() || debugSessionActive),
    fetchThreads: async (forceRefresh) => {
      const adapter = debugFactory.getActiveAdapter();
      if (!adapter?.isActive()) return [];
      return adapter.getRtosThreads(forceRefresh);
    },
    inspectMemory: async (addressHex, length) => {
      await getHexMemoryPanel().openPanel({ addressOrSymbol: addressHex, length });
    },
  });
  rtosThreadsViewRef = rtosThreadsView;
  context.subscriptions.push(rtosThreadsView);
  if (typeof vscode.window.registerWebviewViewProvider === 'function') {
    context.subscriptions.push(
      vscode.window.registerWebviewViewProvider(MamboRtosThreadsViewProvider.viewType, rtosThreadsView, {
        webviewOptions: { retainContextWhenHidden: true },
      })
    );
  }

  // ---- 4.9.2c Run & Debug 侧边栏 Cortex Core Registers 视图 (`mambo.registers`) ----
  const registersView = new MamboRegistersViewProvider({
    isDebugSessionActive: () => Boolean(debugFactory.getActiveAdapter()?.isActive() || debugSessionActive),
    readRegisters: async () => {
      const adapter = debugFactory.getActiveAdapter();
      if (!adapter?.isActive()) return [];
      return adapter.readCoreRegistersSnapshot();
    },
    writeRegister: async (name, expression) => {
      const adapter = debugFactory.getActiveAdapter();
      if (!adapter?.isActive() || !adapter.isTargetStopped()) {
        return { ok: false, message: '仅在 Web GDB 停核暂停时允许修改核心寄存器。' };
      }
      const gate = await arbiter.enforceHardwareWriteGate(
        `修改 Cortex-M 核心寄存器 ${name} = ${expression}`,
        'user'
      );
      if (!gate.allowed) {
        return { ok: false, message: gate.reason };
      }
      try {
        await adapter.writeCoreRegister(name, expression);
        return { ok: true, message: `已修改寄存器 ${name} = ${expression}` };
      } catch (err) {
        return { ok: false, message: err instanceof Error ? err.message : String(err) };
      }
    },
  });
  registersViewRef = registersView;
  context.subscriptions.push(registersView);
  if (typeof vscode.window.registerWebviewViewProvider === 'function') {
    context.subscriptions.push(
      vscode.window.registerWebviewViewProvider(MamboRegistersViewProvider.viewType, registersView, {
        webviewOptions: { retainContextWhenHidden: true },
      })
    );
  }

  // ---- 4.9.3 Build Analyzer 面板（懒单例 + previousReport Δ 差值） ----
  let previousCoreBuildReport: CoreBuildAnalysisReport | undefined;
  const runFirmwareBuildAnalysis = (opts?: {
    board?: SupportedBoardId;
    topN?: number;
  }): { coreReport: CoreBuildAnalysisReport; uiReport: UiBuildAnalysisReport } | undefined => {
    const board = opts?.board && isSupportedBoard(opts.board) ? opts.board : state.board;
    const elfBytes = getCurrentElfBytes();
    const mapText = fs.hasFile('build/zephyr/zephyr.map')
      ? fs.readTextFile('build/zephyr/zephyr.map')
      : undefined;
    if (!elfBytes && !mapText) return undefined;

    const stackUsageFiles: Record<string, string> = {};
    for (const [p, text] of fs.getAllTextFiles().entries()) {
      if (p.endsWith('.su')) {
        stackUsageFiles[p] = text;
      }
    }

    const coreReport = analyzeFirmwareBuild({
      board,
      elfBytes,
      mapText,
      stackUsageFiles: Object.keys(stackUsageFiles).length > 0 ? stackUsageFiles : undefined,
      previousReport:
        previousCoreBuildReport && previousCoreBuildReport.board === board
          ? previousCoreBuildReport
          : undefined,
      topSymbolLimit: opts?.topN ?? 100,
    });
    previousCoreBuildReport = coreReport;

    const boardMeta = SUPPORTED_BOARDS[board];
    const uiReport: UiBuildAnalysisReport = {
      app: state.app,
      board,
      boardDisplayName: boardMeta?.displayName ?? board,
      generatedAt: new Date().toISOString(),
      regions: coreReport.regions.map((r) => ({
        name: r.name,
        kind: r.kind,
        usedBytes: r.usedBytes,
        totalBytes: r.sizeBytes,
        deltaBytes: r.deltaBytes,
        baseAddress: r.base,
      })),
      modules: flattenTreemapModules(coreReport.flashTreemap, coreReport.ramTreemap),
      symbols: coreReport.topSymbols.map((s) => {
        const loc = findSymbolSourceLocation(s.name);
        return {
          name: s.name,
          section: s.section,
          region: s.memoryKind,
          modulePath: s.modulePath,
          sizeBytes: s.size,
          deltaBytes: s.deltaBytes,
          address: s.address,
          file: loc?.file,
          line: loc?.line,
        };
      }),
      stacks: coreReport.stackRisks.map((s) => ({
        name: s.name,
        source: s.source === 'runtime+static' ? 'combined' : s.source,
        staticBytes: s.staticFrameBytes,
        runtimeHighWaterBytes: s.runtimeUsedBytes,
        stackSizeBytes: s.runtimeTotalBytes ?? Math.max(s.staticFrameBytes ?? 256, 1024),
        usagePercent: s.runtimePeakPercent,
        note: s.reason,
      })),
    };
    return { coreReport, uiReport };
  };

  let buildAnalyzerPanel: MamboBuildAnalyzerPanel | undefined;
  const getBuildAnalyzerPanel = (): MamboBuildAnalyzerPanel => {
    if (!buildAnalyzerPanel) {
      buildAnalyzerPanel = new MamboBuildAnalyzerPanel({
        analyzeBuild: async () => runFirmwareBuildAnalysis()?.uiReport,
        openLocation: async (file, line) => openWorkspaceLocation(file, line),
      });
      context.subscriptions.push(buildAnalyzerPanel);
    }
    return buildAnalyzerPanel;
  };

  // ---- 4.9.4 Pinout & DTS Inspector 面板（优先 build/zephyr/zephyr.dts，回退 sdk/generated/zephyr.dts） ----
  const runDeviceTreePinoutAnalysis = async (
    targetBoard?: SupportedBoardId
  ): Promise<{ coreReport: CorePinoutAnalysisReport; uiReport: PinoutDtsReport; dtsPath: string } | undefined> => {
    const board = targetBoard && isSupportedBoard(targetBoard) ? targetBoard : state.board;
    let dtsPath = 'build/zephyr/zephyr.dts';
    let dtsText: string | null = fs.hasFile(dtsPath) ? fs.readTextFile(dtsPath) : null;

    if (!dtsText || !dtsText.trim()) {
      await mountOverlayForBoard(board);
      const fallbackPath = 'sdk/generated/zephyr.dts';
      const overlayDts = await zephyrOverlay.readText(fallbackPath).catch(() => null);
      if (overlayDts && overlayDts.trim()) {
        dtsPath = fallbackPath;
        dtsText = overlayDts;
      }
    }

    if (!dtsText || !dtsText.trim()) {
      const sdkMeta = await getCoreAdapter()?.getSdkMetadata?.(board).catch(() => undefined);
      if (sdkMeta?.baselineConfig?.zephyrDts) {
        const metaDts = sdkMeta.baselineConfig.zephyrDts;
        if (metaDts.includes('{') && metaDts.includes('}')) {
          dtsPath = 'sdk/generated/zephyr.dts';
          dtsText = metaDts;
        }
      }
    }

    if (!dtsText || !dtsText.trim()) return undefined;

    // 若当前解析的是预构建基线 sdk/generated/zephyr.dts，自动叠加工作区当前 App 的 overlay 以便实时校验 status="okay" 冲突
    const overlayApplied: string[] = [];
    if (dtsPath !== 'build/zephyr/zephyr.dts') {
      const appPrefix = state.app && state.app !== '.' ? `${normalizeMamboPath(state.app)}/` : '';
      const candidateOverlays = [
        `${appPrefix}app.overlay`,
        `${appPrefix}boards/${board}.overlay`,
        ...(state.extraOverlay
          ? state.extraOverlay
              .split(/[;,]/)
              .map((s) => s.trim())
              .filter(Boolean)
              .map((rel) => (rel.includes('/') ? normalizeMamboPath(rel) : `${appPrefix}${normalizeMamboPath(rel)}`))
          : []),
      ];
      const seenOverlays = new Set<string>();
      for (const ovPath of candidateOverlays) {
        if (seenOverlays.has(ovPath)) continue;
        seenOverlays.add(ovPath);
        if (fs.hasFile(ovPath)) {
          const ovText = fs.readTextFile(ovPath);
          if (ovText && ovText.trim()) {
            dtsText = `${dtsText}\n/* === mambo-ide overlay: ${ovPath} === */\n${ovText}\n`;
            overlayApplied.push(ovPath);
          }
        }
      }
    }

    const stm32PkgIndex = (await getCoreAdapter()?.loadStm32PackageIndex?.().catch(() => null)) as
      | import('../../core/src/stm32-packages.ts').Stm32PackageIndex
      | null
      | undefined;

    const coreReport = analyzeDeviceTreePinout(dtsText, board, {
      packageIndex: stm32PkgIndex,
    });
    const conflictByPin = new Map<string, string[]>();
    const posByPin = new Map<string, string>();
    for (const p of coreReport.pins) {
      if (p.packagePosition) posByPin.set(p.pin.toUpperCase(), p.packagePosition);
    }
    for (const c of coreReport.conflicts) {
      if (c.kind === 'pin-conflict') {
        conflictByPin.set(
          c.resource.toUpperCase(),
          c.participants.map((p) => p.peripheral)
        );
      }
    }
    const dmaConflictKeys = new Set(
      coreReport.conflicts.filter((c) => c.kind === 'dma-conflict').map((c) => c.resource)
    );

    const boardMeta = SUPPORTED_BOARDS[board];
    const pkgSpec = coreReport.packageSpec;
    const uiReport: PinoutDtsReport = {
      board,
      boardDisplayName: boardMeta?.displayName ?? board,
      mcu: coreReport.boardSummary.mcu || boardMeta?.mcu || board,
      packageType: coreReport.boardSummary.packageType,
      packageKind: coreReport.boardSummary.packageKind,
      packageSpec: pkgSpec
        ? {
            id: pkgSpec.id,
            displayName: pkgSpec.displayName,
            kind: pkgSpec.kind,
            nominalPinCount: pkgSpec.nominalPinCount,
            totalPositions: pkgSpec.totalPositions,
            gpioCount: pkgSpec.gpioCount,
            rows: pkgSpec.rows ? [...pkgSpec.rows] : undefined,
            cols: pkgSpec.cols,
            pinsPerSide: pkgSpec.pinsPerSide,
            pins: pkgSpec.pins.map((p) => ({
              pos: p.pos,
              name: p.name,
              gpio: p.gpio,
              kind: p.kind,
            })),
          }
        : undefined,
      overlayApplied: overlayApplied.length > 0 ? overlayApplied : undefined,
      dtsPath,
      pins: coreReport.pins.map((p) => {
        const conflictsWith = conflictByPin.get(p.pin.toUpperCase());
        return {
          pin: p.pin,
          port: p.port,
          pinNumber: p.pinNumber,
          packagePosition: p.packagePosition,
          peripheral: p.peripheral,
          signal: p.signal,
          category: mapCorePinCategory(p.category),
          altFunction: p.sourceRef,
          deviceLabel: p.parentPeripheral,
          status: p.status ?? 'okay',
          conflict: Boolean(conflictsWith),
          conflictWith: conflictsWith?.filter((n) => n !== p.peripheral),
          dtsFile: dtsPath,
          dtsLine: p.line,
        };
      }),
      peripherals: coreReport.peripherals.map((p) => {
        const params: Array<{ key: string; value: string }> = [];
        if (p.frequencyHz !== undefined) {
          params.push({
            key: '频率/波特率',
            value: p.frequencyHz >= 1_000_000 ? `${(p.frequencyHz / 1_000_000).toFixed(2)} MHz` : `${p.frequencyHz} Hz`,
          });
        }
        if (p.interrupts.length > 0) {
          params.push({ key: 'IRQ', value: p.interrupts.join(', ') });
        }
        if (p.compatible.length > 0) {
          params.push({ key: 'compatible', value: p.compatible[0] });
        }
        const hasPinConflict = p.pins.some((pin) => conflictByPin.has(pin.pin.toUpperCase()));
        return {
          id: p.path,
          name: p.displayName,
          category: mapCorePinCategory(p.category),
          targetDevice: p.children.map((c) => c.label || c.name).join(' / ') || undefined,
          summary: p.summary,
          params,
          pins: p.pins.map((x) => x.pin),
          dmaSummary:
            p.dmas.length > 0
              ? p.dmas.map((d) => `${d.controller} S${d.stream}C${d.channel}`).join(', ')
              : undefined,
          status: hasPinConflict
            ? 'conflict'
            : p.status === 'disabled'
              ? 'disabled'
              : p.status === 'implicit-okay'
                ? 'implicit-okay'
                : 'okay',
          dtsFile: dtsPath,
          dtsLine: p.line,
        };
      }),
      dmaAllocations: coreReport.dmas.map((d) => ({
        controller: d.controller,
        stream: `Stream${d.stream}`,
        channel: `Ch${d.channel}`,
        peripheral: d.peripheral,
        direction: d.directionName,
        conflict: dmaConflictKeys.has(`${d.controller} Stream${d.stream}`),
        dtsFile: dtsPath,
        dtsLine: d.line,
      })),
      conflicts: coreReport.conflicts.map((c) => ({
        kind: c.kind,
        pin: c.resource,
        packagePosition: c.kind === 'pin-conflict' ? posByPin.get(c.resource.toUpperCase()) : undefined,
        peripherals: c.participants.map((p) => p.peripheral),
        participants: c.participants.map((p) => ({
          peripheral: p.peripheral,
          signal: p.signal,
          line: p.line,
          status: p.status,
        })),
        reason: c.message,
        dtsFile: dtsPath,
        dtsLine: c.participants[0]?.line,
      })),
    };
    return { coreReport, uiReport, dtsPath };
  };

  let pinoutPanel: MamboPinoutInspectorPanel | undefined;
  const getPinoutPanel = (): MamboPinoutInspectorPanel => {
    if (!pinoutPanel) {
      pinoutPanel = new MamboPinoutInspectorPanel({
        parsePinout: async () => (await runDeviceTreePinoutAnalysis())?.uiReport,
        openDtsLocation: async (file, line) => openWorkspaceLocation(file, line),
      });
      context.subscriptions.push(pinoutPanel);
    }
    return pinoutPanel;
  };

  // ---- 4.9.5 Kconfig Menuconfig 面板（parseKconfigCatalog + applyKconfigEditsToPrjConf + Pyodide 热重生成 + 刷新 LSP） ----
  const loadKconfigCatalogForApp = async (targetApp?: string, targetBoard?: SupportedBoardId) => {
    const appPath = normalizeMamboPath(targetApp || state.app);
    const board = targetBoard && isSupportedBoard(targetBoard) ? targetBoard : state.board;
    const appPrefix = appPath && appPath !== '.' ? `${appPath}/` : '';
    const prjConfPath = `${appPrefix}prj.conf`;
    const appPrjConf = fs.hasFile(prjConfPath) ? fs.readTextFile(prjConfPath) : '';

    await mountOverlayForBoard(board);
    const baselineDotConfigText =
      (await zephyrOverlay.readText('sdk/generated/.config').catch(() => null)) ?? '';
    const dotConfigText = fs.hasFile('build/zephyr/.config')
      ? fs.readTextFile('build/zephyr/.config')
      : baselineDotConfigText || appPrjConf;
    const autoconfH = fs.hasFile('build/zephyr/include/generated/zephyr/autoconf.h')
      ? fs.readTextFile('build/zephyr/include/generated/zephyr/autoconf.h')
      : ((await zephyrOverlay.readText('sdk/generated/zephyr/autoconf.h').catch(() => null)) ?? '');

    const kconfigSources: Record<string, string> = {};
    let kconfigCount = 0;
    for (const [p, text] of fs.getAllTextFiles().entries()) {
      const base = p.split('/').pop() ?? '';
      if ((base === 'Kconfig' || base.startsWith('Kconfig.')) && kconfigCount < 80) {
        kconfigSources[p] = text;
        kconfigCount++;
      }
    }

    const catalog = parseKconfigCatalog({
      dotConfigText,
      autoconfH,
      kconfigSources,
      appPrjConf,
      baselineDotConfigText: baselineDotConfigText || undefined,
    });

    const uiSymbols: KconfigSymbolItem[] = catalog.items.map((item) => {
      const uiType: UiKconfigValueType = item.type === 'tristate' ? 'bool' : item.type;
      return {
        name: item.key,
        prompt: item.prompt,
        type: uiType,
        category: item.category,
        value: item.currentValue,
        defaultValue: item.defaultValue ?? item.baselineValue ?? item.currentValue,
        dependsOn: item.dependsOn,
        dependencyMet: true,
        help: item.help,
      };
    });

    return {
      appPath,
      prjConfPath,
      board,
      catalog,
      uiLoadResult: {
        appPath,
        prjConfPath,
        board,
        categories: catalog.groups.map((g) => g.name),
        symbols: uiSymbols,
      },
    };
  };

  const applyKconfigEditsForApp = async (
    edits: Record<string, KconfigEditValue>,
    targetApp?: string,
    regenerate = true
  ) => {
    const appPath = normalizeMamboPath(targetApp || state.app);
    const appPrefix = appPath && appPath !== '.' ? `${appPath}/` : '';
    const prjConfPath = `${appPrefix}prj.conf`;
    const existingPrjConf = fs.hasFile(prjConfPath) ? fs.readTextFile(prjConfPath) : '';
    const updatedPrjConf = applyKconfigEditsToPrjConf(existingPrjConf, edits);
    await fs.writeTextFile(prjConfPath, updatedPrjConf);

    const startMs = Date.now();
    let engine: 'pyodide' | 'deterministic-merge' = 'deterministic-merge';
    let durationMs = 0;
    let warnings: string[] = [];

    if (regenerate) {
      const core = getCoreAdapter();
      if (core?.regenerateConfigWithPyodide) {
        const appOverlayPath = `${appPrefix}app.overlay`;
        const overlayText = fs.hasFile(appOverlayPath) ? fs.readTextFile(appOverlayPath) : '';
        const regen = await core.regenerateConfigWithPyodide(
          state.board,
          appPath,
          updatedPrjConf,
          overlayText
        );
        engine = regen.engine === 'pyodide-real' ? 'pyodide' : 'deterministic-merge';
        durationMs = regen.durationMs;
        warnings = regen.warnings;
      }
      await indexer.refreshFromBuildOutputs().catch(() => undefined);
    }

    if (durationMs === 0) durationMs = Date.now() - startMs;
    const updatedKeys = Object.keys(edits);
    state.dirtyCount = fs.getDirtyFiles().length;
    sidebarRef?.pushState();

    return {
      ok: true,
      prjConfPath,
      engine,
      durationMs,
      updatedKeys,
      warnings,
      message: `已更新 ${prjConfPath}（${updatedKeys.length} 项）${regenerate ? `并完成热重生成 (${engine}, ${Math.round(durationMs)} ms)` : ''}`,
    };
  };

  let menuconfigPanel: MamboMenuconfigPanel | undefined;
  const getMenuconfigPanel = (): MamboMenuconfigPanel => {
    if (!menuconfigPanel) {
      menuconfigPanel = new MamboMenuconfigPanel({
        loadConfig: async () => (await loadKconfigCatalogForApp()).uiLoadResult,
        applyAndRegenerate: async (changes, appPath) =>
          applyKconfigEditsForApp(changes, appPath, true),
      });
      context.subscriptions.push(menuconfigPanel);
    }
    return menuconfigPanel;
  };

  // ---- 4.9.6 Crash Inspector 面板（SWD 采集 + JSON 离线还原 + Backtrace 直跳源码） ----
  let lastCoreCrashReport: CrashInspectionReport | undefined;

  const toUiCrashReport = (
    report: CrashInspectionReport,
    source: 'swd' | 'json-import' | 'rtt-log'
  ): CrashReportData => {
    const suggestions = Array.from(
      new Set(report.diagnoses.flatMap((d) => d.suggestions).filter(Boolean))
    );
    return {
      capturedAt: new Date().toISOString(),
      board: isSupportedBoard(report.board) ? report.board : state.board,
      app: state.app,
      source,
      faultType: report.faultTitle,
      severity: report.hasFault ? 'critical' : 'warning',
      rootCauseZh: report.diagnoses[0]?.explanation ?? report.summary,
      suggestions:
        suggestions.length > 0
          ? suggestions
          : ['请结合 Backtrace 调用栈与寄存器状态排查触发异常的源码行。'],
      faultRegisters: {
        cfsr: report.registers.cfsr,
        hfsr: report.registers.hfsr,
        dfsr: report.registers.dfsr,
        mmfar: report.registers.mmfar,
        bfar: report.registers.bfar,
        shcsr: report.registers.shcsr,
      },
      coreRegisters: {
        ...report.coreRegs,
        ...(report.exceptionFrame
          ? {
              pc: report.exceptionFrame.pc,
              lr: report.exceptionFrame.lr,
              sp: report.exceptionFrame.callerSp,
              xpsr: report.exceptionFrame.xpsr,
              r0: report.exceptionFrame.r0,
              r1: report.exceptionFrame.r1,
              r2: report.exceptionFrame.r2,
              r3: report.exceptionFrame.r3,
              r12: report.exceptionFrame.r12,
            }
          : {}),
      },
      backtrace: report.backtrace.map((f) => {
        const loc = findSymbolSourceLocation(f.symbol);
        return {
          index: f.frameIndex,
          address: f.address,
          addressHex: f.addressHex,
          symbol: f.symbol,
          offset: f.offset,
          file: loc?.file,
          line: loc?.line,
          sourcePreview: f.sourceHint,
        };
      }),
    };
  };

  const inspectOfflineCrashJson = (jsonText: string): CrashReportData => {
    const parsed = JSON.parse(jsonText) as Record<string, unknown>;
    const reproSub =
      (parsed.reproSnapshot as Record<string, unknown> | undefined) ??
      (parsed.crashSnapshot as Record<string, unknown> | undefined) ??
      parsed;
    const regsRaw =
      (reproSub.registers as Record<string, unknown> | undefined) ??
      (reproSub.faultRegisters as Record<string, unknown> | undefined) ??
      reproSub;
    const coreRegsRaw =
      (reproSub.coreRegs as Record<string, unknown> | undefined) ??
      (reproSub.coreRegisters as Record<string, unknown> | undefined);

    const stackBase64 = typeof reproSub.stackBase64 === 'string' ? reproSub.stackBase64 : undefined;
    const snapshot: CrashRegisterSnapshot = {
      cfsr: Number(regsRaw.cfsr ?? 0) >>> 0,
      hfsr: Number(regsRaw.hfsr ?? 0) >>> 0,
      dfsr: regsRaw.dfsr !== undefined ? Number(regsRaw.dfsr) >>> 0 : undefined,
      mmfar: regsRaw.mmfar !== undefined ? Number(regsRaw.mmfar) >>> 0 : undefined,
      bfar: regsRaw.bfar !== undefined ? Number(regsRaw.bfar) >>> 0 : undefined,
      afsr: regsRaw.afsr !== undefined ? Number(regsRaw.afsr) >>> 0 : undefined,
      shcsr: regsRaw.shcsr !== undefined ? Number(regsRaw.shcsr) >>> 0 : undefined,
      icsr: regsRaw.icsr !== undefined ? Number(regsRaw.icsr) >>> 0 : undefined,
      coreRegs: coreRegsRaw
        ? (coreRegsRaw as CrashRegisterSnapshot['coreRegs'])
        : regsRaw.pc !== undefined || regsRaw.lr !== undefined || regsRaw.sp !== undefined
          ? {
              pc: regsRaw.pc !== undefined ? Number(regsRaw.pc) >>> 0 : undefined,
              lr: regsRaw.lr !== undefined ? Number(regsRaw.lr) >>> 0 : undefined,
              sp: regsRaw.sp !== undefined ? Number(regsRaw.sp) >>> 0 : undefined,
            }
          : undefined,
      stackAddress:
        reproSub.stackAddress !== undefined ? Number(reproSub.stackAddress) >>> 0 : undefined,
      stackBytes: stackBase64 ? decodeBase64ToBytes(stackBase64) : undefined,
    };

    const board =
      typeof reproSub.board === 'string' && reproSub.board.trim()
        ? reproSub.board.trim()
        : typeof parsed.board === 'string' && parsed.board.trim()
          ? parsed.board.trim()
          : state.board;

    const coreReport = inspectCortexMCrashOffline({
      board,
      snapshot,
      elfBytes: getCurrentElfBytes(),
    });
    lastCoreCrashReport = coreReport;
    return toUiCrashReport(coreReport, 'json-import');
  };

  let crashInspectorPanel: MamboCrashInspectorPanel | undefined;
  const getCrashInspectorPanel = (): MamboCrashInspectorPanel => {
    if (!crashInspectorPanel) {
      crashInspectorPanel = new MamboCrashInspectorPanel({
        captureHardwareCrash: async () => {
          const syncRes = await ensureTargetFirmwareSynced({
            app: state.app,
            board: state.board,
            toolLabel: 'Crash Inspector 硬件故障抓取',
            protectCrashContext: true,
          });
          if (!syncRes.proceed) {
            throw new Error('已取消抓取硬件故障现场。');
          }
          const core = getCoreAdapter();
          const swdSpeedKhz = state.swdSpeedKhz > 0 ? state.swdSpeedKhz : undefined;
          const gdbTransport = createActiveGdbMemoryTransport();
          let coreReport: CrashInspectionReport;
          if (gdbTransport) {
            coreReport = await inspectCortexMCrash({
              board: state.board,
              transport: gdbTransport,
              elfBytes: getCurrentElfBytes(),
            });
          } else if (core?.inspectCrash) {
            const startGen = releaseGeneration;
            const plotter = arbiter.getPlotterApi();
            let suspendedPlotter = false;
            if (plotter?.suspendHardwareProbe && (await isPlotterHardwareConnected())) {
              await plotter.suspendHardwareProbe().catch(() => undefined);
              suspendedPlotter = true;
            }
            try {
              coreReport = await core.inspectCrash(state.runner, state.board, swdSpeedKhz);
            } finally {
              if (suspendedPlotter && startGen === releaseGeneration && plotter?.resumeHardwareProbe) {
                await plotter.resumeHardwareProbe().catch(() => undefined);
              }
            }
          } else {
            coreReport = await withTemporarySwdTransport(state.runner, state.board, async (transport) =>
              inspectCortexMCrash({
                board: state.board,
                transport,
                elfBytes: getCurrentElfBytes(),
              })
            );
          }
          lastCoreCrashReport = coreReport;
          return toUiCrashReport(coreReport, 'swd');
        },
        parseImportedSnapshot: (jsonText) => inspectOfflineCrashJson(jsonText),
        openSourceLocation: async (file, line) => openWorkspaceLocation(file, line),
      });
      context.subscriptions.push(crashInspectorPanel);
    }
    return crashInspectorPanel;
  };

  // ---- 4.9.7 Target Console 面板（TargetConsoleBuffer + Plotter 零抢占协同 + 非停核 SWD RTT） ----
  const targetConsoleBuffer = new TargetConsoleBuffer();
  let consoleRttTransport: SwdTraceTransport | null = null;
  let consoleRttAddr: number | null = null;
  let consoleRttTimer: ReturnType<typeof setInterval> | null = null;
  let consoleRttPollInFlight = false;
  let targetConsolePanel: MamboTargetConsolePanel | undefined;

  const disconnectConsoleRtt = async (): Promise<boolean> => {
    const hadSession = Boolean(consoleRttTransport || consoleRttTimer);
    if (consoleRttTimer) {
      clearInterval(consoleRttTimer);
      consoleRttTimer = null;
    }
    consoleRttAddr = null;
    consoleRttPollInFlight = false;
    if (consoleRttTransport) {
      const t = consoleRttTransport;
      consoleRttTransport = null;
      await t.close().catch(() => undefined);
    }
    if (consoleRttActive) {
      consoleRttActive = false;
      refreshProbeStatus();
    }
    return hadSession;
  };

  const mapConsoleLevel = (lvl: string): UiTargetLogLevel => {
    const up = lvl.toUpperCase();
    if (up === 'ERR' || up === 'WRN' || up === 'INF' || up === 'DBG') return up;
    return 'RAW';
  };

  const getTargetConsolePanel = (): MamboTargetConsolePanel => {
    if (!targetConsolePanel) {
      targetConsolePanel = new MamboTargetConsolePanel({
        getPlotterStatus: async () => ({
          connected: await isPlotterHardwareConnected(),
          mode: 'rtt',
          probeName: state.activeProbeLabel ?? state.runner,
        }),
        focusPlotterTerminal: async () => {
          const terminals = (vscode.window as { terminals?: readonly vscode.Terminal[] }).terminals;
          const existing = Array.isArray(terminals)
            ? terminals.find((t) => /ares.*stream|rtt/i.test(t.name))
            : undefined;
          if (existing) {
            existing.show(false);
            return;
          }
          await runAction('openPlotter');
        },
        connectRtt: async () => {
          if (await isPlotterHardwareConnected()) {
            return {
              ok: false,
              message: '检测到 ARES Plotter 已占用 USB 探针，请使用「切换/聚焦 ARES Stream Terminal」。',
            };
          }
          const syncRes = await ensureTargetFirmwareSynced({
            app: state.app,
            board: state.board,
            toolLabel: 'Target Console (SWD RTT)',
          });
          if (!syncRes.proceed) {
            return { ok: false, message: '已取消连接 SWD RTT：未确认板内固件与当前 ELF 一致。' };
          }
          const core = getCoreAdapter();
          if (!core?.openSwdTraceTransport) {
            return { ok: false, message: '当前运行时未启用 @mambo/core SWD RTT 传输驱动。' };
          }
          const rttSyms = await queryCurrentElfSymbols('_SEGGER_RTT');
          const rttSym = rttSyms.find((s) => s.name === '_SEGGER_RTT') ?? rttSyms[0];
          if (!rttSym) {
            return {
              ok: false,
              message: '未在 zephyr.elf 中找到 _SEGGER_RTT 符号，请先构建带 RTT 控制台的固件。',
            };
          }
          await disconnectConsoleRtt();
          const swdSpeedKhz = state.swdSpeedKhz > 0 ? state.swdSpeedKhz : undefined;
          const transport = await core.openSwdTraceTransport(state.runner, state.board, swdSpeedKhz);
          consoleRttTransport = transport;
          consoleRttAddr = rttSym.address >>> 0;
          consoleRttActive = true;
          updateProbeStatusBar('rtt', `Target Console 正在通过 ${transport.probeName} 读取 RTT 日志。`, state.runner);
          consoleRttTimer = setInterval(() => {
            if (!consoleRttTransport || consoleRttAddr === null || consoleRttPollInFlight) return;
            consoleRttPollInFlight = true;
            void targetConsoleBuffer
              .pollFromRtt(consoleRttTransport, consoleRttAddr)
              .then((entries) => {
                for (const entry of entries) {
                  targetConsolePanel?.appendLine({
                    timestampMs: entry.hostTimestampMs,
                    level: mapConsoleLevel(entry.level),
                    module: entry.module,
                    spans: entry.spans,
                    rawText: entry.plainText,
                  });
                }
              })
              .catch(() => {
                void targetConsolePanel?.disconnectRtt();
              })
              .finally(() => {
                consoleRttPollInFlight = false;
              });
          }, 120);
          return {
            ok: true,
            probeName: transport.probeName,
            message: `已建立非停核 SWD RTT 连接 (${transport.probeName}, _SEGGER_RTT @ ${rttSym.addressHex})`,
          };
        },
        disconnectRtt: async () => {
          await disconnectConsoleRtt();
        },
        sendCommand: async (command) => {
          if (consoleRttTransport && consoleRttAddr !== null) {
            const written = await targetConsoleBuffer.sendCommandToRtt(
              consoleRttTransport,
              consoleRttAddr,
              command
            );
            return {
              ok: written > 0,
              message: written > 0 ? undefined : 'RTT Down 通道缓冲区已满，未写入任何字节',
            };
          }
          const core = getCoreAdapter();
          if (core?.targetIo) {
            const res = await core.targetIo('write', `${command}\n`, getCurrentElfBytes());
            if (res.output) {
              for (const line of res.output.split(/\r?\n/).filter(Boolean)) {
                targetConsolePanel?.appendRawText(line);
              }
            }
            return { ok: true };
          }
          return {
            ok: false,
            message: '请先点击「连接 SWD RTT」或使用「切换/聚焦 ARES Stream Terminal」。',
          };
        },
      });
      context.subscriptions.push(targetConsolePanel);
    }
    return targetConsolePanel;
  };

  releaseAuxSwdProbesRef = async (): Promise<string[]> => {
    const notes: string[] = [];
    if (liveWatchView.isPolling()) {
      liveWatchView.stopPolling();
      notes.push('已停止 Live Watch 轮询');
    }
    if (hexMemoryPanelRef) {
      hexMemoryPanelRef.stopAutoTrack();
      notes.push('已停止 Hex Memory 自动追踪');
    }
    if (await releaseLiveWatchTransport()) {
      notes.push('已释放 Live Watch SWD 探针');
    }
    if (await disconnectConsoleRtt()) {
      notes.push('已断开 Target Console RTT 探针');
    }
    return notes;
  };

  activeCleanup = async () => {
    await releaseAuxSwdProbesRef?.();
  };

  // ==================== 4.10 PR #7：多探针管理 + 可复现现场包 + PWA 离线预缓存 ====================

  const selectProbeInteractive = async (): Promise<void> => {
    const detected = (await getCoreAdapter()?.listConnectedProbes?.().catch(() => [])) ?? [];
    probeRegistry.upsertDetectedProbes(detected);
    await persistAndSyncProbes();

    const probes = probeRegistry.listProbes();
    const activeIds = new Set<string>(
      [
        probeRegistry.getActiveProbe('stlink')?.id,
        probeRegistry.getActiveProbe('cmsis-dap')?.id,
      ].filter((id): id is string => Boolean(id))
    );

    type ProbePickItem = vscode.QuickPickItem & {
      action: 'select' | 'alias' | 'authorize';
      probeId?: string;
      probeKind?: ProbeKind;
    };

    const items: ProbePickItem[] = probes.map((p) => ({
      label: `${p.online ? '$(plug)' : '$(circle-slash)'} ${formatProbeLabel(p)}${activeIds.has(p.id) ? ' [当前]' : ''}`,
      description: `${p.kind} · ${p.online ? '在线' : '离线记忆'}`,
      detail: `ID: ${p.id}`,
      action: 'select',
      probeId: p.id,
      probeKind: p.kind,
    }));

    if (probes.length > 0) {
      items.push({
        label: '$(edit) 绑定 / 编辑探针别名',
        description: '为已记忆探针设置易识别名称（如 云台-STLink / 底盘-DAP）',
        action: 'alias',
      });
    }
    items.push({
      label: '$(add) 授权新的 WebUSB / WebHID 调试探针',
      description: '弹出浏览器硬件设备授权对话框以发现新探针',
      action: 'authorize',
    });

    const picked = await vscode.window.showQuickPick(items, {
      placeHolder: `选择或管理调试探针（当前: ${state.activeProbeLabel ?? '自动'}）`,
    });
    if (!picked) return;

    if (picked.action === 'select' && picked.probeId && picked.probeKind) {
      const selected = probeRegistry.selectActiveProbe(picked.probeKind, picked.probeId);
      state.runner = picked.probeKind;
      await persistAndSyncProbes();
      void vscode.window.showInformationMessage(`已切换当前探针：${formatProbeLabel(selected)}`);
      return;
    }

    if (picked.action === 'alias') {
      const targetPick = await vscode.window.showQuickPick(
        probes.map((p) => ({
          label: formatProbeLabel(p),
          description: `${p.kind} · ${p.online ? '在线' : '离线'}`,
          probeId: p.id,
          currentAlias: p.alias ?? '',
        })),
        { placeHolder: '选择要设置别名的调试探针' }
      );
      if (!targetPick) return;
      const newAlias = await vscode.window.showInputBox({
        prompt: '输入探针别名（留空则清除别名）',
        placeHolder: '例如: 云台-STLink 或 底盘-DAP',
        value: targetPick.currentAlias,
      });
      if (newAlias === undefined) return;
      const updated = probeRegistry.setAlias(targetPick.probeId, newAlias);
      await persistAndSyncProbes();
      if (updated) {
        void vscode.window.showInformationMessage(`已更新探针别名：${formatProbeLabel(updated)}`);
      }
      return;
    }

    if (picked.action === 'authorize') {
      const nav = (globalThis as {
        navigator?: {
          usb?: { requestDevice?(opts: { filters: Array<{ vendorId: number }> }): Promise<unknown> };
          hid?: { requestDevice?(opts: { filters: Array<{ vendorId: number }> }): Promise<unknown[]> };
        };
      }).navigator;
      try {
        if (state.runner === 'cmsis-dap' && typeof nav?.hid?.requestDevice === 'function') {
          await nav.hid.requestDevice({ filters: [{ vendorId: 0x0d28 }, { vendorId: 0xc251 }] });
        } else if (typeof nav?.usb?.requestDevice === 'function') {
          await nav.usb.requestDevice({ filters: [{ vendorId: 0x0483 }] });
        } else {
          void vscode.window.showInformationMessage(
            '请在浏览器环境中通过点击按钮或执行 West Flash 完成 WebUSB/WebHID 探针授权。'
          );
          return;
        }
        const refreshed = (await getCoreAdapter()?.listConnectedProbes?.().catch(() => [])) ?? [];
        probeRegistry.upsertDetectedProbes(refreshed);
        await persistAndSyncProbes();
        void vscode.window.showInformationMessage(`已完成探针授权，当前已识别 ${probeRegistry.listProbes().length} 台探针。`);
      } catch (err) {
        void vscode.window.showWarningMessage(
          `授权新探针未完成：${err instanceof Error ? err.message : String(err)}`
        );
      }
    }
  };

  const buildReproBundlePayload = async (opts?: {
    title?: string;
    notes?: string;
    includeTrace?: boolean;
  }) => {
    const unifiedDiff = fs.exportUnifiedDiff();
    const crashSnapshot: ReproCrashSnapshot | undefined = lastCoreCrashReport
      ? {
          cfsr: lastCoreCrashReport.registers.cfsr,
          hfsr: lastCoreCrashReport.registers.hfsr,
          mmfar: lastCoreCrashReport.registers.mmfar,
          bfar: lastCoreCrashReport.registers.bfar,
          pc: lastCoreCrashReport.exceptionFrame?.pc ?? lastCoreCrashReport.coreRegs?.pc,
          lr: lastCoreCrashReport.exceptionFrame?.lr ?? lastCoreCrashReport.coreRegs?.lr,
          sp: lastCoreCrashReport.exceptionFrame?.callerSp ?? lastCoreCrashReport.coreRegs?.sp,
          summary: lastCoreCrashReport.summary,
          decodedFlags: lastCoreCrashReport.baseFaultReport?.decodedFlags ?? [],
        }
      : undefined;

    const created = await createReproBundle({
      title: opts?.title?.trim() || `${state.app} (${state.board}) 复现现场`,
      notes: opts?.notes,
      board: state.board,
      app: state.app,
      runner: state.runner,
      buildOptions: {
        pristine: state.pristine,
        overlayFiles: state.extraOverlay.trim() ? [state.extraOverlay.trim()] : undefined,
        swdSpeedKhz: state.swdSpeedKhz > 0 ? state.swdSpeedKhz : undefined,
      },
      unifiedDiff,
      crashSnapshot,
    });
    const summary = summarizeReproBundle(created.bundle);
    const urlEncode = await encodeReproToUrlParam(created.bundle);
    return { ...created, summary, urlEncode };
  };

  const buildShareableReproLink = (queryString: string): string => {
    if (hostOriginHref) {
      try {
        const u = new URL(hostOriginHref);
        const paramVal = new URLSearchParams(queryString.replace(/^\?/, '')).get('repro');
        if (paramVal) {
          u.searchParams.set('repro', paramVal);
          return u.toString();
        }
      } catch {
        // 回退返回相对 queryString
      }
    }
    return queryString;
  };

  const previewAndApplyReproInput = async (rawInput: string): Promise<boolean> => {
    const trimmed = rawInput.trim();
    if (!trimmed) return false;

    const isUrlToken =
      trimmed.startsWith('http://') ||
      trimmed.startsWith('https://') ||
      trimmed.startsWith('?') ||
      trimmed.includes('repro=') ||
      trimmed.startsWith('gz1.') ||
      trimmed.startsWith('raw1.');

    const verifyRes = isUrlToken
      ? await decodeReproFromUrlParam(trimmed)
      : await parseAndVerifyReproBundle(trimmed);

    if (!verifyRes.ok || !verifyRes.bundle || !verifyRes.summary) {
      void vscode.window.showErrorMessage(
        `可复现现场包校验失败：${verifyRes.error ?? '格式无效或 SHA-256 不匹配'}`
      );
      return false;
    }

    const { bundle, summary } = verifyRes;
    const filesPreview =
      summary.files.length > 0
        ? summary.files
            .slice(0, 6)
            .map((f) => `${f.path} (+${f.additions}/-${f.deletions})`)
            .join('、')
        : '无代码补丁（仅切换板卡/应用/诊断快照）';

    const confirmBtn = '确认还原现场';
    const choice = await vscode.window.showInformationMessage(
      `即将还原可复现现场「${summary.title}」\n板卡: ${summary.board} | 应用: ${summary.app}\n涉及 ${summary.fileCount} 个文件（+${summary.totalAdditions} / -${summary.totalDeletions} 行）：${filesPreview}\nSHA-256: ${bundle.checksumSha256.slice(0, 12)}...${summary.hasCrashSnapshot ? ' | 含崩溃快照' : ''}`,
      { modal: true },
      confirmBtn
    );
    if (choice !== confirmBtn) return false;

    if (bundle.unifiedDiff.trim()) {
      const applyRes = await fs.applyUnifiedDiff(bundle.unifiedDiff);
      if (applyRes.rejectedHunks.length > 0) {
        void vscode.window.showWarningMessage(
          `已还原 ${applyRes.appliedFiles.length} 个文件，另有 ${applyRes.rejectedHunks.length} 处 Diff Hunk 未能自动应用。`
        );
      }
    }

    if (isSupportedBoard(bundle.board) && bundle.board !== state.board) {
      state.board = bundle.board;
      void svdView.loadForBoard(bundle.board);
      void mountOverlayForBoard(bundle.board);
    }
    if (bundle.app) {
      state.app = normalizeMamboPath(bundle.app);
    }
    if (bundle.runner === 'stlink' || bundle.runner === 'cmsis-dap') {
      state.runner = bundle.runner;
      syncProbeSelectionToAdapterAndState();
    }
    if (bundle.crashSnapshot) {
      const offlineReport = inspectCortexMCrashOffline({
        board: state.board,
        snapshot: {
          cfsr: bundle.crashSnapshot.cfsr ?? 0,
          hfsr: bundle.crashSnapshot.hfsr ?? 0,
          mmfar: bundle.crashSnapshot.mmfar,
          bfar: bundle.crashSnapshot.bfar,
          coreRegs: {
            pc: bundle.crashSnapshot.pc,
            lr: bundle.crashSnapshot.lr,
            sp: bundle.crashSnapshot.sp,
          },
        },
        elfBytes: getCurrentElfBytes(),
      });
      lastCoreCrashReport = offlineReport;
      crashInspectorPanel?.setReport(toUiCrashReport(offlineReport, 'json-import'));
    }

    syncWorkspaceState();
    void vscode.window.showInformationMessage(
      `已成功还原现场「${summary.title}」（${state.board} / ${state.app}）`
    );
    return true;
  };
  previewAndApplyReproRef = previewAndApplyReproInput;

  // 若初始 URL 深链直接带 ?repro=，立即触发预览确认
  if (deepLink.repro) {
    void applyDeepLinkIfNeeded(deepLink);
  }

  // PR #7：启动异步拉取顶层宿主 URL 查询串与 PWA 离线就绪状态
  void requestHostBridgeState()
    .then((hostState) => {
      if (!hostState) return;
      hostOriginHref = hostState.href || '';
      state.offlineReady = Boolean(hostState.offlineReady);
      sidebarRef?.pushState();
      if (hostState.search) {
        const topDeepLink = parseDeepLinkParams(hostState.search);
        void applyDeepLinkIfNeeded(topDeepLink);
      }
    })
    .catch(() => undefined);

  const triggerPwaPrecache = async (): Promise<void> => {
    if (typeof BroadcastChannel !== 'function') {
      void vscode.window.showWarningMessage(
        '当前宿主环境不支持 BroadcastChannel / PWA Service Worker 离线预缓存。'
      );
      return;
    }
    const id = `pwa-precache-${Date.now()}-${Math.random().toString(36).slice(2, 8)}`;
    const result = await new Promise<{
      ok: boolean;
      done?: number;
      total?: number;
      cached?: number;
      failed?: number;
      error?: string;
    }>((resolve) => {
      let ch: BroadcastChannel | null = null;
      let settled = false;
      const finish = (payload: {
        ok: boolean;
        done?: number;
        total?: number;
        cached?: number;
        failed?: number;
        error?: string;
      }) => {
        if (settled) return;
        settled = true;
        clearTimeout(timer);
        try {
          ch?.close();
        } catch {
          // ignore
        }
        resolve(payload);
      };
      const timer = setTimeout(
        () => finish({ ok: false, error: '等待宿主 PWA Service Worker 响应超时（请确认已在 HTTPS/localhost 页面中打开）。' }),
        180_000
      );
      try {
        ch = new BroadcastChannel('mambo-hw-bridge');
        ch.onmessage = (ev: MessageEvent<Record<string, unknown>>) => {
          const msg = ev.data;
          if (!msg || msg.id !== id || msg.type !== 'host.pwaPrecacheResult') return;
          finish({
            ok: Boolean(msg.ok),
            done: typeof msg.done === 'number' ? msg.done : undefined,
            total: typeof msg.total === 'number' ? msg.total : undefined,
            cached: typeof msg.cached === 'number' ? msg.cached : undefined,
            failed: typeof msg.failed === 'number' ? msg.failed : undefined,
            error: typeof msg.error === 'string' ? msg.error : undefined,
          });
        };
        ch.postMessage({ type: 'host.pwaPrecache', id });
      } catch (err) {
        finish({ ok: false, error: err instanceof Error ? err.message : String(err) });
      }
    });

    if (result.ok) {
      state.offlineReady = true;
      sidebarRef?.pushState();
      void vscode.window.showInformationMessage(
        `赛场纯离线 PWA 预缓存已完成（已缓存 ${result.cached ?? result.done ?? 0}/${result.total ?? 0} 项核心资产），断网后可直接编译与烧录。`
      );
    } else {
      void vscode.window.showWarningMessage(
        `离线 PWA 预缓存未完成：${result.error ?? '未知错误'}`
      );
    }
  };

  // ==================== PR #5 辅助：SDK Override 与 .clang-format 命令实现 ====================

  const resolveSdkTargetPath = (rawArg?: unknown): string | undefined => {
    if (typeof rawArg === 'string' && rawArg.trim()) {
      return normalizeMamboPath(rawArg);
    }
    if (rawArg && typeof rawArg === 'object' && 'path' in rawArg) {
      const uriLike = rawArg as { scheme?: string; path?: string };
      if (!uriLike.scheme || uriLike.scheme === MAMBO_FS_SCHEME) {
        return normalizeMamboPath(String(uriLike.path ?? ''));
      }
    }
    const activeUri = vscode.window.activeTextEditor?.document?.uri;
    if (activeUri && activeUri.scheme === MAMBO_FS_SCHEME) {
      return normalizeMamboPath(activeUri.path);
    }
    return undefined;
  };

  const formatWorkspaceFileOrActive = async (targetPath?: string): Promise<string> => {
    if (targetPath) {
      const norm = normalizeMamboPath(targetPath);
      if (!fs.hasFile(norm)) {
        throw new Error(`工作区文件不存在: ${norm}`);
      }
      const original = fs.readTextFile(norm);
      const res = await indexer.formatCode(original, norm);
      if (res.changed) {
        await fs.writeTextFile(norm, res.formatted);
        return `[format] 已使用 ${res.engine} 格式化 ${norm}`;
      }
      return `[format] ${norm} 已符合 .clang-format 规范 (${res.engine})，无需修改`;
    }
    const editor = vscode.window.activeTextEditor;
    if (!editor) {
      void vscode.window.showInformationMessage('请先打开要格式化的 C/C++ 文件。');
      return '[format] 当前无活动编辑器文件。';
    }
    const res = await indexer.formatDocument(editor.document);
    if (res.changed && res.edits.length > 0) {
      if (typeof editor.edit === 'function') {
        await editor.edit((eb) => {
          for (const e of res.edits) {
            eb.replace(e.range, e.newText);
          }
        });
      } else if (editor.document.uri.scheme === MAMBO_FS_SCHEME) {
        await fs.writeTextFile(normalizeMamboPath(editor.document.uri.path), res.formatted);
      }
      const msg = `已使用 .clang-format (${res.engine}) 格式化当前文件。`;
      void vscode.window.showInformationMessage(msg);
      return msg;
    }
    const msg = `当前文件已符合 .clang-format 规范 (${res.engine})。`;
    void vscode.window.showInformationMessage(msg);
    return msg;
  };

  // 5. 左侧 WebviewView (`mambo.sidebar`)
  const sidebar = new MamboSidebarViewProvider({
    getState: () => ({
      ...state,
      workspaceMode: fs.getWorkspaceMode(),
      dirtyCount: fs.getDirtyFiles().length,
      sdkOverrideCount: fs.listSdkOverrides().length,
    }),
    onStateChange: (partial) => {
      const prevBoard = state.board;
      const prevRunner = state.runner;
      Object.assign(state, partial);
      if (partial.authMode) {
        arbiter.setAuthMode(partial.authMode);
      }
      if (partial.board && partial.board !== prevBoard) {
        void svdView.loadForBoard(partial.board);
        void mountOverlayForBoard(partial.board);
      }
      if (partial.runner && partial.runner !== prevRunner) {
        syncProbeSelectionToAdapterAndState();
      }
    },
    onAction: runAction,
  });
  sidebarRef = sidebar;
  context.subscriptions.push(
    vscode.window.registerWebviewViewProvider(MamboSidebarViewProvider.viewType, sidebar)
  );

  // 6. 注册全部命令（38 个命令全量覆盖 package.json#contributes.commands）
  const commands: Array<[string, (...args: unknown[]) => Promise<void>]> = [
    ['mambo.build', () => runAction('build')],
    ['mambo.flash', () => runAction('flash')],
    ['mambo.buildAndFlash', () => runAction('buildAndFlash')],
    ['mambo.openPlotter', () => runAction('openPlotter')],
    ['mambo.faultDump', () => runAction('faultDump')],
    ['mambo.precommit', () => runAction('precommit')],
    ['mambo.createPr', () => runAction('createPr')],
    ['mambo.openLocalFolder', () => runAction('openLocalFolder')],
    ['mambo.exportPatch', () => runAction('exportPatch')],
    ['mambo.debug', () => runAction('debug')],
    ['mambo.openPerfettoTrace', () => perfettoView.openPanel({ app: state.app })],
    [
      'mambo.startPerfettoCapture',
      async () => {
        await perfettoView.openPanel({ app: state.app });
        await perfettoView.startCapture({ app: state.app });
      },
    ],
    ['mambo.importTraceFile', () => perfettoView.importTraceFile()],
    ['mambo.overlayPlotterCsv', () => perfettoView.overlayPlotterCsv()],
    ['mambo.releaseUsb', async () => {
      const probeState = await inspectOpenedWebProbes();
      const statusDesc = debugSessionActive
        ? `当前状态：Web GDB 正在占用 (${state.runner})`
        : tracingSessionActive
          ? `当前状态：Perfetto 正在采集 (${state.runner})`
          : probeState.openedNames.length > 0
            ? `当前状态：检测到打开的句柄 (${probeState.openedNames.join(', ')})`
            : `当前状态：USB 探针已释放 / 空闲（已授权设备 ${probeState.authorizedCount} 台，0 个打开句柄）`;
      const pick = await vscode.window.showQuickPick(
        [
          {
            label: '$(plug) 立即释放全部 USB 调试探针',
            description: '停止调试/Perfetto 采集/暂停 RTT 并关闭所有 WebUSB/WebHID 句柄',
            action: 'release',
          },
          {
            label: '$(debug-alt) 启动 Web GDB 硬件调试 (F5)',
            description: `${state.board} / ${state.runner}`,
            action: 'debug',
          },
          {
            label: '$(pulse) 打开 Perfetto 实时追踪',
            description: `${state.board} / ${state.runner}`,
            action: 'trace',
          },
          {
            label: '$(info) 仅刷新状态',
            description: statusDesc,
            action: 'status',
          },
        ],
        { placeHolder: statusDesc }
      );
      if (!pick) return;
      if (pick.action === 'release') {
        const msg = await releaseAllUsbProbes();
        void vscode.window.showInformationMessage(msg);
      } else if (pick.action === 'debug') {
        await runAction('debug');
      } else if (pick.action === 'trace') {
        await perfettoView.openPanel({ app: state.app });
      } else {
        const latest = await inspectOpenedWebProbes();
        const nextMode = debugSessionActive
          ? 'debugging'
          : tracingSessionActive
            ? 'tracing'
            : latest.openedNames.length > 0
              ? 'debugging'
              : 'released';
        updateProbeStatusBar(nextMode);
        void vscode.window.showInformationMessage(
          debugSessionActive || tracingSessionActive || latest.openedNames.length > 0
            ? `USB 探针正在被占用：${latest.openedNames.join(', ') || (tracingSessionActive ? 'Perfetto Trace' : 'Web GDB')}`
            : `USB 探针已彻底释放（0 个打开的 WebUSB/WebHID 句柄，本地工具和其他网页可直接连接）。`
        );
      }
    }],
    ['mambo.clearAssetCache', async () => {
      const confirmBtn = '确认清理缓存';
      const choice = await vscode.window.showWarningMessage(
        '将清理浏览器本地持久化的 Wasm 编译器、Board SDK 与 GDB 资产缓存（不会删除工作区代码修改），下次编译或调试时将重新拉取。是否继续？',
        { modal: true },
        confirmBtn
      );
      if (choice !== confirmBtn) return;
      const core = getCoreAdapter();
      if (!core?.clearAssetCache) {
        void vscode.window.showWarningMessage('当前运行时未提供本地工具链缓存清理能力。');
        return;
      }
      const res = await core.clearAssetCache();
      const details = [
        `Cache API: ${res.cacheDeleted ? '已删除' : '无缓存或已空'}`,
        `IndexedDB: ${res.idbDeleted ? '已删除' : '无缓存或已空'}`,
      ].join('，');
      void vscode.window.showInformationMessage(`Mambo 本地工具链缓存已清理（${details}）。`);
    }],
    ['mambo.newTerminal', async () => { openNewWestTerminal(); }],
    // PR #5: SDK Override 与 .clang-format 命令
    [
      'mambo.unlockSdkOverride',
      async (arg?: unknown) => {
        const target = resolveSdkTargetPath(arg);
        if (!target || !isSdkOverlayPath(target)) {
          void vscode.window.showWarningMessage(
            '请先在编辑器或资源管理器中选中 zephyr/、modules/ 或 sdk/generated/ 下的只读 SDK 文件。'
          );
          return;
        }
        const ok = await fs.unlockSdkOverride(target);
        refreshSdkOverlayContextKeys();
        if (ok) {
          void vscode.window.showInformationMessage(
            `已解锁 SDK Override 覆写：${target}（修改仅生效于本地构建与独立 .patch，绝不污染 Mambo 主仓 PR）。`
          );
        } else {
          void vscode.window.showWarningMessage(`无法解锁 SDK 文件：${target}`);
        }
      },
    ],
    [
      'mambo.revertSdkOverride',
      async (arg?: unknown) => {
        const target = resolveSdkTargetPath(arg);
        if (!target) {
          void vscode.window.showWarningMessage('未定位到需要还原的 SDK Override 文件。');
          return;
        }
        const ok = fs.revertSdkOverride(target);
        refreshSdkOverlayContextKeys();
        if (ok) {
          void vscode.window.showInformationMessage(`已还原上游 SDK 原版并恢复只读保护：${target}`);
        } else {
          void vscode.window.showInformationMessage(`文件 ${target} 当前未处于 SDK Override 解锁状态。`);
        }
      },
    ],
    [
      'mambo.exportSdkOverridePatch',
      async () => {
        const patch = fs.exportSdkOverridesPatch();
        if (!patch.trim()) {
          void vscode.window.showInformationMessage('当前没有已修改的 SDK Override 补丁可导出。');
          return;
        }
        const doc = await vscode.workspace.openTextDocument({ content: patch, language: 'diff' });
        await vscode.window.showTextDocument(doc);
      },
    ],
    [
      'mambo.formatDocument',
      async (arg?: unknown) => {
        const targetPath = typeof arg === 'string' ? arg : undefined;
        await formatWorkspaceFileOrActive(targetPath);
      },
    ],
    // PR #6: 6 大 Editor Tab 原生面板命令
    ['mambo.openHexMemory', async () => getHexMemoryPanel().openPanel()],
    ['mambo.openRtosThreads', async () => rtosThreadsView.reveal()],
    [
      'mambo.openDisassemblyView',
      async () => {
        const prevEditor = vscode.window.activeTextEditor;
        await vscode.commands.executeCommand('debug.action.openDisassemblyView');
        // 若此前聚焦在 C 源码编辑器且当前只有单列，则把反汇编自动移到右侧分屏实现“左代码 + 右反汇编”同步对照
        if (prevEditor && (prevEditor.viewColumn ?? vscode.ViewColumn.One) === vscode.ViewColumn.One) {
          const visibleCount = Array.isArray(vscode.window.visibleTextEditors)
            ? vscode.window.visibleTextEditors.length
            : 1;
          if (visibleCount <= 1) {
            await Promise.resolve(
              vscode.commands.executeCommand('workbench.action.moveEditorToNextGroup')
            ).catch(() => undefined);
          }
        }
      },
    ],
    ['mambo.openBuildAnalyzer', async () => getBuildAnalyzerPanel().openPanel({ autoAnalyze: true })],
    ['mambo.openPinoutInspector', async () => getPinoutPanel().openPanel({ autoParse: true })],
    ['mambo.openMenuconfig', async () => getMenuconfigPanel().openPanel({ reload: true })],
    ['mambo.openCrashInspector', async () => getCrashInspectorPanel().openPanel()],
    ['mambo.openTargetConsole', async () => getTargetConsolePanel().openPanel()],
    // PR #7: 多探针管理、可复现现场包导出/导入、离线 PWA 预缓存
    ['mambo.selectProbe', async () => selectProbeInteractive()],
    [
      'mambo.exportReproBundle',
      async () => {
        const title = await vscode.window.showInputBox({
          prompt: '输入可复现现场包标题',
          value: `${state.app} (${state.board}) 复现现场`,
        });
        if (title === undefined) return;
        const { json, filename, summary, urlEncode } = await buildReproBundlePayload({ title });
        const copyLinkBtn = '复制 ?repro= 分享链接';
        const openJsonBtn = '打开 .mambo-repro.json 分享包';
        if (!urlEncode.tooLargeForUrl && urlEncode.queryString) {
          const shareLink = buildShareableReproLink(urlEncode.queryString);
          const pick = await vscode.window.showInformationMessage(
            `已生成可复现现场包（${summary.fileCount} 文件, +${summary.totalAdditions}/-${summary.totalDeletions} 行，短链 ${urlEncode.encodedBytes} B）`,
            copyLinkBtn,
            openJsonBtn
          );
          if (pick === copyLinkBtn) {
            await vscode.env?.clipboard?.writeText?.(shareLink);
            void vscode.window.showInformationMessage('已复制 ?repro= 分享链接到剪贴板。');
            return;
          }
          if (pick === openJsonBtn) {
            const doc = await vscode.workspace.openTextDocument({ content: json, language: 'json' });
            await vscode.window.showTextDocument(doc);
          }
        } else {
          const pick = await vscode.window.showInformationMessage(
            `已生成可复现现场包 ${filename}（${summary.estimatedJsonBytes} B，超出 6 KB 短链上限，建议使用文件分享）`,
            openJsonBtn
          );
          if (pick === openJsonBtn) {
            const doc = await vscode.workspace.openTextDocument({ content: json, language: 'json' });
            await vscode.window.showTextDocument(doc);
          }
        }
      },
    ],
    [
      'mambo.importReproBundle',
      async (arg?: unknown) => {
        let raw = typeof arg === 'string' ? arg : '';
        if (!raw) {
          const clip =
            (await Promise.resolve(vscode.env?.clipboard?.readText?.()).catch(() => '')) ?? '';
          const prefill =
            clip.includes('repro=') || clip.trim().startsWith('{') || clip.startsWith('gz1.') || clip.startsWith('raw1.')
              ? clip.trim()
              : '';
          const input = await vscode.window.showInputBox({
            prompt: '粘贴 ?repro=... 分享链接、.mambo-repro.json 内容，或输入工作区内的 .mambo-repro.json 路径',
            placeHolder: '例如: ?repro=gz1... 或 repro.mambo-repro.json',
            value: prefill,
            ignoreFocusOut: true,
          });
          if (!input?.trim()) return;
          raw = input.trim();
        }
        const maybePath = normalizeMamboPath(raw);
        if (maybePath && fs.hasFile(maybePath)) {
          raw = fs.readTextFile(maybePath);
        }
        await previewAndApplyReproInput(raw);
      },
    ],
    ['mambo.precacheOfflinePwa', async () => triggerPwaPrecache()],
    ['mambo.githubAuth', async () => githubAuth.manageAccount()],
    ['mambo.createAppRepo', async (arg?: unknown) => { await createAppAndRepoInteractive(arg); }],
  ];
  for (const [id, handler] of commands) {
    context.subscriptions.push(vscode.commands.registerCommand(id, handler));
  }

  // 6.5 SVD 外设寄存器树视图命令
  context.subscriptions.push(
    vscode.commands.registerCommand('mambo.peripherals.refresh', (node?: SvdTreeNode) =>
      node ? svdView.refreshNode(node) : svdView.refreshAllExpanded()
    ),
    vscode.commands.registerCommand('mambo.peripherals.filter', () => svdView.promptFilter()),
    vscode.commands.registerCommand('mambo.peripherals.cycleFormat', () => svdView.cycleFormat()),
    vscode.commands.registerCommand('mambo.peripherals.pin', (node?: SvdTreeNode) => {
      if (node) svdView.togglePin(node);
    }),
    vscode.commands.registerCommand('mambo.peripherals.unpin', (node?: SvdTreeNode) => {
      if (node) svdView.togglePin(node);
    }),
    vscode.commands.registerCommand('mambo.peripherals.editValue', (node?: SvdTreeNode) =>
      node ? svdView.editNodeValue(node) : Promise.resolve()
    ),
    vscode.commands.registerCommand('mambo.peripherals.copyValue', (node?: SvdTreeNode) =>
      node ? svdView.copyValue(node) : Promise.resolve()
    )
  );

  const createAppAndRepoInteractive = async (
    rawArgs?: unknown
  ): Promise<string | undefined> => {
    let presetAppName = '';
    let presetRepoName = '';
    let presetMode: 'public' | 'private' | 'local' | undefined;

    if (Array.isArray(rawArgs)) {
      const tokens = rawArgs.map(String);
      for (let i = 0; i < tokens.length; i++) {
        const t = tokens[i];
        if (t === '--public') presetMode = 'public';
        else if (t === '--private') presetMode = 'private';
        else if (t === '--local' || t === '--local-only') presetMode = 'local';
        else if (t === '--repo' && tokens[i + 1]) presetRepoName = tokens[++i].trim();
        else if (!t.startsWith('-') && !presetAppName) presetAppName = t.trim();
      }
    } else if (rawArgs && typeof rawArgs === 'object') {
      const obj = rawArgs as { appName?: unknown; repoName?: unknown; mode?: unknown };
      if (typeof obj.appName === 'string') presetAppName = obj.appName.trim();
      if (typeof obj.repoName === 'string') presetRepoName = obj.repoName.trim();
      if (obj.mode === 'public' || obj.mode === 'private' || obj.mode === 'local') {
        presetMode = obj.mode;
      }
    }

    const appName =
      presetAppName ||
      (
        await vscode.window.showInputBox({
          title: '新建 Mambo 应用 (1/2)',
          prompt: '输入新应用名称（将创建在 apps/<名称>/，开箱可编译且带 west.yml 与 SPDX 头）',
          placeHolder: '例如: my_infantry、gimbal_demo、sentry_chassis',
          ignoreFocusOut: true,
          validateInput: (val) => {
            const err = validateNewAppName(val);
            if (err) return err;
            const norm = val.trim();
            if (fs.hasFile(`apps/${norm}/CMakeLists.txt`)) {
              return `工作区已存在 apps/${norm}/CMakeLists.txt，请换一个名称`;
            }
            return undefined;
          },
        })
      )?.trim();
    if (!appName) return undefined;

    const nameErr = validateNewAppName(appName);
    if (nameErr) {
      void vscode.window.showWarningMessage(nameErr);
      return nameErr;
    }
    const mountPrefix = `apps/${appName}`;
    if (fs.hasFile(`${mountPrefix}/CMakeLists.txt`)) {
      const msg = `工作区已存在 ${mountPrefix}/CMakeLists.txt，请换一个应用名。`;
      void vscode.window.showWarningMessage(msg);
      return msg;
    }

    let mode = presetMode;
    if (!mode) {
      type CreateMode = 'public' | 'private' | 'local';
      const pickedMode = await vscode.window.showQuickPick<vscode.QuickPickItem & { mode: CreateMode }>(
        [
          {
            mode: 'public',
            label: '$(repo-create) 新建本地 App + 自动创建 GitHub 公开仓库（推荐）',
            description: '一键建仓并推送初始模板，生成可分享 Web IDE 链接',
            detail: '后续在 apps/' + appName + ' 内的 Commit & PR 将自动路由到你的独立仓库。',
          },
          {
            mode: 'private',
            label: '$(lock) 新建本地 App + 自动创建 GitHub 私有仓库',
            description: '适合战队内部兵种代码（需要勾选 repo 权限的 PAT）',
            detail: '自动创建私有仓并推送模板，仅授权成员可见。',
          },
          {
            mode: 'local',
            label: '$(folder) 仅在本地工作区新建 App（暂不建 GitHub 仓库）',
            description: '离线可用，随时可编译烧录',
            detail: '仅写入 apps/' + appName + '/ 模板文件，不联网创建远程仓库。',
          },
        ],
        {
          title: `新建 Mambo 应用: ${appName} (2/2)`,
          placeHolder: '是否同时在你的 GitHub 账号下自动创建独立仓库？',
          ignoreFocusOut: true,
        }
      );
      if (!pickedMode) return undefined;
      mode = pickedMode.mode;
    }

    const writeLocalDraft = async (files: Record<string, string>) => {
      for (const [relPath, content] of Object.entries(files)) {
        await fs.writeTextFile(`${mountPrefix}/${relPath}`, content);
      }
      state.app = mountPrefix;
      syncWorkspaceState();
      try {
        const mainDoc = await vscode.workspace.openTextDocument(fs.toUri(`${mountPrefix}/src/main.c`));
        await vscode.window.showTextDocument(mainDoc);
      } catch {
        // 忽略极简 Mock 宿主未实现编辑器打开的情况
      }
    };

    if (mode === 'local') {
      const files = buildNewAppScaffoldFiles({ appName, board: state.board });
      await writeLocalDraft(files);
      const msg = `已在本地工作区创建 ${mountPrefix} 并设为当前构建目标（可直接 West Build）。`;
      void vscode.window.showInformationMessage(msg);
      return msg;
    }

    const isPrivate = mode === 'private';
    let resolvedAuth = await githubAuth.getToken({ requirePrivateRepo: isPrivate });
    if (!resolvedAuth) {
      resolvedAuth = await githubAuth.interactiveLogin({
        reason: `创建 GitHub ${isPrivate ? '私有' : '公开'}仓库`,
        requirePrivateRepo: isPrivate,
      });
      if (!resolvedAuth) {
        return '已取消：未登录 GitHub。';
      }
    } else if (
      isPrivate &&
      resolvedAuth.tokenKind === 'classic-pat' &&
      resolvedAuth.scopes.length > 0 &&
      !resolvedAuth.scopes.includes('repo')
    ) {
      const upgradeBtn = '前往生成勾选 repo 的 PAT';
      const tryAnywayBtn = '仍尝试创建';
      const pick = await vscode.window.showWarningMessage(
        `当前 PAT 权限为 (${resolvedAuth.scopes.join(', ')})，创建私有仓库需要完整 repo 权限。`,
        upgradeBtn,
        tryAnywayBtn,
        '取消'
      );
      if (pick === upgradeBtn) {
        resolvedAuth = await githubAuth.interactiveLogin({
          reason: '创建私有仓库需完整 repo 权限',
          requirePrivateRepo: true,
        });
        if (!resolvedAuth) return '已取消：未更新私有仓权限。';
      } else if (pick !== tryAnywayBtn) {
        return '已取消创建私有仓库。';
      }
    }

    const repoName =
      presetRepoName ||
      (
        await vscode.window.showInputBox({
          title: `确认 GitHub ${isPrivate ? '私有' : '公开'}仓库名称`,
          prompt: resolvedAuth.login
            ? `将在 https://github.com/${resolvedAuth.login}/ 下自动创建新仓库并推送初始模板`
            : '输入要创建的 GitHub 仓库名（默认与应用名相同）',
          value: appName,
          ignoreFocusOut: true,
          validateInput: validateNewAppName,
        })
      )?.trim();
    if (!repoName) return undefined;

    const predictedRepoFull = resolvedAuth.login ? `${resolvedAuth.login}/${repoName}` : undefined;
    const files = buildNewAppScaffoldFiles({
      appName,
      board: state.board,
      repoFullName: predictedRepoFull,
    });

    const created = await createGitHubAppRepo({
      repoName,
      isPrivate,
      token: resolvedAuth.token,
      files,
      commitMessage: `chore: init Mambo app ${appName}`,
    });

    if (!created.ok || !created.repo) {
      const keepLocalBtn = '仍保留为本地 App';
      const decision = await vscode.window.showWarningMessage(
        `${created.message}。是否先在本地工作区保留 ${mountPrefix}？`,
        keepLocalBtn,
        '取消'
      );
      if (decision === keepLocalBtn) {
        const localFiles = buildNewAppScaffoldFiles({ appName, board: state.board });
        await writeLocalDraft(localFiles);
        return `远程建仓未完成，已将模板保留在本地 ${mountPrefix}。`;
      }
      return created.message;
    }

    // 建仓并推送成功：将远端文件作为独立仓库基线挂载到 apps/<appName>，并注册路由
    const mountedEntries: Record<string, string> = {};
    for (const [relPath, content] of Object.entries(files)) {
      mountedEntries[`${mountPrefix}/${relPath}`] = content;
    }
    await fs.writeReadonlyReferenceFiles(mountedEntries);
    repoManager.registerRepo({
      id: `${created.repo}@${created.defaultBranch ?? 'main'}`,
      repo: created.repo,
      ref: created.defaultBranch ?? 'main',
      mountPrefix,
      defaultBranch: created.defaultBranch ?? 'main',
      isPrivate: Boolean(created.isPrivate),
      fileCount: Object.keys(files).length,
      westManifest: files['west.yml'] ? parseWestYml(files['west.yml']) : undefined,
      source: 'github',
    });
    state.app = mountPrefix;
    syncWorkspaceState();
    try {
      const mainDoc = await vscode.workspace.openTextDocument(fs.toUri(`${mountPrefix}/src/main.c`));
      await vscode.window.showTextDocument(mainDoc);
    } catch {
      // 忽略极简 Mock 宿主未实现编辑器打开的情况
    }

    const shareUrl = `https://ttwards.github.io/mambo/?repo=${created.repo}&ref=${created.defaultBranch ?? 'main'}&board=${state.board}`;
    const openRepoBtn = '打开 GitHub 仓库';
    const copyLinkBtn = '复制 Web IDE 分享链接';
    void vscode.window
      .showInformationMessage(
        `已创建 ${created.repo} 并挂载到 ${mountPrefix}（后续 Commit & PR 将自动指向该仓库）`,
        openRepoBtn,
        copyLinkBtn
      )
      .then((choice) => {
        if (choice === openRepoBtn && created.htmlUrl) {
          void vscode.env?.openExternal?.(vscode.Uri.parse(created.htmlUrl));
        } else if (choice === copyLinkBtn) {
          void vscode.env?.clipboard?.writeText?.(shareUrl);
          void vscode.window.showInformationMessage(`已复制直达链接：${shareUrl}`);
        }
      });

    return `${created.message} (${created.htmlUrl ?? created.repo}) -> 已挂载到 /${mountPrefix}`;
  };

  // 6.8 接入 West Terminal 全部 8 个新子命令回调（同步应用到主终端及未来多开终端）
  westTerminalOptionsRef = {
    githubAuth,
    onCreateAppRepo: (subArgs) => createAppAndRepoInteractive(subArgs),
    onOpenBuildAnalyzer: () => getBuildAnalyzerPanel().openPanel({ autoAnalyze: true }),
    onOpenPinoutInspector: () => getPinoutPanel().openPanel({ autoParse: true }),
    onOpenMenuconfig: () => getMenuconfigPanel().openPanel({ reload: true }),
    onOpenTargetConsole: () => getTargetConsolePanel().openPanel(),
    onManageProbes: async (subArgs) => {
      const detected = (await getCoreAdapter()?.listConnectedProbes?.().catch(() => [])) ?? [];
      probeRegistry.upsertDetectedProbes(detected);
      await persistAndSyncProbes();
      const action = (subArgs[0] ?? 'list').toLowerCase();
      if (action === 'list' || action === 'info') {
        const list = probeRegistry.listProbes();
        if (list.length === 0) {
          return '[west probe] 暂无已授权或记忆的调试探针，运行 `west probe select` 或点击侧边栏「多探针切换」授权。';
        }
        const activeSt = probeRegistry.getActiveProbe('stlink')?.id;
        const activeDap = probeRegistry.getActiveProbe('cmsis-dap')?.id;
        const lines = list.map((p) => {
          const mark = p.id === activeSt || p.id === activeDap ? '*' : ' ';
          return `  ${mark} [${p.online ? 'ONLINE' : 'OFFLINE'}] ${p.kind.padEnd(9)} ${formatProbeLabel(p)}  (${p.id})`;
        });
        return `[west probe] 探针列表 (${list.length}):\n${lines.join('\n')}`;
      }
      if (action === 'select') {
        const query = subArgs[1]?.trim();
        if (!query) {
          await selectProbeInteractive();
          return '[west probe] 已打开多探针交互选择菜单。';
        }
        const target = probeRegistry
          .listProbes()
          .find((p) => p.id === query || p.serialNumber === query || p.alias === query);
        if (!target) {
          throw new Error(`未找到匹配 "${query}" 的探针（请先运行 west probe list 查看 ID/序列号）`);
        }
        const selected = probeRegistry.selectActiveProbe(target.kind, target.id);
        state.runner = target.kind;
        await persistAndSyncProbes();
        return `[west probe] 已切换活跃探针为: ${formatProbeLabel(selected)}`;
      }
      if (action === 'alias') {
        const idOrSn = subArgs[1]?.trim();
        const alias = subArgs.slice(2).join(' ').trim();
        if (!idOrSn) throw new Error('用法: west probe alias <id|serial> <别名>');
        const target = probeRegistry
          .listProbes()
          .find((p) => p.id === idOrSn || p.serialNumber === idOrSn);
        if (!target) throw new Error(`未找到探针: ${idOrSn}`);
        const updated = probeRegistry.setAlias(target.id, alias);
        await persistAndSyncProbes();
        return `[west probe] 已更新探针别名: ${updated ? formatProbeLabel(updated) : target.id}`;
      }
      await selectProbeInteractive();
      return '[west probe] 已打开探针管理面板。';
    },
    onReproBundle: async (subArgs) => {
      const action = (subArgs[0] ?? 'export').toLowerCase();
      if (action === 'import') {
        const fileArg = subArgs[1];
        if (fileArg && fs.hasFile(normalizeMamboPath(fileArg))) {
          const applied = await previewAndApplyReproInput(fs.readTextFile(normalizeMamboPath(fileArg)));
          return applied ? `[west repro] 已从 ${fileArg} 还原现场。` : '[west repro] 已取消还原现场。';
        }
        await vscode.commands.executeCommand('mambo.importReproBundle', fileArg);
        return '[west repro] 已完成现场包导入流程。';
      }
      if (action === 'inspect') {
        const fileArg = subArgs[1];
        if (!fileArg) throw new Error('用法: west repro inspect <path/to/file.mambo-repro.json>');
        const norm = normalizeMamboPath(fileArg);
        if (!fs.hasFile(norm)) throw new Error(`文件不存在: ${norm}`);
        const res = await parseAndVerifyReproBundle(fs.readTextFile(norm));
        if (!res.ok || !res.summary) throw new Error(res.error ?? '校验失败');
        return `[west repro] 校验通过: "${res.summary.title}" (${res.summary.board} / ${res.summary.app})，${res.summary.fileCount} 文件 (+${res.summary.totalAdditions}/-${res.summary.totalDeletions})`;
      }
      const { filename, summary, urlEncode } = await buildReproBundlePayload();
      const linkNote =
        !urlEncode.tooLargeForUrl && urlEncode.queryString
          ? `\n  短链参数 (${urlEncode.encodedBytes} B): ${urlEncode.queryString}`
          : `\n  (${urlEncode.reason ?? '体积超过短链上限，请使用 JSON 导出'})`;
      return `[west repro] 已生成现场包 ${filename}（${summary.fileCount} 文件, +${summary.totalAdditions}/-${summary.totalDeletions} 行）${linkNote}`;
    },
    onFormatFile: async (targetPath) => formatWorkspaceFileOrActive(targetPath),
    onManageOverrides: async (subArgs) => {
      const action = (subArgs[0] ?? 'list').toLowerCase();
      if (action === 'unlock') {
        const rawPath = subArgs[1];
        if (!rawPath) throw new Error('用法: west override unlock <zephyr/...|modules/...>');
        const ok = await fs.unlockSdkOverride(rawPath);
        refreshSdkOverlayContextKeys();
        if (!ok) throw new Error(`无法解锁 SDK 路径: ${rawPath}`);
        return `[west override] 已解锁 SDK Override: ${normalizeMamboPath(rawPath)}`;
      }
      if (action === 'revert') {
        const rawPath = subArgs[1];
        if (!rawPath) throw new Error('用法: west override revert <path>');
        const ok = fs.revertSdkOverride(rawPath);
        refreshSdkOverlayContextKeys();
        return ok
          ? `[west override] 已还原上游原版: ${normalizeMamboPath(rawPath)}`
          : `[west override] 未找到已解锁覆写: ${normalizeMamboPath(rawPath)}`;
      }
      if (action === 'diff' || action === 'export-patch') {
        const patch = fs.exportSdkOverridesPatch();
        return patch ? patch : '[west override] 当前无已修改的 SDK 覆写补丁。';
      }
      const list = fs.listSdkOverrides();
      if (list.length === 0) {
        return '[west override] 当前无已解锁的上游 SDK 覆写文件。';
      }
      return `[west override] 已解锁 SDK 覆写 (${list.length}):\n${list
        .map((it) => `  [OVR${it.modified ? '*' : ''}] ${it.path} (${it.byteLength} B)`)
        .join('\n')}`;
    },
  };
  terminal.setTerminalOptions(westTerminalOptionsRef);

  // 7. 统一 MCP Router (6 大域 35 工具 + 3 条通道)
  const mcpRouter = new MamboMcpRouter(
    fs,
    arbiter,
    terminal,
    indexer,
    getCoreAdapter,
    () => ({
      app: state.app,
      board: state.board,
      runner: state.runner,
      swdSpeedKhz: state.swdSpeedKhz,
      flashVerify: state.flashVerify,
      flashReset: state.flashReset,
      optLevel: state.optLevel,
      optAll: state.optAll,
    }),
    cfg.get<string>('bridge.wsUrl', 'ws://127.0.0.1:17890')
  );
  mcpRouter.setPerfettoTraceHost(perfettoView);
  mcpRouter.setRouterOptions({
    queryLsp: async (params) => indexer.queryLsp(params as unknown as MamboLspQueryRequest),
    analyzeBuild: async (params) => {
      const board = isSupportedBoard(params.board) ? params.board : state.board;
      const topN =
        typeof params.topN === 'number' && Number.isFinite(params.topN) && params.topN > 0
          ? Math.floor(params.topN)
          : 50;
      const res = runFirmwareBuildAnalysis({ board, topN });
      if (!res) {
        return {
          ok: false,
          error: '当前会话尚未找到构建生成的 zephyr.elf / zephyr.map，请先执行 mambo_west_build。',
        };
      }
      const { coreReport } = res;
      return {
        ok: true,
        board: coreReport.board,
        totals: coreReport.totals,
        regions: coreReport.regions.map((r) => ({
          name: r.name,
          kind: r.kind,
          usedBytes: r.usedBytes,
          sizeBytes: r.sizeBytes,
          freeBytes: r.freeBytes,
          percent: r.percent,
          deltaBytes: r.deltaBytes,
        })),
        topSymbols: coreReport.topSymbols.slice(0, topN),
        stackRisks: coreReport.stackRisks,
        warnings: coreReport.warnings,
      };
    },
    analyzePinout: async (params) => {
      const board = isSupportedBoard(params.board) ? params.board : state.board;
      const res = await runDeviceTreePinoutAnalysis(board);
      if (!res) {
        return {
          ok: false,
          error: `未找到板卡 ${board} 的 build/zephyr/zephyr.dts 或 sdk/generated/zephyr.dts。`,
        };
      }
      const { coreReport, dtsPath } = res;
      const catFilter = typeof params.category === 'string' ? params.category.trim().toUpperCase() : '';
      const conflictsOnly = Boolean(params.conflictsOnly);
      const filteredPeripherals = catFilter
        ? coreReport.peripherals.filter(
            (p) =>
              p.category.toUpperCase() === catFilter ||
              mapCorePinCategory(p.category) === catFilter
          )
        : coreReport.peripherals;
      const filteredPins = catFilter
        ? coreReport.pins.filter(
            (p) =>
              p.category.toUpperCase() === catFilter ||
              mapCorePinCategory(p.category) === catFilter
          )
        : coreReport.pins;
      return {
        ok: true,
        board: coreReport.board,
        dtsPath,
        healthScore: coreReport.healthScore,
        healthGrade: coreReport.healthGrade,
        boardSummary: coreReport.boardSummary,
        conflicts: coreReport.conflicts,
        ...(conflictsOnly
          ? {}
          : {
              peripherals: filteredPeripherals,
              pins: filteredPins,
              dmas: coreReport.dmas,
            }),
      };
    },
    editKconfig: async (params) => {
      const action = String(params.action ?? 'list').trim().toLowerCase();
      const appPath = typeof params.app === 'string' ? params.app : state.app;
      if (action === 'apply') {
        const rawEdits = params.edits;
        if (!rawEdits || typeof rawEdits !== 'object' || Array.isArray(rawEdits)) {
          return { ok: false, error: 'mambo_kconfig_edit (apply) 必须提供非空 edits 对象。' };
        }
        const edits: Record<string, KconfigEditValue> = {};
        for (const [k, v] of Object.entries(rawEdits as Record<string, unknown>)) {
          if (v === null || typeof v === 'boolean' || typeof v === 'number' || typeof v === 'string') {
            edits[k] = v;
          } else {
            edits[k] = String(v);
          }
        }
        return applyKconfigEditsForApp(edits, appPath, params.regenerate !== false);
      }
      const loaded = await loadKconfigCatalogForApp(appPath);
      if (action === 'search') {
        const q = String(params.query ?? '').trim().toLowerCase();
        const matches = loaded.catalog.items
          .filter(
            (it) =>
              !q ||
              it.key.toLowerCase().includes(q) ||
              it.prompt.toLowerCase().includes(q) ||
              it.help.toLowerCase().includes(q)
          )
          .slice(0, 100);
        return {
          ok: true,
          app: loaded.appPath,
          prjConfPath: loaded.prjConfPath,
          query: params.query ?? '',
          totalMatches: matches.length,
          items: matches,
        };
      }
      return {
        ok: true,
        app: loaded.appPath,
        prjConfPath: loaded.prjConfPath,
        stats: loaded.catalog.stats,
        groups: loaded.catalog.groups.map((g) => ({
          name: g.name,
          count: g.items.length,
          enabledCount: g.enabledCount,
          overriddenCount: g.overriddenCount,
        })),
        items: loaded.catalog.items.slice(0, 150),
      };
    },
    liveWatchAction: async (params, _initiator) => {
      const action = String(params.action ?? 'list').trim().toLowerCase();
      const runner: FlashRunnerId =
        params.runner === 'stlink' || params.runner === 'cmsis-dap' ? params.runner : state.runner;
      const board: SupportedBoardId = isSupportedBoard(params.board) ? params.board : state.board;

      if (action === 'list') {
        syncUiEntriesToLiveWatchEngine(liveWatchView.getEntries());
        return {
          ok: true,
          polling: liveWatchView.isPolling(),
          rateHz: liveWatchView.getSampleRateHz(),
          entries: liveWatchView.getEntries(),
        };
      }

      if (action === 'add') {
        const expr = String(params.expression ?? '').trim();
        if (!expr) return { ok: false, error: 'liveWatch add 需要提供 expression 参数。' };
        const prefType =
          typeof params.type === 'string'
            ? (params.type as CoreLiveWatchValueType)
            : undefined;
        const added = await liveWatchView.addExpression(
          expr,
          prefType ? toUiWatchType(prefType) : undefined
        );
        if (!added) return { ok: false, error: `添加监视表达式 "${expr}" 失败。` };
        if (added.address !== undefined) {
          syncUiEntriesToLiveWatchEngine(liveWatchView.getEntries());
        }
        return { ok: true, entry: added };
      }

      if (action === 'remove') {
        const exprOrId = String(params.expression ?? params.id ?? '').trim();
        if (!exprOrId) return { ok: false, error: 'liveWatch remove 需要提供 expression 或 id。' };
        const match = liveWatchView
          .getEntries()
          .find((e) => e.id === exprOrId || e.expression === exprOrId);
        if (!match) return { ok: false, error: `未找到监视项 "${exprOrId}"。` };
        liveWatchView.removeEntry(match.id);
        liveWatchEngine.removeEntry(match.id);
        return { ok: true, removedId: match.id, expression: match.expression };
      }

      if (action === 'sample') {
        syncUiEntriesToLiveWatchEngine(liveWatchView.getEntries());
        if (liveWatchEngine.listEntries().length === 0) {
          return { ok: true, samples: [], note: '当前 Live Watch 列表为空或尚无已解析地址的条目。' };
        }
        const execSample = async (transport: SwdTraceTransport) => {
          const samples = await liveWatchEngine.sampleOnce(transport);
          liveWatchView.applyPollResult({
            probeName: transport.probeName,
            timestamp: Date.now(),
            values: samples.map((s) => ({
              id: s.id,
              address: s.address,
              value: s.value,
              formattedValue: s.formatted,
              numericValue: typeof s.value === 'boolean' ? (s.value ? 1 : 0) : Number(s.value),
              rawHex: s.rawHex,
            })),
          });
          return { ok: true, probeName: transport.probeName, samples };
        };
        return withTemporarySwdTransport(runner, board, execSample);
      }

      if (action === 'write') {
        const expr = String(params.expression ?? '').trim();
        if (!expr) return { ok: false, error: 'liveWatch write 需要提供 expression 参数。' };
        if (params.value === undefined) return { ok: false, error: 'liveWatch write 需要提供 value 参数。' };

        let uiEntry = liveWatchView
          .getEntries()
          .find((e) => e.expression === expr || e.id === expr);
        const explicitType =
          typeof params.type === 'string'
            ? (params.type as CoreLiveWatchValueType)
            : undefined;
        if (!uiEntry) {
          uiEntry = await liveWatchView.addExpression(
            expr,
            explicitType ? toUiWatchType(explicitType) : undefined
          );
        }
        if (!uiEntry) return { ok: false, error: `无法解析监视目标 "${expr}"。` };
        let address = uiEntry.address;
        const effectiveType: CoreLiveWatchValueType = explicitType ?? uiEntry.type;
        if (address === undefined) {
          const resolved = await resolveLiveWatchExpr(expr, effectiveType);
          address = resolved.address;
        }
        const parsedVal = parseWatchScalarValue(
          params.value as string | number | boolean,
          effectiveType
        );
        const existingEngineEntry = liveWatchEngine.listEntries().find((e) => e.id === uiEntry!.id);
        if (existingEngineEntry) {
          liveWatchEngine.updateEntry(uiEntry.id, {
            expression: uiEntry.expression,
            address: address >>> 0,
            type: effectiveType,
          });
        } else {
          liveWatchEngine.addEntry({
            id: uiEntry.id,
            expression: uiEntry.expression,
            address: address >>> 0,
            type: effectiveType,
          });
        }
        const execWrite = async (transport: SwdTraceTransport) => {
          const sample = await liveWatchEngine.writeEntryValue(
            transport,
            uiEntry!.id,
            parsedVal,
            board
          );
          liveWatchView.applyPollResult({
            probeName: transport.probeName,
            timestamp: sample.timestampMs,
            values: [
              {
                id: sample.id,
                address: sample.address,
                value: sample.value,
                formattedValue: sample.formatted,
                numericValue: typeof sample.value === 'boolean' ? (sample.value ? 1 : 0) : Number(sample.value),
                rawHex: sample.rawHex,
              },
            ],
          });
          return { ok: true, sample };
        };
        return withTemporarySwdTransport(runner, board, execWrite);
      }

      return { ok: false, error: `不支持的 mambo_live_watch action: "${action}"` };
    },
    manageProbes: async (params) => {
      const detected = (await getCoreAdapter()?.listConnectedProbes?.().catch(() => [])) ?? [];
      probeRegistry.upsertDetectedProbes(detected);
      const action = String(params.action ?? 'list').trim().toLowerCase();

      if (action === 'select') {
        const probeId = String(params.probeId ?? '').trim();
        if (!probeId) return { ok: false, error: 'mambo_probe_manage (select) 需要提供 probeId。' };
        const target = probeRegistry
          .listProbes()
          .find((p) => p.id === probeId || p.serialNumber === probeId);
        if (!target) return { ok: false, error: `未找到探针 "${probeId}"。` };
        const kind: ProbeKind =
          params.kind === 'stlink' || params.kind === 'cmsis-dap' ? params.kind : target.kind;
        const selected = probeRegistry.selectActiveProbe(kind, target.id);
        state.runner = kind;
        await persistAndSyncProbes();
        return {
          ok: true,
          selected,
          label: formatProbeLabel(selected),
          preferredSerial: probeRegistry.getPreferredSerial(kind),
        };
      }

      if (action === 'alias') {
        const probeId = String(params.probeId ?? '').trim();
        if (!probeId) return { ok: false, error: 'mambo_probe_manage (alias) 需要提供 probeId。' };
        const target = probeRegistry
          .listProbes()
          .find((p) => p.id === probeId || p.serialNumber === probeId);
        if (!target) return { ok: false, error: `未找到探针 "${probeId}"。` };
        const updated = probeRegistry.setAlias(target.id, String(params.alias ?? ''));
        await persistAndSyncProbes();
        return {
          ok: true,
          probe: updated,
          label: updated ? formatProbeLabel(updated) : undefined,
        };
      }

      await persistAndSyncProbes();
      const kindFilter: ProbeKind | undefined =
        params.kind === 'stlink' || params.kind === 'cmsis-dap' ? params.kind : undefined;
      return {
        ok: true,
        probes: probeRegistry.listProbes(kindFilter ? { kind: kindFilter } : undefined),
        active: {
          stlink: probeRegistry.getActiveProbe('stlink') ?? null,
          'cmsis-dap': probeRegistry.getActiveProbe('cmsis-dap') ?? null,
        },
        preferredSerials: {
          stlink: probeRegistry.getPreferredSerial('stlink') ?? null,
          'cmsis-dap': probeRegistry.getPreferredSerial('cmsis-dap') ?? null,
        },
      };
    },
    reproBundleAction: async (params) => {
      const action = String(params.action ?? 'export').trim().toLowerCase();
      if (action === 'inspect') {
        const raw = String(params.bundleJson ?? '').trim();
        if (!raw) return { ok: false, error: 'mambo_repro_bundle (inspect) 需要提供 bundleJson 或 ?repro= 参数。' };
        const isUrlToken =
          raw.startsWith('http://') ||
          raw.startsWith('https://') ||
          raw.startsWith('?') ||
          raw.includes('repro=') ||
          raw.startsWith('gz1.') ||
          raw.startsWith('raw1.');
        const res = isUrlToken
          ? await decodeReproFromUrlParam(raw)
          : await parseAndVerifyReproBundle(raw);
        if (!res.ok) {
          return {
            ok: false,
            error: res.error ?? '现场包校验失败',
            errorCode: res.errorCode,
          };
        }
        return {
          ok: true,
          summary: res.summary,
          bundle: res.bundle,
        };
      }
      const { bundle, filename, summary, urlEncode } = await buildReproBundlePayload({
        title: typeof params.title === 'string' ? params.title : undefined,
        notes: typeof params.notes === 'string' ? params.notes : undefined,
        includeTrace: Boolean(params.includeTrace),
      });
      return {
        ok: true,
        filename,
        summary,
        bundle,
        tooLargeForUrl: urlEncode.tooLargeForUrl,
        urlQuery: urlEncode.queryString,
        encodedBytes: urlEncode.encodedBytes,
      };
    },
  });
  mcpRouter.startAllTransports();
  activeRouter = mcpRouter;
  context.subscriptions.push(mcpRouter);

  fs.onDidChangeFile(() => {
    state.dirtyCount = fs.getDirtyFiles().length;
    state.sdkOverrideCount = fs.listSdkOverrides().length;
    sidebar.pushState();
  });

  return {
    fs,
    arbiter,
    terminal,
    indexer,
    mcpRouter,
    perfettoView,
    zephyrOverlay,
    liveWatchView,
    probeRegistry,
    toolCount: MAMBO_MCP_TOOLS.length,
    setCoreAdapter(adapter: MamboCoreAdapter) {
      coreAdapter = adapter;
      syncProbeSelectionToAdapterAndState();
    },
  };
}

export function deactivate(): void {
  void Promise.resolve(activeCleanup?.()).catch(() => undefined);
  activeCleanup = undefined;
  activeRouter?.dispose();
  activeRouter = undefined;
}
