// SPDX-License-Identifier: Apache-2.0

import * as vscode from 'vscode';
import {
  MAMBO_FS_SCHEME,
  MamboFsProvider,
  normalizeMamboPath,
  parseDeepLinkParams,
} from './mambo-fs-provider';
import { HardwareArbiter } from './hardware-arbiter';
import { MamboWestTerminal } from './west-terminal';
import { MamboSidebarViewProvider } from './sidebar-view';
import { CSymbolIndexer } from './c-symbol-indexer';
import { MAMBO_MCP_TOOLS, MamboMcpRouter } from './agent-bridge';
import { DefaultMamboCoreAdapter } from './default-core-adapter';
import { MamboDebugAdapterFactory } from './gdb-debug-adapter';
import { extractCEvaluatableExpression } from './gdb-mi-parser';
import { SvdPeripheralViewProvider, type SvdTreeNode } from './svd-peripheral-view';
import { PerfettoTraceViewProvider } from './perfetto-view';
import {
  RepoWorkspaceManager,
  compareWestManifestWithSdk,
  importGitHubRepo,
  parseRepoSpec,
} from './repo-workspace-manager';
import type {
  FlashRunnerId,
  HardwareAuthMode,
  MamboCoreAdapter,
  SidebarBuildState,
  SupportedBoardId,
} from './types';

export interface MamboExtensionExports {
  fs: MamboFsProvider;
  arbiter: HardwareArbiter;
  terminal: MamboWestTerminal;
  indexer: CSymbolIndexer;
  mcpRouter: MamboMcpRouter;
  perfettoView: PerfettoTraceViewProvider;
  toolCount: number;
  setCoreAdapter(adapter: MamboCoreAdapter): void;
}

let activeRouter: MamboMcpRouter | undefined;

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
  // Default real @mambo/core adapter (can still be overridden by tests via setCoreAdapter)
  coreAdapter = new DefaultMamboCoreAdapter({ assetsBaseUrl, fs });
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

  // 3. 开放式多仓库管理器 + 原生 Pseudoterminal (`Mambo West`) + 按 App 隔离的最近构建 ELF 缓存
  const repoManager = new RepoWorkspaceManager();
  let sidebarRef: MamboSidebarViewProvider | undefined;
  let perfettoViewRef: PerfettoTraceViewProvider | undefined;
  const lastBuiltElfByApp = new Map<
    string,
    { elfBytes: Uint8Array; app: string; board: SupportedBoardId }
  >();
  const syncWorkspaceState = () => {
    state.apps = fs.listApps();
    if (state.apps.length > 0 && !state.apps.includes(state.app)) {
      state.app = state.apps[0];
    }
    state.workspaceMode = fs.getWorkspaceMode();
    state.dirtyCount = fs.getDirtyFiles().length;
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

  // 4. 轻量 C/DT 符号索引器 + 保存时 Wasm 诊断
  const indexer = new CSymbolIndexer(fs, getCoreAdapter, () => state.board);
  indexer.rebuildIndex();
  context.subscriptions.push(indexer);

  // 若 URL 深链接包含 ?repo=owner/name 且非默认底层仓，自动从 GitHub 拉取并挂载独立兵种仓
  if (deepLink.repo && deepLink.repo.toLowerCase() !== 'ttwards/mambo') {
    void (async () => {
      const token = await context.secrets.get('mambo.github.fineGrainedPat');
      const res = await importGitHubRepo({
        repoSpec: deepLink.repo!,
        ref: deepLink.ref,
        token,
        fs,
      });
      if (res.ok && res.info) {
        repoManager.registerRepo(res.info);
        if (deepLink.app) {
          state.app = res.info.mountPrefix ? `${res.info.mountPrefix}/${deepLink.app}` : deepLink.app;
        } else if (res.detectedApps.length > 0) {
          state.app = res.detectedApps[0];
        }
        syncWorkspaceState();
        if (res.info.westManifest) {
          const sdkMeta = coreAdapter?.getSdkMetadata
            ? await coreAdapter.getSdkMetadata(state.board).catch(() => undefined)
            : undefined;
          const cmp = compareWestManifestWithSdk(res.info.westManifest, sdkMeta);
          for (const n of cmp.notes) {
            void vscode.window.showInformationMessage(n);
          }
        }
        void vscode.window.showInformationMessage(res.message);
      } else {
        void vscode.window.showWarningMessage(res.message);
      }
    })();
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

  const runAction = async (
    action:
      | 'build'
      | 'dryRunBuild'
      | 'flash'
      | 'buildAndFlash'
      | 'debug'
      | 'openPlotter'
      | 'openPerfettoTrace'
      | 'faultDump'
      | 'precommit'
      | 'createPr'
      | 'importRepo'
      | 'openLocalFolder'
      | 'exportPatch'
      | 'releaseUsb'
      | 'clearAssetCache'
  ): Promise<void> => {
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
    }
    state.dirtyCount = fs.getDirtyFiles().length;
    sidebar.pushState();
  };

  // 4.5 Web GDB 内联调试适配器 (mambo-gdb) + CMSIS-SVD 外设寄存器树视图 (mambo.peripherals)
  //     + Perfetto 实时性能追踪面板 + 常驻底部状态栏 USB 探针占用/释放指示器
  let svdViewRef: SvdPeripheralViewProvider | undefined;
  let probeStatusItem: vscode.StatusBarItem | undefined;
  let debugSessionActive = false;
  let tracingSessionActive = false;

  const isPlotterHardwareConnected = async (): Promise<boolean> => {
    const plotter = arbiter.getPlotterApi();
    if (!plotter?.getStatus) return false;
    try {
      const st = (await plotter.getStatus()) as
        | {
            connected?: boolean;
            hardwareConnected?: boolean;
            transport?: string;
            probeConnected?: boolean;
          }
        | undefined;
      const isHardwareTransport =
        typeof st?.transport === 'string'
          ? st.transport.toLowerCase() !== 'sim' && st.transport.toLowerCase() !== 'none'
          : true;
      return Boolean(
        (st?.hardwareConnected || st?.probeConnected || st?.connected) && isHardwareTransport
      );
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
    mode: 'idle' | 'flashing' | 'debugging' | 'tracing' | 'released',
    detail?: string
  ): void => {
    if (!probeStatusItem) return;
    if (mode === 'debugging') {
      probeStatusItem.text = `$(debug-alt) USB: Web GDB 占用中 (${state.runner})`;
      probeStatusItem.tooltip =
        detail ?? 'Web GDB 正在独占硬件调试探针；点击可停止调试并彻底释放 USB 给其他工具。';
      probeStatusItem.backgroundColor = new vscode.ThemeColor('statusBarItem.warningBackground');
    } else if (mode === 'tracing') {
      probeStatusItem.text = `$(pulse) USB: Perfetto 采集中 (${state.runner})`;
      probeStatusItem.tooltip =
        detail ?? 'Perfetto Trace 正在通过非停核 SWD 采集性能数据；点击可停止采集并彻底释放 USB 探针。';
      probeStatusItem.backgroundColor = new vscode.ThemeColor('statusBarItem.warningBackground');
    } else if (mode === 'flashing') {
      probeStatusItem.text = `$(sync~spin) USB: 正在烧录 (${state.runner})...`;
      probeStatusItem.tooltip = detail ?? '正在通过 WebUSB/WebHID 烧录固件，完成后自动释放接口。';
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

  if (typeof vscode.window.createStatusBarItem === 'function') {
    probeStatusItem = vscode.window.createStatusBarItem(vscode.StatusBarAlignment.Left, 50);
    probeStatusItem.command = 'mambo.releaseUsb';
    updateProbeStatusBar('idle');
    probeStatusItem.show();
    context.subscriptions.push(probeStatusItem);
  }

  const releaseAllUsbProbes = async (): Promise<string> => {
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
    // 2. 若 ARES Plotter 真实处于硬件连接活跃态，通知其暂停释放
    const plotter = arbiter.getPlotterApi();
    const plotterHwActive = await isPlotterHardwareConnected();
    if (plotter?.suspendHardwareProbe) {
      await plotter.suspendHardwareProbe().catch(() => undefined);
      if (plotterHwActive) {
        actions.push('已通知 ARES Plotter 暂停探针');
      }
    }
    // 3. 兜底关闭当前页面所有仍处于 opened 状态的 ST-Link/CMSIS-DAP WebUSB/WebHID 句柄
    const nav = globalThis.navigator as {
      usb?: { getDevices?(): Promise<Array<{ vendorId: number; productName?: string; opened: boolean; close(): Promise<void> }>> };
      hid?: { getDevices?(): Promise<Array<{ productName?: string; opened: boolean; close(): Promise<void> }>> };
    } | undefined;
    let closedCount = 0;
    try {
      if (typeof nav?.usb?.getDevices === 'function') {
        for (const d of await nav.usb.getDevices()) {
          if (d.opened) {
            await d.close().catch(() => undefined);
            closedCount++;
          }
        }
      }
      if (typeof nav?.hid?.getDevices === 'function') {
        for (const d of await nav.hid.getDevices()) {
          if (d.opened) {
            await d.close().catch(() => undefined);
            closedCount++;
          }
        }
      }
    } catch {
      // 忽略环境限制
    }
    if (closedCount > 0) {
      actions.push(`关闭了 ${closedCount} 个活动 USB/HID 句柄`);
    }
    debugSessionActive = false;
    tracingSessionActive = false;
    svdViewRef?.setDebugSessionActive(false);
    const postReleaseProbe = await inspectOpenedWebProbes();
    updateProbeStatusBar(
      'released',
      `USB 探针已彻底释放（当前 ${postReleaseProbe.openedNames.length} 个打开句柄），本地工具或其他网页现可直接使用。`
    );
    const summary =
      actions.length > 0
        ? `USB 调试探针已彻底释放（${actions.join('，')}），其他网页或本地工具现可直接使用。`
        : '确认无活动占用：ST-Link / CMSIS-DAP USB 接口当前已处于释放状态，其他网页或本地工具可直接使用。';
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
    },
    onSessionStateChange: (active) => {
      debugSessionActive = active;
      svdViewRef?.setDebugSessionActive(active);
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
      const gate = await arbiter.enforceSafetyGate(
        2,
        `SVD 写入外设寄存器 ${label} (0x${(address >>> 0).toString(16)}) = 0x${(value >>> 0).toString(16)}`,
        'user',
        false
      );
      if (!gate.allowed) return false;
      await active.writeMemoryU32(address, value);
      return true;
    },
  });
  svdViewRef = svdView;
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

  // 5. 左侧 WebviewView (`mambo.sidebar`)
  const sidebar = new MamboSidebarViewProvider({
    getState: () => ({
      ...state,
      workspaceMode: fs.getWorkspaceMode(),
      dirtyCount: fs.getDirtyFiles().length,
    }),
    onStateChange: (partial) => {
      const prevBoard = state.board;
      Object.assign(state, partial);
      if (partial.authMode) {
        arbiter.setAuthMode(partial.authMode);
      }
      if (partial.board && partial.board !== prevBoard) {
        void svdView.loadForBoard(partial.board);
      }
    },
    onAction: runAction,
  });
  sidebarRef = sidebar;
  context.subscriptions.push(
    vscode.window.registerWebviewViewProvider(MamboSidebarViewProvider.viewType, sidebar)
  );

  // 6. 注册全部命令
  const commands: Array<[string, () => Promise<void>]> = [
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

  // 7. 统一 MCP Router (6 大域 28 工具 + 3 条通道)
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
  mcpRouter.startAllTransports();
  activeRouter = mcpRouter;
  context.subscriptions.push(mcpRouter);

  fs.onDidChangeFile(() => {
    state.dirtyCount = fs.getDirtyFiles().length;
    sidebar.pushState();
  });

  return {
    fs,
    arbiter,
    terminal,
    indexer,
    mcpRouter,
    perfettoView,
    toolCount: MAMBO_MCP_TOOLS.length,
    setCoreAdapter(adapter: MamboCoreAdapter) {
      coreAdapter = adapter;
    },
  };
}

export function deactivate(): void {
  activeRouter?.dispose();
  activeRouter = undefined;
}
