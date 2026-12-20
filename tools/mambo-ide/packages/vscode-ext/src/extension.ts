// SPDX-License-Identifier: Apache-2.0

import * as vscode from 'vscode';
import {
  MAMBO_FS_SCHEME,
  MamboFsProvider,
  parseDeepLinkParams,
} from './mambo-fs-provider';
import { HardwareArbiter } from './hardware-arbiter';
import { MamboWestTerminal } from './west-terminal';
import { MamboSidebarViewProvider } from './sidebar-view';
import { CSymbolIndexer } from './c-symbol-indexer';
import { MAMBO_MCP_TOOLS, MamboMcpRouter } from './agent-bridge';
import { DefaultMamboCoreAdapter } from './default-core-adapter';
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
    pristine: false,
    verbose: false,
    extraOverlay: '',
    extraConf: '',
    authMode: cfg.get<HardwareAuthMode>('agent.hardwareAuthMode', 'prompt'),
    apps: [],
    workspaceMode: 'memory',
    dirtyCount: 0,
    mountedRepos: [],
  };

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

  // 3. 开放式多仓库管理器 + 原生 Pseudoterminal (`Mambo West`)
  const repoManager = new RepoWorkspaceManager();
  let sidebarRef: MamboSidebarViewProvider | undefined;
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

  const createWestTerminalPty = (): MamboWestTerminal =>
    new MamboWestTerminal(
      context,
      fs,
      arbiter,
      getCoreAdapter,
      () => ({ app: state.app, board: state.board, runner: state.runner }),
      repoManager,
      () => syncWorkspaceState()
    );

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
    if (state.verbose) parts.push('-v');
    if (state.extraOverlay.trim()) parts.push('--extra-dtc-overlay', state.extraOverlay.trim());
    if (state.extraConf.trim()) parts.push('--extra-conf', state.extraConf.trim());
    parts.push(state.app);
    return parts.join(' ');
  };

  const buildFlashCommand = (): string => `west flash --board ${state.board} -r ${state.runner}`;

  const runAction = async (
    action:
      | 'build'
      | 'dryRunBuild'
      | 'flash'
      | 'buildAndFlash'
      | 'openPlotter'
      | 'faultDump'
      | 'precommit'
      | 'createPr'
      | 'importRepo'
      | 'openLocalFolder'
      | 'exportPatch'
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
      case 'openPlotter':
        await terminal.runCommand('west rtt', true);
        break;
      case 'faultDump':
        await terminal.runCommand('west fault-dump', true);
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

  // 5. 左侧 WebviewView (`mambo.sidebar`)
  const sidebar = new MamboSidebarViewProvider({
    getState: () => ({
      ...state,
      workspaceMode: fs.getWorkspaceMode(),
      dirtyCount: fs.getDirtyFiles().length,
    }),
    onStateChange: (partial) => {
      Object.assign(state, partial);
      if (partial.authMode) {
        arbiter.setAuthMode(partial.authMode);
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
    ['mambo.newTerminal', async () => { openNewWestTerminal(); }],
  ];
  for (const [id, handler] of commands) {
    context.subscriptions.push(vscode.commands.registerCommand(id, handler));
  }

  // 7. 统一 MCP Router (6 大域 27 工具 + 3 条通道)
  const mcpRouter = new MamboMcpRouter(
    fs,
    arbiter,
    terminal,
    indexer,
    getCoreAdapter,
    () => ({ app: state.app, board: state.board, runner: state.runner }),
    cfg.get<string>('bridge.wsUrl', 'ws://127.0.0.1:17890')
  );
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
