// SPDX-License-Identifier: Apache-2.0

import * as vscode from 'vscode';
import type { FlashRunnerId, HardwareAuthMode, SidebarBuildState, SupportedBoardId } from './types';

export interface SidebarActionHandlers {
  getState(): SidebarBuildState;
  onStateChange(partial: Partial<SidebarBuildState>): void;
  onAction(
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
  ): Promise<void>;
}

function makeNonce(): string {
  const chars = 'ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789';
  let out = '';
  for (let i = 0; i < 24; i++) {
    out += chars.charAt(Math.floor(Math.random() * chars.length));
  }
  return out;
}

/**
 * 左侧 Mambo 快捷面板 WebviewViewProvider (`mambo.sidebar`)。
 * 硬性契约：所有一键大按钮均委托给主扩展在底部 `Mambo West` 终端同步回显并执行真实命令。
 */
export class MamboSidebarViewProvider implements vscode.WebviewViewProvider {
  static readonly viewType = 'mambo.sidebar';
  private view: vscode.WebviewView | undefined;

  constructor(private readonly handlers: SidebarActionHandlers) {}

  resolveWebviewView(webviewView: vscode.WebviewView): void {
    this.view = webviewView;
    webviewView.webview.options = { enableScripts: true };
    webviewView.webview.html = this.renderHtml(webviewView.webview);

    webviewView.webview.onDidReceiveMessage(async (msg: Record<string, unknown>) => {
      if (msg.type === 'ready') {
        this.pushState();
        return;
      }
      if (msg.type === 'update') {
        const partial: Partial<SidebarBuildState> = {};
        if (typeof msg.app === 'string') partial.app = msg.app;
        if (
          msg.board === 'robomaster_board_c' ||
          msg.board === 'dm_mc02' ||
          msg.board === 'robomaster_board_a'
        ) {
          partial.board = msg.board as SupportedBoardId;
        }
        if (msg.runner === 'stlink' || msg.runner === 'cmsis-dap') {
          partial.runner = msg.runner as FlashRunnerId;
        }
        if (typeof msg.pristine === 'boolean') partial.pristine = msg.pristine;
        if (typeof msg.debug === 'boolean') partial.debug = msg.debug;
        if (typeof msg.verbose === 'boolean') partial.verbose = msg.verbose;
        if (typeof msg.tracing === 'boolean') partial.tracing = msg.tracing;
        if (typeof msg.extraOverlay === 'string') partial.extraOverlay = msg.extraOverlay;
        if (typeof msg.extraConf === 'string') partial.extraConf = msg.extraConf;
        if (msg.authMode === 'prompt' || msg.authMode === 'session_trust') {
          partial.authMode = msg.authMode as HardwareAuthMode;
        }
        this.handlers.onStateChange(partial);
        this.pushState();
        return;
      }
      if (msg.type === 'action' && typeof msg.action === 'string') {
        const valid = new Set([
          'build',
          'dryRunBuild',
          'flash',
          'buildAndFlash',
          'debug',
          'openPlotter',
          'openPerfettoTrace',
          'faultDump',
          'precommit',
          'createPr',
          'importRepo',
          'openLocalFolder',
        ]);
        if (valid.has(msg.action)) {
          await this.handlers.onAction(
            msg.action as Parameters<SidebarActionHandlers['onAction']>[0]
          );
          this.pushState();
        }
      }
    });
  }

  pushState(): void {
    if (!this.view) return;
    void this.view.webview.postMessage({ type: 'state', state: this.handlers.getState() });
  }

  private renderHtml(webview: vscode.Webview): string {
    const nonce = makeNonce();
    return `<!DOCTYPE html>
<html lang="zh-CN">
<head>
  <meta charset="UTF-8" />
  <meta http-equiv="Content-Security-Policy" content="default-src 'none'; style-src ${webview.cspSource} 'unsafe-inline'; script-src 'nonce-${nonce}';" />
  <meta name="viewport" content="width=device-width, initial-scale=1.0" />
  <style>
    body {
      font-family: var(--vscode-font-family);
      font-size: var(--vscode-font-size);
      color: var(--vscode-foreground);
      padding: 10px;
      margin: 0;
    }
    .section {
      margin-bottom: 12px;
      padding-bottom: 10px;
      border-bottom: 1px solid var(--vscode-panel-border);
    }
    label {
      display: block;
      font-size: 11px;
      opacity: 0.85;
      margin-bottom: 3px;
      margin-top: 6px;
    }
    select, input[type="text"] {
      width: 100%;
      box-sizing: border-box;
      padding: 4px 6px;
      background: var(--vscode-input-background);
      color: var(--vscode-input-foreground);
      border: 1px solid var(--vscode-input-border, transparent);
      border-radius: 3px;
    }
    .row {
      display: flex;
      flex-wrap: wrap;
      gap: 6px 10px;
      margin-top: 8px;
      align-items: center;
    }
    .row label {
      display: inline-flex;
      align-items: center;
      gap: 4px;
      margin: 0;
    }
    .btn-grid {
      display: grid;
      grid-template-columns: 1fr 1fr;
      gap: 6px;
    }
    button {
      padding: 7px 8px;
      border: none;
      border-radius: 3px;
      cursor: pointer;
      font-size: 12px;
      font-weight: 600;
      background: var(--vscode-button-secondaryBackground);
      color: var(--vscode-button-secondaryForeground);
    }
    button:hover {
      background: var(--vscode-button-secondaryHoverBackground);
    }
    button.primary {
      grid-column: span 2;
      background: var(--vscode-button-background);
      color: var(--vscode-button-foreground);
    }
    button.primary:hover {
      background: var(--vscode-button-hoverBackground);
    }
    .badge {
      font-size: 11px;
      opacity: 0.8;
      margin-top: 6px;
    }
    .motto {
      margin-top: 12px;
      font-size: 10.5px;
      line-height: 1.45;
      font-style: italic;
      opacity: 0.42;
      transition: opacity 0.2s ease;
      user-select: text;
    }
    .motto:hover {
      opacity: 0.82;
    }
  </style>
</head>
<body>
  <div class="section">
    <label for="app">App (应用目录)</label>
    <select id="app"></select>

    <label for="board">Board (目标板卡)</label>
    <select id="board">
      <option value="robomaster_board_c">robomaster_board_c (C板 STM32F407)</option>
      <option value="dm_mc02">dm_mc02 (达妙 STM32H723)</option>
      <option value="robomaster_board_a">robomaster_board_a (A板 STM32F427)</option>
    </select>

    <label for="runner">Runner (烧录器)</label>
    <select id="runner">
      <option value="stlink">stlink (WebUSB)</option>
      <option value="cmsis-dap">cmsis-dap (WebHID 免驱)</option>
    </select>

    <div class="row">
      <label title="纯净重编：清空增量编译缓存后从头编译（保留板卡 SDK 预热基线）"><input type="checkbox" id="pristine" /> --pristine</label>
      <label title="调试模式：对用户源码使用 -Og -g 优化，保留完整局部变量、行号与单步调试信息"><input type="checkbox" id="debug" /> --debug</label>
      <label title="详细模式：打印每个编译单元与链接步骤的完整命令行"><input type="checkbox" id="verbose" /> -v</label>
      <label title="开启后优先使用 -tracing Board SDK 编译 SystemView 内核事件追踪"><input type="checkbox" id="tracing" /> Tracing (SystemView SDK)</label>
    </div>

    <label for="extraOverlay">Extra Overlay (.overlay)</label>
    <input type="text" id="extraOverlay" placeholder="可选，例如 app.overlay" />

    <label for="extraConf">Extra Conf (.conf)</label>
    <input type="text" id="extraConf" placeholder="可选，例如 prj_debug.conf" />
  </div>

  <div class="section">
    <div class="btn-grid">
      <button class="primary" data-action="buildAndFlash">Build &amp; Flash</button>
      <button data-action="build">West Build</button>
      <button data-action="flash">West Flash</button>
      <button data-action="debug" title="启动 Web GDB 硬件单步断点调试 (F5)">Debug (F5)</button>
      <button data-action="openPerfettoTrace" title="打开 Perfetto 实时追踪面板，采集 Cortex-M 线程调度、热点与变量曲线">Perfetto Trace</button>
      <button data-action="openPlotter">RTT Plotter</button>
      <button data-action="faultDump">Fault 诊断</button>
      <button data-action="precommit">Pre-commit</button>
      <button data-action="createPr">Commit &amp; PR</button>
      <button data-action="dryRunBuild">构建检视 (Dry-Run)</button>
      <button data-action="importRepo">导入外部仓库</button>
      <button data-action="openLocalFolder">打开本地文件夹</button>
    </div>
  </div>

  <div class="section" style="border-bottom: none;">
    <label for="authMode">Agent 硬件控制授权</label>
    <select id="authMode">
      <option value="prompt">每次弹窗确认 (默认安全)</option>
      <option value="session_trust">会话信任自动烧录 (仅 Level 1)</option>
    </select>
    <div class="badge" id="statusBadge">Workspace: - | Dirty: 0</div>
    <p class="motto">You launch a thousand Chromium instances every day &mdash; how about you make sure this is one of them?</p>
  </div>

  <script nonce="${nonce}">
    const vscode = acquireVsCodeApi();
    const els = {
      app: document.getElementById('app'),
      board: document.getElementById('board'),
      runner: document.getElementById('runner'),
      pristine: document.getElementById('pristine'),
      debug: document.getElementById('debug'),
      verbose: document.getElementById('verbose'),
      tracing: document.getElementById('tracing'),
      extraOverlay: document.getElementById('extraOverlay'),
      extraConf: document.getElementById('extraConf'),
      authMode: document.getElementById('authMode'),
      statusBadge: document.getElementById('statusBadge'),
    };

    function sendUpdate() {
      vscode.postMessage({
        type: 'update',
        app: els.app.value,
        board: els.board.value,
        runner: els.runner.value,
        pristine: els.pristine.checked,
        debug: els.debug.checked,
        verbose: els.verbose.checked,
        tracing: els.tracing.checked,
        extraOverlay: els.extraOverlay.value,
        extraConf: els.extraConf.value,
        authMode: els.authMode.value,
      });
    }

    ['change', 'input'].forEach((evt) => {
      els.extraOverlay.addEventListener(evt, sendUpdate);
      els.extraConf.addEventListener(evt, sendUpdate);
    });
    let runnerManuallySet = false;
    els.runner.addEventListener('change', () => {
      runnerManuallySet = true;
    });
    els.board.addEventListener('change', () => {
      if (!runnerManuallySet) {
        els.runner.value = els.board.value === 'dm_mc02' ? 'cmsis-dap' : 'stlink';
      }
    });
    ['app', 'board', 'runner', 'pristine', 'debug', 'verbose', 'tracing', 'authMode'].forEach((k) => {
      els[k].addEventListener('change', sendUpdate);
    });

    document.querySelectorAll('button[data-action]').forEach((btn) => {
      btn.addEventListener('click', () => {
        vscode.postMessage({ type: 'action', action: btn.dataset.action });
      });
    });

    window.addEventListener('message', (event) => {
      const msg = event.data;
      if (msg.type !== 'state') return;
      const st = msg.state;
      const apps = Array.isArray(st.apps) ? st.apps : [];
      if (els.app.options.length !== apps.length || Array.from(els.app.options).some((o, i) => o.value !== apps[i])) {
        els.app.innerHTML = '';
        apps.forEach((a) => {
          const opt = document.createElement('option');
          opt.value = a;
          opt.textContent = a;
          els.app.appendChild(opt);
        });
      }
      els.app.value = st.app;
      els.board.value = st.board;
      els.runner.value = st.runner;
      els.pristine.checked = Boolean(st.pristine);
      els.debug.checked = Boolean(st.debug);
      els.verbose.checked = Boolean(st.verbose);
      els.tracing.checked = Boolean(st.tracing);
      if (document.activeElement !== els.extraOverlay) els.extraOverlay.value = st.extraOverlay || '';
      if (document.activeElement !== els.extraConf) els.extraConf.value = st.extraConf || '';
      els.authMode.value = st.authMode;
      els.statusBadge.textContent = 'Workspace: ' + st.workspaceMode + ' | Dirty: ' + st.dirtyCount;
    });

    vscode.postMessage({ type: 'ready' });
  </script>
</body>
</html>`;
  }
}
