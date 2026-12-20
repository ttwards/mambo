// SPDX-License-Identifier: Apache-2.0

import * as vscode from 'vscode';
import type {
  BuildOptLevel,
  FlashRunnerId,
  HardwareAuthMode,
  SidebarBuildState,
  SupportedBoardId,
} from './types';

export const LEGACY_SIDEBAR_ACTIONS = [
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
  'releaseUsb',
  'clearAssetCache',
] as const;

export const EXTRA_SIDEBAR_ACTIONS = [
  'openBuildAnalyzer',
  'openPinoutInspector',
  'openMenuconfig',
  'openHexMemory',
  'openCrashInspector',
  'openTargetConsole',
  'selectProbe',
  'exportReproBundle',
  'importReproBundle',
  'precacheOfflinePwa',
  'exportSdkOverridePatch',
] as const;

export const SIDEBAR_ACTIONS = [
  ...LEGACY_SIDEBAR_ACTIONS,
  ...EXTRA_SIDEBAR_ACTIONS,
] as const;

export type SidebarAction = (typeof SIDEBAR_ACTIONS)[number];

const VALID_SIDEBAR_ACTIONS: ReadonlySet<string> = new Set<string>(SIDEBAR_ACTIONS);

export interface SidebarActionHandlers {
  getState(): SidebarBuildState;
  onStateChange(partial: Partial<SidebarBuildState>): void;
  onAction(action: SidebarAction | (string & {})): Promise<void>;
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
        if (typeof msg.swdSpeedKhz === 'number' && Number.isFinite(msg.swdSpeedKhz) && msg.swdSpeedKhz >= 0) {
          partial.swdSpeedKhz = Math.round(msg.swdSpeedKhz);
        }
        if (typeof msg.flashVerify === 'boolean') partial.flashVerify = msg.flashVerify;
        if (typeof msg.flashReset === 'boolean') partial.flashReset = msg.flashReset;
        if (
          msg.optLevel === 'default' ||
          msg.optLevel === 'Og' ||
          msg.optLevel === 'O0' ||
          msg.optLevel === 'O2' ||
          msg.optLevel === 'Os'
        ) {
          partial.optLevel = msg.optLevel as BuildOptLevel;
        }
        if (typeof msg.optAll === 'boolean') partial.optAll = msg.optAll;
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
        if (VALID_SIDEBAR_ACTIONS.has(msg.action)) {
          await this.handlers.onAction(msg.action as SidebarAction);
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
    .two-col {
      display: grid;
      grid-template-columns: 1fr 1fr;
      gap: 6px;
      margin-top: 6px;
    }
    .two-col > div > label {
      margin-top: 0;
    }
    details.diag-box,
    details.advanced-box {
      margin-bottom: 10px;
      padding: 6px 8px;
      border: 1px solid var(--vscode-panel-border);
      border-radius: 4px;
      background: var(--vscode-sideBarSectionHeader-background, transparent);
    }
    details.diag-box > summary,
    details.advanced-box > summary {
      cursor: pointer;
      font-size: 11.5px;
      font-weight: 600;
      opacity: 0.9;
      user-select: none;
      list-style-position: inside;
    }
    details.diag-box[open] > summary,
    details.advanced-box[open] > summary {
      margin-bottom: 6px;
      padding-bottom: 4px;
      border-bottom: 1px solid var(--vscode-panel-border);
    }
    .diag-grid {
      display: grid;
      grid-template-columns: 1fr 1fr;
      gap: 5px;
    }
    .mini-actions {
      display: grid;
      grid-template-columns: 1fr 1fr;
      gap: 6px;
      margin-top: 10px;
    }
    .row label.disabled-opt {
      opacity: 0.45;
    }
    button.mini-btn {
      padding: 5px 6px;
      font-size: 11px;
      font-weight: 500;
      line-height: 1.25;
      overflow: hidden;
      text-overflow: ellipsis;
      white-space: nowrap;
    }
    button.full-span {
      grid-column: span 2;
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
    .status-panel {
      display: flex;
      flex-direction: column;
      gap: 3px;
      margin-top: 6px;
    }
    .badge {
      font-size: 11px;
      line-height: 1.35;
      color: var(--vscode-descriptionForeground, var(--vscode-foreground));
      word-break: break-word;
    }
    .badge-sub {
      font-size: 10.5px;
    }
    .badge-accent {
      color: var(--vscode-charts-orange, var(--vscode-editorWarning-foreground, #cca700));
      font-weight: 600;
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

    <div class="two-col">
      <div>
        <label for="runner">Runner (烧录器)</label>
        <select id="runner">
          <option value="stlink">stlink (WebUSB)</option>
          <option value="cmsis-dap">cmsis-dap (WebHID)</option>
        </select>
      </div>
      <div>
        <label for="swdSpeedKhz">SWD 频率</label>
        <select id="swdSpeedKhz" title="统一作用于烧录、Web GDB 调试、Perfetto 追踪与 Fault 诊断；飞线长或干扰大时可降频">
          <option value="0">Auto (1.8M/4M)</option>
          <option value="4000">4 MHz</option>
          <option value="1800">1.8 MHz (稳健)</option>
          <option value="950">950 kHz</option>
          <option value="480">480 kHz</option>
          <option value="240">240 kHz</option>
          <option value="125">125 kHz</option>
        </select>
      </div>
    </div>

    <div class="row">
      <label title="纯净重编：清空增量编译缓存后从头编译（保留板卡 SDK 预热基线）"><input type="checkbox" id="pristine" /> --pristine</label>
      <label title="调试模式：对用户源码使用 -Og -g 优化，保留完整局部变量、行号与单步调试信息"><input type="checkbox" id="debug" /> --debug</label>
      <label title="详细模式：打印每个编译单元与链接步骤的完整命令行"><input type="checkbox" id="verbose" /> -v</label>
      <label title="开启后优先使用 -tracing Board SDK 编译 SystemView 内核事件追踪"><input type="checkbox" id="tracing" /> Tracing (SystemView SDK)</label>
    </div>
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

  <details class="diag-box">
    <summary>诊断分析与赛场工具</summary>
    <div class="diag-grid">
      <button class="mini-btn" data-action="openBuildAnalyzer" title="查看固件 Flash / SRAM 内存占用、段分布与符号体积剖析">Build Analyzer</button>
      <button class="mini-btn" data-action="openPinoutInspector" title="查看芯片引脚复用、外设分配与 Devicetree 配置">Pinout &amp; DTS</button>
      <button class="mini-btn" data-action="openMenuconfig" title="可视化浏览与编辑 Zephyr Kconfig 配置项">Menuconfig</button>
      <button class="mini-btn" data-action="openHexMemory" title="打开十六进制内存检视器，读取目标 MCU 实时内存">Hex Memory</button>
      <button class="mini-btn" data-action="openCrashInspector" title="深度解析 Cortex-M HardFault / BusFault 寄存器与调用栈">Crash Inspector</button>
      <button class="mini-btn" data-action="openTargetConsole" title="打开目标板串口 / RTT 交互控制台">Target Console</button>
      <button class="mini-btn" data-action="selectProbe" title="在多台已连接的 ST-Link / CMSIS-DAP 探针间指定当前目标">多探针切换</button>
      <button class="mini-btn" data-action="exportReproBundle" title="将当前代码修改、配置与诊断上下文打包为可分享的现场复现包">分享现场包</button>
      <button class="mini-btn" data-action="importReproBundle" title="从分享链接或现场包恢复代码、板卡与构建配置">导入现场包</button>
      <button class="mini-btn" data-action="precacheOfflinePwa" title="预下载工具链、Board SDK 与静态资源以支持赛场断网离线编译烧录">离线 PWA 预缓存</button>
    </div>
  </details>

  <details class="advanced-box">
    <summary>高级构建与硬件设置</summary>

    <label for="optLevel">优化等级</label>
    <select id="optLevel" title="覆写用户源码编译器优化等级，并自动隔离增量 .o 缓存">
      <option value="default">默认 (SDK)</option>
      <option value="Og">-Og (调试友好)</option>
      <option value="O0">-O0 (零优化)</option>
      <option value="O2">-O2 (速度优先)</option>
      <option value="Os">-Os (体积优先)</option>
    </select>

    <div class="row">
      <label id="optAllLabel" title="连同底层 Zephyr / HAL / Mambo 驱动按所选优化等级全源码重编并缓存到本地（首次约 1.5~2.5 分钟，后续改 main.c 仍秒编）"><input type="checkbox" id="optAll" /> 连同底层 Zephyr/HAL/驱动一并重编 (--opt-all)</label>
    </div>

    <div class="row">
      <label title="烧录后逐字节回读 Flash 校验一致性（关闭后附加 --no-verify）"><input type="checkbox" id="flashVerify" /> 100% 回读校验 (--verify)</label>
      <label title="烧录完成后软复位运行新固件（关闭后保持停核并附加 --no-reset）"><input type="checkbox" id="flashReset" /> 烧录后自动复位 (--reset)</label>
    </div>

    <label for="extraOverlay">Extra Overlay (.overlay)</label>
    <input type="text" id="extraOverlay" placeholder="可选，例如 app.overlay" />

    <label for="extraConf">Extra Conf (.conf)</label>
    <input type="text" id="extraConf" placeholder="可选，例如 prj_debug.conf" />

    <label for="authMode">Agent 硬件控制授权</label>
    <select id="authMode">
      <option value="prompt">每次弹窗确认 (默认安全)</option>
      <option value="session_trust">会话信任自动烧录 (仅 Level 1)</option>
    </select>

    <div class="mini-actions">
      <button class="mini-btn" data-action="releaseUsb" title="停止调试/追踪并立即关闭所有打开的 WebUSB/WebHID 探针句柄">释放 USB 探针</button>
      <button class="mini-btn" data-action="clearAssetCache" title="清理本地浏览器持久化缓存的 Wasm 工具链、SDK 与 GDB 资源">清理本地工具链缓存</button>
      <button class="mini-btn full-span" data-action="exportSdkOverridePatch" title="导出针对底层 Board SDK / Zephyr 源码的本地覆写补丁">导出 SDK 覆写补丁</button>
    </div>
  </details>

  <div class="section" style="border-bottom: none; padding-bottom: 0;">
    <div class="status-panel">
      <div class="badge" id="statusBadge">Workspace: - | Dirty: 0</div>
      <div class="badge badge-sub" id="probePwaBadge">
        <span id="probePwaText">探针: 自动 | 离线 PWA: 在线</span><span id="sdkOverrideBadge" class="badge-accent" hidden></span>
      </div>
    </div>
    <p class="motto">You launch a thousand Chromium instances every day &mdash; how about you make sure this is one of them?</p>
  </div>

  <script nonce="${nonce}">
    const vscode = acquireVsCodeApi();
    const els = {
      app: document.getElementById('app'),
      board: document.getElementById('board'),
      runner: document.getElementById('runner'),
      swdSpeedKhz: document.getElementById('swdSpeedKhz'),
      optLevel: document.getElementById('optLevel'),
      optAll: document.getElementById('optAll'),
      optAllLabel: document.getElementById('optAllLabel'),
      flashVerify: document.getElementById('flashVerify'),
      flashReset: document.getElementById('flashReset'),
      pristine: document.getElementById('pristine'),
      debug: document.getElementById('debug'),
      verbose: document.getElementById('verbose'),
      tracing: document.getElementById('tracing'),
      extraOverlay: document.getElementById('extraOverlay'),
      extraConf: document.getElementById('extraConf'),
      authMode: document.getElementById('authMode'),
      statusBadge: document.getElementById('statusBadge'),
      probePwaText: document.getElementById('probePwaText'),
      sdkOverrideBadge: document.getElementById('sdkOverrideBadge'),
    };

    function syncOptAllDisabled() {
      const isDefault = els.optLevel.value === 'default';
      els.optAll.disabled = isDefault;
      els.optAllLabel.classList.toggle('disabled-opt', isDefault);
    }

    function sendUpdate() {
      syncOptAllDisabled();
      vscode.postMessage({
        type: 'update',
        app: els.app.value,
        board: els.board.value,
        runner: els.runner.value,
        swdSpeedKhz: Number(els.swdSpeedKhz.value) || 0,
        optLevel: els.optLevel.value,
        optAll: els.optAll.checked,
        flashVerify: els.flashVerify.checked,
        flashReset: els.flashReset.checked,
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
    [
      'app',
      'board',
      'runner',
      'swdSpeedKhz',
      'optLevel',
      'optAll',
      'flashVerify',
      'flashReset',
      'pristine',
      'debug',
      'verbose',
      'tracing',
      'authMode',
    ].forEach((k) => {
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
        els.app.textContent = '';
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
      els.swdSpeedKhz.value = String(typeof st.swdSpeedKhz === 'number' ? st.swdSpeedKhz : 0);
      els.optLevel.value = st.optLevel || 'default';
      els.optAll.checked = Boolean(st.optAll);
      syncOptAllDisabled();
      els.flashVerify.checked = st.flashVerify !== false;
      els.flashReset.checked = st.flashReset !== false;
      els.pristine.checked = Boolean(st.pristine);
      els.debug.checked = Boolean(st.debug);
      els.verbose.checked = Boolean(st.verbose);
      els.tracing.checked = Boolean(st.tracing);
      if (document.activeElement !== els.extraOverlay) els.extraOverlay.value = st.extraOverlay || '';
      if (document.activeElement !== els.extraConf) els.extraConf.value = st.extraConf || '';
      els.authMode.value = st.authMode;
      els.statusBadge.textContent = 'Workspace: ' + (st.workspaceMode || '-') + ' | Dirty: ' + (st.dirtyCount ?? 0);
      const probeLabel =
        typeof st.activeProbeLabel === 'string' && st.activeProbeLabel.trim()
          ? st.activeProbeLabel.trim()
          : '自动';
      const pwaStatus = st.offlineReady ? '已就绪' : '在线';
      els.probePwaText.textContent = '探针: ' + probeLabel + ' | 离线 PWA: ' + pwaStatus;
      const overrideCount =
        typeof st.sdkOverrideCount === 'number' && Number.isFinite(st.sdkOverrideCount) && st.sdkOverrideCount > 0
          ? Math.floor(st.sdkOverrideCount)
          : 0;
      if (overrideCount > 0) {
        els.sdkOverrideBadge.textContent = ' | SDK 覆写: ' + overrideCount;
        els.sdkOverrideBadge.hidden = false;
      } else {
        els.sdkOverrideBadge.textContent = '';
        els.sdkOverrideBadge.hidden = true;
      }
    });

    vscode.postMessage({ type: 'ready' });
  </script>
</body>
</html>`;
  }
}
