// SPDX-License-Identifier: Apache-2.0

import * as vscode from 'vscode';
import type { SupportedBoardId } from './types';

export type KconfigValueType = 'bool' | 'int' | 'hex' | 'string' | 'choice';

export interface KconfigSymbolItem {
  name: string;
  prompt?: string;
  type: KconfigValueType;
  category: string;
  value: boolean | number | string;
  defaultValue: boolean | number | string;
  dependsOn?: string[];
  dependencyMet?: boolean;
  help?: string;
  choices?: string[];
  min?: number;
  max?: number;
}

export interface KconfigLoadResult {
  appPath: string;
  prjConfPath?: string;
  board?: SupportedBoardId;
  categories?: string[];
  symbols: KconfigSymbolItem[];
}

export interface KconfigApplyResult {
  ok: boolean;
  engine: 'pyodide' | 'deterministic-merge';
  durationMs: number;
  updatedKeys?: string[];
  message?: string;
}

export interface MenuconfigViewDeps {
  loadConfig: () => Promise<KconfigLoadResult | undefined>;
  applyAndRegenerate: (
    changes: Record<string, boolean | number | string>,
    appPath: string
  ) => Promise<KconfigApplyResult>;
  getInitialConfig?: () => KconfigLoadResult | undefined;
}

const DEFAULT_CATEGORIES = [
  'ARES / Mambo',
  'Zephyr Kernel',
  'Drivers',
  'Tracing & Logging',
];

function makeNonce(): string {
  const chars = 'ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789';
  let out = '';
  for (let i = 0; i < 24; i++) {
    out += chars.charAt(Math.floor(Math.random() * chars.length));
  }
  return out;
}

export function buildMenuconfigCsp(cspSource: string, nonce: string): string {
  return [
    "default-src 'none'",
    `img-src ${cspSource} data:`,
    `style-src ${cspSource} 'unsafe-inline'`,
    `script-src 'nonce-${nonce}'`,
  ].join('; ');
}

export function formatRegenEngineLabel(engine: 'pyodide' | 'deterministic-merge'): string {
  return engine === 'pyodide' ? 'Pyodide 真实重生成' : '确定性增量合并';
}

export function normalizeKconfigInputValue(
  type: KconfigValueType,
  raw: unknown
): boolean | number | string {
  if (type === 'bool') {
    if (typeof raw === 'boolean') return raw;
    if (typeof raw === 'string') return raw === 'y' || raw === 'true' || raw === '1';
    return Boolean(raw);
  }
  if (type === 'int') {
    const n = typeof raw === 'number' ? raw : Number(String(raw ?? '').trim());
    return Number.isFinite(n) ? Math.trunc(n) : 0;
  }
  if (type === 'hex') {
    const s = String(raw ?? '').trim();
    if (!s) return '0x0';
    return s.startsWith('0x') || s.startsWith('0X') ? s : '0x' + s;
  }
  return String(raw ?? '');
}

/**
 * VS Code Editor Tab：`Mambo: Kconfig Menuconfig` (`mambo.menuconfig`)
 * 左侧分类树 + 右侧符号编辑表，支持按 CONFIG_* 搜索、仅看已修改、依赖标签、help 折叠与一键应用到 prj.conf 并热重生成。
 */
export class MamboMenuconfigPanel implements vscode.Disposable {
  static readonly viewType = 'mambo.menuconfig';

  private panel: vscode.WebviewPanel | undefined;
  private appPath = '';
  private prjConfPath = 'prj.conf';
  private board: SupportedBoardId | undefined;
  private categories: string[] = [...DEFAULT_CATEGORIES];
  private symbols: KconfigSymbolItem[] = [];
  private originalValues = new Map<string, boolean | number | string>();
  private draftValues = new Map<string, boolean | number | string>();
  private loading = false;
  private applying = false;
  private lastApplyResult: KconfigApplyResult | undefined;
  private notice: { level: 'info' | 'ok' | 'warn' | 'error'; text: string } | undefined;
  private readonly disposables: vscode.Disposable[] = [];

  constructor(private readonly deps: MenuconfigViewDeps) {
    const init = deps.getInitialConfig?.();
    if (init) {
      this.applyLoadedConfig(init);
    }
  }

  async openPanel(options?: { reload?: boolean }): Promise<void> {
    if (this.panel) {
      this.panel.reveal(vscode.ViewColumn.One, false);
    } else {
      const panel = vscode.window.createWebviewPanel(
        MamboMenuconfigPanel.viewType,
        'Mambo: Kconfig Menuconfig',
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
      const dispDisp = panel.onDidDispose(() => {
        this.panel = undefined;
        msgDisp.dispose();
        dispDisp.dispose();
      });
      this.disposables.push(msgDisp, dispDisp);
    }

    if (options?.reload || this.symbols.length === 0) {
      await this.reload();
    } else {
      this.pushState();
    }
  }

  async reload(): Promise<void> {
    if (this.loading) return;
    this.loading = true;
    this.pushState();
    try {
      const loaded = await this.deps.loadConfig();
      if (loaded) {
        this.applyLoadedConfig(loaded);
        this.notice = {
          level: 'info',
          text: `已加载 ${loaded.appPath}（共 ${loaded.symbols.length} 项 Kconfig 符号）`,
        };
      } else {
        this.notice = { level: 'warn', text: '未能加载 Kconfig 符号树，请检查当前 App 与 prj.conf。' };
      }
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err);
      this.notice = { level: 'error', text: `加载 Kconfig 失败：${msg}` };
    } finally {
      this.loading = false;
      this.pushState();
    }
  }

  private applyLoadedConfig(loaded: KconfigLoadResult): void {
    this.appPath = loaded.appPath;
    this.prjConfPath = loaded.prjConfPath ?? `${loaded.appPath}/prj.conf`;
    this.board = loaded.board;
    this.symbols = loaded.symbols.map((s) => ({ ...s }));
    this.originalValues.clear();
    this.draftValues.clear();
    for (const s of this.symbols) {
      this.originalValues.set(s.name, s.value);
      this.draftValues.set(s.name, s.value);
    }
    const catSet = new Set<string>(loaded.categories ?? DEFAULT_CATEGORIES);
    for (const s of this.symbols) {
      if (s.category) catSet.add(s.category);
    }
    this.categories = Array.from(catSet);
  }

  setSymbolValue(name: string, rawValue: unknown): boolean {
    const sym = this.symbols.find((s) => s.name === name);
    if (!sym) return false;
    const normalized = normalizeKconfigInputValue(sym.type, rawValue);
    this.draftValues.set(name, normalized);
    this.pushState();
    return true;
  }

  resetSymbolToDefault(name: string): boolean {
    const sym = this.symbols.find((s) => s.name === name);
    if (!sym) return false;
    this.draftValues.set(name, sym.defaultValue);
    this.pushState();
    return true;
  }

  getPendingChanges(): Record<string, boolean | number | string> {
    const diff: Record<string, boolean | number | string> = {};
    for (const s of this.symbols) {
      const cur = this.draftValues.get(s.name);
      const orig = this.originalValues.get(s.name);
      if (cur !== undefined && cur !== orig) {
        diff[s.name] = cur;
      }
    }
    return diff;
  }

  async applyChanges(): Promise<KconfigApplyResult | undefined> {
    if (this.applying) return undefined;
    const changes = this.getPendingChanges();
    const changeKeys = Object.keys(changes);
    if (changeKeys.length === 0) {
      this.notice = { level: 'info', text: '没有待写入的修改项。' };
      this.pushState();
      return undefined;
    }

    this.applying = true;
    this.notice = { level: 'info', text: `正在应用 ${changeKeys.length} 项配置到 prj.conf 并热重生成...` };
    this.pushState();

    try {
      const res = await this.deps.applyAndRegenerate(changes, this.appPath);
      this.lastApplyResult = res;
      if (res.ok) {
        for (const [k, v] of Object.entries(changes)) {
          this.originalValues.set(k, v);
          const sym = this.symbols.find((s) => s.name === k);
          if (sym) sym.value = v;
        }
        const engineLabel = formatRegenEngineLabel(res.engine);
        this.notice = {
          level: 'ok',
          text:
            res.message ??
            `已应用 ${changeKeys.length} 项修改 · 引擎：${engineLabel} (${Math.round(res.durationMs)} ms)`,
        };
      } else {
        this.notice = {
          level: 'error',
          text: res.message ?? '应用到 prj.conf 并热重生成失败',
        };
      }
      return res;
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err);
      this.notice = { level: 'error', text: `热重生成异常：${msg}` };
      return {
        ok: false,
        engine: 'deterministic-merge',
        durationMs: 0,
        message: msg,
      };
    } finally {
      this.applying = false;
      this.pushState();
    }
  }

  async handleWebviewMessage(msg: Record<string, unknown>): Promise<void> {
    const type = typeof msg.type === 'string' ? msg.type : '';
    switch (type) {
      case 'ready':
        this.pushState();
        return;
      case 'reload':
        await this.reload();
        return;
      case 'setValue':
        if (typeof msg.name === 'string') {
          this.setSymbolValue(msg.name, msg.value);
        }
        return;
      case 'resetDefault':
        if (typeof msg.name === 'string') {
          this.resetSymbolToDefault(msg.name);
        }
        return;
      case 'applyAndRegenerate':
        await this.applyChanges();
        return;
      default:
        return;
    }
  }

  pushState(): void {
    if (!this.panel) return;
    const pendingChanges = this.getPendingChanges();
    const modifiedKeys = new Set(Object.keys(pendingChanges));
    void this.panel.webview.postMessage({
      type: 'state',
      state: {
        appPath: this.appPath,
        prjConfPath: this.prjConfPath,
        board: this.board,
        loading: this.loading,
        applying: this.applying,
        categories: this.categories,
        modifiedCount: modifiedKeys.size,
        lastApplyResult: this.lastApplyResult
          ? {
              ...this.lastApplyResult,
              engineLabel: formatRegenEngineLabel(this.lastApplyResult.engine),
            }
          : undefined,
        notice: this.notice,
        symbols: this.symbols.map((s) => {
          const currentValue = this.draftValues.get(s.name) ?? s.value;
          const isModified = modifiedKeys.has(s.name);
          const isDefault = currentValue === s.defaultValue;
          return {
            ...s,
            currentValue,
            isModified,
            isDefault,
          };
        }),
      },
    });
  }

  dispose(): void {
    if (this.panel) {
      this.panel.dispose();
      this.panel = undefined;
    }
    for (const d of this.disposables) {
      d.dispose();
    }
    this.disposables.length = 0;
  }

  renderHtml(webview: vscode.Webview): string {
    const nonce = makeNonce();
    const csp = buildMenuconfigCsp(webview.cspSource, nonce);

    return `<!DOCTYPE html>
<html lang="zh-CN">
<head>
  <meta charset="UTF-8" />
  <meta http-equiv="Content-Security-Policy" content="${csp}" />
  <meta name="viewport" content="width=device-width, initial-scale=1.0" />
  <title>Mambo: Kconfig Menuconfig</title>
  <style>
    * { box-sizing: border-box; }
    html { width: 100%; height: 100%; margin: 0; padding: 0; }
    html, :root { --mambo-mono-font: 'Cascadia Mono', 'JetBrains Mono', Consolas, 'SFMono-Regular', Menlo, var(--vscode-font-family, 'PingFang SC', 'Hiragino Sans GB', 'Microsoft YaHei UI', 'Microsoft YaHei', sans-serif), monospace; }
    body {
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
      padding: 9px 14px;
      border-bottom: 1px solid var(--vscode-panel-border);
      background: var(--vscode-editorWidget-background, var(--vscode-sideBar-background));
      display: flex;
      flex-direction: column;
      gap: 7px;
      flex-shrink: 0;
    }
    .bar-row {
      display: flex;
      align-items: center;
      justify-content: space-between;
      gap: 8px;
      flex-wrap: wrap;
    }
    .group {
      display: flex;
      align-items: center;
      gap: 7px;
      flex-wrap: wrap;
    }
    .path-badge {
      padding: 2px 9px;
      border-radius: 10px;
      font-family: var(--mambo-mono-font);
      font-size: 11.5px;
      font-weight: 600;
      background: rgba(55, 148, 255, 0.16);
      color: var(--vscode-charts-blue, #3794ff);
      border: 1px solid rgba(55, 148, 255, 0.38);
    }
    .engine-badge {
      padding: 2px 9px;
      border-radius: 10px;
      font-size: 11px;
      font-variant-numeric: tabular-nums;
      background: rgba(56, 161, 105, 0.18);
      border: 1px solid rgba(56, 161, 105, 0.5);
      color: var(--vscode-charts-green, #4ec9b0);
    }
    .engine-badge.hidden { display: none; }
    input[type="text"], input[type="number"], select {
      height: 25px;
      padding: 2px 8px;
      font-size: 12px;
      background: var(--vscode-input-background);
      color: var(--vscode-input-foreground);
      border: 1px solid var(--vscode-input-border, var(--vscode-panel-border));
      border-radius: 3px;
      outline: none;
    }
    input[type="text"]:focus, input[type="number"]:focus, select:focus {
      border-color: var(--vscode-focusBorder, #007acc);
    }
    #searchInput {
      width: min(260px, 46vw);
      font-family: var(--mambo-mono-font);
    }
    .toggle-label {
      display: inline-flex;
      align-items: center;
      gap: 5px;
      font-size: 11.5px;
      cursor: pointer;
    }
    button {
      height: 26px;
      padding: 0 11px;
      border: none;
      border-radius: 3px;
      cursor: pointer;
      font-size: 12px;
      font-weight: 500;
      white-space: nowrap;
      background: var(--vscode-button-secondaryBackground);
      color: var(--vscode-button-secondaryForeground);
    }
    button:hover:not(:disabled) { background: var(--vscode-button-secondaryHoverBackground); }
    button:disabled { opacity: 0.45; cursor: not-allowed; }
    button.primary {
      background: var(--vscode-button-background);
      color: var(--vscode-button-foreground);
      font-weight: 600;
    }
    button.primary:hover:not(:disabled) { background: var(--vscode-button-hoverBackground); }
    .notice {
      display: none;
      padding: 5px 14px;
      font-size: 11.5px;
      border-bottom: 1px solid var(--vscode-panel-border);
      background: var(--vscode-editorWidget-background);
      flex-shrink: 0;
    }
    .notice.visible { display: block; }
    .notice.ok { color: var(--vscode-charts-green, #4ec9b0); }
    .notice.warn { color: var(--vscode-editorWarning-foreground, #cca700); }
    .notice.error { color: var(--vscode-errorForeground, #f14c4c); }
    .workspace {
      flex: 1;
      min-height: 0;
      overflow: hidden;
      display: grid;
      grid-template-columns: minmax(170px, 230px) minmax(0, 1fr);
    }
    .cat-sidebar {
      min-width: 0;
      min-height: 0;
      border-right: 1px solid var(--vscode-panel-border);
      background: var(--vscode-sideBar-background, var(--vscode-editor-background));
      overflow-y: auto;
      padding: 8px;
    }
    @media (max-width: 680px) {
      .workspace {
        grid-template-columns: 1fr;
        grid-template-rows: minmax(120px, 32%) 1fr;
      }
      .cat-sidebar {
        border-right: none;
        border-bottom: 1px solid var(--vscode-panel-border);
      }
    }
    .cat-title {
      font-size: 10.5px;
      font-weight: 600;
      text-transform: uppercase;
      letter-spacing: 0.04em;
      color: var(--vscode-descriptionForeground, var(--vscode-foreground));
      padding: 4px 6px 8px 6px;
    }
    .cat-item {
      width: 100%;
      height: auto;
      padding: 7px 9px;
      margin-bottom: 3px;
      border-radius: 4px;
      background: transparent;
      color: var(--vscode-foreground);
      display: flex;
      align-items: center;
      justify-content: space-between;
      text-align: left;
      font-size: 12px;
    }
    .cat-item:hover { background: var(--vscode-list-hoverBackground); }
    .cat-item.active {
      background: var(--vscode-list-activeSelectionBackground, #094771);
      color: var(--vscode-list-activeSelectionForeground, #ffffff);
      font-weight: 600;
    }
    .cat-counts {
      display: inline-flex;
      align-items: center;
      gap: 4px;
      font-size: 10.5px;
      font-variant-numeric: tabular-nums;
    }
    .mod-dot {
      padding: 0 5px;
      border-radius: 8px;
      background: rgba(245, 158, 11, 0.25);
      color: var(--vscode-editorWarning-foreground, #f5b942);
      font-weight: 700;
    }
    .symbols-pane {
      min-width: 0;
      min-height: 0;
      overflow-y: auto;
      padding: 10px 14px;
      display: flex;
      flex-direction: column;
      gap: 8px;
    }
    .sym-card {
      border: 1px solid var(--vscode-panel-border);
      border-left: 3px solid transparent;
      border-radius: 5px;
      padding: 9px 11px;
      background: var(--vscode-editor-background);
    }
    .sym-card.modified {
      border-left-color: var(--vscode-charts-blue, #3794ff);
      background: rgba(55, 148, 255, 0.05);
    }
    .sym-card.unmet {
      opacity: 0.65;
    }
    .sym-top {
      display: flex;
      align-items: center;
      justify-content: space-between;
      gap: 12px;
      flex-wrap: wrap;
    }
    .sym-info {
      flex: 1 1 320px;
      min-width: 0;
    }
    .sym-name-row {
      display: flex;
      align-items: center;
      gap: 6px;
      flex-wrap: wrap;
    }
    .sym-name {
      font-family: var(--mambo-mono-font);
      font-size: 12.5px;
      font-weight: 600;
    }
    .sym-prompt {
      font-size: 11.5px;
      color: var(--vscode-descriptionForeground, var(--vscode-foreground));
      margin-top: 2px;
    }
    .tag {
      padding: 1px 6px;
      border-radius: 3px;
      font-size: 10px;
      font-family: var(--mambo-mono-font);
      background: rgba(128, 128, 128, 0.16);
    }
    .tag.mod {
      background: rgba(55, 148, 255, 0.2);
      color: var(--vscode-charts-blue, #3794ff);
      font-weight: 600;
    }
    .tag.dep {
      background: rgba(168, 85, 247, 0.16);
      color: var(--vscode-charts-purple, #c586c0);
    }
    .tag.dep-unmet {
      background: rgba(241, 76, 76, 0.16);
      color: var(--vscode-errorForeground, #f14c4c);
    }
    .sym-control {
      display: flex;
      align-items: center;
      gap: 6px;
      flex-shrink: 0;
    }
    .val-input {
      width: 150px;
      font-family: var(--mambo-mono-font);
    }
    .mini-btn {
      height: 23px;
      padding: 0 7px;
      font-size: 11px;
    }
    .help-box {
      display: none;
      margin-top: 8px;
      padding: 7px 9px;
      border-radius: 4px;
      font-size: 11.5px;
      line-height: 1.5;
      background: var(--vscode-sideBar-background, var(--vscode-editorWidget-background));
      border: 1px solid var(--vscode-panel-border);
      color: var(--vscode-descriptionForeground, var(--vscode-foreground));
      white-space: pre-wrap;
    }
    .help-box.open { display: block; }
    .empty-state {
      padding: 36px 20px;
      text-align: center;
      color: var(--vscode-descriptionForeground, var(--vscode-foreground));
    }
  </style>
</head>
<body>
  <div class="toolbar">
    <div class="bar-row">
      <div class="group">
        <span class="path-badge" id="appPathBadge">App: 未加载</span>
        <span class="engine-badge hidden" id="engineBadge"></span>
      </div>
      <div class="group">
        <button id="reloadBtn">重新读取</button>
        <button id="applyBtn" class="primary" disabled>应用到 prj.conf 并热重生成</button>
      </div>
    </div>
    <div class="bar-row">
      <div class="group">
        <input id="searchInput" type="text" placeholder="搜索 CONFIG_* 符号名或说明..." />
        <label class="toggle-label">
          <input id="onlyModChk" type="checkbox" />
          仅看已修改 (<span id="modCountSpan">0</span>)
        </label>
      </div>
      <span style="font-size:11px;opacity:0.75;" id="countSummary">0 项配置</span>
    </div>
  </div>

  <div id="noticeBar" class="notice"></div>

  <div class="workspace">
    <nav class="cat-sidebar">
      <div class="cat-title">Kconfig 分类树</div>
      <div id="categoryList"></div>
    </nav>
    <main class="symbols-pane" id="symbolsPane"></main>
  </div>

  <script nonce="${nonce}">
    (function () {
      const vscode = acquireVsCodeApi();
      const els = {
        appPathBadge: document.getElementById('appPathBadge'),
        engineBadge: document.getElementById('engineBadge'),
        reloadBtn: document.getElementById('reloadBtn'),
        applyBtn: document.getElementById('applyBtn'),
        searchInput: document.getElementById('searchInput'),
        onlyModChk: document.getElementById('onlyModChk'),
        modCountSpan: document.getElementById('modCountSpan'),
        countSummary: document.getElementById('countSummary'),
        noticeBar: document.getElementById('noticeBar'),
        categoryList: document.getElementById('categoryList'),
        symbolsPane: document.getElementById('symbolsPane'),
      };

      let currentState = null;
      let activeCategory = '__ALL__';
      let searchText = '';
      let onlyModified = false;
      const expandedHelp = new Set();

      els.reloadBtn.addEventListener('click', () => vscode.postMessage({ type: 'reload' }));
      els.applyBtn.addEventListener('click', () => vscode.postMessage({ type: 'applyAndRegenerate' }));
      els.searchInput.addEventListener('input', () => {
        searchText = els.searchInput.value.trim().toLowerCase();
        renderSymbols();
      });
      els.onlyModChk.addEventListener('change', () => {
        onlyModified = els.onlyModChk.checked;
        renderSymbols();
      });

      function renderCategories() {
        els.categoryList.textContent = '';
        if (!currentState) return;
        const symbols = currentState.symbols || [];
        const cats = ['__ALL__'].concat(currentState.categories || []);

        for (const cat of cats) {
          const subset = cat === '__ALL__' ? symbols : symbols.filter((s) => s.category === cat);
          const modCnt = subset.filter((s) => s.isModified).length;

          const btn = document.createElement('button');
          btn.className = 'cat-item' + (activeCategory === cat ? ' active' : '');

          const label = document.createElement('span');
          label.textContent = cat === '__ALL__' ? '全部配置项' : cat;

          const counts = document.createElement('span');
          counts.className = 'cat-counts';
          if (modCnt > 0) {
            const md = document.createElement('span');
            md.className = 'mod-dot';
            md.textContent = String(modCnt);
            counts.appendChild(md);
          }
          const tot = document.createElement('span');
          tot.style.opacity = '0.72';
          tot.textContent = String(subset.length);
          counts.appendChild(tot);

          btn.appendChild(label);
          btn.appendChild(counts);
          btn.addEventListener('click', () => {
            activeCategory = cat;
            renderCategories();
            renderSymbols();
          });
          els.categoryList.appendChild(btn);
        }
      }

      function renderSymbols() {
        els.symbolsPane.textContent = '';
        const all = (currentState && currentState.symbols) || [];
        const filtered = all.filter((s) => {
          if (activeCategory !== '__ALL__' && s.category !== activeCategory) return false;
          if (onlyModified && !s.isModified) return false;
          if (!searchText) return true;
          return (
            s.name.toLowerCase().includes(searchText) ||
            (s.prompt && s.prompt.toLowerCase().includes(searchText)) ||
            (s.help && s.help.toLowerCase().includes(searchText))
          );
        });

        els.countSummary.textContent = '显示 ' + filtered.length + ' / ' + all.length + ' 项配置';

        if (filtered.length === 0) {
          const empty = document.createElement('div');
          empty.className = 'empty-state';
          empty.textContent = onlyModified
            ? '当前没有已修改的配置项'
            : '没有匹配的 CONFIG_* 符号';
          els.symbolsPane.appendChild(empty);
          return;
        }

        for (const sym of filtered) {
          const card = document.createElement('div');
          card.className =
            'sym-card' +
            (sym.isModified ? ' modified' : '') +
            (sym.dependencyMet === false ? ' unmet' : '');

          const top = document.createElement('div');
          top.className = 'sym-top';

          const info = document.createElement('div');
          info.className = 'sym-info';

          const nameRow = document.createElement('div');
          nameRow.className = 'sym-name-row';

          const nameEl = document.createElement('span');
          nameEl.className = 'sym-name';
          nameEl.textContent = sym.name;
          nameRow.appendChild(nameEl);

          const typeTag = document.createElement('span');
          typeTag.className = 'tag';
          typeTag.textContent = sym.type;
          nameRow.appendChild(typeTag);

          if (sym.isModified) {
            const modTag = document.createElement('span');
            modTag.className = 'tag mod';
            modTag.textContent = '已修改';
            nameRow.appendChild(modTag);
          }

          for (const dep of sym.dependsOn || []) {
            const depTag = document.createElement('span');
            depTag.className = 'tag ' + (sym.dependencyMet === false ? 'dep-unmet' : 'dep');
            depTag.textContent = 'depends on ' + dep;
            nameRow.appendChild(depTag);
          }

          info.appendChild(nameRow);
          if (sym.prompt) {
            const p = document.createElement('div');
            p.className = 'sym-prompt';
            p.textContent = sym.prompt;
            info.appendChild(p);
          }

          const ctrl = document.createElement('div');
          ctrl.className = 'sym-control';

          if (sym.type === 'bool') {
            const lbl = document.createElement('label');
            lbl.className = 'toggle-label';
            const chk = document.createElement('input');
            chk.type = 'checkbox';
            chk.checked = Boolean(sym.currentValue);
            chk.addEventListener('change', () => {
              vscode.postMessage({ type: 'setValue', name: sym.name, value: chk.checked });
            });
            const txt = document.createElement('span');
            txt.textContent = chk.checked ? 'y (启用)' : 'n (禁用)';
            lbl.appendChild(chk);
            lbl.appendChild(txt);
            ctrl.appendChild(lbl);
          } else if (sym.type === 'choice' && Array.isArray(sym.choices) && sym.choices.length > 0) {
            const sel = document.createElement('select');
            sel.className = 'val-input';
            for (const ch of sym.choices) {
              const opt = document.createElement('option');
              opt.value = ch;
              opt.textContent = ch;
              if (String(sym.currentValue) === ch) opt.selected = true;
              sel.appendChild(opt);
            }
            sel.addEventListener('change', () => {
              vscode.postMessage({ type: 'setValue', name: sym.name, value: sel.value });
            });
            ctrl.appendChild(sel);
          } else {
            const inp = document.createElement('input');
            inp.className = 'val-input';
            inp.type = sym.type === 'int' ? 'number' : 'text';
            inp.value = String(sym.currentValue ?? '');
            if (sym.type === 'int' && typeof sym.min === 'number') inp.min = String(sym.min);
            if (sym.type === 'int' && typeof sym.max === 'number') inp.max = String(sym.max);
            inp.addEventListener('change', () => {
              vscode.postMessage({ type: 'setValue', name: sym.name, value: inp.value });
            });
            ctrl.appendChild(inp);
          }

          if (sym.help) {
            const helpBtn = document.createElement('button');
            helpBtn.className = 'mini-btn';
            helpBtn.textContent = expandedHelp.has(sym.name) ? '收起 help' : 'help';
            helpBtn.addEventListener('click', () => {
              if (expandedHelp.has(sym.name)) expandedHelp.delete(sym.name);
              else expandedHelp.add(sym.name);
              renderSymbols();
            });
            ctrl.appendChild(helpBtn);
          }

          const resetBtn = document.createElement('button');
          resetBtn.className = 'mini-btn';
          resetBtn.textContent = '恢复默认';
          resetBtn.disabled = Boolean(sym.isDefault);
          resetBtn.title = '默认值: ' + String(sym.defaultValue);
          resetBtn.addEventListener('click', () => {
            vscode.postMessage({ type: 'resetDefault', name: sym.name });
          });
          ctrl.appendChild(resetBtn);

          top.appendChild(info);
          top.appendChild(ctrl);
          card.appendChild(top);

          if (sym.help) {
            const helpBox = document.createElement('div');
            helpBox.className = 'help-box' + (expandedHelp.has(sym.name) ? ' open' : '');
            helpBox.textContent = sym.help;
            card.appendChild(helpBox);
          }

          els.symbolsPane.appendChild(card);
        }
      }

      window.addEventListener('message', (event) => {
        const msg = event.data;
        if (!msg || msg.type !== 'state' || !msg.state) return;
        currentState = msg.state;

        els.appPathBadge.textContent =
          (currentState.appPath ? currentState.appPath + ' · ' : '') +
          (currentState.prjConfPath || 'prj.conf');

        const modCnt = currentState.modifiedCount || 0;
        els.modCountSpan.textContent = String(modCnt);
        els.applyBtn.disabled = Boolean(currentState.applying) || modCnt === 0;
        els.applyBtn.textContent = currentState.applying
          ? '正在热重生成...'
          : '应用到 prj.conf 并热重生成' + (modCnt > 0 ? ' (' + modCnt + ')' : '');

        if (currentState.lastApplyResult) {
          const r = currentState.lastApplyResult;
          els.engineBadge.className = 'engine-badge';
          els.engineBadge.textContent =
            '引擎: ' + r.engineLabel + ' · ' + Math.round(r.durationMs || 0) + ' ms';
        } else {
          els.engineBadge.className = 'engine-badge hidden';
        }

        if (currentState.notice && currentState.notice.text) {
          els.noticeBar.className = 'notice visible ' + (currentState.notice.level || 'info');
          els.noticeBar.textContent = currentState.notice.text;
        } else {
          els.noticeBar.className = 'notice';
          els.noticeBar.textContent = '';
        }

        renderCategories();
        renderSymbols();
      });

      vscode.postMessage({ type: 'ready' });
    })();
  </script>
</body>
</html>`;
  }
}
