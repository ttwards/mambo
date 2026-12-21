// SPDX-License-Identifier: Apache-2.0

import * as vscode from 'vscode';
import type { RtosThreadSnapshot } from './types';

export interface RtosThreadsViewDeps {
  isDebugSessionActive?(): boolean;
  fetchThreads(forceRefresh?: boolean): Promise<readonly RtosThreadSnapshot[]>;
  inspectMemory?(addressHex: string, length?: number): Promise<void>;
}

export interface RtosThreadRowViewModel {
  readonly tid: number;
  readonly name: string;
  readonly state: string;
  readonly priority: number;
  readonly isCurrent: boolean;
  readonly addrHex: string;
  readonly stackStartHex: string;
  readonly stackSize: number;
  readonly stackUsed: number;
  readonly stackPeakUsed?: number;
  readonly effectiveUsed: number;
  readonly usedPercent: number;
  readonly peakPercent?: number;
  readonly freeBytes: number;
  readonly riskLevel: 'ok' | 'warn' | 'danger';
  readonly spHex?: string;
  readonly pcHex?: string;
  readonly entrySymbol?: string;
}

function makeNonce(): string {
  const chars = 'ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789';
  let out = '';
  for (let i = 0; i < 24; i++) {
    out += chars[Math.floor(Math.random() * chars.length)];
  }
  return out;
}

function buildRtosThreadsCsp(cspSource: string, nonce: string): string {
  return [
    "default-src 'none'",
    `style-src ${cspSource} 'unsafe-inline'`,
    `script-src 'nonce-${nonce}'`,
  ].join('; ');
}

function fmtHex32(val: number): string {
  return '0x' + (val >>> 0).toString(16).toUpperCase().padStart(8, '0');
}

export function buildRtosThreadRows(
  threads: readonly RtosThreadSnapshot[]
): RtosThreadRowViewModel[] {
  return threads.map((th) => {
    const stackSize = Math.max(0, th.stackSize || 0);
    const stackUsed = Math.max(0, th.stackUsed || 0);
    const stackPeakUsed =
      typeof th.stackPeakUsed === 'number' && Number.isFinite(th.stackPeakUsed)
        ? Math.max(stackUsed, Math.min(stackSize || th.stackPeakUsed, th.stackPeakUsed))
        : undefined;
    const effectiveUsed = stackPeakUsed !== undefined ? stackPeakUsed : stackUsed;
    const usedPercent = stackSize > 0 ? Math.min(100, Math.round((stackUsed / stackSize) * 1000) / 10) : 0;
    const peakPercent =
      stackPeakUsed !== undefined && stackSize > 0
        ? Math.min(100, Math.round((stackPeakUsed / stackSize) * 1000) / 10)
        : undefined;
    const displayPct = peakPercent !== undefined ? peakPercent : usedPercent;
    const riskLevel: 'ok' | 'warn' | 'danger' =
      displayPct >= 90 ? 'danger' : displayPct >= 75 ? 'warn' : 'ok';
    const freeBytes = stackSize > 0 ? Math.max(0, stackSize - effectiveUsed) : 0;

    return {
      tid: th.tid,
      name: th.name || `thread_${th.tid}`,
      state: th.state || (th.isCurrent ? 'RUNNING' : 'READY'),
      priority: th.priority,
      isCurrent: Boolean(th.isCurrent),
      addrHex: fmtHex32(th.addr),
      stackStartHex: th.stackStart ? fmtHex32(th.stackStart) : '-',
      stackSize,
      stackUsed,
      ...(stackPeakUsed !== undefined ? { stackPeakUsed } : {}),
      effectiveUsed,
      usedPercent,
      ...(peakPercent !== undefined ? { peakPercent } : {}),
      freeBytes,
      riskLevel,
      ...(th.sp ? { spHex: fmtHex32(th.sp) } : {}),
      ...(th.pc ? { pcHex: fmtHex32(th.pc) } : {}),
      ...(th.entrySymbol ? { entrySymbol: th.entrySymbol } : {}),
    };
  });
}

/**
 * VS Code 下边栏 Panel（Debug 专属 Tab）：`RTOS Threads` (`mambo.rtosThreads`)
 * 展示全部 Zephyr 线程状态、优先级、当前 SP 栈深与 `0xAA` 历史最高栈水位进度条，
 * 并支持一键跳转到下边栏 Hex Memory 检视线程栈或 k_thread TCB。
 */
export class MamboRtosThreadsViewProvider implements vscode.WebviewViewProvider, vscode.Disposable {
  static readonly viewType = 'mambo.rtosThreads';

  private view: vscode.WebviewView | undefined;
  private debugSessionActive = false;
  private loading = false;
  private threads: RtosThreadRowViewModel[] = [];
  private notice: { level: 'info' | 'ok' | 'warn' | 'error'; text: string } | undefined;
  private lastUpdatedAt = 0;
  private readonly disposables: vscode.Disposable[] = [];

  constructor(private readonly deps: RtosThreadsViewDeps) {}

  resolveWebviewView(webviewView: vscode.WebviewView): void {
    this.view = webviewView;
    webviewView.webview.options = { enableScripts: true };
    webviewView.webview.html = this.renderHtml(webviewView.webview);

    const msgDisp = webviewView.webview.onDidReceiveMessage((msg: Record<string, unknown>) => {
      void this.handleWebviewMessage(msg);
    });
    const visDisp = webviewView.onDidChangeVisibility?.(() => {
      if (webviewView.visible) {
        this.pushState();
        if (this.debugSessionActive && this.threads.length === 0) {
          void this.refresh(false);
        }
      }
    });
    const dispDisp = webviewView.onDidDispose(() => {
      if (this.view === webviewView) {
        this.view = undefined;
      }
      msgDisp.dispose();
      visDisp?.dispose();
      dispDisp.dispose();
    });
    this.disposables.push(msgDisp, dispDisp);
    if (visDisp) this.disposables.push(visDisp);

    this.debugSessionActive = this.deps.isDebugSessionActive
      ? this.deps.isDebugSessionActive()
      : this.debugSessionActive;
    this.pushState();
  }

  isOpen(): boolean {
    return Boolean(this.view && this.view.visible !== false);
  }

  async reveal(): Promise<void> {
    if (this.view) {
      this.view.show?.(false);
      this.pushState();
      return;
    }
    if (typeof vscode.commands?.executeCommand === 'function') {
      await Promise.resolve(vscode.commands.executeCommand('mambo.rtosThreads.focus')).catch(
        () => undefined
      );
    }
  }

  setDebugSessionActive(active: boolean): void {
    this.debugSessionActive = active;
    if (!active) {
      this.threads = [];
      this.notice = {
        level: 'info',
        text: 'Web GDB 调试会话已结束，线程栈视图已清空。',
      };
    } else {
      this.notice = {
        level: 'info',
        text: 'Web GDB 已连接：停核暂停时自动扫描 Zephyr 线程链表与 0xAA 栈水位。',
      };
    }
    this.pushState();
  }

  async refresh(forceRefresh = true): Promise<void> {
    const inDebug = this.deps.isDebugSessionActive
      ? this.deps.isDebugSessionActive()
      : this.debugSessionActive;
    this.debugSessionActive = inDebug;
    if (!inDebug) {
      this.threads = [];
      this.notice = {
        level: 'info',
        text: 'RTOS Threads 仅在 Web GDB 调试暂停时采集（复用调试通道，不额外占用 USB 探针）。',
      };
      this.pushState();
      return;
    }
    if (this.loading) return;
    this.loading = true;
    this.pushState();
    try {
      const raw = await this.deps.fetchThreads(forceRefresh);
      this.threads = buildRtosThreadRows(raw);
      this.lastUpdatedAt = Date.now();
      if (this.threads.length === 0) {
        this.notice = {
          level: 'warn',
          text: '未扫描到 Zephyr _kernel.threads 链表（请确认目标已暂停且固件包含调试符号 _kernel）。',
        };
      } else {
        const hasWatermark = this.threads.some((t) => t.stackPeakUsed !== undefined);
        const dangerCount = this.threads.filter((t) => t.riskLevel === 'danger').length;
        this.notice = dangerCount > 0
          ? {
              level: 'error',
              text: `发现 ${dangerCount} 个线程栈水位达到高危（≥90%），建议立即调大对应线程栈空间。`,
            }
          : hasWatermark
            ? undefined
            : {
                level: 'info',
                text: '当前显示瞬时 SP 栈深；在 prj.conf 启用 CONFIG_INIT_STACKS=y 可同时显示 0xAA 历史最高水位。',
              };
      }
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err);
      this.notice = { level: 'error', text: `读取 Zephyr 线程失败：${msg}` };
    } finally {
      this.loading = false;
      this.pushState();
    }
  }

  getThreads(): readonly RtosThreadRowViewModel[] {
    return this.threads;
  }

  async handleWebviewMessage(msg: Record<string, unknown>): Promise<void> {
    const type = typeof msg.type === 'string' ? msg.type : '';
    switch (type) {
      case 'ready':
        this.pushState();
        return;
      case 'refresh':
        await this.refresh(true);
        return;
      case 'inspectMemory': {
        const addr = typeof msg.address === 'string' ? msg.address.trim() : '';
        const len = typeof msg.length === 'number' && Number.isFinite(msg.length) ? msg.length : 256;
        if (addr && this.deps.inspectMemory) {
          await this.deps.inspectMemory(addr, len);
        }
        return;
      }
      default:
        return;
    }
  }

  pushState(): void {
    if (!this.view) return;
    void this.view.webview.postMessage({
      type: 'state',
      state: {
        debugSessionActive: this.deps.isDebugSessionActive
          ? this.deps.isDebugSessionActive()
          : this.debugSessionActive,
        loading: this.loading,
        threads: this.threads,
        notice: this.notice,
        lastUpdatedAt: this.lastUpdatedAt,
      },
    });
  }

  dispose(): void {
    this.view = undefined;
    for (const d of this.disposables) {
      d.dispose();
    }
    this.disposables.length = 0;
  }

  renderHtml(webview: vscode.Webview): string {
    const nonce = makeNonce();
    const csp = buildRtosThreadsCsp(webview.cspSource, nonce);

    return `<!DOCTYPE html>
<html lang="zh-CN">
<head>
  <meta charset="UTF-8" />
  <meta http-equiv="Content-Security-Policy" content="${csp}" />
  <meta name="viewport" content="width=device-width, initial-scale=1.0" />
  <title>Mambo: RTOS Threads</title>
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
      display: flex;
      align-items: center;
      justify-content: space-between;
      flex-wrap: wrap;
      gap: 6px;
      padding: 6px 10px;
      border-bottom: 1px solid var(--vscode-panel-border);
      background: var(--vscode-editorWidget-background, var(--vscode-sideBar-background));
      flex-shrink: 0;
    }
    .group {
      display: flex;
      align-items: center;
      flex-wrap: wrap;
      gap: 6px;
    }
    .summary-chip {
      padding: 2px 8px;
      border-radius: 10px;
      font-size: 11px;
      font-family: var(--mambo-mono-font);
      background: rgba(55, 148, 255, 0.14);
      color: var(--vscode-charts-blue, #3794ff);
      border: 1px solid rgba(55, 148, 255, 0.35);
    }
    .summary-chip.warn {
      background: rgba(245, 158, 11, 0.18);
      color: var(--vscode-editorWarning-foreground, #cca700);
      border-color: rgba(245, 158, 11, 0.45);
    }
    .summary-chip.danger {
      background: rgba(241, 76, 76, 0.2);
      color: var(--vscode-errorForeground, #f14c4c);
      border-color: var(--vscode-errorForeground, #f14c4c);
    }
    input[type="text"], select {
      height: 23px;
      padding: 1px 7px;
      font-size: 11.5px;
      background: var(--vscode-input-background);
      color: var(--vscode-input-foreground);
      border: 1px solid var(--vscode-input-border, var(--vscode-panel-border));
      border-radius: 3px;
      outline: none;
    }
    #searchInput {
      width: min(190px, 38vw);
    }
    button {
      height: 23px;
      padding: 0 9px;
      border: none;
      border-radius: 3px;
      cursor: pointer;
      font-size: 11.5px;
      font-weight: 500;
      background: var(--vscode-button-secondaryBackground);
      color: var(--vscode-button-secondaryForeground);
    }
    button:hover:not(:disabled) { background: var(--vscode-button-secondaryHoverBackground); }
    button.primary {
      background: var(--vscode-button-background);
      color: var(--vscode-button-foreground);
    }
    button.primary:hover:not(:disabled) { background: var(--vscode-button-hoverBackground); }
    button:disabled { opacity: 0.5; cursor: not-allowed; }
    .notice {
      display: none;
      padding: 4px 10px;
      font-size: 11px;
      border-bottom: 1px solid var(--vscode-panel-border);
      background: var(--vscode-editorWidget-background);
      flex-shrink: 0;
    }
    .notice.visible { display: block; }
    .notice.ok { color: var(--vscode-charts-green, #4ec9b0); }
    .notice.warn { color: var(--vscode-editorWarning-foreground, #cca700); }
    .notice.error { color: var(--vscode-errorForeground, #f14c4c); }
    .table-wrap {
      flex: 1;
      min-height: 0;
      overflow: auto;
      padding: 0 10px 8px 10px;
    }
    table {
      width: 100%;
      border-collapse: collapse;
      font-size: 11.5px;
      font-variant-numeric: tabular-nums;
    }
    thead th {
      position: sticky;
      top: 0;
      z-index: 2;
      text-align: left;
      padding: 6px 6px;
      background: var(--vscode-editor-background);
      border-bottom: 1px solid var(--vscode-panel-border);
      color: var(--vscode-descriptionForeground, var(--vscode-foreground));
      font-size: 11px;
      font-weight: 600;
      white-space: nowrap;
      cursor: pointer;
      user-select: none;
    }
    tbody td {
      padding: 5px 6px;
      border-bottom: 1px solid var(--vscode-panel-border);
      vertical-align: middle;
      white-space: nowrap;
    }
    tbody tr:hover { background: var(--vscode-list-hoverBackground); }
    tbody tr.current-row {
      background: rgba(56, 161, 105, 0.08);
    }
    tbody tr.danger-row {
      background: rgba(241, 76, 76, 0.1);
    }
    .state-pill {
      display: inline-block;
      padding: 1px 6px;
      border-radius: 9px;
      font-size: 10px;
      font-weight: 600;
      font-family: var(--mambo-mono-font);
    }
    .state-pill.running {
      background: rgba(56, 161, 105, 0.22);
      color: var(--vscode-charts-green, #4ec9b0);
    }
    .state-pill.ready {
      background: rgba(55, 148, 255, 0.18);
      color: var(--vscode-charts-blue, #3794ff);
    }
    .state-pill.pending {
      background: rgba(245, 158, 11, 0.18);
      color: var(--vscode-editorWarning-foreground, #cca700);
    }
    .state-pill.suspended {
      background: rgba(128, 128, 128, 0.2);
      color: var(--vscode-descriptionForeground, var(--vscode-foreground));
    }
    .stack-cell {
      min-width: 190px;
    }
    .stack-bar {
      position: relative;
      height: 7px;
      border-radius: 4px;
      background: rgba(128, 128, 128, 0.22);
      overflow: hidden;
      margin-bottom: 3px;
    }
    .stack-peak-fill {
      position: absolute;
      top: 0;
      left: 0;
      height: 100%;
      border-radius: 4px;
      opacity: 0.42;
    }
    .stack-curr-fill {
      position: absolute;
      top: 0;
      left: 0;
      height: 100%;
      border-radius: 4px;
    }
    .stack-meta {
      display: flex;
      justify-content: space-between;
      gap: 8px;
      font-size: 10.5px;
      font-family: var(--mambo-mono-font);
      color: var(--vscode-descriptionForeground, var(--vscode-foreground));
    }
    .mono { font-family: var(--mambo-mono-font); }
    .addr-link {
      background: transparent;
      border: none;
      padding: 0;
      height: auto;
      font-size: 11px;
      font-family: var(--mambo-mono-font);
      color: var(--vscode-textLink-foreground, #3794ff);
      cursor: pointer;
    }
    .addr-link:hover {
      background: transparent;
      text-decoration: underline;
    }
    .empty-msg {
      padding: 24px 12px;
      text-align: center;
      opacity: 0.72;
      font-size: 11.5px;
    }
  </style>
</head>
<body>
  <div class="toolbar">
    <div class="group">
      <span class="summary-chip" id="summaryChip">等待停核扫描</span>
      <span class="summary-chip" id="peakChip" style="display:none;"></span>
    </div>
    <div class="group">
      <input id="searchInput" type="text" placeholder="搜索线程名 / 状态 / 符号..." />
      <select id="sortSelect" title="排序方式">
        <option value="default">当前优先 / 优先级</option>
        <option value="stackPct">按栈水位降序</option>
        <option value="priority">按优先级升序</option>
        <option value="name">按线程名</option>
      </select>
      <button id="refreshBtn" class="primary">刷新线程</button>
    </div>
  </div>
  <div id="noticeBar" class="notice"></div>
  <div class="table-wrap">
    <table>
      <thead>
        <tr>
          <th data-sort="default">状态</th>
          <th data-sort="name">线程 (TID)</th>
          <th data-sort="priority">优先级</th>
          <th data-sort="stackPct">栈占用 (SP / 0xAA 峰值)</th>
          <th>栈基址 (点查内存)</th>
          <th>TCB / PC</th>
        </tr>
      </thead>
      <tbody id="threadsBody"></tbody>
    </table>
  </div>

  <script nonce="${nonce}">
    (function () {
      const vscode = acquireVsCodeApi();
      const els = {
        summaryChip: document.getElementById('summaryChip'),
        peakChip: document.getElementById('peakChip'),
        searchInput: document.getElementById('searchInput'),
        sortSelect: document.getElementById('sortSelect'),
        refreshBtn: document.getElementById('refreshBtn'),
        noticeBar: document.getElementById('noticeBar'),
        threadsBody: document.getElementById('threadsBody'),
      };

      let latestState = null;
      let query = '';
      let sortBy = 'default';

      els.refreshBtn.addEventListener('click', () => vscode.postMessage({ type: 'refresh' }));
      els.searchInput.addEventListener('input', () => {
        query = els.searchInput.value.trim().toLowerCase();
        renderTable();
      });
      els.sortSelect.addEventListener('change', () => {
        sortBy = els.sortSelect.value;
        renderTable();
      });
      document.querySelectorAll('th[data-sort]').forEach((th) => {
        th.addEventListener('click', () => {
          sortBy = th.dataset.sort || 'default';
          els.sortSelect.value = sortBy;
          renderTable();
        });
      });

      function barColor(risk) {
        if (risk === 'danger') return 'var(--vscode-errorForeground, #f14c4c)';
        if (risk === 'warn') return 'var(--vscode-editorWarning-foreground, #cca700)';
        return 'var(--vscode-charts-blue, #3794ff)';
      }

      function stateClass(st, isCurrent) {
        if (isCurrent) return 'running';
        const up = String(st || '').toUpperCase();
        if (up.includes('RUN')) return 'running';
        if (up.includes('PEND') || up.includes('WAIT') || up.includes('SLEEP')) return 'pending';
        if (up.includes('SUSP') || up.includes('DEAD')) return 'suspended';
        return 'ready';
      }

      function renderTable() {
        els.threadsBody.textContent = '';
        const list = (latestState && Array.isArray(latestState.threads) ? latestState.threads : []).slice();
        const filtered = list.filter((t) => {
          if (!query) return true;
          return (
            String(t.name || '').toLowerCase().includes(query) ||
            String(t.state || '').toLowerCase().includes(query) ||
            String(t.entrySymbol || '').toLowerCase().includes(query)
          );
        });

        filtered.sort((a, b) => {
          if (sortBy === 'stackPct') {
            const pa = a.peakPercent !== undefined ? a.peakPercent : a.usedPercent;
            const pb = b.peakPercent !== undefined ? b.peakPercent : b.usedPercent;
            return pb - pa;
          }
          if (sortBy === 'priority') return a.priority - b.priority;
          if (sortBy === 'name') return String(a.name).localeCompare(String(b.name));
          if (a.isCurrent !== b.isCurrent) return a.isCurrent ? -1 : 1;
          if (a.priority !== b.priority) return a.priority - b.priority;
          return a.tid - b.tid;
        });

        if (filtered.length === 0) {
          const tr = document.createElement('tr');
          const td = document.createElement('td');
          td.colSpan = 6;
          td.className = 'empty-msg';
          td.textContent = latestState && latestState.debugSessionActive
            ? '暂无匹配线程数据，停核暂停后点击「刷新线程」扫描 Zephyr _kernel 链表。'
            : '启动 Web GDB 调试 (F5) 并暂停后，此处将实时显示全部 Zephyr 线程与栈水位。';
          tr.appendChild(td);
          els.threadsBody.appendChild(tr);
          return;
        }

        for (const t of filtered) {
          const tr = document.createElement('tr');
          if (t.riskLevel === 'danger') tr.className = 'danger-row';
          else if (t.isCurrent) tr.className = 'current-row';

          const tdState = document.createElement('td');
          const pill = document.createElement('span');
          pill.className = 'state-pill ' + stateClass(t.state, t.isCurrent);
          pill.textContent = (t.isCurrent ? '▶ ' : '') + t.state;
          tdState.appendChild(pill);
          tr.appendChild(tdState);

          const tdName = document.createElement('td');
          const nameMain = document.createElement('span');
          nameMain.style.fontWeight = t.isCurrent ? '700' : '600';
          nameMain.textContent = t.name;
          tdName.appendChild(nameMain);
          const tidTag = document.createElement('span');
          tidTag.className = 'mono';
          tidTag.style.opacity = '0.62';
          tidTag.style.marginLeft = '6px';
          tidTag.style.fontSize = '10.5px';
          tidTag.textContent = '#' + t.tid + (t.entrySymbol && t.entrySymbol !== t.name ? ' · ' + t.entrySymbol : '');
          tdName.appendChild(tidTag);
          tr.appendChild(tdName);

          const tdPrio = document.createElement('td');
          tdPrio.className = 'mono';
          tdPrio.textContent = String(t.priority);
          tr.appendChild(tdPrio);

          const tdStack = document.createElement('td');
          tdStack.className = 'stack-cell';
          if (t.stackSize > 0) {
            const bar = document.createElement('div');
            bar.className = 'stack-bar';
            const color = barColor(t.riskLevel);
            if (t.peakPercent !== undefined) {
              const peakFill = document.createElement('div');
              peakFill.className = 'stack-peak-fill';
              peakFill.style.width = Math.min(100, t.peakPercent).toFixed(1) + '%';
              peakFill.style.background = color;
              bar.appendChild(peakFill);
            }
            const currFill = document.createElement('div');
            currFill.className = 'stack-curr-fill';
            currFill.style.width = Math.min(100, t.usedPercent).toFixed(1) + '%';
            currFill.style.background = color;
            bar.appendChild(currFill);
            tdStack.appendChild(bar);

            const meta = document.createElement('div');
            meta.className = 'stack-meta';
            const left = document.createElement('span');
            if (t.stackPeakUsed !== undefined) {
              left.textContent = '峰值 ' + t.stackPeakUsed + 'B (SP ' + t.stackUsed + 'B) / ' + t.stackSize + 'B';
            } else {
              left.textContent = 'SP ' + t.stackUsed + 'B / ' + t.stackSize + 'B';
            }
            const right = document.createElement('span');
            const pct = t.peakPercent !== undefined ? t.peakPercent : t.usedPercent;
            right.style.fontWeight = t.riskLevel === 'ok' ? '500' : '700';
            if (t.riskLevel !== 'ok') right.style.color = color;
            right.textContent = pct.toFixed(1) + '% · 余 ' + t.freeBytes + 'B';
            meta.appendChild(left);
            meta.appendChild(right);
            tdStack.appendChild(meta);
          } else {
            tdStack.textContent = '-';
          }
          tr.appendChild(tdStack);

          const tdStackAddr = document.createElement('td');
          if (t.stackStartHex && t.stackStartHex !== '-') {
            const btn = document.createElement('button');
            btn.className = 'addr-link';
            btn.textContent = t.stackStartHex;
            btn.title = '在下边栏 Hex Memory 中检视该线程栈内存 (' + t.stackSize + ' B)';
            btn.addEventListener('click', () => {
              vscode.postMessage({
                type: 'inspectMemory',
                address: t.stackStartHex,
                length: Math.min(1024, Math.max(256, t.stackSize || 256)),
              });
            });
            tdStackAddr.appendChild(btn);
          } else {
            tdStackAddr.textContent = '-';
          }
          tr.appendChild(tdStackAddr);

          const tdTcb = document.createElement('td');
          const tcbBtn = document.createElement('button');
          tcbBtn.className = 'addr-link';
          tcbBtn.textContent = t.addrHex;
          tcbBtn.title = '在下边栏 Hex Memory 中检视 k_thread 结构体';
          tcbBtn.addEventListener('click', () => {
            vscode.postMessage({ type: 'inspectMemory', address: t.addrHex, length: 256 });
          });
          tdTcb.appendChild(tcbBtn);
          if (t.pcHex) {
            const pcSpan = document.createElement('span');
            pcSpan.className = 'mono';
            pcSpan.style.opacity = '0.68';
            pcSpan.style.marginLeft = '6px';
            pcSpan.style.fontSize = '10.5px';
            pcSpan.textContent = 'PC ' + t.pcHex;
            tdTcb.appendChild(pcSpan);
          }
          tr.appendChild(tdTcb);

          els.threadsBody.appendChild(tr);
        }
      }

      window.addEventListener('message', (event) => {
        const msg = event.data;
        if (!msg || msg.type !== 'state' || !msg.state) return;
        latestState = msg.state;
        const threads = Array.isArray(latestState.threads) ? latestState.threads : [];

        els.refreshBtn.disabled = Boolean(latestState.loading);
        els.refreshBtn.textContent = latestState.loading ? '扫描中...' : '刷新线程';

        if (!latestState.debugSessionActive) {
          els.summaryChip.className = 'summary-chip';
          els.summaryChip.textContent = '未在调试会话';
          els.peakChip.style.display = 'none';
        } else {
          els.summaryChip.className = 'summary-chip';
          els.summaryChip.textContent = 'Zephyr 线程: ' + threads.length;
          if (threads.length > 0) {
            let maxPct = 0;
            let maxName = '';
            for (const t of threads) {
              const p = t.peakPercent !== undefined ? t.peakPercent : t.usedPercent;
              if (p >= maxPct) {
                maxPct = p;
                maxName = t.name;
              }
            }
            els.peakChip.style.display = 'inline-block';
            els.peakChip.className =
              'summary-chip' + (maxPct >= 90 ? ' danger' : maxPct >= 75 ? ' warn' : '');
            els.peakChip.textContent = '最高栈水位: ' + maxName + ' ' + maxPct.toFixed(1) + '%';
          } else {
            els.peakChip.style.display = 'none';
          }
        }

        if (latestState.notice && latestState.notice.text) {
          els.noticeBar.className = 'notice visible ' + (latestState.notice.level || 'info');
          els.noticeBar.textContent = latestState.notice.text;
        } else {
          els.noticeBar.className = 'notice';
          els.noticeBar.textContent = '';
        }

        renderTable();
      });

      vscode.postMessage({ type: 'ready' });
    })();
  </script>
</body>
</html>`;
  }
}
