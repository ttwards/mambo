// SPDX-License-Identifier: Apache-2.0

import * as vscode from 'vscode';
import type { CoreRegisterSnapshotEntry } from './gdb-debug-adapter';

export type RegisterNumberFormat = 'hex' | 'dec' | 'udec' | 'bin';

export interface RegistersViewDeps {
  isDebugSessionActive?(): boolean;
  readRegisters(): Promise<readonly CoreRegisterSnapshotEntry[]>;
  writeRegister?(name: string, expression: string): Promise<{ ok: boolean; message?: string }>;
}

export interface RegisterDisplayRow {
  readonly name: string;
  readonly group: 'core' | 'special' | 'fpu';
  readonly rawHex: string;
  readonly numericValue?: number;
  readonly formatted: string;
  readonly changed: boolean;
  readonly previousFormatted?: string;
  readonly bitBadges?: readonly string[];
}

function makeNonce(): string {
  const chars = 'ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789';
  let out = '';
  for (let i = 0; i < 24; i++) {
    out += chars[Math.floor(Math.random() * chars.length)];
  }
  return out;
}

function buildRegistersCsp(cspSource: string, nonce: string): string {
  return [
    "default-src 'none'",
    `style-src ${cspSource} 'unsafe-inline'`,
    `script-src 'nonce-${nonce}'`,
  ].join('; ');
}

export function formatRegisterValue(
  rawHex: string,
  numericValue: number | undefined,
  format: RegisterNumberFormat
): string {
  if (numericValue === undefined || !Number.isFinite(numericValue)) {
    return rawHex;
  }
  const u32 = numericValue >>> 0;
  switch (format) {
    case 'dec':
      return String(u32 | 0);
    case 'udec':
      return String(u32);
    case 'bin': {
      const bits = u32.toString(2).padStart(32, '0');
      return `${bits.slice(0, 8)}_${bits.slice(8, 16)}_${bits.slice(16, 24)}_${bits.slice(24, 32)}`;
    }
    case 'hex':
    default:
      return '0x' + u32.toString(16).toUpperCase().padStart(8, '0');
  }
}

export function decodeSpecialRegisterBadges(name: string, numericValue?: number): string[] | undefined {
  if (numericValue === undefined || !Number.isFinite(numericValue)) return undefined;
  const v = numericValue >>> 0;
  const lower = name.toLowerCase();
  if (lower === 'xpsr' || lower === 'cpsr') {
    const flags: string[] = [];
    if (v & (1 << 31)) flags.push('N');
    if (v & (1 << 30)) flags.push('Z');
    if (v & (1 << 29)) flags.push('C');
    if (v & (1 << 28)) flags.push('V');
    if (v & (1 << 27)) flags.push('Q');
    if (v & (1 << 24)) flags.push('T');
    const isr = v & 0x1ff;
    flags.push(isr === 0 ? 'Thread' : `ISR#${isr}`);
    return flags;
  }
  if (lower === 'control') {
    return [
      v & 1 ? 'Unpriv' : 'Priv',
      v & 2 ? 'PSP' : 'MSP',
      ...(v & 4 ? ['FPCA'] : []),
    ];
  }
  if (lower === 'primask') {
    return [v & 1 ? 'IRQ Masked' : 'IRQ Enabled'];
  }
  return undefined;
}

/**
 * Run & Debug 侧边栏视图：`Mambo: Registers` (`mambo.registers`)
 * 对标 Cortex-Debug 核心寄存器面板：
 * - 单步暂停变化琥珀色高亮 + 上次旧值对比 tooltip
 * - 一键切换 HEX / DEC / UDEC / BIN 格式
 * - xPSR / CONTROL / PRIMASK 标志位胶囊解码
 * - 支持行内编辑修改寄存器（走安全门禁与活动 GDB 会话）
 */
export class MamboRegistersViewProvider implements vscode.WebviewViewProvider, vscode.Disposable {
  static readonly viewType = 'mambo.registers';

  private view: vscode.WebviewView | undefined;
  private debugSessionActive = false;
  private format: RegisterNumberFormat = 'hex';
  private entries: readonly CoreRegisterSnapshotEntry[] = [];
  private previousByName = new Map<string, { rawHex: string; numericValue?: number }>();
  private changedNames = new Set<string>();
  private notice: { level: 'info' | 'ok' | 'warn' | 'error'; text: string } | undefined;
  private readonly disposables: vscode.Disposable[] = [];

  constructor(private readonly deps: RegistersViewDeps) {}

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
        if (this.debugSessionActive && this.entries.length === 0) {
          void this.refresh();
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

  getFormat(): RegisterNumberFormat {
    return this.format;
  }

  setFormat(fmt: RegisterNumberFormat): void {
    this.format = fmt;
    this.pushState();
  }

  setDebugSessionActive(active: boolean): void {
    this.debugSessionActive = active;
    if (!active) {
      this.entries = [];
      this.previousByName.clear();
      this.changedNames.clear();
      this.notice = undefined;
    }
    this.pushState();
  }

  async refresh(): Promise<void> {
    const inDebug = this.deps.isDebugSessionActive
      ? this.deps.isDebugSessionActive()
      : this.debugSessionActive;
    this.debugSessionActive = inDebug;
    if (!inDebug) {
      this.entries = [];
      this.previousByName.clear();
      this.changedNames.clear();
      this.pushState();
      return;
    }

    try {
      const next = await this.deps.readRegisters();
      const nextChanged = new Set<string>();
      const hadPrev = this.entries.length > 0;
      const prevMap = new Map<string, { rawHex: string; numericValue?: number }>();
      for (const old of this.entries) {
        prevMap.set(old.name, { rawHex: old.rawHex, numericValue: old.numericValue });
      }
      if (hadPrev) {
        for (const cur of next) {
          const prev = prevMap.get(cur.name);
          if (prev && prev.rawHex !== cur.rawHex) {
            nextChanged.add(cur.name);
          }
        }
        this.previousByName = prevMap;
      } else {
        this.previousByName.clear();
      }
      this.entries = next;
      this.changedNames = nextChanged;
      this.notice = undefined;
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err);
      this.notice = { level: 'error', text: `读取核心寄存器失败：${msg}` };
    }
    this.pushState();
  }

  getRows(): RegisterDisplayRow[] {
    return this.entries.map((entry) => {
      const changed = this.changedNames.has(entry.name);
      const prev = this.previousByName.get(entry.name);
      const formatted = formatRegisterValue(entry.rawHex, entry.numericValue, this.format);
      const previousFormatted =
        changed && prev
          ? formatRegisterValue(prev.rawHex, prev.numericValue, this.format)
          : undefined;
      const bitBadges = decodeSpecialRegisterBadges(entry.name, entry.numericValue);
      return {
        name: entry.name,
        group: entry.group,
        rawHex: entry.rawHex,
        ...(entry.numericValue !== undefined ? { numericValue: entry.numericValue } : {}),
        formatted,
        changed,
        ...(previousFormatted ? { previousFormatted } : {}),
        ...(bitBadges ? { bitBadges } : {}),
      };
    });
  }

  async handleWebviewMessage(msg: Record<string, unknown>): Promise<void> {
    const type = typeof msg.type === 'string' ? msg.type : '';
    switch (type) {
      case 'ready':
        this.pushState();
        return;
      case 'refresh':
        await this.refresh();
        return;
      case 'setFormat': {
        const fmt = String(msg.format ?? 'hex');
        if (fmt === 'hex' || fmt === 'dec' || fmt === 'udec' || fmt === 'bin') {
          this.setFormat(fmt);
        }
        return;
      }
      case 'writeRegister': {
        const name = typeof msg.name === 'string' ? msg.name.trim() : '';
        const expression = typeof msg.value === 'string' ? msg.value.trim() : '';
        if (!name || !expression || !this.deps.writeRegister) return;
        const res = await this.deps.writeRegister(name, expression);
        this.notice = res.ok
          ? { level: 'ok', text: res.message ?? `已写入寄存器 ${name} = ${expression}` }
          : { level: 'warn', text: res.message ?? `写入寄存器 ${name} 已取消或失败` };
        if (res.ok) {
          await this.refresh();
        } else {
          this.pushState();
        }
        return;
      }
      default:
        return;
    }
  }

  pushState(): void {
    if (!this.view) return;
    const rows = this.getRows();
    void this.view.webview.postMessage({
      type: 'state',
      state: {
        debugSessionActive: this.deps.isDebugSessionActive
          ? this.deps.isDebugSessionActive()
          : this.debugSessionActive,
        format: this.format,
        changedCount: this.changedNames.size,
        canWrite: Boolean(this.deps.writeRegister),
        rows,
        notice: this.notice,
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
    const csp = buildRegistersCsp(webview.cspSource, nonce);

    return `<!DOCTYPE html>
<html lang="zh-CN">
<head>
  <meta charset="UTF-8" />
  <meta http-equiv="Content-Security-Policy" content="${csp}" />
  <meta name="viewport" content="width=device-width, initial-scale=1.0" />
  <title>Mambo: Registers</title>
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
      background: var(--vscode-sideBar-background, var(--vscode-editor-background));
      display: flex;
      flex-direction: column;
    }
    .toolbar {
      padding: 6px 8px;
      border-bottom: 1px solid var(--vscode-panel-border);
      background: var(--vscode-editorWidget-background, var(--vscode-sideBar-background));
      display: flex;
      flex-direction: column;
      gap: 5px;
      flex-shrink: 0;
    }
    .row {
      display: flex;
      align-items: center;
      justify-content: space-between;
      gap: 5px;
      flex-wrap: wrap;
    }
    .fmt-group {
      display: inline-flex;
      border: 1px solid var(--vscode-panel-border);
      border-radius: 3px;
      overflow: hidden;
    }
    .fmt-btn {
      height: 21px;
      padding: 0 7px;
      border: none;
      border-radius: 0;
      font-size: 10.5px;
      font-family: var(--mambo-mono-font);
      background: transparent;
      color: var(--vscode-foreground);
      opacity: 0.72;
      cursor: pointer;
    }
    .fmt-btn.active {
      opacity: 1;
      font-weight: 700;
      background: var(--vscode-button-background);
      color: var(--vscode-button-foreground);
    }
    button.mini-btn {
      height: 21px;
      padding: 0 7px;
      border: 1px solid var(--vscode-panel-border);
      border-radius: 3px;
      font-size: 10.5px;
      background: transparent;
      color: var(--vscode-foreground);
      cursor: pointer;
    }
    button.mini-btn:hover {
      background: var(--vscode-list-hoverBackground);
    }
    button.mini-btn.active {
      border-color: var(--vscode-charts-orange, #cca700);
      color: var(--vscode-charts-orange, #cca700);
      font-weight: 600;
    }
    input[type="text"] {
      flex: 1;
      min-width: 80px;
      height: 22px;
      padding: 1px 6px;
      font-size: 11px;
      background: var(--vscode-input-background);
      color: var(--vscode-input-foreground);
      border: 1px solid var(--vscode-input-border, var(--vscode-panel-border));
      border-radius: 3px;
      outline: none;
    }
    .notice {
      display: none;
      padding: 4px 8px;
      font-size: 11px;
      border-bottom: 1px solid var(--vscode-panel-border);
      background: var(--vscode-editorWidget-background);
      flex-shrink: 0;
    }
    .notice.visible { display: block; }
    .notice.ok { color: var(--vscode-charts-green, #4ec9b0); }
    .notice.warn { color: var(--vscode-editorWarning-foreground, #cca700); }
    .notice.error { color: var(--vscode-errorForeground, #f14c4c); }
    .list-wrap {
      flex: 1;
      min-height: 0;
      overflow-y: auto;
      padding: 4px 6px 10px 6px;
    }
    details.reg-group {
      margin-bottom: 6px;
    }
    details.reg-group > summary {
      cursor: pointer;
      font-size: 10.5px;
      font-weight: 600;
      letter-spacing: 0.03em;
      text-transform: uppercase;
      color: var(--vscode-descriptionForeground, var(--vscode-foreground));
      padding: 3px 4px;
      user-select: none;
    }
    .reg-row {
      display: flex;
      flex-direction: column;
      gap: 2px;
      padding: 3px 6px;
      border-radius: 3px;
      border-left: 2px solid transparent;
      font-family: var(--mambo-mono-font);
      font-size: 11.5px;
      font-variant-numeric: tabular-nums;
    }
    .reg-row:hover {
      background: var(--vscode-list-hoverBackground);
    }
    .reg-row.changed {
      border-left-color: var(--vscode-charts-orange, #cca700);
      background: rgba(245, 158, 11, 0.16);
      animation: regFlash 0.7s ease-out;
    }
    @keyframes regFlash {
      0% { background: rgba(245, 158, 11, 0.42); }
      100% { background: rgba(245, 158, 11, 0.16); }
    }
    .reg-main {
      display: flex;
      align-items: center;
      justify-content: space-between;
      gap: 6px;
    }
    .reg-name {
      font-weight: 600;
      color: var(--vscode-charts-blue, #3794ff);
      flex-shrink: 0;
    }
    .reg-val-wrap {
      display: inline-flex;
      align-items: center;
      gap: 4px;
      min-width: 0;
    }
    .reg-val {
      overflow: hidden;
      text-overflow: ellipsis;
      white-space: nowrap;
      user-select: text;
    }
    .reg-row.changed .reg-val {
      color: var(--vscode-editorWarning-foreground, #f5b942);
      font-weight: 700;
    }
    .reg-edit-btn {
      border: none;
      background: transparent;
      color: var(--vscode-descriptionForeground, var(--vscode-foreground));
      cursor: pointer;
      padding: 0 3px;
      font-size: 10.5px;
      opacity: 0;
    }
    .reg-row:hover .reg-edit-btn { opacity: 0.85; }
    .reg-edit-btn:hover { opacity: 1; color: var(--vscode-foreground); }
    .reg-badges {
      display: flex;
      flex-wrap: wrap;
      gap: 3px;
      padding-left: 2px;
    }
    .flag-chip {
      font-size: 9.5px;
      padding: 0 5px;
      border-radius: 7px;
      background: rgba(55, 148, 255, 0.15);
      color: var(--vscode-charts-blue, #3794ff);
    }
    .edit-form {
      display: flex;
      gap: 4px;
      margin-top: 3px;
    }
    .empty-msg {
      padding: 18px 8px;
      text-align: center;
      font-size: 11px;
      opacity: 0.72;
    }
  </style>
</head>
<body>
  <div class="toolbar">
    <div class="row">
      <div class="fmt-group" id="fmtGroup" role="group" aria-label="寄存器格式">
        <button class="fmt-btn active" data-fmt="hex">HEX</button>
        <button class="fmt-btn" data-fmt="dec">DEC</button>
        <button class="fmt-btn" data-fmt="udec">UDEC</button>
        <button class="fmt-btn" data-fmt="bin">BIN</button>
      </div>
      <div style="display:flex;gap:4px;">
        <button class="mini-btn" id="onlyChangedBtn" title="仅显示相对上一次停核发生变化的寄存器">仅看变化 (0)</button>
        <button class="mini-btn" id="refreshBtn" title="重新从活动 Web GDB 会话读取寄存器">刷新</button>
      </div>
    </div>
    <div class="row">
      <input id="filterInput" type="text" placeholder="筛选寄存器 (如 r0, sp, pc, xpsr)..." />
    </div>
  </div>
  <div id="noticeBar" class="notice"></div>
  <div class="list-wrap" id="listWrap"></div>

  <script nonce="${nonce}">
    (function () {
      const vscode = acquireVsCodeApi();
      const els = {
        fmtGroup: document.getElementById('fmtGroup'),
        onlyChangedBtn: document.getElementById('onlyChangedBtn'),
        refreshBtn: document.getElementById('refreshBtn'),
        filterInput: document.getElementById('filterInput'),
        noticeBar: document.getElementById('noticeBar'),
        listWrap: document.getElementById('listWrap'),
      };

      let latestState = null;
      let onlyChanged = false;
      let filterText = '';
      let editingName = '';

      els.fmtGroup.querySelectorAll('.fmt-btn').forEach((btn) => {
        btn.addEventListener('click', () => {
          vscode.postMessage({ type: 'setFormat', format: btn.dataset.fmt || 'hex' });
        });
      });
      els.onlyChangedBtn.addEventListener('click', () => {
        onlyChanged = !onlyChanged;
        els.onlyChangedBtn.classList.toggle('active', onlyChanged);
        renderList();
      });
      els.refreshBtn.addEventListener('click', () => vscode.postMessage({ type: 'refresh' }));
      els.filterInput.addEventListener('input', () => {
        filterText = els.filterInput.value.trim().toLowerCase();
        renderList();
      });

      function renderGroup(title, items, defaultOpen) {
        if (items.length === 0) return null;
        const details = document.createElement('details');
        details.className = 'reg-group';
        if (defaultOpen) details.open = true;
        const summary = document.createElement('summary');
        const chg = items.filter((r) => r.changed).length;
        summary.textContent = title + ' (' + items.length + (chg > 0 ? ' · Δ' + chg : '') + ')';
        details.appendChild(summary);

        const canWrite = Boolean(latestState && latestState.canWrite);
        for (const r of items) {
          const row = document.createElement('div');
          row.className = 'reg-row' + (r.changed ? ' changed' : '');
          row.title = r.changed && r.previousFormatted
            ? r.name + ' 发生变化: ' + r.previousFormatted + ' -> ' + r.formatted
            : r.name + ' = ' + r.formatted + ' (' + r.rawHex + ')';

          const main = document.createElement('div');
          main.className = 'reg-main';
          const nameEl = document.createElement('span');
          nameEl.className = 'reg-name';
          nameEl.textContent = r.name;
          main.appendChild(nameEl);

          const valWrap = document.createElement('span');
          valWrap.className = 'reg-val-wrap';
          const valEl = document.createElement('span');
          valEl.className = 'reg-val';
          valEl.textContent = r.formatted;
          valWrap.appendChild(valEl);

          if (canWrite) {
            const editBtn = document.createElement('button');
            editBtn.className = 'reg-edit-btn';
            editBtn.textContent = '✎';
            editBtn.title = '修改寄存器 ' + r.name + ' 的值';
            editBtn.addEventListener('click', (ev) => {
              ev.stopPropagation();
              editingName = editingName === r.name ? '' : r.name;
              renderList();
            });
            valWrap.appendChild(editBtn);
          }

          main.appendChild(valWrap);
          row.appendChild(main);

          if (Array.isArray(r.bitBadges) && r.bitBadges.length > 0) {
            const badges = document.createElement('div');
            badges.className = 'reg-badges';
            for (const b of r.bitBadges) {
              const chip = document.createElement('span');
              chip.className = 'flag-chip';
              chip.textContent = b;
              badges.appendChild(chip);
            }
            row.appendChild(badges);
          }

          if (editingName === r.name && canWrite) {
            const form = document.createElement('div');
            form.className = 'edit-form';
            const inp = document.createElement('input');
            inp.type = 'text';
            inp.value = r.rawHex;
            inp.placeholder = '输入新值 (如 0x100 或 42)';
            const okBtn = document.createElement('button');
            okBtn.className = 'mini-btn';
            okBtn.textContent = '写入';
            const submit = () => {
              const val = inp.value.trim();
              if (!val) return;
              editingName = '';
              vscode.postMessage({ type: 'writeRegister', name: r.name, value: val });
            };
            okBtn.addEventListener('click', submit);
            inp.addEventListener('keydown', (ev) => {
              if (ev.key === 'Enter') submit();
              if (ev.key === 'Escape') {
                editingName = '';
                renderList();
              }
            });
            form.appendChild(inp);
            form.appendChild(okBtn);
            row.appendChild(form);
          }

          details.appendChild(row);
        }
        return details;
      }

      function renderList() {
        els.listWrap.textContent = '';
        const rows = (latestState && Array.isArray(latestState.rows) ? latestState.rows : []).filter((r) => {
          if (onlyChanged && !r.changed) return false;
          if (!filterText) return true;
          return (
            String(r.name).toLowerCase().includes(filterText) ||
            String(r.formatted).toLowerCase().includes(filterText)
          );
        });

        if (rows.length === 0) {
          const div = document.createElement('div');
          div.className = 'empty-msg';
          div.textContent = latestState && latestState.debugSessionActive
            ? (onlyChanged ? '本次单步暂停没有发生变化的寄存器。' : '目标暂停后此处将显示全部 Cortex-M 核心寄存器。')
            : '启动 Web GDB 调试 (F5) 并暂停后自动显示寄存器。';
          els.listWrap.appendChild(div);
          return;
        }

        const core = rows.filter((r) => r.group === 'core');
        const special = rows.filter((r) => r.group === 'special');
        const fpu = rows.filter((r) => r.group === 'fpu');

        const g1 = renderGroup('Core', core, true);
        const g2 = renderGroup('Special', special, true);
        const g3 = renderGroup('FPU', fpu, Boolean(filterText) || fpu.some((r) => r.changed));
        if (g1) els.listWrap.appendChild(g1);
        if (g2) els.listWrap.appendChild(g2);
        if (g3) els.listWrap.appendChild(g3);
      }

      window.addEventListener('message', (event) => {
        const msg = event.data;
        if (!msg || msg.type !== 'state' || !msg.state) return;
        latestState = msg.state;

        els.fmtGroup.querySelectorAll('.fmt-btn').forEach((btn) => {
          btn.classList.toggle('active', btn.dataset.fmt === latestState.format);
        });
        els.onlyChangedBtn.textContent = '仅看变化 (' + (latestState.changedCount || 0) + ')';

        if (latestState.notice && latestState.notice.text) {
          els.noticeBar.className = 'notice visible ' + (latestState.notice.level || 'info');
          els.noticeBar.textContent = latestState.notice.text;
        } else {
          els.noticeBar.className = 'notice';
          els.noticeBar.textContent = '';
        }

        renderList();
      });

      vscode.postMessage({ type: 'ready' });
    })();
  </script>
</body>
</html>`;
  }
}
