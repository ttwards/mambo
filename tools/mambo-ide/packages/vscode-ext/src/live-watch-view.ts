// SPDX-License-Identifier: Apache-2.0

import * as vscode from 'vscode';

export type LiveWatchValueType =
  | 'f32'
  | 'i32'
  | 'u32'
  | 'i16'
  | 'u16'
  | 'u8'
  | 'bool'
  | 'hex32';

export type LiveWatchSampleRateHz = 1 | 5 | 10 | 20;

export interface LiveWatchSymbolCandidate {
  name: string;
  address: number;
  addressHex?: string;
  size?: number;
  section?: string;
  type?: string;
}

export interface LiveWatchEntry {
  id: string;
  expression: string;
  address?: number;
  addressHex?: string;
  type: LiveWatchValueType;
  value?: number | string | boolean;
  formattedValue: string;
  rawHex?: string;
  history: number[];
  changed: boolean;
  lastUpdatedAt?: number;
  error?: string;
}

export interface LiveWatchSampleItem {
  id: string;
  address?: number;
  value?: number | string | boolean;
  formattedValue?: string;
  numericValue?: number;
  rawHex?: string;
  error?: string;
}

export interface LiveWatchPollResult {
  values: LiveWatchSampleItem[];
  probeName?: string;
  timestamp?: number;
}

export interface LiveWatchWriteRequest {
  id: string;
  expression: string;
  address?: number;
  type: LiveWatchValueType;
  value: string;
}

export interface LiveWatchWriteResult {
  ok: boolean;
  cancelled?: boolean;
  message?: string;
  newValue?: number | string | boolean;
  formattedValue?: string;
}

export interface LiveWatchViewDeps {
  resolveExpression?: (
    expression: string,
    preferredType?: LiveWatchValueType
  ) => Promise<
    | {
        expression?: string;
        address: number;
        size?: number;
        suggestedType?: LiveWatchValueType;
      }
    | undefined
  >;
  listElfSymbols?: () => Promise<LiveWatchSymbolCandidate[]>;
  pollValues?: (entries: readonly LiveWatchEntry[]) => Promise<LiveWatchPollResult>;
  writeValue?: (req: LiveWatchWriteRequest) => Promise<LiveWatchWriteResult>;
  getProbeName?: () => string;
  onPollingStateChange?: (running: boolean, rateHz: LiveWatchSampleRateHz) => void;
  initialEntries?: Array<{
    expression: string;
    address?: number;
    type?: LiveWatchValueType;
    value?: number | string | boolean;
    formattedValue?: string;
    history?: number[];
  }>;
}

const VALID_TYPES = new Set<LiveWatchValueType>([
  'f32',
  'i32',
  'u32',
  'i16',
  'u16',
  'u8',
  'bool',
  'hex32',
]);

const VALID_RATES = new Set<LiveWatchSampleRateHz>([1, 5, 10, 20]);
const MAX_SPARKLINE_POINTS = 32;

function makeNonce(): string {
  const chars = 'ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789';
  let out = '';
  for (let i = 0; i < 24; i++) {
    out += chars.charAt(Math.floor(Math.random() * chars.length));
  }
  return out;
}

export function buildLiveWatchCsp(cspSource: string, nonce: string): string {
  return [
    "default-src 'none'",
    `img-src ${cspSource} data:`,
    `style-src ${cspSource} 'unsafe-inline'`,
    `script-src 'nonce-${nonce}'`,
  ].join('; ');
}

export function formatHexAddress(addr: number | undefined): string {
  if (addr === undefined || !Number.isFinite(addr)) return '未解析';
  return '0x' + (addr >>> 0).toString(16).toUpperCase().padStart(8, '0');
}

export function formatLiveWatchValue(
  value: number | string | boolean | undefined,
  type: LiveWatchValueType
): string {
  if (value === undefined || value === null) return '—';
  if (typeof value === 'boolean') return value ? 'true (1)' : 'false (0)';
  if (typeof value === 'string') return value;
  if (!Number.isFinite(value)) return String(value);

  switch (type) {
    case 'f32':
      if (Math.abs(value) >= 1e5 || (value !== 0 && Math.abs(value) < 1e-3)) {
        return value.toExponential(3);
      }
      return Number(value.toFixed(4)).toString();
    case 'bool':
      return value !== 0 ? 'true (1)' : 'false (0)';
    case 'hex32':
      return '0x' + (value >>> 0).toString(16).toUpperCase().padStart(8, '0');
    case 'u32':
      return String(value >>> 0);
    case 'u16':
      return String(value & 0xffff);
    case 'u8':
      return String(value & 0xff);
    case 'i16':
      return String((value << 16) >> 16);
    case 'i32':
    default:
      return String(value | 0);
  }
}

export function inferWatchTypeFromName(expression: string, size?: number): LiveWatchValueType {
  if (size === 1) return 'u8';
  if (size === 2) return 'i16';
  const lower = expression.toLowerCase();
  if (/(flag|enable|ready|ok|active|valid|is_)/.test(lower)) return 'bool';
  if (/(mask|reg|addr|ptr|hex|status|flags)$/.test(lower)) return 'hex32';
  if (/(cnt|count|idx|tick|seq|err|mode|state|id|rpm)$/.test(lower)) return 'i32';
  return 'f32';
}

/**
 * 左侧边栏 Live Watch 实时监视视图 (`mambo.liveWatch`)。
 * 支持非停核 SWD 实时轮询（1/5/10/20 Hz）、微型 Sparkline 趋势图与受 Level 2 确认保护的变量写入。
 */
export class MamboLiveWatchViewProvider implements vscode.WebviewViewProvider, vscode.Disposable {
  static readonly viewType = 'mambo.liveWatch';

  private view: vscode.WebviewView | undefined;
  private readonly entries: LiveWatchEntry[] = [];
  private nextId = 1;
  private polling = false;
  private rateHz: LiveWatchSampleRateHz = 10;
  private pollTimer: ReturnType<typeof setInterval> | undefined;
  private pollInFlight = false;
  private probeName = '未连接探针';
  private statusMessage = '';
  private statusLevel: 'info' | 'ok' | 'warn' | 'error' = 'info';
  private lastPollAt: number | undefined;
  private readonly disposables: vscode.Disposable[] = [];

  constructor(private readonly deps: LiveWatchViewDeps = {}) {
    if (deps.getProbeName) {
      this.probeName = deps.getProbeName() || this.probeName;
    }
    if (Array.isArray(deps.initialEntries)) {
      for (const init of deps.initialEntries) {
        const type = init.type && VALID_TYPES.has(init.type) ? init.type : inferWatchTypeFromName(init.expression);
        this.entries.push({
          id: `w${this.nextId++}`,
          expression: init.expression.trim(),
          address: init.address,
          addressHex: formatHexAddress(init.address),
          type,
          value: init.value,
          formattedValue: init.formattedValue ?? formatLiveWatchValue(init.value, type),
          history: Array.isArray(init.history) ? init.history.slice(-MAX_SPARKLINE_POINTS) : [],
          changed: false,
        });
      }
    }
  }

  resolveWebviewView(webviewView: vscode.WebviewView): void {
    this.view = webviewView;
    webviewView.webview.options = { enableScripts: true };
    webviewView.webview.html = this.renderHtml(webviewView.webview);

    const msgDisp = webviewView.webview.onDidReceiveMessage((msg: Record<string, unknown>) => {
      void this.handleWebviewMessage(msg);
    });
    const disposeDisp = webviewView.onDidDispose(() => {
      this.stopPolling();
      this.view = undefined;
      msgDisp.dispose();
      disposeDisp.dispose();
    });
    this.disposables.push(msgDisp, disposeDisp);
    this.pushState();
  }

  getEntries(): readonly LiveWatchEntry[] {
    return this.entries;
  }

  isPolling(): boolean {
    return this.polling;
  }

  getSampleRateHz(): LiveWatchSampleRateHz {
    return this.rateHz;
  }

  async addExpression(rawExpr: string, preferredType?: LiveWatchValueType): Promise<LiveWatchEntry | undefined> {
    const trimmed = rawExpr.trim();
    if (!trimmed) return undefined;

    const existing = this.entries.find((e) => e.expression === trimmed);
    if (existing) {
      this.setStatus('warn', `表达式 "${trimmed}" 已在监视列表中`);
      this.pushState();
      return existing;
    }

    let resolvedAddress: number | undefined;
    let resolvedSize: number | undefined;
    let suggestedType: LiveWatchValueType | undefined = preferredType;
    let finalExpr = trimmed;

    if (/^0x[0-9a-f]+$/i.test(trimmed)) {
      resolvedAddress = parseInt(trimmed, 16) >>> 0;
    } else if (this.deps.resolveExpression) {
      try {
        const res = await this.deps.resolveExpression(trimmed, preferredType);
        if (res) {
          resolvedAddress = res.address >>> 0;
          resolvedSize = res.size;
          suggestedType = suggestedType ?? res.suggestedType;
          if (res.expression) finalExpr = res.expression;
        }
      } catch (err) {
        const msg = err instanceof Error ? err.message : String(err);
        this.setStatus('warn', `解析 "${trimmed}" 失败：${msg}`);
      }
    }

    const type: LiveWatchValueType =
      suggestedType && VALID_TYPES.has(suggestedType)
        ? suggestedType
        : inferWatchTypeFromName(finalExpr, resolvedSize);

    const entry: LiveWatchEntry = {
      id: `w${this.nextId++}`,
      expression: finalExpr,
      address: resolvedAddress,
      addressHex: formatHexAddress(resolvedAddress),
      type,
      formattedValue: '—',
      history: [],
      changed: false,
    };
    this.entries.push(entry);
    this.setStatus('ok', `已添加监视：${finalExpr}`);
    this.pushState();

    if (this.polling) {
      void this.pollOnce();
    }
    return entry;
  }

  removeEntry(id: string): boolean {
    const idx = this.entries.findIndex((e) => e.id === id);
    if (idx < 0) return false;
    this.entries.splice(idx, 1);
    if (this.entries.length === 0 && this.polling) {
      this.stopPolling();
    } else {
      this.pushState();
    }
    return true;
  }

  clearEntries(): void {
    this.entries.length = 0;
    this.stopPolling();
    this.setStatus('info', '已清空监视列表');
    this.pushState();
  }

  setEntryType(id: string, nextType: LiveWatchValueType): boolean {
    if (!VALID_TYPES.has(nextType)) return false;
    const entry = this.entries.find((e) => e.id === id);
    if (!entry) return false;
    entry.type = nextType;
    if (entry.value !== undefined) {
      entry.formattedValue = formatLiveWatchValue(entry.value, nextType);
    }
    this.pushState();
    return true;
  }

  setSampleRate(rateHz: LiveWatchSampleRateHz): void {
    if (!VALID_RATES.has(rateHz)) return;
    this.rateHz = rateHz;
    if (this.polling) {
      this.restartPollTimer();
      this.deps.onPollingStateChange?.(true, this.rateHz);
    }
    this.pushState();
  }

  startPolling(): void {
    if (this.polling) return;
    this.polling = true;
    this.setStatus('ok', `已启动非停核轮询 (${this.rateHz} Hz)`);
    this.restartPollTimer();
    this.deps.onPollingStateChange?.(true, this.rateHz);
    this.pushState();
    void this.pollOnce();
  }

  stopPolling(): void {
    if (this.pollTimer) {
      clearInterval(this.pollTimer);
      this.pollTimer = undefined;
    }
    if (!this.polling) return;
    this.polling = false;
    this.setStatus('info', '已停止实时轮询');
    this.deps.onPollingStateChange?.(false, this.rateHz);
    this.pushState();
  }

  async pollOnce(): Promise<void> {
    if (!this.deps.pollValues || this.entries.length === 0 || this.pollInFlight) return;
    this.pollInFlight = true;
    try {
      const result = await this.deps.pollValues(this.entries);
      this.applyPollResult(result);
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err);
      this.setStatus('error', `轮询读取异常：${msg}`);
      this.pushState();
    } finally {
      this.pollInFlight = false;
    }
  }

  applyPollResult(result: LiveWatchPollResult): void {
    if (result.probeName) {
      this.probeName = result.probeName;
    }
    const ts = result.timestamp ?? Date.now();
    this.lastPollAt = ts;

    const byId = new Map<string, LiveWatchSampleItem>();
    for (const item of result.values) {
      byId.set(item.id, item);
    }

    for (const entry of this.entries) {
      const sample = byId.get(entry.id);
      if (!sample) {
        entry.changed = false;
        continue;
      }
      if (sample.address !== undefined) {
        entry.address = sample.address >>> 0;
        entry.addressHex = formatHexAddress(entry.address);
      }
      if (sample.error) {
        entry.error = sample.error;
        entry.changed = false;
        continue;
      }
      entry.error = undefined;
      const nextFormatted =
        sample.formattedValue ?? formatLiveWatchValue(sample.value, entry.type);
      entry.changed = entry.formattedValue !== '—' && entry.formattedValue !== nextFormatted;
      entry.value = sample.value;
      entry.formattedValue = nextFormatted;
      entry.rawHex = sample.rawHex;
      entry.lastUpdatedAt = ts;

      const numeric =
        typeof sample.numericValue === 'number' && Number.isFinite(sample.numericValue)
          ? sample.numericValue
          : typeof sample.value === 'number' && Number.isFinite(sample.value)
            ? sample.value
            : typeof sample.value === 'boolean'
              ? sample.value
                ? 1
                : 0
              : undefined;
      if (numeric !== undefined) {
        entry.history.push(numeric);
        if (entry.history.length > MAX_SPARKLINE_POINTS) {
          entry.history.splice(0, entry.history.length - MAX_SPARKLINE_POINTS);
        }
      }
    }

    this.pushState();
  }

  async pickElfSymbol(): Promise<LiveWatchEntry | undefined> {
    if (!this.deps.listElfSymbols) {
      this.setStatus('warn', '当前未加载 ELF 符号表，请先执行 West Build');
      this.pushState();
      return undefined;
    }
    const symbols = await this.deps.listElfSymbols();
    if (!symbols || symbols.length === 0) {
      this.setStatus('warn', '未找到可用 ELF 符号，请先构建固件');
      this.pushState();
      return undefined;
    }
    const items = symbols.map((sym) => ({
      label: sym.name,
      description: `${sym.addressHex ?? formatHexAddress(sym.address)}${sym.size ? ` (${sym.size} B)` : ''}`,
      detail: sym.section ? `段 ${sym.section}${sym.type ? ` · ${sym.type}` : ''}` : undefined,
      symbol: sym,
    }));
    const picked = await vscode.window.showQuickPick(items, {
      placeHolder: '搜索并选择要加入 Live Watch 的 ELF 全局符号',
      matchOnDescription: true,
      matchOnDetail: true,
    });
    if (!picked) return undefined;
    const sym = picked.symbol;
    const existing = this.entries.find((e) => e.expression === sym.name);
    if (existing) {
      this.setStatus('warn', `符号 "${sym.name}" 已在监视列表中`);
      this.pushState();
      return existing;
    }
    const type = inferWatchTypeFromName(sym.name, sym.size);
    const entry: LiveWatchEntry = {
      id: `w${this.nextId++}`,
      expression: sym.name,
      address: sym.address >>> 0,
      addressHex: sym.addressHex ?? formatHexAddress(sym.address),
      type,
      formattedValue: '—',
      history: [],
      changed: false,
    };
    this.entries.push(entry);
    this.setStatus('ok', `已从 ELF 添加符号：${sym.name}`);
    this.pushState();
    if (this.polling) {
      void this.pollOnce();
    }
    return entry;
  }

  async requestWriteValue(id: string, rawValue: string): Promise<LiveWatchWriteResult> {
    const entry = this.entries.find((e) => e.id === id);
    if (!entry) {
      return { ok: false, message: '目标监视项不存在' };
    }
    if (!this.deps.writeValue) {
      const res: LiveWatchWriteResult = {
        ok: false,
        message: '未配置 SWD 写入处理器（需经 Level 2 安全门禁）',
      };
      this.setStatus('warn', res.message ?? '');
      this.pushState();
      return res;
    }

    try {
      const res = await this.deps.writeValue({
        id: entry.id,
        expression: entry.expression,
        address: entry.address,
        type: entry.type,
        value: rawValue,
      });
      if (res.cancelled) {
        this.setStatus('info', `已取消写入 ${entry.expression}（Level 2 安全门禁）`);
      } else if (res.ok) {
        if (res.newValue !== undefined || res.formattedValue !== undefined) {
          entry.value = res.newValue ?? entry.value;
          entry.formattedValue =
            res.formattedValue ?? formatLiveWatchValue(res.newValue, entry.type);
          entry.changed = true;
          if (typeof res.newValue === 'number' && Number.isFinite(res.newValue)) {
            entry.history.push(res.newValue);
            if (entry.history.length > MAX_SPARKLINE_POINTS) {
              entry.history.splice(0, entry.history.length - MAX_SPARKLINE_POINTS);
            }
          }
        }
        this.setStatus('ok', res.message ?? `已安全写入 ${entry.expression} = ${rawValue}`);
      } else {
        this.setStatus('error', res.message ?? `写入 ${entry.expression} 失败`);
      }
      this.pushState();
      return res;
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err);
      this.setStatus('error', `写入异常：${msg}`);
      this.pushState();
      return { ok: false, message: msg };
    }
  }

  async handleWebviewMessage(msg: Record<string, unknown>): Promise<void> {
    const type = typeof msg.type === 'string' ? msg.type : '';
    switch (type) {
      case 'ready':
        this.pushState();
        return;
      case 'togglePolling':
        if (this.polling) {
          this.stopPolling();
        } else {
          this.startPolling();
        }
        return;
      case 'setRate': {
        const hz = Number(msg.rateHz) as LiveWatchSampleRateHz;
        this.setSampleRate(hz);
        return;
      }
      case 'addExpression': {
        const expr = typeof msg.expression === 'string' ? msg.expression : '';
        const pref =
          typeof msg.valueType === 'string' && VALID_TYPES.has(msg.valueType as LiveWatchValueType)
            ? (msg.valueType as LiveWatchValueType)
            : undefined;
        await this.addExpression(expr, pref);
        return;
      }
      case 'pickElfSymbol':
        await this.pickElfSymbol();
        return;
      case 'clearAll':
        this.clearEntries();
        return;
      case 'removeEntry':
        if (typeof msg.id === 'string') {
          this.removeEntry(msg.id);
        }
        return;
      case 'changeType':
        if (typeof msg.id === 'string' && typeof msg.valueType === 'string') {
          this.setEntryType(msg.id, msg.valueType as LiveWatchValueType);
        }
        return;
      case 'writeValue':
        if (typeof msg.id === 'string' && typeof msg.value === 'string') {
          await this.requestWriteValue(msg.id, msg.value);
        }
        return;
      default:
        return;
    }
  }

  pushState(): void {
    if (!this.view) return;
    if (this.deps.getProbeName) {
      const liveProbe = this.deps.getProbeName();
      if (liveProbe) this.probeName = liveProbe;
    }
    void this.view.webview.postMessage({
      type: 'state',
      state: {
        polling: this.polling,
        rateHz: this.rateHz,
        probeName: this.probeName,
        lastPollAt: this.lastPollAt,
        statusMessage: this.statusMessage,
        statusLevel: this.statusLevel,
        entries: this.entries.map((e) => ({
          id: e.id,
          expression: e.expression,
          address: e.address,
          addressHex: e.addressHex ?? formatHexAddress(e.address),
          type: e.type,
          formattedValue: e.formattedValue,
          rawHex: e.rawHex,
          history: e.history,
          changed: e.changed,
          error: e.error,
        })),
      },
    });
  }

  dispose(): void {
    this.stopPolling();
    for (const d of this.disposables) {
      d.dispose();
    }
    this.disposables.length = 0;
  }

  private restartPollTimer(): void {
    if (this.pollTimer) {
      clearInterval(this.pollTimer);
    }
    const intervalMs = Math.max(50, Math.round(1000 / this.rateHz));
    this.pollTimer = setInterval(() => {
      void this.pollOnce();
    }, intervalMs);
  }

  private setStatus(level: 'info' | 'ok' | 'warn' | 'error', message: string): void {
    this.statusLevel = level;
    this.statusMessage = message;
  }

  renderHtml(webview: vscode.Webview): string {
    const nonce = makeNonce();
    const csp = buildLiveWatchCsp(webview.cspSource, nonce);

    return `<!DOCTYPE html>
<html lang="zh-CN">
<head>
  <meta charset="UTF-8" />
  <meta http-equiv="Content-Security-Policy" content="${csp}" />
  <meta name="viewport" content="width=device-width, initial-scale=1.0" />
  <title>Mambo Live Watch</title>
  <style>
    * { box-sizing: border-box; }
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
      padding: 8px;
      border-bottom: 1px solid var(--vscode-panel-border);
      background: var(--vscode-editorWidget-background, var(--vscode-sideBar-background));
      display: flex;
      flex-direction: column;
      gap: 6px;
      flex-shrink: 0;
    }
    .row {
      display: flex;
      align-items: center;
      gap: 5px;
      flex-wrap: wrap;
    }
    .grow { flex: 1 1 120px; min-width: 0; }
    input[type="text"], select {
      height: 24px;
      padding: 2px 6px;
      font-size: 11.5px;
      background: var(--vscode-input-background);
      color: var(--vscode-input-foreground);
      border: 1px solid var(--vscode-input-border, var(--vscode-panel-border));
      border-radius: 3px;
      outline: none;
    }
    input[type="text"]:focus, select:focus {
      border-color: var(--vscode-focusBorder, #007acc);
    }
    button {
      height: 24px;
      padding: 0 8px;
      border: none;
      border-radius: 3px;
      cursor: pointer;
      font-size: 11.5px;
      font-weight: 500;
      display: inline-flex;
      align-items: center;
      justify-content: center;
      gap: 4px;
      white-space: nowrap;
      background: var(--vscode-button-secondaryBackground);
      color: var(--vscode-button-secondaryForeground);
    }
    button:hover:not(:disabled) {
      background: var(--vscode-button-secondaryHoverBackground);
    }
    button.primary {
      background: var(--vscode-button-background);
      color: var(--vscode-button-foreground);
    }
    button.primary:hover:not(:disabled) {
      background: var(--vscode-button-hoverBackground);
    }
    button.running {
      background: rgba(56, 161, 105, 0.22);
      color: var(--vscode-charts-green, #4ec9b0);
      border: 1px solid rgba(56, 161, 105, 0.55);
    }
    button.icon-btn {
      width: 22px;
      height: 22px;
      padding: 0;
      font-size: 12px;
      background: transparent;
      color: var(--vscode-foreground);
      opacity: 0.78;
    }
    button.icon-btn:hover {
      opacity: 1;
      background: var(--vscode-list-hoverBackground);
    }
    button.icon-btn.danger:hover {
      color: var(--vscode-errorForeground, #f14c4c);
    }
    .pulse-dot {
      width: 7px;
      height: 7px;
      border-radius: 50%;
      background: var(--vscode-descriptionForeground, #888);
      display: inline-block;
    }
    .pulse-dot.active {
      background: var(--vscode-charts-green, #4ec9b0);
      box-shadow: 0 0 0 0 rgba(78, 201, 176, 0.7);
      animation: livePulse 1.5s infinite;
    }
    @keyframes livePulse {
      0% { box-shadow: 0 0 0 0 rgba(78, 201, 176, 0.65); }
      70% { box-shadow: 0 0 0 6px rgba(78, 201, 176, 0); }
      100% { box-shadow: 0 0 0 0 rgba(78, 201, 176, 0); }
    }
    .rate-pills {
      display: inline-flex;
      border: 1px solid var(--vscode-panel-border);
      border-radius: 3px;
      overflow: hidden;
    }
    .rate-pill {
      height: 22px;
      padding: 0 6px;
      border-radius: 0;
      font-size: 11px;
      font-variant-numeric: tabular-nums;
      background: transparent;
      color: var(--vscode-foreground);
      opacity: 0.75;
    }
    .rate-pill.active {
      opacity: 1;
      background: var(--vscode-button-background);
      color: var(--vscode-button-foreground);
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
    .main {
      flex: 1;
      min-height: 0;
      overflow: auto;
    }
    table {
      width: 100%;
      border-collapse: collapse;
      table-layout: fixed;
      font-variant-numeric: tabular-nums;
    }
    thead th {
      position: sticky;
      top: 0;
      z-index: 2;
      text-align: left;
      font-size: 10.5px;
      font-weight: 600;
      text-transform: uppercase;
      letter-spacing: 0.03em;
      padding: 5px 6px;
      background: var(--vscode-sideBarSectionHeader-background, var(--vscode-editorWidget-background));
      border-bottom: 1px solid var(--vscode-panel-border);
      color: var(--vscode-descriptionForeground, var(--vscode-foreground));
    }
    tbody td {
      padding: 5px 6px;
      border-bottom: 1px solid var(--vscode-panel-border);
      vertical-align: middle;
    }
    tbody tr:hover {
      background: var(--vscode-list-hoverBackground);
    }
    .sym-name {
      font-family: var(--mambo-mono-font);
      font-size: 11.5px;
      font-weight: 600;
      white-space: nowrap;
      overflow: hidden;
      text-overflow: ellipsis;
    }
    .sym-addr {
      font-family: var(--mambo-mono-font);
      font-size: 10px;
      opacity: 0.68;
      margin-top: 1px;
    }
    .type-sel {
      width: 100%;
      height: 21px;
      font-size: 10.5px;
      padding: 0 3px;
      font-family: var(--mambo-mono-font);
    }
    .val-cell {
      font-family: var(--mambo-mono-font);
      font-size: 12px;
      font-weight: 600;
      border-radius: 3px;
      padding: 2px 4px;
      display: inline-block;
      max-width: 100%;
      overflow: hidden;
      text-overflow: ellipsis;
      white-space: nowrap;
      transition: background-color 0.45s ease;
    }
    .val-cell.changed {
      background: rgba(245, 158, 11, 0.28);
      color: var(--vscode-editorWarning-foreground, #f5b942);
      animation: valFlash 0.7s ease-out;
    }
    .val-cell.err {
      color: var(--vscode-errorForeground, #f14c4c);
      font-weight: 500;
      font-size: 11px;
    }
    @keyframes valFlash {
      0% { background: rgba(245, 158, 11, 0.55); }
      100% { background: rgba(245, 158, 11, 0.14); }
    }
    .sparkline-svg {
      display: block;
      width: 68px;
      height: 20px;
    }
    .actions-wrap {
      display: inline-flex;
      align-items: center;
      gap: 2px;
    }
    .write-row td {
      background: var(--vscode-editorWidget-background);
      padding: 6px 8px;
    }
    .write-box {
      display: flex;
      align-items: center;
      gap: 6px;
      flex-wrap: wrap;
    }
    .l2-tag {
      font-size: 10px;
      padding: 1px 5px;
      border-radius: 3px;
      background: rgba(241, 76, 76, 0.18);
      border: 1px solid rgba(241, 76, 76, 0.5);
      color: var(--vscode-errorForeground, #f14c4c);
      font-weight: 600;
    }
    .empty-state {
      padding: 24px 14px;
      text-align: center;
      color: var(--vscode-descriptionForeground, var(--vscode-foreground));
    }
    .empty-title {
      font-size: 13px;
      font-weight: 600;
      color: var(--vscode-foreground);
      margin-bottom: 6px;
    }
    .empty-desc {
      font-size: 11.5px;
      line-height: 1.5;
      margin: 0 auto 12px auto;
      max-width: 280px;
    }
    .quick-chips {
      display: flex;
      justify-content: center;
      flex-wrap: wrap;
      gap: 6px;
      margin-top: 8px;
    }
    .quick-chip {
      height: 22px;
      padding: 0 8px;
      border-radius: 11px;
      font-family: var(--mambo-mono-font);
      font-size: 11px;
      border: 1px solid var(--vscode-panel-border);
      background: var(--vscode-editor-background);
      color: var(--vscode-foreground);
    }
    .statusbar {
      display: flex;
      align-items: center;
      justify-content: space-between;
      gap: 8px;
      padding: 5px 8px;
      font-size: 10.5px;
      border-top: 1px solid var(--vscode-panel-border);
      background: var(--vscode-statusBar-background, var(--vscode-editorWidget-background));
      color: var(--vscode-descriptionForeground, var(--vscode-foreground));
      flex-shrink: 0;
      font-variant-numeric: tabular-nums;
    }
    .status-pill {
      display: inline-flex;
      align-items: center;
      gap: 5px;
      white-space: nowrap;
      overflow: hidden;
      text-overflow: ellipsis;
    }
  </style>
</head>
<body>
  <div class="toolbar">
    <div class="row">
      <button id="togglePollBtn" class="primary" title="非停核 SWD 后台轮询变量值">
        <span id="pollDot" class="pulse-dot"></span>
        <span id="pollBtnLabel">启动轮询</span>
      </button>
      <div class="rate-pills" id="ratePills" role="group" aria-label="采样频率">
        <button class="rate-pill" data-rate="1">1 Hz</button>
        <button class="rate-pill" data-rate="5">5 Hz</button>
        <button class="rate-pill active" data-rate="10">10 Hz</button>
        <button class="rate-pill" data-rate="20">20 Hz</button>
      </div>
      <button id="clearBtn" title="清空所有监视项">清空</button>
    </div>
    <div class="row">
      <input
        id="exprInput"
        class="grow"
        type="text"
        placeholder="输入表达式，如 g_imu_hz、motors[0].rpm"
      />
      <button id="addBtn" class="primary">添加</button>
      <button id="pickElfBtn" title="从已编译 zephyr.elf 符号表中检索添加">从 ELF 选择符号</button>
    </div>
  </div>

  <div id="noticeBar" class="notice"></div>

  <div class="main">
    <table id="watchTable">
      <thead>
        <tr>
          <th style="width: 34%;">变量 / 地址</th>
          <th style="width: 17%;">类型</th>
          <th style="width: 21%;">实时值</th>
          <th style="width: 16%;">趋势</th>
          <th style="width: 12%;">操作</th>
        </tr>
      </thead>
      <tbody id="watchBody"></tbody>
    </table>

    <div id="emptyState" class="empty-state">
      <div class="empty-title">Live Watch 非停核实时监视</div>
      <p class="empty-desc">
        在电机与 IMU 高速运行期间通过 SWD 零停核读取 SRAM 符号值，支持实时 Sparkline 趋势曲线与 Level 2 安全写入。
      </p>
      <button id="emptyPickBtn" class="primary">从 ELF 选择符号</button>
      <div class="quick-chips">
        <button class="quick-chip" data-sample="g_imu_hz">+ g_imu_hz</button>
        <button class="quick-chip" data-sample="motors[0].rpm">+ motors[0].rpm</button>
        <button class="quick-chip" data-sample="g_chassis_vx">+ g_chassis_vx</button>
      </div>
    </div>
  </div>

  <div class="statusbar">
    <span class="status-pill" id="rateStatus">采样频率: 10 Hz · 空闲</span>
    <span class="status-pill" id="probeStatus">探针: 未连接探针</span>
  </div>

  <script nonce="${nonce}">
    (function () {
      const vscode = acquireVsCodeApi();
      const TYPES = ['f32', 'i32', 'u32', 'i16', 'u16', 'u8', 'bool', 'hex32'];
      const els = {
        togglePollBtn: document.getElementById('togglePollBtn'),
        pollDot: document.getElementById('pollDot'),
        pollBtnLabel: document.getElementById('pollBtnLabel'),
        ratePills: document.getElementById('ratePills'),
        clearBtn: document.getElementById('clearBtn'),
        exprInput: document.getElementById('exprInput'),
        addBtn: document.getElementById('addBtn'),
        pickElfBtn: document.getElementById('pickElfBtn'),
        emptyPickBtn: document.getElementById('emptyPickBtn'),
        noticeBar: document.getElementById('noticeBar'),
        watchTable: document.getElementById('watchTable'),
        watchBody: document.getElementById('watchBody'),
        emptyState: document.getElementById('emptyState'),
        rateStatus: document.getElementById('rateStatus'),
        probeStatus: document.getElementById('probeStatus'),
      };

      let editingId = null;
      let latestState = null;

      function submitAdd() {
        const expr = els.exprInput.value.trim();
        if (!expr) return;
        vscode.postMessage({ type: 'addExpression', expression: expr });
        els.exprInput.value = '';
      }

      els.togglePollBtn.addEventListener('click', () => {
        vscode.postMessage({ type: 'togglePolling' });
      });

      els.ratePills.querySelectorAll('.rate-pill').forEach((btn) => {
        btn.addEventListener('click', () => {
          vscode.postMessage({ type: 'setRate', rateHz: Number(btn.dataset.rate) });
        });
      });

      els.clearBtn.addEventListener('click', () => {
        editingId = null;
        vscode.postMessage({ type: 'clearAll' });
      });

      els.addBtn.addEventListener('click', submitAdd);
      els.exprInput.addEventListener('keydown', (e) => {
        if (e.key === 'Enter') submitAdd();
      });

      els.pickElfBtn.addEventListener('click', () => {
        vscode.postMessage({ type: 'pickElfSymbol' });
      });
      els.emptyPickBtn.addEventListener('click', () => {
        vscode.postMessage({ type: 'pickElfSymbol' });
      });

      document.querySelectorAll('.quick-chip').forEach((chip) => {
        chip.addEventListener('click', () => {
          const sample = chip.dataset.sample;
          if (sample) vscode.postMessage({ type: 'addExpression', expression: sample });
        });
      });

      function createSparklineSvg(history) {
        const svgNS = 'http://www.w3.org/2000/svg';
        const svg = document.createElementNS(svgNS, 'svg');
        svg.setAttribute('class', 'sparkline-svg');
        svg.setAttribute('viewBox', '0 0 68 20');
        svg.setAttribute('aria-hidden', 'true');

        if (!Array.isArray(history) || history.length < 2) {
          const line = document.createElementNS(svgNS, 'line');
          line.setAttribute('x1', '2');
          line.setAttribute('y1', '10');
          line.setAttribute('x2', '66');
          line.setAttribute('y2', '10');
          line.setAttribute('stroke', 'currentColor');
          line.setAttribute('stroke-opacity', '0.25');
          line.setAttribute('stroke-dasharray', '2 2');
          svg.appendChild(line);
          return svg;
        }

        let min = Infinity;
        let max = -Infinity;
        for (const v of history) {
          if (v < min) min = v;
          if (v > max) max = v;
        }
        const span = max - min || 1;
        const pts = history.map((v, i) => {
          const x = 2 + (i / (history.length - 1)) * 62;
          const y = 17 - ((v - min) / span) * 14;
          return [x.toFixed(1), y.toFixed(1)];
        });

        const polyline = document.createElementNS(svgNS, 'polyline');
        polyline.setAttribute('fill', 'none');
        polyline.setAttribute('stroke', 'var(--vscode-charts-blue, #3794ff)');
        polyline.setAttribute('stroke-width', '1.5');
        polyline.setAttribute('stroke-linejoin', 'round');
        polyline.setAttribute('points', pts.map((p) => p.join(',')).join(' '));
        svg.appendChild(polyline);

        const last = pts[pts.length - 1];
        const dot = document.createElementNS(svgNS, 'circle');
        dot.setAttribute('cx', last[0]);
        dot.setAttribute('cy', last[1]);
        dot.setAttribute('r', '2');
        dot.setAttribute('fill', 'var(--vscode-charts-green, #4ec9b0)');
        svg.appendChild(dot);

        return svg;
      }

      function renderState(st) {
        latestState = st;
        els.togglePollBtn.className = st.polling ? 'running' : 'primary';
        els.pollDot.className = st.polling ? 'pulse-dot active' : 'pulse-dot';
        els.pollBtnLabel.textContent = st.polling ? '停止轮询' : '启动轮询';

        els.ratePills.querySelectorAll('.rate-pill').forEach((btn) => {
          btn.classList.toggle('active', Number(btn.dataset.rate) === st.rateHz);
        });

        if (st.statusMessage) {
          els.noticeBar.className = 'notice visible ' + (st.statusLevel || 'info');
          els.noticeBar.textContent = st.statusMessage;
        } else {
          els.noticeBar.className = 'notice';
          els.noticeBar.textContent = '';
        }

        els.rateStatus.textContent =
          '采样频率: ' + st.rateHz + ' Hz · ' + (st.polling ? '非停核采集中' : '已暂停');
        els.probeStatus.textContent = '探针: ' + (st.probeName || '未连接探针');

        const entries = Array.isArray(st.entries) ? st.entries : [];
        els.watchTable.style.display = entries.length > 0 ? 'table' : 'none';
        els.emptyState.style.display = entries.length > 0 ? 'none' : 'block';

        els.watchBody.textContent = '';
        for (const item of entries) {
          const tr = document.createElement('tr');

          // 1. 变量名 / 地址
          const tdName = document.createElement('td');
          const nameEl = document.createElement('div');
          nameEl.className = 'sym-name';
          nameEl.textContent = item.expression;
          nameEl.title = item.expression;
          const addrEl = document.createElement('div');
          addrEl.className = 'sym-addr';
          addrEl.textContent = item.addressHex || '未解析';
          tdName.appendChild(nameEl);
          tdName.appendChild(addrEl);
          tr.appendChild(tdName);

          // 2. 类型下拉
          const tdType = document.createElement('td');
          const sel = document.createElement('select');
          sel.className = 'type-sel';
          sel.setAttribute('aria-label', '数据类型');
          for (const t of TYPES) {
            const opt = document.createElement('option');
            opt.value = t;
            opt.textContent = t;
            if (t === item.type) opt.selected = true;
            sel.appendChild(opt);
          }
          sel.addEventListener('change', () => {
            vscode.postMessage({ type: 'changeType', id: item.id, valueType: sel.value });
          });
          tdType.appendChild(sel);
          tr.appendChild(tdType);

          // 3. 实时值
          const tdVal = document.createElement('td');
          const valSpan = document.createElement('span');
          if (item.error) {
            valSpan.className = 'val-cell err';
            valSpan.textContent = item.error;
            valSpan.title = item.error;
          } else {
            valSpan.className = 'val-cell' + (item.changed ? ' changed' : '');
            valSpan.textContent = item.formattedValue || '—';
            valSpan.title = item.rawHex ? 'Raw: ' + item.rawHex : valSpan.textContent;
          }
          tdVal.appendChild(valSpan);
          tr.appendChild(tdVal);

          // 4. Sparkline 趋势线
          const tdSpark = document.createElement('td');
          tdSpark.appendChild(createSparklineSvg(item.history));
          tr.appendChild(tdSpark);

          // 5. 操作（编辑写入 / 删除）
          const tdAct = document.createElement('td');
          const wrap = document.createElement('div');
          wrap.className = 'actions-wrap';

          const editBtn = document.createElement('button');
          editBtn.className = 'icon-btn';
          editBtn.title = '写入新值（触发 Level 2 物理安全确认）';
          editBtn.textContent = '✎';
          editBtn.addEventListener('click', () => {
            editingId = editingId === item.id ? null : item.id;
            if (latestState) renderState(latestState);
          });

          const delBtn = document.createElement('button');
          delBtn.className = 'icon-btn danger';
          delBtn.title = '移除监视项';
          delBtn.textContent = '✕';
          delBtn.addEventListener('click', () => {
            if (editingId === item.id) editingId = null;
            vscode.postMessage({ type: 'removeEntry', id: item.id });
          });

          wrap.appendChild(editBtn);
          wrap.appendChild(delBtn);
          tdAct.appendChild(wrap);
          tr.appendChild(tdAct);
          els.watchBody.appendChild(tr);

          if (editingId === item.id) {
            const wTr = document.createElement('tr');
            wTr.className = 'write-row';
            const wTd = document.createElement('td');
            wTd.colSpan = 5;

            const box = document.createElement('div');
            box.className = 'write-box';

            const tag = document.createElement('span');
            tag.className = 'l2-tag';
            tag.textContent = 'Level 2 安全写入';

            const input = document.createElement('input');
            input.type = 'text';
            input.className = 'grow';
            input.placeholder = '新值 (' + item.type + ')';
            input.value = item.formattedValue === '—' ? '' : item.formattedValue;

            const applyBtn = document.createElement('button');
            applyBtn.className = 'primary';
            applyBtn.textContent = '确认写入';
            const doWrite = () => {
              const val = input.value.trim();
              if (!val) return;
              vscode.postMessage({ type: 'writeValue', id: item.id, value: val });
              editingId = null;
            };
            applyBtn.addEventListener('click', doWrite);
            input.addEventListener('keydown', (e) => {
              if (e.key === 'Enter') doWrite();
              if (e.key === 'Escape') {
                editingId = null;
                if (latestState) renderState(latestState);
              }
            });

            const cancelBtn = document.createElement('button');
            cancelBtn.textContent = '取消';
            cancelBtn.addEventListener('click', () => {
              editingId = null;
              if (latestState) renderState(latestState);
            });

            box.appendChild(tag);
            box.appendChild(input);
            box.appendChild(applyBtn);
            box.appendChild(cancelBtn);
            wTd.appendChild(box);
            wTr.appendChild(wTd);
            els.watchBody.appendChild(wTr);
            setTimeout(() => input.focus(), 0);
          }
        }
      }

      window.addEventListener('message', (event) => {
        const msg = event.data;
        if (!msg || typeof msg !== 'object') return;
        if (msg.type === 'state' && msg.state) {
          renderState(msg.state);
        }
      });

      vscode.postMessage({ type: 'ready' });
    })();
  </script>
</body>
</html>`;
  }
}
