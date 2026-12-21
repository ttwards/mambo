// SPDX-License-Identifier: Apache-2.0

import * as vscode from 'vscode';

export type TargetLogLevel = 'ERR' | 'WRN' | 'INF' | 'DBG' | 'RAW';

export interface AnsiSpan {
  text: string;
  fg?: string;
  bg?: string;
  bold?: boolean;
  dim?: boolean;
  underline?: boolean;
}

export interface TargetLogLine {
  id?: string;
  timestampMs: number;
  level: TargetLogLevel;
  module?: string;
  spans: AnsiSpan[];
  rawText?: string;
}

export interface PlotterCoexistenceStatus {
  connected: boolean;
  mode?: string;
  probeName?: string;
}

export interface TargetConsoleDeps {
  getPlotterStatus?: () => Promise<PlotterCoexistenceStatus> | PlotterCoexistenceStatus;
  focusPlotterTerminal?: () => Promise<void>;
  connectRtt?: () => Promise<{ ok: boolean; probeName?: string; message?: string }>;
  disconnectRtt?: () => Promise<void>;
  sendCommand?: (command: string) => Promise<{ ok: boolean; message?: string }>;
  exportLog?: (content: string, defaultFileName: string) => Promise<string | undefined>;
  initialLines?: TargetLogLine[];
}

const VALID_LEVELS = new Set<TargetLogLevel>(['ERR', 'WRN', 'INF', 'DBG', 'RAW']);
const MAX_BUFFERED_LINES = 2000;

const ANSI_COLOR_MAP: Record<string, string> = {
  black: '#1e1e1e',
  red: '#f14c4c',
  green: '#4ec9b0',
  yellow: '#cca700',
  blue: '#3794ff',
  magenta: '#c586c0',
  cyan: '#29b8db',
  white: '#e5e5e5',
  brightBlack: '#767676',
  brightRed: '#f87171',
  brightGreen: '#73c991',
  brightYellow: '#f5b942',
  brightBlue: '#60a5fa',
  brightMagenta: '#d8b4fe',
  brightCyan: '#67e8f9',
  brightWhite: '#ffffff',
};

const QUICK_SHELL_COMMANDS = [
  'help',
  'kernel threads',
  'kernel stacks',
  'device list',
  'log status',
] as const;

function makeNonce(): string {
  const chars = 'ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789';
  let out = '';
  for (let i = 0; i < 24; i++) {
    out += chars.charAt(Math.floor(Math.random() * chars.length));
  }
  return out;
}

export function buildTargetConsoleCsp(cspSource: string, nonce: string): string {
  return [
    "default-src 'none'",
    `img-src ${cspSource} data:`,
    `style-src ${cspSource} 'unsafe-inline'`,
    `script-src 'nonce-${nonce}'`,
  ].join('; ');
}

/**
 * 严格白名单校验 ANSI 样式颜色，防止通过恶意颜色字段注入 CSS 表达式。
 */
export function sanitizeAnsiColor(raw: string | undefined): string | undefined {
  if (!raw || typeof raw !== 'string') return undefined;
  const trimmed = raw.trim();
  if (ANSI_COLOR_MAP[trimmed]) return ANSI_COLOR_MAP[trimmed];
  if (/^#[0-9a-fA-F]{3}$/.test(trimmed) || /^#[0-9a-fA-F]{6}$/.test(trimmed)) {
    return trimmed;
  }
  return undefined;
}

/**
 * 轻量安全地将含基础 SGR ANSI 转义码的字符串解析为结构化 AnsiSpan[]。
 */
export function parseAnsiTextToSpans(input: string): AnsiSpan[] {
  const sgrRe = /\x1b\[([0-9;]*)m/g;
  const spans: AnsiSpan[] = [];
  let lastIdx = 0;
  let fg: string | undefined;
  let bg: string | undefined;
  let bold = false;
  let dim = false;
  let underline = false;

  const fgTable: Record<number, string> = {
    30: ANSI_COLOR_MAP.black,
    31: ANSI_COLOR_MAP.red,
    32: ANSI_COLOR_MAP.green,
    33: ANSI_COLOR_MAP.yellow,
    34: ANSI_COLOR_MAP.blue,
    35: ANSI_COLOR_MAP.magenta,
    36: ANSI_COLOR_MAP.cyan,
    37: ANSI_COLOR_MAP.white,
    90: ANSI_COLOR_MAP.brightBlack,
    91: ANSI_COLOR_MAP.brightRed,
    92: ANSI_COLOR_MAP.brightGreen,
    93: ANSI_COLOR_MAP.brightYellow,
    94: ANSI_COLOR_MAP.brightBlue,
    95: ANSI_COLOR_MAP.brightMagenta,
    96: ANSI_COLOR_MAP.brightCyan,
    97: ANSI_COLOR_MAP.brightWhite,
  };

  let match: RegExpExecArray | null;
  while ((match = sgrRe.exec(input)) !== null) {
    if (match.index > lastIdx) {
      spans.push({
        text: input.slice(lastIdx, match.index),
        fg,
        bg,
        bold: bold || undefined,
        dim: dim || undefined,
        underline: underline || undefined,
      });
    }
    const codes = match[1]
      .split(';')
      .filter(Boolean)
      .map((c) => Number(c));
    if (codes.length === 0) codes.push(0);
    for (const code of codes) {
      if (code === 0) {
        fg = undefined;
        bg = undefined;
        bold = false;
        dim = false;
        underline = false;
      } else if (code === 1) bold = true;
      else if (code === 2) dim = true;
      else if (code === 4) underline = true;
      else if (code === 22) {
        bold = false;
        dim = false;
      } else if (code === 24) underline = false;
      else if (code === 39) fg = undefined;
      else if (code === 49) bg = undefined;
      else if (fgTable[code]) fg = fgTable[code];
      else if (code >= 40 && code <= 47 && fgTable[code - 10]) bg = fgTable[code - 10];
    }
    lastIdx = sgrRe.lastIndex;
  }

  if (lastIdx < input.length) {
    spans.push({
      text: input.slice(lastIdx),
      fg,
      bg,
      bold: bold || undefined,
      dim: dim || undefined,
      underline: underline || undefined,
    });
  }
  return spans.length > 0 ? spans : [{ text: input }];
}

export function formatTargetLogExport(lines: readonly TargetLogLine[]): string {
  return lines
    .map((line) => {
      const ts = new Date(line.timestampMs).toISOString();
      const mod = line.module ? `[${line.module}] ` : '';
      const text = line.rawText ?? line.spans.map((s) => s.text).join('');
      return `${ts} [${line.level}] ${mod}${text}`;
    })
    .join('\n');
}

/**
 * VS Code Editor Tab：`Mambo: Target Console (RTT / Shell)` (`mambo.targetConsole`)
 * 遵循 KISS 原则绝不抢占 ARES Plotter USB：支持 Plotter 协同跳转、非停核 SWD RTT 连接、
 * 级别/模块/关键字过滤、纯 DOM 安全 AnsiSpan[] 渲染与 Zephyr Shell 交互。
 */
export class MamboTargetConsolePanel implements vscode.Disposable {
  static readonly viewType = 'mambo.targetConsole';

  private panel: vscode.WebviewPanel | undefined;
  private lines: TargetLogLine[] = [];
  private nextSeq = 1;
  private rttConnected = false;
  private rttConnecting = false;
  private probeName = '';
  private plotterStatus: PlotterCoexistenceStatus = { connected: false };
  private notice: { level: 'info' | 'ok' | 'warn' | 'error'; text: string } | undefined;
  private readonly disposables: vscode.Disposable[] = [];

  constructor(private readonly deps: TargetConsoleDeps = {}) {
    if (Array.isArray(deps.initialLines)) {
      for (const line of deps.initialLines) {
        this.lines.push(this.normalizeLine(line));
      }
    }
  }

  async openPanel(): Promise<void> {
    if (this.panel) {
      this.panel.reveal(vscode.ViewColumn.One, false);
    } else {
      const panel = vscode.window.createWebviewPanel(
        MamboTargetConsolePanel.viewType,
        'Mambo: Target Console',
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

    await this.refreshPlotterStatus();
    this.pushState();
  }

  async refreshPlotterStatus(): Promise<PlotterCoexistenceStatus> {
    if (this.deps.getPlotterStatus) {
      try {
        this.plotterStatus = await this.deps.getPlotterStatus();
      } catch {
        this.plotterStatus = { connected: false };
      }
    }
    return this.plotterStatus;
  }

  appendLine(line: TargetLogLine): void {
    const normalized = this.normalizeLine(line);
    this.lines.push(normalized);
    if (this.lines.length > MAX_BUFFERED_LINES) {
      this.lines.splice(0, this.lines.length - MAX_BUFFERED_LINES);
    }
    if (this.panel) {
      void this.panel.webview.postMessage({
        type: 'appendLines',
        lines: [normalized],
      });
    }
  }

  appendRawText(
    rawText: string,
    opts?: { level?: TargetLogLevel; module?: string; timestampMs?: number }
  ): void {
    this.appendLine({
      timestampMs: opts?.timestampMs ?? Date.now(),
      level: opts?.level ?? 'RAW',
      module: opts?.module,
      spans: parseAnsiTextToSpans(rawText),
      rawText,
    });
  }

  getLines(): readonly TargetLogLine[] {
    return this.lines;
  }

  clearLines(): void {
    this.lines = [];
    this.pushState();
  }

  async connectRtt(): Promise<boolean> {
    if (this.rttConnected || this.rttConnecting) return this.rttConnected;
    await this.refreshPlotterStatus();
    if (this.plotterStatus.connected) {
      this.notice = {
        level: 'warn',
        text: '检测到 ARES Plotter 正在占用硬件探针，为避免 USB 冲突请先使用「切换/聚焦 ARES Stream Terminal」或断开 Plotter。',
      };
      this.pushState();
      return false;
    }
    if (!this.deps.connectRtt) {
      this.notice = { level: 'warn', text: '未配置 SWD RTT 连接处理器' };
      this.pushState();
      return false;
    }
    this.rttConnecting = true;
    this.pushState();
    try {
      const res = await this.deps.connectRtt();
      if (res.ok) {
        this.rttConnected = true;
        this.probeName = res.probeName ?? 'SWD RTT';
        this.notice = { level: 'ok', text: res.message ?? `已建立非停核 SWD RTT 连接 (${this.probeName})` };
      } else {
        this.notice = { level: 'error', text: res.message ?? 'SWD RTT 连接失败' };
      }
      return this.rttConnected;
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err);
      this.notice = { level: 'error', text: `SWD RTT 连接异常：${msg}` };
      return false;
    } finally {
      this.rttConnecting = false;
      this.pushState();
    }
  }

  async disconnectRtt(): Promise<void> {
    if (this.deps.disconnectRtt) {
      try {
        await this.deps.disconnectRtt();
      } catch {
        // 忽略断开异常确保状态复位
      }
    }
    this.rttConnected = false;
    this.notice = { level: 'info', text: '已断开 SWD RTT 控制台会话并释放探针' };
    this.pushState();
  }

  async sendShellCommand(rawCmd: string): Promise<boolean> {
    const cmd = rawCmd.trim();
    if (!cmd) return false;
    this.appendLine({
      timestampMs: Date.now(),
      level: 'RAW',
      module: 'shell',
      spans: [
        { text: 'uart:~$ ', fg: '#4ec9b0', bold: true },
        { text: cmd, fg: '#ffffff' },
      ],
      rawText: `uart:~$ ${cmd}`,
    });

    if (!this.deps.sendCommand) {
      this.notice = { level: 'warn', text: '未配置 Zephyr Shell 命令发送器' };
      this.pushState();
      return false;
    }
    try {
      const res = await this.deps.sendCommand(cmd);
      if (!res.ok) {
        this.notice = { level: 'error', text: res.message ?? `发送命令 "${cmd}" 失败` };
        this.pushState();
      }
      return res.ok;
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err);
      this.notice = { level: 'error', text: `命令发送异常：${msg}` };
      this.pushState();
      return false;
    }
  }

  async exportLogFile(): Promise<string> {
    const content = formatTargetLogExport(this.lines);
    const defaultName = 'mambo-target-console.log';
    if (this.deps.exportLog) {
      const saved = await this.deps.exportLog(content, defaultName);
      this.notice = saved
        ? { level: 'ok', text: `日志已导出至 ${saved}` }
        : { level: 'ok', text: `已导出 ${this.lines.length} 行日志` };
      this.pushState();
      return content;
    }
    const uri = await vscode.window.showSaveDialog({
      defaultUri: vscode.Uri.file(defaultName),
      filters: { Log: ['log', 'txt'] },
    });
    if (uri) {
      await vscode.workspace.fs.writeFile(uri, new TextEncoder().encode(content));
      this.notice = { level: 'ok', text: `日志已保存至 ${uri.path}` };
      this.pushState();
    }
    return content;
  }

  async handleWebviewMessage(msg: Record<string, unknown>): Promise<void> {
    const type = typeof msg.type === 'string' ? msg.type : '';
    switch (type) {
      case 'ready':
        await this.refreshPlotterStatus();
        this.pushState();
        return;
      case 'focusPlotterTerminal':
        if (this.deps.focusPlotterTerminal) {
          await this.deps.focusPlotterTerminal();
        }
        return;
      case 'toggleRtt':
        if (this.rttConnected) {
          await this.disconnectRtt();
        } else {
          await this.connectRtt();
        }
        return;
      case 'sendCommand':
        if (typeof msg.command === 'string') {
          await this.sendShellCommand(msg.command);
        }
        return;
      case 'clear':
        this.clearLines();
        return;
      case 'exportLog':
        await this.exportLogFile();
        return;
      default:
        return;
    }
  }

  pushState(): void {
    if (!this.panel) return;
    void this.panel.webview.postMessage({
      type: 'state',
      state: {
        rttConnected: this.rttConnected,
        rttConnecting: this.rttConnecting,
        probeName: this.probeName,
        plotterStatus: this.plotterStatus,
        notice: this.notice,
        quickCommands: QUICK_SHELL_COMMANDS,
        lines: this.lines,
      },
    });
  }

  dispose(): void {
    if (this.rttConnected) {
      void this.disconnectRtt();
    }
    if (this.panel) {
      this.panel.dispose();
      this.panel = undefined;
    }
    for (const d of this.disposables) {
      d.dispose();
    }
    this.disposables.length = 0;
  }

  private normalizeLine(line: TargetLogLine): TargetLogLine {
    const level: TargetLogLevel = VALID_LEVELS.has(line.level) ? line.level : 'RAW';
    const spans: AnsiSpan[] = (line.spans ?? []).map((s) => ({
      text: String(s.text ?? ''),
      fg: sanitizeAnsiColor(s.fg),
      bg: sanitizeAnsiColor(s.bg),
      bold: Boolean(s.bold) || undefined,
      dim: Boolean(s.dim) || undefined,
      underline: Boolean(s.underline) || undefined,
    }));
    return {
      id: line.id ?? `l${this.nextSeq++}`,
      timestampMs: Number.isFinite(line.timestampMs) ? line.timestampMs : Date.now(),
      level,
      module: line.module ? String(line.module) : undefined,
      spans: spans.length > 0 ? spans : [{ text: line.rawText ?? '' }],
      rawText: line.rawText ?? spans.map((s) => s.text).join(''),
    };
  }

  renderHtml(webview: vscode.Webview): string {
    const nonce = makeNonce();
    const csp = buildTargetConsoleCsp(webview.cspSource, nonce);

    return `<!DOCTYPE html>
<html lang="zh-CN">
<head>
  <meta charset="UTF-8" />
  <meta http-equiv="Content-Security-Policy" content="${csp}" />
  <meta name="viewport" content="width=device-width, initial-scale=1.0" />
  <title>Mambo: Target Console</title>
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
    .mode-bar {
      padding: 8px 14px;
      border-bottom: 1px solid var(--vscode-panel-border);
      background: var(--vscode-editorWidget-background, var(--vscode-sideBar-background));
      display: flex;
      align-items: center;
      justify-content: space-between;
      gap: 8px;
      flex-wrap: wrap;
      flex-shrink: 0;
    }
    .filter-bar {
      padding: 7px 14px;
      border-bottom: 1px solid var(--vscode-panel-border);
      background: var(--vscode-sideBar-background, var(--vscode-editor-background));
      display: flex;
      align-items: center;
      justify-content: space-between;
      gap: 8px;
      flex-wrap: wrap;
      flex-shrink: 0;
    }
    .group {
      display: flex;
      align-items: center;
      gap: 6px;
      flex-wrap: wrap;
    }
    .status-chip {
      padding: 2px 9px;
      border-radius: 10px;
      font-size: 11px;
      font-weight: 600;
      border: 1px solid var(--vscode-panel-border);
      background: var(--vscode-editor-background);
    }
    .status-chip.connected {
      border-color: rgba(56, 161, 105, 0.6);
      background: rgba(56, 161, 105, 0.18);
      color: var(--vscode-charts-green, #4ec9b0);
    }
    .status-chip.plotter {
      border-color: rgba(55, 148, 255, 0.55);
      background: rgba(55, 148, 255, 0.16);
      color: var(--vscode-charts-blue, #3794ff);
    }
    button {
      height: 24px;
      padding: 0 9px;
      border: none;
      border-radius: 3px;
      cursor: pointer;
      font-size: 11.5px;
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
    }
    button.primary:hover:not(:disabled) { background: var(--vscode-button-hoverBackground); }
    button.danger {
      background: rgba(241, 76, 76, 0.2);
      border: 1px solid var(--vscode-errorForeground, #f14c4c);
      color: var(--vscode-errorForeground, #f14c4c);
    }
    .lvl-chip {
      height: 22px;
      padding: 0 7px;
      border-radius: 10px;
      font-size: 10.5px;
      font-weight: 700;
      font-family: var(--mambo-mono-font);
      border: 1px solid var(--vscode-panel-border);
      background: transparent;
      color: var(--vscode-foreground);
      opacity: 0.45;
    }
    .lvl-chip.active { opacity: 1; }
    .lvl-chip[data-lvl="ERR"].active {
      background: rgba(241, 76, 76, 0.22);
      border-color: var(--vscode-errorForeground, #f14c4c);
      color: var(--vscode-errorForeground, #f87171);
    }
    .lvl-chip[data-lvl="WRN"].active {
      background: rgba(245, 158, 11, 0.22);
      border-color: var(--vscode-editorWarning-foreground, #cca700);
      color: var(--vscode-editorWarning-foreground, #f5b942);
    }
    .lvl-chip[data-lvl="INF"].active {
      background: rgba(56, 161, 105, 0.2);
      border-color: rgba(56, 161, 105, 0.6);
      color: var(--vscode-charts-green, #4ec9b0);
    }
    .lvl-chip[data-lvl="DBG"].active {
      background: rgba(55, 148, 255, 0.2);
      border-color: rgba(55, 148, 255, 0.55);
      color: var(--vscode-charts-blue, #3794ff);
    }
    .lvl-chip[data-lvl="RAW"].active {
      background: rgba(128, 128, 128, 0.24);
      border-color: rgba(128, 128, 128, 0.6);
    }
    input[type="text"], select {
      height: 24px;
      padding: 2px 7px;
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
    .toggle-label {
      display: inline-flex;
      align-items: center;
      gap: 4px;
      font-size: 11px;
      cursor: pointer;
    }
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
    .log-viewport {
      flex: 1;
      min-height: 0;
      overflow-y: auto;
      padding: 8px 14px;
      font-family: var(--mambo-mono-font);
      font-size: 12px;
      line-height: 1.55;
      background: var(--vscode-terminal-background, var(--vscode-editor-background));
      color: var(--vscode-terminal-foreground, var(--vscode-foreground));
      font-variant-numeric: tabular-nums;
    }
    .log-row {
      display: flex;
      align-items: baseline;
      gap: 8px;
      padding: 1px 4px;
      border-radius: 2px;
      white-space: pre-wrap;
      word-break: break-word;
    }
    .log-row:hover { background: var(--vscode-list-hoverBackground); }
    .log-ts {
      color: var(--vscode-descriptionForeground, #888);
      font-size: 10.5px;
      flex-shrink: 0;
      user-select: none;
    }
    .log-lvl {
      width: 34px;
      text-align: center;
      font-size: 10px;
      font-weight: 700;
      border-radius: 3px;
      padding: 0 3px;
      flex-shrink: 0;
    }
    .log-lvl.ERR { background: rgba(241, 76, 76, 0.22); color: var(--vscode-errorForeground, #f87171); }
    .log-lvl.WRN { background: rgba(245, 158, 11, 0.22); color: var(--vscode-editorWarning-foreground, #f5b942); }
    .log-lvl.INF { background: rgba(56, 161, 105, 0.18); color: var(--vscode-charts-green, #4ec9b0); }
    .log-lvl.DBG { background: rgba(55, 148, 255, 0.18); color: var(--vscode-charts-blue, #3794ff); }
    .log-lvl.RAW { background: rgba(128, 128, 128, 0.18); color: var(--vscode-descriptionForeground, #aaa); }
    .log-mod {
      color: var(--vscode-charts-purple, #c586c0);
      font-size: 11px;
      flex-shrink: 0;
    }
    .log-msg { flex: 1; min-width: 0; }
    .shell-footer {
      border-top: 1px solid var(--vscode-panel-border);
      background: var(--vscode-editorWidget-background, var(--vscode-sideBar-background));
      padding: 8px 14px;
      display: flex;
      flex-direction: column;
      gap: 6px;
      flex-shrink: 0;
    }
    .quick-cmds {
      display: flex;
      align-items: center;
      gap: 5px;
      flex-wrap: wrap;
    }
    .cmd-chip {
      height: 21px;
      padding: 0 8px;
      border-radius: 10px;
      font-family: var(--mambo-mono-font);
      font-size: 11px;
      border: 1px solid var(--vscode-panel-border);
      background: var(--vscode-editor-background);
      color: var(--vscode-foreground);
    }
    .shell-input-row {
      display: flex;
      align-items: center;
      gap: 7px;
    }
    .shell-prompt {
      font-family: var(--mambo-mono-font);
      font-weight: 700;
      color: var(--vscode-charts-green, #4ec9b0);
      white-space: nowrap;
    }
    #shellInput {
      flex: 1;
      height: 26px;
      font-family: var(--mambo-mono-font);
    }
    .empty-msg {
      padding: 36px 20px;
      text-align: center;
      color: var(--vscode-descriptionForeground, var(--vscode-foreground));
      font-family: var(--vscode-font-family);
    }
  </style>
</head>
<body>
  <div class="mode-bar">
    <div class="group">
      <span class="status-chip" id="rttStatusChip">SWD RTT: 未连接</span>
      <button id="toggleRttBtn" class="primary">连接 SWD RTT（非停核）</button>
    </div>
    <div class="group">
      <span class="status-chip plotter" id="plotterChip" style="display:none;">ARES Plotter 正在使用 USB 通道</span>
      <button id="focusPlotterBtn" style="display:none;" title="聚焦 ARES Plotter 内置 Stream Terminal，避免与示波器抢占 USB">切换/聚焦 ARES Stream Terminal</button>
    </div>
  </div>

  <div class="filter-bar">
    <div class="group" id="levelChips">
      <button class="lvl-chip active" data-lvl="ERR">ERR</button>
      <button class="lvl-chip active" data-lvl="WRN">WRN</button>
      <button class="lvl-chip active" data-lvl="INF">INF</button>
      <button class="lvl-chip active" data-lvl="DBG">DBG</button>
      <button class="lvl-chip active" data-lvl="RAW">RAW</button>
      <select id="moduleSelect" aria-label="模块过滤">
        <option value="__ALL__">全部模块</option>
      </select>
      <input id="keywordInput" type="text" placeholder="关键字过滤..." style="width: min(170px, 40vw);" />
    </div>
    <div class="group">
      <label class="toggle-label"><input id="tsChk" type="checkbox" checked /> 主机时间戳</label>
      <label class="toggle-label"><input id="autoScrollChk" type="checkbox" checked /> 自动滚屏</label>
      <button id="clearBtn">清屏</button>
      <button id="exportBtn">导出 .log</button>
    </div>
  </div>

  <div id="noticeBar" class="notice"></div>

  <div class="log-viewport" id="logViewport" role="log" aria-live="polite"></div>

  <div class="shell-footer">
    <div class="quick-cmds" id="quickCmds">
      <span style="font-size:11px;opacity:0.72;">Zephyr Shell 快捷命令:</span>
    </div>
    <div class="shell-input-row">
      <span class="shell-prompt">uart:~$</span>
      <input id="shellInput" type="text" placeholder="输入 Zephyr Shell 命令并回车发送（支持 ↑ / ↓ 历史）" />
      <button id="sendCmdBtn" class="primary">发送</button>
    </div>
  </div>

  <script nonce="${nonce}">
    (function () {
      const vscode = acquireVsCodeApi();
      const els = {
        rttStatusChip: document.getElementById('rttStatusChip'),
        toggleRttBtn: document.getElementById('toggleRttBtn'),
        plotterChip: document.getElementById('plotterChip'),
        focusPlotterBtn: document.getElementById('focusPlotterBtn'),
        levelChips: document.getElementById('levelChips'),
        moduleSelect: document.getElementById('moduleSelect'),
        keywordInput: document.getElementById('keywordInput'),
        tsChk: document.getElementById('tsChk'),
        autoScrollChk: document.getElementById('autoScrollChk'),
        clearBtn: document.getElementById('clearBtn'),
        exportBtn: document.getElementById('exportBtn'),
        noticeBar: document.getElementById('noticeBar'),
        logViewport: document.getElementById('logViewport'),
        quickCmds: document.getElementById('quickCmds'),
        shellInput: document.getElementById('shellInput'),
        sendCmdBtn: document.getElementById('sendCmdBtn'),
      };

      const activeLevels = new Set(['ERR', 'WRN', 'INF', 'DBG', 'RAW']);
      let allLines = [];
      let selectedModule = '__ALL__';
      let keyword = '';
      let showTimestamp = true;
      let autoScroll = true;
      const cmdHistory = [];
      let historyIdx = -1;

      function fmtTime(ms) {
        const d = new Date(ms || Date.now());
        const hh = String(d.getHours()).padStart(2, '0');
        const mm = String(d.getMinutes()).padStart(2, '0');
        const ss = String(d.getSeconds()).padStart(2, '0');
        const mss = String(d.getMilliseconds()).padStart(3, '0');
        return hh + ':' + mm + ':' + ss + '.' + mss;
      }

      function safeColor(c) {
        if (typeof c !== 'string') return '';
        const t = c.trim();
        return /^#[0-9a-fA-F]{3}([0-9a-fA-F]{3})?$/.test(t) ? t : '';
      }

      function matchesFilter(line) {
        if (!activeLevels.has(line.level || 'RAW')) return false;
        if (selectedModule !== '__ALL__' && (line.module || '') !== selectedModule) return false;
        if (keyword) {
          const hay = ((line.module || '') + ' ' + (line.rawText || '')).toLowerCase();
          if (!hay.includes(keyword)) return false;
        }
        return true;
      }

      function buildLogRowElement(line) {
        const row = document.createElement('div');
        row.className = 'log-row';

        if (showTimestamp) {
          const ts = document.createElement('span');
          ts.className = 'log-ts';
          ts.textContent = fmtTime(line.timestampMs);
          row.appendChild(ts);
        }

        const lvl = document.createElement('span');
        const lv = line.level || 'RAW';
        lvl.className = 'log-lvl ' + lv;
        lvl.textContent = lv;
        row.appendChild(lvl);

        if (line.module) {
          const mod = document.createElement('span');
          mod.className = 'log-mod';
          mod.textContent = '[' + line.module + ']';
          row.appendChild(mod);
        }

        const msg = document.createElement('span');
        msg.className = 'log-msg';
        const spans = Array.isArray(line.spans) ? line.spans : [{ text: line.rawText || '' }];
        for (const seg of spans) {
          const sp = document.createElement('span');
          sp.textContent = seg.text || '';
          const fg = safeColor(seg.fg);
          const bg = safeColor(seg.bg);
          if (fg) sp.style.color = fg;
          if (bg) sp.style.backgroundColor = bg;
          if (seg.bold) sp.style.fontWeight = '700';
          if (seg.dim) sp.style.opacity = '0.65';
          if (seg.underline) sp.style.textDecoration = 'underline';
          msg.appendChild(sp);
        }
        row.appendChild(msg);
        return row;
      }

      function refreshModuleOptions() {
        const mods = new Set();
        for (const l of allLines) {
          if (l.module) mods.add(l.module);
        }
        const sorted = Array.from(mods).sort();
        const prev = selectedModule;
        els.moduleSelect.textContent = '';
        const allOpt = document.createElement('option');
        allOpt.value = '__ALL__';
        allOpt.textContent = '全部模块 (' + sorted.length + ')';
        els.moduleSelect.appendChild(allOpt);
        for (const m of sorted) {
          const opt = document.createElement('option');
          opt.value = m;
          opt.textContent = m;
          if (m === prev) opt.selected = true;
          els.moduleSelect.appendChild(opt);
        }
      }

      function renderLogViewport() {
        els.logViewport.textContent = '';
        const filtered = allLines.filter(matchesFilter);
        if (filtered.length === 0) {
          const empty = document.createElement('div');
          empty.className = 'empty-msg';
          empty.textContent =
            allLines.length === 0
              ? '暂无目标板日志。点击「连接 SWD RTT（非停核）」开始监听 Zephyr 日志与 Shell，或若 ARES Plotter 已连接请直接聚焦 Plotter Stream Terminal。'
              : '当前过滤条件下无匹配日志行';
          els.logViewport.appendChild(empty);
          return;
        }
        const frag = document.createDocumentFragment();
        for (const line of filtered) {
          frag.appendChild(buildLogRowElement(line));
        }
        els.logViewport.appendChild(frag);
        if (autoScroll) {
          els.logViewport.scrollTop = els.logViewport.scrollHeight;
        }
      }

      function sendCommand(raw) {
        const cmd = String(raw || '').trim();
        if (!cmd) return;
        cmdHistory.push(cmd);
        historyIdx = cmdHistory.length;
        vscode.postMessage({ type: 'sendCommand', command: cmd });
      }

      els.toggleRttBtn.addEventListener('click', () => vscode.postMessage({ type: 'toggleRtt' }));
      els.focusPlotterBtn.addEventListener('click', () => {
        vscode.postMessage({ type: 'focusPlotterTerminal' });
      });

      els.levelChips.querySelectorAll('.lvl-chip').forEach((btn) => {
        btn.addEventListener('click', () => {
          const lvl = btn.dataset.lvl;
          if (!lvl) return;
          if (activeLevels.has(lvl)) activeLevels.delete(lvl);
          else activeLevels.add(lvl);
          btn.classList.toggle('active', activeLevels.has(lvl));
          renderLogViewport();
        });
      });

      els.moduleSelect.addEventListener('change', () => {
        selectedModule = els.moduleSelect.value;
        renderLogViewport();
      });
      els.keywordInput.addEventListener('input', () => {
        keyword = els.keywordInput.value.trim().toLowerCase();
        renderLogViewport();
      });
      els.tsChk.addEventListener('change', () => {
        showTimestamp = els.tsChk.checked;
        renderLogViewport();
      });
      els.autoScrollChk.addEventListener('change', () => {
        autoScroll = els.autoScrollChk.checked;
      });
      els.clearBtn.addEventListener('click', () => vscode.postMessage({ type: 'clear' }));
      els.exportBtn.addEventListener('click', () => vscode.postMessage({ type: 'exportLog' }));

      els.sendCmdBtn.addEventListener('click', () => {
        sendCommand(els.shellInput.value);
        els.shellInput.value = '';
      });
      els.shellInput.addEventListener('keydown', (e) => {
        if (e.key === 'Enter') {
          sendCommand(els.shellInput.value);
          els.shellInput.value = '';
        } else if (e.key === 'ArrowUp' && cmdHistory.length > 0) {
          e.preventDefault();
          historyIdx = Math.max(0, historyIdx - 1);
          els.shellInput.value = cmdHistory[historyIdx] || '';
        } else if (e.key === 'ArrowDown' && cmdHistory.length > 0) {
          e.preventDefault();
          historyIdx = Math.min(cmdHistory.length, historyIdx + 1);
          els.shellInput.value = cmdHistory[historyIdx] || '';
        }
      });

      function renderQuickCmds(cmds) {
        els.quickCmds.textContent = '';
        const lbl = document.createElement('span');
        lbl.style.fontSize = '11px';
        lbl.style.opacity = '0.72';
        lbl.textContent = 'Zephyr Shell 快捷命令:';
        els.quickCmds.appendChild(lbl);
        for (const cmd of cmds || []) {
          const btn = document.createElement('button');
          btn.className = 'cmd-chip';
          btn.textContent = cmd;
          btn.addEventListener('click', () => sendCommand(cmd));
          els.quickCmds.appendChild(btn);
        }
      }

      window.addEventListener('message', (event) => {
        const msg = event.data;
        if (!msg || typeof msg !== 'object') return;

        if (msg.type === 'appendLines' && Array.isArray(msg.lines)) {
          for (const l of msg.lines) allLines.push(l);
          refreshModuleOptions();
          renderLogViewport();
          return;
        }

        if (msg.type === 'state' && msg.state) {
          const st = msg.state;
          allLines = Array.isArray(st.lines) ? st.lines.slice() : [];

          els.rttStatusChip.className = 'status-chip' + (st.rttConnected ? ' connected' : '');
          els.rttStatusChip.textContent = st.rttConnected
            ? 'SWD RTT: 已连接' + (st.probeName ? ' (' + st.probeName + ')' : '')
            : 'SWD RTT: 未连接';

          els.toggleRttBtn.disabled = Boolean(st.rttConnecting);
          els.toggleRttBtn.className = st.rttConnected ? 'danger' : 'primary';
          els.toggleRttBtn.textContent = st.rttConnecting
            ? '连接中...'
            : st.rttConnected
              ? '断开 SWD RTT'
              : '连接 SWD RTT（非停核）';

          const plotterOn = Boolean(st.plotterStatus && st.plotterStatus.connected);
          els.plotterChip.style.display = plotterOn ? 'inline-block' : 'none';
          els.focusPlotterBtn.style.display = plotterOn ? 'inline-block' : 'none';
          if (plotterOn && st.plotterStatus.mode) {
            els.plotterChip.textContent =
              'ARES Plotter 已连接 (' + st.plotterStatus.mode + ') · USB 零抢占协同';
          }

          if (st.notice && st.notice.text) {
            els.noticeBar.className = 'notice visible ' + (st.notice.level || 'info');
            els.noticeBar.textContent = st.notice.text;
          } else {
            els.noticeBar.className = 'notice';
            els.noticeBar.textContent = '';
          }

          renderQuickCmds(st.quickCommands);
          refreshModuleOptions();
          renderLogViewport();
        }
      });

      vscode.postMessage({ type: 'ready' });
    })();
  </script>
</body>
</html>`;
  }
}
