// SPDX-License-Identifier: Apache-2.0

import * as vscode from 'vscode';
import type { SupportedBoardId } from './types';

export interface FaultBitBadge {
  register: 'CFSR' | 'HFSR' | 'DFSR' | 'SHCSR';
  bitName: string;
  description: string;
  severity: 'critical' | 'warning' | 'info';
}

export interface CrashCoreRegisters {
  pc?: number;
  lr?: number;
  sp?: number;
  xpsr?: number;
  r0?: number;
  r1?: number;
  r2?: number;
  r3?: number;
  r4?: number;
  r5?: number;
  r6?: number;
  r7?: number;
  r8?: number;
  r9?: number;
  r10?: number;
  r11?: number;
  r12?: number;
}

export interface CrashFaultRegisters {
  cfsr?: number;
  hfsr?: number;
  dfsr?: number;
  mmfar?: number;
  bfar?: number;
  shcsr?: number;
}

export interface CrashBacktraceFrame {
  index: number;
  address: number;
  addressHex?: string;
  symbol?: string;
  offset?: number;
  file?: string;
  line?: number;
  sourcePreview?: string;
}

export interface CrashReportData {
  capturedAt?: string;
  board?: SupportedBoardId;
  app?: string;
  source?: 'swd' | 'json-import' | 'rtt-log';
  faultType: string;
  severity: 'critical' | 'warning';
  rootCauseZh: string;
  suggestions: string[];
  faultRegisters: CrashFaultRegisters;
  coreRegisters: CrashCoreRegisters;
  activeBits?: FaultBitBadge[];
  backtrace: CrashBacktraceFrame[];
}

export interface CrashInspectorDeps {
  captureHardwareCrash: () => Promise<CrashReportData | undefined>;
  parseImportedSnapshot?: (jsonText: string) => Promise<CrashReportData> | CrashReportData;
  exportMarkdownReport?: (markdown: string, defaultFileName: string) => Promise<string | undefined>;
  openSourceLocation?: (file: string, line: number) => Promise<void>;
  getInitialReport?: () => CrashReportData | undefined;
}

function makeNonce(): string {
  const chars = 'ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789';
  let out = '';
  for (let i = 0; i < 24; i++) {
    out += chars.charAt(Math.floor(Math.random() * chars.length));
  }
  return out;
}

export function buildCrashInspectorCsp(cspSource: string, nonce: string): string {
  return [
    "default-src 'none'",
    `img-src ${cspSource} data:`,
    `style-src ${cspSource} 'unsafe-inline'`,
    `script-src 'nonce-${nonce}'`,
  ].join('; ');
}

export function formatRegHex(val: number | undefined): string {
  if (val === undefined || !Number.isFinite(val)) return '—';
  return '0x' + (val >>> 0).toString(16).toUpperCase().padStart(8, '0');
}

/**
 * 标准 ARMv7-M / ARMv8-M Fault 寄存器位域解码器，用于将 CFSR/HFSR/DFSR/SHCSR 数值解码为可视化徽章。
 */
export function decodeFaultRegisterBits(regs: CrashFaultRegisters): FaultBitBadge[] {
  const badges: FaultBitBadge[] = [];
  const cfsr = (regs.cfsr ?? 0) >>> 0;
  const hfsr = (regs.hfsr ?? 0) >>> 0;
  const dfsr = (regs.dfsr ?? 0) >>> 0;
  const shcsr = (regs.shcsr ?? 0) >>> 0;

  const cfsrDefs: Array<[number, string, string, 'critical' | 'warning']> = [
    [0, 'IACCVIOL', '指令取指访问违例 (MemManage)', 'critical'],
    [1, 'DACCVIOL', '数据访存权限违例 / 空指针或越界 (MemManage)', 'critical'],
    [3, 'MUNSTKERR', '异常返回出栈时 MemManage 错误', 'critical'],
    [4, 'MSTKERR', '异常入栈时 MemManage 错误（疑似栈溢出）', 'critical'],
    [7, 'MMARVALID', 'MMFAR 寄存器地址有效', 'warning'],
    [8, 'IBUSERR', '指令总线错误 (BusFault)', 'critical'],
    [9, 'PRECISERR', '精确数据总线错误（BFAR 指向非法地址）', 'critical'],
    [10, 'IMPRECISERR', '非精确数据总线错误（写缓冲延迟触发）', 'critical'],
    [11, 'UNSTKERR', '异常返回出栈总线错误', 'critical'],
    [12, 'STKERR', '异常入栈总线错误（常见于线程栈溢出）', 'critical'],
    [15, 'BFARVALID', 'BFAR 寄存器保存了确切出错地址', 'warning'],
    [16, 'UNDEFINSTR', '执行了未定义指令 (UsageFault)', 'critical'],
    [17, 'INVSTATE', '非法执行状态（如 Thumb 位清零 / 函数指针破坏）', 'critical'],
    [18, 'INVPC', '非法 PC / EXC_RETURN 载入', 'critical'],
    [19, 'NOCP', '尝试访问未使能的协处理器 (FPU)', 'warning'],
    [20, 'STKOF', '硬件栈指针越界限制 (ARMv8-M Stack Limit)', 'critical'],
    [24, 'UNALIGNED', '非对齐内存访问错误', 'warning'],
    [25, 'DIVBYZERO', '整数除零异常', 'critical'],
  ];
  for (const [bit, name, desc, sev] of cfsrDefs) {
    if ((cfsr & (1 << bit)) !== 0) {
      badges.push({ register: 'CFSR', bitName: name, description: desc, severity: sev });
    }
  }

  if ((hfsr & (1 << 1)) !== 0) {
    badges.push({
      register: 'HFSR',
      bitName: 'VECTTBL',
      description: '读取异常向量表时发生总线错误',
      severity: 'critical',
    });
  }
  if ((hfsr & (1 << 30)) !== 0) {
    badges.push({
      register: 'HFSR',
      bitName: 'FORCED',
      description: '由可配置异常（Bus/Mem/UsageFault）升级触发 HardFault',
      severity: 'critical',
    });
  }
  if ((hfsr & (1 << 31)) !== 0) {
    badges.push({
      register: 'HFSR',
      bitName: 'DEBUGEVT',
      description: '调试事件触发 HardFault',
      severity: 'warning',
    });
  }

  const dfsrDefs: Array<[number, string, string]> = [
    [0, 'HALTED', '调试器主动暂停核心'],
    [1, 'BKPT', '命中软件/硬件断点'],
    [2, 'DWTTRAP', '命中 DWT 数据观察点'],
    [3, 'VCATCH', '命中 Vector Catch'],
    [4, 'EXTERNAL', '外部调试请求'],
  ];
  for (const [bit, name, desc] of dfsrDefs) {
    if ((dfsr & (1 << bit)) !== 0) {
      badges.push({ register: 'DFSR', bitName: name, description: desc, severity: 'info' });
    }
  }

  const shcsrDefs: Array<[number, string, string]> = [
    [0, 'MEMFAULTACT', 'MemManage 异常正在激活'],
    [1, 'BUSFAULTACT', 'BusFault 异常正在激活'],
    [3, 'USGFAULTACT', 'UsageFault 异常正在激活'],
    [16, 'MEMFAULTENA', 'MemManage 已使能'],
    [17, 'BUSFAULTENA', 'BusFault 已使能'],
    [18, 'USGFAULTENA', 'UsageFault 已使能'],
  ];
  for (const [bit, name, desc] of shcsrDefs) {
    if ((shcsr & (1 << bit)) !== 0) {
      badges.push({ register: 'SHCSR', bitName: name, description: desc, severity: 'info' });
    }
  }

  return badges;
}

export function formatCrashReportMarkdown(report: CrashReportData): string {
  const bits =
    report.activeBits && report.activeBits.length > 0
      ? report.activeBits
      : decodeFaultRegisterBits(report.faultRegisters);
  const lines: string[] = [
    `# Mambo Cortex-M 硬件崩溃诊断报告`,
    '',
    `- **故障类型**: ${report.faultType}`,
    `- **目标板卡**: ${report.board ?? 'unknown'}`,
    `- **应用**: ${report.app ?? 'unknown'}`,
    `- **采集来源**: ${report.source ?? 'swd'}`,
    `- **采集时间**: ${report.capturedAt ?? new Date().toISOString()}`,
    '',
    '## 根因总结',
    '',
    `> ${report.rootCauseZh}`,
    '',
    '## 排查建议',
    '',
    ...report.suggestions.map((s, idx) => `${idx + 1}. ${s}`),
    '',
    '## Fault 状态寄存器',
    '',
    '| 寄存器 | 数值 |',
    '| --- | --- |',
    `| CFSR | \`${formatRegHex(report.faultRegisters.cfsr)}\` |`,
    `| HFSR | \`${formatRegHex(report.faultRegisters.hfsr)}\` |`,
    `| DFSR | \`${formatRegHex(report.faultRegisters.dfsr)}\` |`,
    `| MMFAR | \`${formatRegHex(report.faultRegisters.mmfar)}\` |`,
    `| BFAR | \`${formatRegHex(report.faultRegisters.bfar)}\` |`,
    `| SHCSR | \`${formatRegHex(report.faultRegisters.shcsr)}\` |`,
    '',
    '### 激活位域',
    '',
    ...(bits.length > 0
      ? bits.map((b) => `- **${b.register}.${b.bitName}**: ${b.description}`)
      : ['- 无异常置位']),
    '',
    '## 核心寄存器',
    '',
    `- PC: \`${formatRegHex(report.coreRegisters.pc)}\`  LR: \`${formatRegHex(report.coreRegisters.lr)}\`  SP: \`${formatRegHex(report.coreRegisters.sp)}\`  xPSR: \`${formatRegHex(report.coreRegisters.xpsr)}\``,
    '',
    '## 崩溃调用栈 (Backtrace)',
    '',
    ...(report.backtrace.length > 0
      ? report.backtrace.map((f) => {
          const addr = f.addressHex ?? formatRegHex(f.address);
          const loc = f.file ? ` (${f.file}${f.line ? `:${f.line}` : ''})` : '';
          return `- \`#${f.index}\` \`${addr}\` **${f.symbol ?? '<unknown>'}**${loc}`;
        })
      : ['- 暂无可用调用栈帧']),
    '',
  ];
  return lines.join('\n');
}

/**
 * VS Code Editor Tab：`Mambo: Crash & Fault Inspector` (`mambo.crashInspector`)
 * 支持 SWD 一键采集、JSON 现场导入、Markdown 报告导出、中文根因卡片、位域徽章、寄存器矩阵与可跳转 Backtrace。
 */
export class MamboCrashInspectorPanel implements vscode.Disposable {
  static readonly viewType = 'mambo.crashInspector';

  private panel: vscode.WebviewPanel | undefined;
  private report: CrashReportData | undefined;
  private capturing = false;
  private notice: { level: 'info' | 'ok' | 'warn' | 'error'; text: string } | undefined;
  private readonly disposables: vscode.Disposable[] = [];

  constructor(private readonly deps: CrashInspectorDeps) {
    this.report = deps.getInitialReport?.();
  }

  async openPanel(): Promise<void> {
    if (this.panel) {
      this.panel.reveal(vscode.ViewColumn.One, false);
      this.pushState();
      return;
    }

    const panel = vscode.window.createWebviewPanel(
      MamboCrashInspectorPanel.viewType,
      'Mambo: Crash Inspector',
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
    this.pushState();
  }

  setReport(report: CrashReportData): void {
    this.report = report;
    this.notice = undefined;
    this.pushState();
  }

  getReport(): CrashReportData | undefined {
    return this.report;
  }

  async captureFromSwd(): Promise<CrashReportData | undefined> {
    if (this.capturing) return this.report;
    this.capturing = true;
    this.notice = { level: 'info', text: '正在通过 SWD 读取 Cortex-M Fault 寄存器与核心栈帧...' };
    this.pushState();
    try {
      const captured = await this.deps.captureHardwareCrash();
      if (captured) {
        this.report = captured;
        this.notice = { level: 'ok', text: `已采集崩溃现场：${captured.faultType}` };
      } else {
        this.notice = { level: 'warn', text: '未读取到硬件崩溃现场，请确认探针已连接。' };
      }
      return captured;
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err);
      this.notice = { level: 'error', text: `SWD 崩溃采集失败：${msg}` };
      return undefined;
    } finally {
      this.capturing = false;
      this.pushState();
    }
  }

  async importJsonSnapshot(jsonText: string): Promise<CrashReportData | undefined> {
    try {
      let parsed: CrashReportData;
      if (this.deps.parseImportedSnapshot) {
        parsed = await this.deps.parseImportedSnapshot(jsonText);
      } else {
        const raw = JSON.parse(jsonText) as Partial<CrashReportData>;
        const faultRegisters: CrashFaultRegisters = raw.faultRegisters ?? {};
        const coreRegisters: CrashCoreRegisters = raw.coreRegisters ?? {};
        const activeBits = raw.activeBits ?? decodeFaultRegisterBits(faultRegisters);
        parsed = {
          capturedAt: raw.capturedAt ?? new Date().toISOString(),
          board: raw.board,
          app: raw.app,
          source: 'json-import',
          faultType: raw.faultType ?? (activeBits[0]?.bitName || 'Imported Crash Snapshot'),
          severity: raw.severity ?? 'critical',
          rootCauseZh:
            raw.rootCauseZh ??
            (activeBits.length > 0
              ? `检测到异常位域 ${activeBits.map((b) => b.bitName).join(', ')}。`
              : '已导入崩溃快照，请结合寄存器与 Backtrace 定位根因。'),
          suggestions: Array.isArray(raw.suggestions) ? raw.suggestions : [],
          faultRegisters,
          coreRegisters,
          activeBits,
          backtrace: Array.isArray(raw.backtrace) ? raw.backtrace : [],
        };
      }
      this.report = parsed;
      this.notice = { level: 'ok', text: `已导入崩溃快照：${parsed.faultType}` };
      this.pushState();
      return parsed;
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err);
      this.notice = { level: 'error', text: `快照 JSON 解析失败：${msg}` };
      this.pushState();
      return undefined;
    }
  }

  async exportMarkdown(): Promise<string | undefined> {
    if (!this.report) {
      this.notice = { level: 'warn', text: '暂无崩溃报告可导出' };
      this.pushState();
      return undefined;
    }
    const md = formatCrashReportMarkdown(this.report);
    const defaultName = `mambo-crash-${(this.report.board ?? 'mcu').replace(/[^a-z0-9_-]/gi, '-')}.md`;
    if (this.deps.exportMarkdownReport) {
      const savedPath = await this.deps.exportMarkdownReport(md, defaultName);
      this.notice = savedPath
        ? { level: 'ok', text: `诊断报告已导出至 ${savedPath}` }
        : { level: 'info', text: '已生成 Markdown 诊断报告' };
      this.pushState();
      return md;
    }
    const uri = await vscode.window.showSaveDialog({
      defaultUri: vscode.Uri.file(defaultName),
      filters: { Markdown: ['md'] },
    });
    if (uri) {
      await vscode.workspace.fs.writeFile(uri, new TextEncoder().encode(md));
      this.notice = { level: 'ok', text: `诊断报告已保存至 ${uri.path}` };
      this.pushState();
    }
    return md;
  }

  async handleWebviewMessage(msg: Record<string, unknown>): Promise<void> {
    const type = typeof msg.type === 'string' ? msg.type : '';
    switch (type) {
      case 'ready':
        this.pushState();
        return;
      case 'captureSwd':
        await this.captureFromSwd();
        return;
      case 'importJson':
        if (typeof msg.jsonText === 'string') {
          await this.importJsonSnapshot(msg.jsonText);
        }
        return;
      case 'exportMarkdown':
        await this.exportMarkdown();
        return;
      case 'openSource': {
        const file = typeof msg.file === 'string' ? msg.file : '';
        const line = typeof msg.line === 'number' && Number.isFinite(msg.line) ? Math.max(1, msg.line) : 1;
        if (file && this.deps.openSourceLocation) {
          await this.deps.openSourceLocation(file, line);
        }
        return;
      }
      default:
        return;
    }
  }

  pushState(): void {
    if (!this.panel) return;
    const report = this.report;
    const activeBits = report
      ? report.activeBits && report.activeBits.length > 0
        ? report.activeBits
        : decodeFaultRegisterBits(report.faultRegisters)
      : [];
    void this.panel.webview.postMessage({
      type: 'state',
      state: {
        capturing: this.capturing,
        notice: this.notice,
        report,
        activeBits,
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
    const csp = buildCrashInspectorCsp(webview.cspSource, nonce);

    return `<!DOCTYPE html>
<html lang="zh-CN">
<head>
  <meta charset="UTF-8" />
  <meta http-equiv="Content-Security-Policy" content="${csp}" />
  <meta name="viewport" content="width=device-width, initial-scale=1.0" />
  <title>Mambo: Crash Inspector</title>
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
      align-items: center;
      justify-content: space-between;
      gap: 8px;
      flex-wrap: wrap;
      flex-shrink: 0;
    }
    .group {
      display: flex;
      align-items: center;
      gap: 7px;
      flex-wrap: wrap;
    }
    button {
      height: 26px;
      padding: 0 11px;
      border: none;
      border-radius: 3px;
      cursor: pointer;
      font-size: 12px;
      font-weight: 500;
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
    .meta-badge {
      padding: 2px 8px;
      border-radius: 10px;
      font-size: 11px;
      font-family: var(--mambo-mono-font);
      background: var(--vscode-badge-background, rgba(128,128,128,0.2));
      color: var(--vscode-badge-foreground, var(--vscode-foreground));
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
    .main {
      flex: 1;
      min-height: 0;
      overflow-y: auto;
      padding: 12px 14px;
      display: flex;
      flex-direction: column;
      gap: 12px;
    }
    .cause-card {
      border-radius: 6px;
      padding: 12px 14px;
      border: 1px solid var(--vscode-errorForeground, #f14c4c);
      border-left: 5px solid var(--vscode-errorForeground, #f14c4c);
      background: rgba(241, 76, 76, 0.12);
    }
    .cause-card.warning {
      border-color: var(--vscode-editorWarning-foreground, #cca700);
      border-left-color: var(--vscode-editorWarning-foreground, #cca700);
      background: rgba(245, 158, 11, 0.13);
    }
    .cause-head {
      display: flex;
      align-items: center;
      justify-content: space-between;
      gap: 8px;
      flex-wrap: wrap;
      margin-bottom: 6px;
    }
    .cause-title {
      font-size: 14px;
      font-weight: 700;
      color: var(--vscode-errorForeground, #f87171);
    }
    .cause-card.warning .cause-title {
      color: var(--vscode-editorWarning-foreground, #f5b942);
    }
    .cause-body {
      font-size: 12.5px;
      line-height: 1.55;
      margin-bottom: 8px;
    }
    .suggestions {
      margin: 0;
      padding-left: 18px;
      font-size: 12px;
      line-height: 1.55;
    }
    .two-col {
      display: grid;
      grid-template-columns: repeat(auto-fit, minmax(min(320px, 100%), 1fr));
      gap: 12px;
      align-items: start;
    }
    .panel-card {
      border: 1px solid var(--vscode-panel-border);
      border-radius: 6px;
      padding: 10px 12px;
      background: var(--vscode-sideBar-background, var(--vscode-editor-background));
    }
    .panel-card h3 {
      margin: 0 0 8px 0;
      font-size: 12px;
      font-weight: 600;
      letter-spacing: 0.02em;
      display: flex;
      align-items: center;
      justify-content: space-between;
    }
    .fault-regs-grid {
      display: grid;
      grid-template-columns: repeat(auto-fit, minmax(120px, 1fr));
      gap: 6px;
      margin-bottom: 9px;
      font-variant-numeric: tabular-nums;
    }
    .reg-tile {
      padding: 6px 8px;
      border-radius: 4px;
      border: 1px solid var(--vscode-panel-border);
      background: var(--vscode-editor-background);
    }
    .reg-tile.nonzero {
      border-color: rgba(241, 76, 76, 0.55);
      background: rgba(241, 76, 76, 0.08);
    }
    .reg-lbl {
      font-size: 10.5px;
      font-weight: 600;
      color: var(--vscode-descriptionForeground, var(--vscode-foreground));
    }
    .reg-val {
      font-family: var(--mambo-mono-font);
      font-size: 12px;
      font-weight: 600;
      margin-top: 2px;
      user-select: text;
    }
    .bit-badges {
      display: flex;
      flex-wrap: wrap;
      gap: 5px;
      margin-bottom: 10px;
    }
    .bit-badge {
      padding: 2px 7px;
      border-radius: 10px;
      font-size: 10.5px;
      font-weight: 600;
      font-family: var(--mambo-mono-font);
    }
    .bit-badge.critical {
      background: rgba(241, 76, 76, 0.22);
      border: 1px solid var(--vscode-errorForeground, #f14c4c);
      color: var(--vscode-errorForeground, #f87171);
    }
    .bit-badge.warning {
      background: rgba(245, 158, 11, 0.22);
      border: 1px solid var(--vscode-editorWarning-foreground, #cca700);
      color: var(--vscode-editorWarning-foreground, #f5b942);
    }
    .bit-badge.info {
      background: rgba(55, 148, 255, 0.18);
      border: 1px solid rgba(55, 148, 255, 0.45);
      color: var(--vscode-charts-blue, #3794ff);
    }
    .core-regs-grid {
      display: grid;
      grid-template-columns: repeat(auto-fit, minmax(115px, 1fr));
      gap: 5px;
      font-variant-numeric: tabular-nums;
    }
    .core-reg-cell {
      padding: 4px 6px;
      border-radius: 3px;
      border: 1px solid var(--vscode-panel-border);
      background: var(--vscode-editor-background);
      display: flex;
      justify-content: space-between;
      align-items: center;
      font-family: var(--mambo-mono-font);
      font-size: 11px;
    }
    .core-reg-cell.key-reg {
      border-color: rgba(55, 148, 255, 0.55);
      background: rgba(55, 148, 255, 0.08);
    }
    .frame-list {
      display: flex;
      flex-direction: column;
      gap: 6px;
    }
    .frame-item {
      border: 1px solid var(--vscode-panel-border);
      border-radius: 5px;
      padding: 8px 10px;
      background: var(--vscode-editor-background);
      transition: border-color 0.15s ease;
    }
    .frame-item.clickable { cursor: pointer; }
    .frame-item.clickable:hover {
      border-color: var(--vscode-focusBorder, #3794ff);
      background: var(--vscode-list-hoverBackground);
    }
    .frame-head {
      display: flex;
      align-items: center;
      justify-content: space-between;
      gap: 8px;
      font-family: var(--mambo-mono-font);
      font-size: 12px;
    }
    .frame-idx {
      padding: 1px 6px;
      border-radius: 3px;
      background: rgba(55, 148, 255, 0.18);
      color: var(--vscode-charts-blue, #3794ff);
      font-weight: 700;
      margin-right: 6px;
    }
    .frame-sym { font-weight: 600; }
    .frame-addr { font-size: 11px; opacity: 0.72; }
    .frame-loc {
      margin-top: 4px;
      font-size: 11.5px;
      color: var(--vscode-textLink-foreground, #3794ff);
      font-family: var(--mambo-mono-font);
    }
    .frame-preview {
      margin-top: 5px;
      padding: 4px 7px;
      border-radius: 3px;
      font-family: var(--mambo-mono-font);
      font-size: 11px;
      background: var(--vscode-sideBar-background, rgba(128,128,128,0.12));
      white-space: pre;
      overflow-x: auto;
    }
    .empty-state {
      padding: 44px 20px;
      text-align: center;
      border: 1px dashed var(--vscode-panel-border);
      border-radius: 6px;
      color: var(--vscode-descriptionForeground, var(--vscode-foreground));
    }
    .hidden-input { display: none; }
  </style>
</head>
<body>
  <div class="toolbar">
    <div class="group">
      <button id="captureBtn" class="primary">采集硬件崩溃现场（SWD）</button>
      <button id="importBtn">导入现场快照 JSON</button>
      <button id="exportBtn" disabled>导出诊断报告 Markdown</button>
    </div>
    <div class="group">
      <span class="meta-badge" id="metaBadge">未采集崩溃现场</span>
    </div>
  </div>

  <div id="noticeBar" class="notice"></div>

  <div class="main" id="mainContainer"></div>

  <input id="jsonFileInput" class="hidden-input" type="file" accept=".json,application/json" />

  <script nonce="${nonce}">
    (function () {
      const vscode = acquireVsCodeApi();
      const els = {
        captureBtn: document.getElementById('captureBtn'),
        importBtn: document.getElementById('importBtn'),
        exportBtn: document.getElementById('exportBtn'),
        metaBadge: document.getElementById('metaBadge'),
        noticeBar: document.getElementById('noticeBar'),
        mainContainer: document.getElementById('mainContainer'),
        jsonFileInput: document.getElementById('jsonFileInput'),
      };

      function fmtHex(v) {
        if (typeof v !== 'number' || !Number.isFinite(v)) return '—';
        return '0x' + (v >>> 0).toString(16).toUpperCase().padStart(8, '0');
      }

      els.captureBtn.addEventListener('click', () => vscode.postMessage({ type: 'captureSwd' }));
      els.importBtn.addEventListener('click', () => {
        els.jsonFileInput.value = '';
        els.jsonFileInput.click();
      });
      els.jsonFileInput.addEventListener('change', async (e) => {
        const file = e.target.files && e.target.files[0];
        if (!file) return;
        const text = await file.text();
        vscode.postMessage({ type: 'importJson', jsonText: text });
      });
      els.exportBtn.addEventListener('click', () => vscode.postMessage({ type: 'exportMarkdown' }));

      function renderEmpty() {
        els.mainContainer.textContent = '';
        const box = document.createElement('div');
        box.className = 'empty-state';
        const h = document.createElement('div');
        h.style.fontSize = '14px';
        h.style.fontWeight = '600';
        h.style.marginBottom = '8px';
        h.style.color = 'var(--vscode-foreground)';
        h.textContent = 'Cortex-M 硬件崩溃诊断台 (Crash Inspector)';
        const p = document.createElement('div');
        p.style.fontSize = '12px';
        p.style.lineHeight = '1.6';
        p.textContent =
          '当开发板触发 HardFault / BusFault / MemManage / UsageFault 时，点击「采集硬件崩溃现场（SWD）」自动读取 CFSR/HFSR/BFAR/MMFAR、核心寄存器并还原源码级调用栈，或导入离线 JSON 快照复盘分析。';
        box.appendChild(h);
        box.appendChild(p);
        els.mainContainer.appendChild(box);
      }

      function renderReport(report, activeBits) {
        els.mainContainer.textContent = '';

        // 1. 病因总结卡片
        const causeCard = document.createElement('section');
        causeCard.className = 'cause-card' + (report.severity === 'warning' ? ' warning' : '');

        const causeHead = document.createElement('div');
        causeHead.className = 'cause-head';
        const title = document.createElement('span');
        title.className = 'cause-title';
        title.textContent = '⚠ ' + (report.faultType || 'Cortex-M HardFault');
        const quickAddrs = document.createElement('div');
        quickAddrs.className = 'group';
        const pcBadge = document.createElement('span');
        pcBadge.className = 'meta-badge';
        pcBadge.textContent = 'PC ' + fmtHex(report.coreRegisters && report.coreRegisters.pc);
        quickAddrs.appendChild(pcBadge);
        if (report.faultRegisters && report.faultRegisters.bfar) {
          const bfarBadge = document.createElement('span');
          bfarBadge.className = 'meta-badge';
          bfarBadge.textContent = 'BFAR ' + fmtHex(report.faultRegisters.bfar);
          quickAddrs.appendChild(bfarBadge);
        }
        if (report.faultRegisters && report.faultRegisters.mmfar) {
          const mmfarBadge = document.createElement('span');
          mmfarBadge.className = 'meta-badge';
          mmfarBadge.textContent = 'MMFAR ' + fmtHex(report.faultRegisters.mmfar);
          quickAddrs.appendChild(mmfarBadge);
        }
        causeHead.appendChild(title);
        causeHead.appendChild(quickAddrs);

        const body = document.createElement('div');
        body.className = 'cause-body';
        body.textContent = report.rootCauseZh || '检测到处理器异常，请检查下方寄存器位域与调用栈。';

        causeCard.appendChild(causeHead);
        causeCard.appendChild(body);

        if (Array.isArray(report.suggestions) && report.suggestions.length > 0) {
          const ul = document.createElement('ol');
          ul.className = 'suggestions';
          for (const tip of report.suggestions) {
            const li = document.createElement('li');
            li.textContent = tip;
            ul.appendChild(li);
          }
          causeCard.appendChild(ul);
        }
        els.mainContainer.appendChild(causeCard);

        // 2. 双栏：寄存器 + Backtrace
        const split = document.createElement('div');
        split.className = 'two-col';

        // 左栏：Fault 寄存器 + 位域徽章 + Core 寄存器矩阵
        const leftCard = document.createElement('div');
        leftCard.className = 'panel-card';

        const fTitle = document.createElement('h3');
        fTitle.textContent = 'SCB Fault 状态寄存器与位域解码';
        leftCard.appendChild(fTitle);

        const fGrid = document.createElement('div');
        fGrid.className = 'fault-regs-grid';
        const fr = report.faultRegisters || {};
        const fPairs = [
          ['CFSR', fr.cfsr],
          ['HFSR', fr.hfsr],
          ['DFSR', fr.dfsr],
          ['MMFAR', fr.mmfar],
          ['BFAR', fr.bfar],
          ['SHCSR', fr.shcsr],
        ];
        for (const [name, val] of fPairs) {
          const tile = document.createElement('div');
          const highlight = (name === 'CFSR' || name === 'HFSR') && typeof val === 'number' && val !== 0;
          tile.className = 'reg-tile' + (highlight ? ' nonzero' : '');
          const lbl = document.createElement('div');
          lbl.className = 'reg-lbl';
          lbl.textContent = name;
          const vEl = document.createElement('div');
          vEl.className = 'reg-val';
          vEl.textContent = fmtHex(val);
          tile.appendChild(lbl);
          tile.appendChild(vEl);
          fGrid.appendChild(tile);
        }
        leftCard.appendChild(fGrid);

        const bitWrap = document.createElement('div');
        bitWrap.className = 'bit-badges';
        if (Array.isArray(activeBits) && activeBits.length > 0) {
          for (const b of activeBits) {
            const badge = document.createElement('span');
            badge.className = 'bit-badge ' + (b.severity || 'info');
            badge.textContent = b.register + '.' + b.bitName;
            badge.title = b.description || '';
            bitWrap.appendChild(badge);
          }
        } else {
          const none = document.createElement('span');
          none.style.fontSize = '11px';
          none.style.opacity = '0.7';
          none.textContent = '无激活 Fault 位域';
          bitWrap.appendChild(none);
        }
        leftCard.appendChild(bitWrap);

        const cTitle = document.createElement('h3');
        cTitle.textContent = '核心寄存器矩阵 (PC / LR / SP / R0-R12 / xPSR)';
        leftCard.appendChild(cTitle);

        const cGrid = document.createElement('div');
        cGrid.className = 'core-regs-grid';
        const cr = report.coreRegisters || {};
        const coreKeys = [
          ['PC', cr.pc, true],
          ['LR', cr.lr, true],
          ['SP', cr.sp, true],
          ['xPSR', cr.xpsr, true],
          ['R0', cr.r0, false],
          ['R1', cr.r1, false],
          ['R2', cr.r2, false],
          ['R3', cr.r3, false],
          ['R4', cr.r4, false],
          ['R5', cr.r5, false],
          ['R6', cr.r6, false],
          ['R7', cr.r7, false],
          ['R8', cr.r8, false],
          ['R9', cr.r9, false],
          ['R10', cr.r10, false],
          ['R11', cr.r11, false],
          ['R12', cr.r12, false],
        ];
        for (const [name, val, isKey] of coreKeys) {
          const cell = document.createElement('div');
          cell.className = 'core-reg-cell' + (isKey ? ' key-reg' : '');
          const kSpan = document.createElement('span');
          kSpan.style.fontWeight = '700';
          kSpan.textContent = name;
          const vSpan = document.createElement('span');
          vSpan.textContent = fmtHex(val);
          cell.appendChild(kSpan);
          cell.appendChild(vSpan);
          cGrid.appendChild(cell);
        }
        leftCard.appendChild(cGrid);

        // 右栏：Backtrace 调用栈
        const rightCard = document.createElement('div');
        rightCard.className = 'panel-card';
        const btTitle = document.createElement('h3');
        btTitle.textContent = '崩溃调用栈 (Backtrace · 点击跳转源码)';
        rightCard.appendChild(btTitle);

        const frameList = document.createElement('div');
        frameList.className = 'frame-list';
        const frames = Array.isArray(report.backtrace) ? report.backtrace : [];
        if (frames.length === 0) {
          const empty = document.createElement('div');
          empty.style.opacity = '0.7';
          empty.style.fontSize = '11.5px';
          empty.textContent = '未能展开调用栈（请确保固件使用 --debug / -g 编译以包含符号与帧信息）';
          frameList.appendChild(empty);
        } else {
          for (const frame of frames) {
            const item = document.createElement('div');
            const hasLoc = Boolean(frame.file);
            item.className = 'frame-item' + (hasLoc ? ' clickable' : '');

            const head = document.createElement('div');
            head.className = 'frame-head';
            const left = document.createElement('span');
            const idx = document.createElement('span');
            idx.className = 'frame-idx';
            idx.textContent = '#' + frame.index;
            const sym = document.createElement('span');
            sym.className = 'frame-sym';
            sym.textContent =
              (frame.symbol || '<unknown>') +
              (typeof frame.offset === 'number' ? '+0x' + frame.offset.toString(16) : '');
            left.appendChild(idx);
            left.appendChild(sym);

            const addr = document.createElement('span');
            addr.className = 'frame-addr';
            addr.textContent = frame.addressHex || fmtHex(frame.address);

            head.appendChild(left);
            head.appendChild(addr);
            item.appendChild(head);

            if (frame.file) {
              const loc = document.createElement('div');
              loc.className = 'frame-loc';
              loc.textContent = frame.file + (frame.line ? ':' + frame.line : '');
              item.appendChild(loc);
              item.addEventListener('click', () => {
                vscode.postMessage({
                  type: 'openSource',
                  file: frame.file,
                  line: frame.line || 1,
                });
              });
            }

            if (frame.sourcePreview) {
              const prev = document.createElement('div');
              prev.className = 'frame-preview';
              prev.textContent = frame.sourcePreview;
              item.appendChild(prev);
            }

            frameList.appendChild(item);
          }
        }
        rightCard.appendChild(frameList);

        split.appendChild(leftCard);
        split.appendChild(rightCard);
        els.mainContainer.appendChild(split);
      }

      window.addEventListener('message', (event) => {
        const msg = event.data;
        if (!msg || msg.type !== 'state' || !msg.state) return;
        const st = msg.state;

        els.captureBtn.disabled = Boolean(st.capturing);
        els.captureBtn.textContent = st.capturing ? '正在采集 SWD...' : '采集硬件崩溃现场（SWD）';
        els.exportBtn.disabled = !st.report;

        if (st.report) {
          els.metaBadge.textContent = [st.report.board, st.report.app, st.report.source]
            .filter(Boolean)
            .join(' · ') || '已加载现场';
        } else {
          els.metaBadge.textContent = '未采集崩溃现场';
        }

        if (st.notice && st.notice.text) {
          els.noticeBar.className = 'notice visible ' + (st.notice.level || 'info');
          els.noticeBar.textContent = st.notice.text;
        } else {
          els.noticeBar.className = 'notice';
          els.noticeBar.textContent = '';
        }

        if (st.report) {
          renderReport(st.report, st.activeBits);
        } else {
          renderEmpty();
        }
      });

      vscode.postMessage({ type: 'ready' });
    })();
  </script>
</body>
</html>`;
  }
}
