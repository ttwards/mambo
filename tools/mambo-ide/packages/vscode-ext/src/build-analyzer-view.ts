// SPDX-License-Identifier: Apache-2.0

import * as vscode from 'vscode';
import type { SupportedBoardId } from './types';

export interface MemoryRegionUsage {
  name: string;
  kind: 'flash' | 'ram';
  usedBytes: number;
  totalBytes: number;
  deltaBytes?: number;
  baseAddress?: number;
}

export interface BuildModuleUsage {
  id?: string;
  path: string;
  label?: string;
  flashBytes: number;
  ramBytes: number;
  flashDeltaBytes?: number;
  ramDeltaBytes?: number;
  category?: string;
}

export interface BuildSymbolItem {
  name: string;
  section: string;
  region: 'flash' | 'ram';
  modulePath: string;
  sizeBytes: number;
  deltaBytes?: number;
  address?: number;
  file?: string;
  line?: number;
}

export interface BuildStackRiskItem {
  name: string;
  source: 'static' | 'runtime' | 'combined';
  staticBytes?: number;
  runtimeHighWaterBytes?: number;
  stackSizeBytes: number;
  usagePercent?: number;
  note?: string;
  file?: string;
  line?: number;
}

export interface BuildAnalysisReport {
  app: string;
  board: SupportedBoardId;
  boardDisplayName?: string;
  generatedAt?: string;
  regions: MemoryRegionUsage[];
  modules: BuildModuleUsage[];
  symbols: BuildSymbolItem[];
  stacks: BuildStackRiskItem[];
}

export interface TreemapInputItem {
  id: string;
  label: string;
  path: string;
  value: number;
  deltaBytes?: number;
  category?: string;
}

export interface TreemapRect extends TreemapInputItem {
  x: number;
  y: number;
  width: number;
  height: number;
  percent: number;
}

export interface BuildAnalyzerViewDeps {
  analyzeBuild: () => Promise<BuildAnalysisReport | undefined>;
  getInitialReport?: () => BuildAnalysisReport | undefined;
  openLocation?: (file: string, line?: number) => Promise<void>;
}

const STACK_HIGH_RISK_PERCENT = 80;

function makeNonce(): string {
  const chars = 'ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789';
  let out = '';
  for (let i = 0; i < 24; i++) {
    out += chars.charAt(Math.floor(Math.random() * chars.length));
  }
  return out;
}

export function buildAnalyzerCsp(cspSource: string, nonce: string): string {
  return [
    "default-src 'none'",
    `img-src ${cspSource} data:`,
    `style-src ${cspSource} 'unsafe-inline'`,
    `script-src 'nonce-${nonce}'`,
  ].join('; ');
}

export function formatBytesCompact(bytes: number): string {
  if (!Number.isFinite(bytes)) return '0 B';
  const abs = Math.abs(bytes);
  const sign = bytes < 0 ? '-' : '';
  if (abs >= 1024 * 1024) return `${sign}${(abs / (1024 * 1024)).toFixed(2)} MB`;
  if (abs >= 1024) return `${sign}${(abs / 1024).toFixed(1)} KB`;
  return `${sign}${Math.round(abs)} B`;
}

export function formatDeltaBytes(delta: number | undefined): string {
  if (delta === undefined || !Number.isFinite(delta) || delta === 0) return '±0 B';
  const prefix = delta > 0 ? '+' : '-';
  return `${prefix}${formatBytesCompact(Math.abs(delta))}`;
}

/**
 * 标准 Bruls-Huizing-van Wijk Squarified Treemap 算法：
 * 将各模块体积映射到 [0, width] × [0, height] 空间并尽量保证方块长宽比接近 1。
 */
export function computeSquarifiedTreemap(
  items: readonly TreemapInputItem[],
  width: number,
  height: number
): TreemapRect[] {
  const positive = items
    .filter((i) => Number.isFinite(i.value) && i.value > 0)
    .sort((a, b) => b.value - a.value);
  if (positive.length === 0 || width <= 0 || height <= 0) return [];

  const totalValue = positive.reduce((acc, i) => acc + i.value, 0);
  if (totalValue <= 0) return [];

  const totalArea = width * height;
  const scaled = positive.map((item) => ({
    item,
    area: (item.value / totalValue) * totalArea,
    percent: (item.value / totalValue) * 100,
  }));

  const rects: TreemapRect[] = [];
  let rx = 0;
  let ry = 0;
  let rw = width;
  let rh = height;

  const worstAspect = (row: typeof scaled, side: number): number => {
    if (row.length === 0 || side <= 0) return Infinity;
    let sum = 0;
    let minA = Infinity;
    let maxA = 0;
    for (const r of row) {
      sum += r.area;
      if (r.area < minA) minA = r.area;
      if (r.area > maxA) maxA = r.area;
    }
    if (sum <= 0 || minA <= 0) return Infinity;
    const s2 = side * side;
    return Math.max((s2 * maxA) / (sum * sum), (sum * sum) / (s2 * minA));
  };

  const layoutRow = (row: typeof scaled) => {
    const sum = row.reduce((acc, r) => acc + r.area, 0);
    if (sum <= 0) return;
    if (rw >= rh) {
      const colW = rh > 0 ? sum / rh : 0;
      let curY = ry;
      for (const r of row) {
        const h = colW > 0 ? r.area / colW : 0;
        rects.push({
          ...r.item,
          x: rx,
          y: curY,
          width: Math.max(0, colW),
          height: Math.max(0, h),
          percent: r.percent,
        });
        curY += h;
      }
      rx += colW;
      rw = Math.max(0, rw - colW);
    } else {
      const rowH = rw > 0 ? sum / rw : 0;
      let curX = rx;
      for (const r of row) {
        const w = rowH > 0 ? r.area / rowH : 0;
        rects.push({
          ...r.item,
          x: curX,
          y: ry,
          width: Math.max(0, w),
          height: Math.max(0, rowH),
          percent: r.percent,
        });
        curX += w;
      }
      ry += rowH;
      rh = Math.max(0, rh - rowH);
    }
  };

  let remaining = scaled.slice();
  let currentRow: typeof scaled = [];
  while (remaining.length > 0) {
    const next = remaining[0];
    const shortSide = Math.min(rw, rh);
    if (
      currentRow.length === 0 ||
      worstAspect([...currentRow, next], shortSide) <= worstAspect(currentRow, shortSide)
    ) {
      currentRow.push(next);
      remaining = remaining.slice(1);
    } else {
      layoutRow(currentRow);
      currentRow = [];
    }
  }
  if (currentRow.length > 0) {
    layoutRow(currentRow);
  }

  return rects;
}

export function normalizeStackRisk(item: BuildStackRiskItem): {
  usedBytes: number;
  percent: number;
  highRisk: boolean;
} {
  const peak = Math.max(item.staticBytes ?? 0, item.runtimeHighWaterBytes ?? 0);
  const percent =
    item.usagePercent !== undefined && Number.isFinite(item.usagePercent)
      ? item.usagePercent
      : item.stackSizeBytes > 0
        ? Math.round((peak / item.stackSizeBytes) * 1000) / 10
        : 0;
  return {
    usedBytes: peak,
    percent,
    highRisk: percent >= STACK_HIGH_RISK_PERCENT,
  };
}

/**
 * VS Code Editor Tab：`Mambo: Build Memory & Stack Analyzer` (`mambo.buildAnalyzer`)
 * 提供板卡内存进度条 + Δ 差值胶囊、交互式 Squarified Treemap、Top 符号表与栈风险联合分析表。
 */
export class MamboBuildAnalyzerPanel implements vscode.Disposable {
  static readonly viewType = 'mambo.buildAnalyzer';

  private panel: vscode.WebviewPanel | undefined;
  private report: BuildAnalysisReport | undefined;
  private analyzing = false;
  private notice: { level: 'info' | 'ok' | 'warn' | 'error'; text: string } | undefined;
  private readonly disposables: vscode.Disposable[] = [];

  constructor(private readonly deps: BuildAnalyzerViewDeps) {
    this.report = deps.getInitialReport?.();
  }

  async openPanel(options?: { autoAnalyze?: boolean }): Promise<void> {
    if (this.panel) {
      this.panel.reveal(vscode.ViewColumn.One, false);
    } else {
      const panel = vscode.window.createWebviewPanel(
        MamboBuildAnalyzerPanel.viewType,
        'Mambo: Build Analyzer',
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

    if (options?.autoAnalyze || !this.report) {
      await this.reanalyze();
    } else {
      this.pushState();
    }
  }

  setReport(report: BuildAnalysisReport): void {
    this.report = report;
    this.notice = undefined;
    this.pushState();
  }

  getReport(): BuildAnalysisReport | undefined {
    return this.report;
  }

  async reanalyze(): Promise<BuildAnalysisReport | undefined> {
    if (this.analyzing) return this.report;
    this.analyzing = true;
    this.pushState();
    try {
      const next = await this.deps.analyzeBuild();
      if (next) {
        this.report = next;
        const highRiskCount = next.stacks.filter((s) => normalizeStackRisk(s).highRisk).length;
        this.notice =
          highRiskCount > 0
            ? { level: 'warn', text: `分析完成：发现 ${highRiskCount} 项高风险栈（≥80% 水位/静态深）` }
            : { level: 'ok', text: `分析完成：${next.app} (${next.board}) · ${next.symbols.length} 个符号` };
      } else {
        this.notice = { level: 'warn', text: '未找到可用的 zephyr.elf，请先执行 West Build 构建固件。' };
      }
      return next;
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err);
      this.notice = { level: 'error', text: `构建分析失败：${msg}` };
      return undefined;
    } finally {
      this.analyzing = false;
      this.pushState();
    }
  }

  async handleWebviewMessage(msg: Record<string, unknown>): Promise<void> {
    const type = typeof msg.type === 'string' ? msg.type : '';
    switch (type) {
      case 'ready':
        this.pushState();
        return;
      case 'reanalyze':
        await this.reanalyze();
        return;
      case 'openLocation': {
        const file = typeof msg.file === 'string' ? msg.file : '';
        const line = typeof msg.line === 'number' && Number.isFinite(msg.line) ? msg.line : undefined;
        if (file && this.deps.openLocation) {
          await this.deps.openLocation(file, line);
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
    const flashTreemap = report
      ? computeSquarifiedTreemap(
          report.modules.map((m, idx) => ({
            id: m.id ?? `m-${idx}`,
            label: m.label ?? m.path.split('/').pop() ?? m.path,
            path: m.path,
            value: m.flashBytes,
            deltaBytes: m.flashDeltaBytes,
            category: m.category,
          })),
          1000,
          260
        )
      : [];
    const ramTreemap = report
      ? computeSquarifiedTreemap(
          report.modules.map((m, idx) => ({
            id: m.id ?? `m-${idx}`,
            label: m.label ?? m.path.split('/').pop() ?? m.path,
            path: m.path,
            value: m.ramBytes,
            deltaBytes: m.ramDeltaBytes,
            category: m.category,
          })),
          1000,
          260
        )
      : [];

    const normalizedStacks = report
      ? report.stacks.map((s) => ({
          ...s,
          ...normalizeStackRisk(s),
        }))
      : [];

    void this.panel.webview.postMessage({
      type: 'state',
      state: {
        analyzing: this.analyzing,
        notice: this.notice,
        report,
        treemap: {
          flash: flashTreemap,
          ram: ramTreemap,
        },
        stacks: normalizedStacks,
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
    const csp = buildAnalyzerCsp(webview.cspSource, nonce);

    return `<!DOCTYPE html>
<html lang="zh-CN">
<head>
  <meta charset="UTF-8" />
  <meta http-equiv="Content-Security-Policy" content="${csp}" />
  <meta name="viewport" content="width=device-width, initial-scale=1.0" />
  <title>Mambo: Build Analyzer</title>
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
    .header {
      padding: 10px 14px;
      border-bottom: 1px solid var(--vscode-panel-border);
      background: var(--vscode-editorWidget-background, var(--vscode-sideBar-background));
      display: flex;
      flex-direction: column;
      gap: 10px;
      flex-shrink: 0;
    }
    .header-top {
      display: flex;
      align-items: center;
      justify-content: space-between;
      gap: 10px;
      flex-wrap: wrap;
    }
    .title-group {
      display: flex;
      align-items: center;
      gap: 8px;
      flex-wrap: wrap;
    }
    .title-text {
      font-size: 13.5px;
      font-weight: 600;
    }
    .badge {
      padding: 2px 8px;
      border-radius: 10px;
      font-size: 11px;
      font-family: var(--mambo-mono-font);
      background: var(--vscode-badge-background, rgba(128,128,128,0.2));
      color: var(--vscode-badge-foreground, var(--vscode-foreground));
    }
    .regions-grid {
      display: grid;
      grid-template-columns: repeat(auto-fit, minmax(220px, 1fr));
      gap: 10px;
    }
    .region-card {
      padding: 8px 10px;
      border-radius: 5px;
      border: 1px solid var(--vscode-panel-border);
      background: var(--vscode-editor-background);
      font-variant-numeric: tabular-nums;
    }
    .region-head {
      display: flex;
      align-items: center;
      justify-content: space-between;
      gap: 6px;
      margin-bottom: 6px;
    }
    .region-name {
      font-weight: 600;
      font-size: 12px;
      letter-spacing: 0.02em;
    }
    .delta-pill {
      padding: 1px 6px;
      border-radius: 9px;
      font-size: 10.5px;
      font-weight: 600;
      font-family: var(--mambo-mono-font);
    }
    .delta-pill.inc {
      background: rgba(241, 76, 76, 0.18);
      color: var(--vscode-errorForeground, #f14c4c);
    }
    .delta-pill.dec {
      background: rgba(56, 161, 105, 0.2);
      color: var(--vscode-charts-green, #4ec9b0);
    }
    .delta-pill.flat {
      background: rgba(128, 128, 128, 0.16);
      color: var(--vscode-descriptionForeground, var(--vscode-foreground));
    }
    .progress-track {
      width: 100%;
      height: 8px;
      border-radius: 4px;
      background: rgba(128, 128, 128, 0.22);
      overflow: hidden;
      margin-bottom: 5px;
    }
    .progress-fill {
      height: 100%;
      border-radius: 4px;
      transition: width 0.35s ease;
    }
    .region-meta {
      display: flex;
      justify-content: space-between;
      font-size: 11px;
      color: var(--vscode-descriptionForeground, var(--vscode-foreground));
    }
    button {
      height: 25px;
      padding: 0 10px;
      border: none;
      border-radius: 3px;
      cursor: pointer;
      font-size: 12px;
      font-weight: 500;
      background: var(--vscode-button-secondaryBackground);
      color: var(--vscode-button-secondaryForeground);
    }
    button:hover:not(:disabled) { background: var(--vscode-button-secondaryHoverBackground); }
    button:disabled { opacity: 0.5; cursor: not-allowed; }
    button.primary {
      background: var(--vscode-button-background);
      color: var(--vscode-button-foreground);
    }
    button.primary:hover:not(:disabled) { background: var(--vscode-button-hoverBackground); }
    .seg-group {
      display: inline-flex;
      border: 1px solid var(--vscode-panel-border);
      border-radius: 4px;
      overflow: hidden;
    }
    .seg-btn {
      height: 23px;
      padding: 0 10px;
      border-radius: 0;
      font-size: 11.5px;
      background: transparent;
      color: var(--vscode-foreground);
      opacity: 0.78;
    }
    .seg-btn.active {
      opacity: 1;
      background: var(--vscode-button-background);
      color: var(--vscode-button-foreground);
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
    .content {
      flex: 1;
      min-height: 0;
      display: flex;
      flex-direction: column;
      overflow: hidden;
    }
    .treemap-section {
      padding: 10px 14px;
      border-bottom: 1px solid var(--vscode-panel-border);
      flex-shrink: 0;
    }
    .section-bar {
      display: flex;
      align-items: center;
      justify-content: space-between;
      gap: 8px;
      margin-bottom: 7px;
      flex-wrap: wrap;
    }
    .treemap-wrap {
      position: relative;
      width: 100%;
      height: clamp(148px, 26vh, 230px);
      border: 1px solid var(--vscode-panel-border);
      border-radius: 5px;
      overflow: hidden;
      background: var(--vscode-sideBar-background, var(--vscode-editor-background));
    }
    .treemap-svg {
      width: 100%;
      height: 100%;
      display: block;
    }
    .tm-node {
      cursor: pointer;
      transition: opacity 0.15s ease;
    }
    .tm-node:hover { opacity: 0.9; }
    .tm-node.dimmed { opacity: 0.35; }
    .tm-tooltip {
      position: fixed;
      pointer-events: none;
      z-index: 50;
      display: none;
      padding: 6px 9px;
      border-radius: 4px;
      font-size: 11.5px;
      background: var(--vscode-editorHoverWidget-background, #252526);
      color: var(--vscode-editorHoverWidget-foreground, var(--vscode-foreground));
      border: 1px solid var(--vscode-editorHoverWidget-border, var(--vscode-panel-border));
      box-shadow: 0 4px 12px rgba(0, 0, 0, 0.35);
      max-width: 340px;
      line-height: 1.45;
    }
    .tabs-bar {
      display: flex;
      align-items: center;
      justify-content: space-between;
      gap: 8px;
      padding: 6px 14px;
      border-bottom: 1px solid var(--vscode-panel-border);
      background: var(--vscode-editorWidget-background, var(--vscode-sideBar-background));
      flex-shrink: 0;
      flex-wrap: wrap;
    }
    .tab-buttons {
      display: flex;
      gap: 6px;
    }
    .tab-btn {
      height: 26px;
      padding: 0 11px;
      border-radius: 4px;
      background: transparent;
      color: var(--vscode-descriptionForeground, var(--vscode-foreground));
      border: 1px solid transparent;
    }
    .tab-btn.active {
      background: var(--vscode-editor-background);
      color: var(--vscode-foreground);
      border-color: var(--vscode-panel-border);
      font-weight: 600;
    }
    .filter-controls {
      display: flex;
      align-items: center;
      gap: 6px;
      flex-wrap: wrap;
    }
    .filter-pill {
      display: none;
      align-items: center;
      gap: 5px;
      padding: 2px 8px;
      border-radius: 10px;
      font-size: 11px;
      background: rgba(55, 148, 255, 0.18);
      color: var(--vscode-charts-blue, #3794ff);
    }
    .filter-pill.visible { display: inline-flex; }
    input[type="text"] {
      height: 24px;
      padding: 2px 8px;
      width: min(210px, 42vw);
      font-size: 12px;
      background: var(--vscode-input-background);
      color: var(--vscode-input-foreground);
      border: 1px solid var(--vscode-input-border, var(--vscode-panel-border));
      border-radius: 3px;
    }
    .table-scroll {
      flex: 1;
      min-height: 0;
      overflow: auto;
      padding: 0 14px 12px 14px;
    }
    table {
      width: 100%;
      border-collapse: collapse;
      font-variant-numeric: tabular-nums;
      font-size: 11.5px;
    }
    thead th {
      position: sticky;
      top: 0;
      z-index: 2;
      text-align: left;
      padding: 7px 6px;
      background: var(--vscode-editor-background);
      border-bottom: 1px solid var(--vscode-panel-border);
      color: var(--vscode-descriptionForeground, var(--vscode-foreground));
      cursor: pointer;
      user-select: none;
      white-space: nowrap;
    }
    tbody td {
      padding: 6px;
      border-bottom: 1px solid var(--vscode-panel-border);
      vertical-align: middle;
    }
    tbody tr:hover { background: var(--vscode-list-hoverBackground); }
    tr.stack-danger {
      background: rgba(241, 76, 76, 0.16);
      color: var(--vscode-errorForeground, #f14c4c);
      font-weight: 600;
    }
    .mono { font-family: var(--mambo-mono-font); }
    .link-btn {
      background: transparent;
      color: var(--vscode-textLink-foreground, #3794ff);
      padding: 0;
      height: auto;
      font-family: var(--mambo-mono-font);
      font-size: 11.5px;
      text-decoration: underline;
    }
    .sec-tag {
      padding: 1px 5px;
      border-radius: 3px;
      font-size: 10.5px;
      font-family: var(--mambo-mono-font);
      background: rgba(128, 128, 128, 0.16);
    }
    .risk-badge {
      padding: 1px 6px;
      border-radius: 8px;
      font-size: 10.5px;
      font-weight: 600;
    }
    .risk-badge.high {
      background: rgba(241, 76, 76, 0.24);
      border: 1px solid var(--vscode-errorForeground, #f14c4c);
      color: var(--vscode-errorForeground, #f14c4c);
    }
    .risk-badge.ok {
      background: rgba(56, 161, 105, 0.18);
      color: var(--vscode-charts-green, #4ec9b0);
    }
    .empty-state {
      padding: 36px 20px;
      text-align: center;
      color: var(--vscode-descriptionForeground, var(--vscode-foreground));
    }
  </style>
</head>
<body>
  <div class="header">
    <div class="header-top">
      <div class="title-group">
        <span class="title-text">构建体积与栈风险分析</span>
        <span class="badge" id="targetBadge">等待分析</span>
      </div>
      <div>
        <button id="reanalyzeBtn" class="primary">重新分析</button>
      </div>
    </div>
    <div class="regions-grid" id="regionsGrid"></div>
  </div>

  <div id="noticeBar" class="notice"></div>

  <div class="content">
    <section class="treemap-section">
      <div class="section-bar">
        <div class="title-group">
          <span style="font-weight:600;font-size:12px;">模块体积分布 (Squarified Treemap)</span>
          <span style="font-size:11px;opacity:0.75;">悬停查看占比 · 点击模块筛选下方符号表</span>
        </div>
        <div class="seg-group" role="group" aria-label="Treemap 视图切换">
          <button id="tmFlashBtn" class="seg-btn active">Flash</button>
          <button id="tmRamBtn" class="seg-btn">RAM</button>
        </div>
      </div>
      <div class="treemap-wrap" id="treemapWrap">
        <svg id="treemapSvg" class="treemap-svg"></svg>
      </div>
    </section>

    <div class="tabs-bar">
      <div class="tab-buttons">
        <button id="tabSymbolsBtn" class="tab-btn active">Top 符号体积</button>
        <button id="tabStacksBtn" class="tab-btn">栈水位与静态栈风险</button>
      </div>
      <div class="filter-controls">
        <span id="moduleFilterPill" class="filter-pill">
          <span id="moduleFilterText"></span>
          <button id="clearFilterBtn" style="height:18px;padding:0 5px;font-size:10.5px;">清除</button>
        </span>
        <input id="searchInput" type="text" placeholder="搜索符号名 / 段 / 模块..." />
      </div>
    </div>

    <div class="table-scroll">
      <div id="symbolsTabPane">
        <table>
          <thead>
            <tr>
              <th data-sort="name" style="width: 34%;">符号名</th>
              <th data-sort="section" style="width: 12%;">段</th>
              <th data-sort="modulePath" style="width: 28%;">所属模块</th>
              <th data-sort="sizeBytes" style="width: 13%;">体积 ▼</th>
              <th data-sort="deltaBytes" style="width: 13%;">相对上次 Δ</th>
            </tr>
          </thead>
          <tbody id="symbolsBody"></tbody>
        </table>
      </div>

      <div id="stacksTabPane" style="display:none;">
        <table>
          <thead>
            <tr>
              <th style="width: 24%;">线程 / 函数</th>
              <th style="width: 12%;">来源</th>
              <th style="width: 18%;">静态最坏 / 运行水位</th>
              <th style="width: 12%;">总栈容量</th>
              <th style="width: 18%;">风险占比 (≥80% 标红)</th>
              <th style="width: 16%;">说明</th>
            </tr>
          </thead>
          <tbody id="stacksBody"></tbody>
        </table>
      </div>
    </div>
  </div>

  <div id="tmTooltip" class="tm-tooltip"></div>

  <script nonce="${nonce}">
    (function () {
      const vscode = acquireVsCodeApi();
      const els = {
        targetBadge: document.getElementById('targetBadge'),
        reanalyzeBtn: document.getElementById('reanalyzeBtn'),
        regionsGrid: document.getElementById('regionsGrid'),
        noticeBar: document.getElementById('noticeBar'),
        tmFlashBtn: document.getElementById('tmFlashBtn'),
        tmRamBtn: document.getElementById('tmRamBtn'),
        treemapWrap: document.getElementById('treemapWrap'),
        treemapSvg: document.getElementById('treemapSvg'),
        tmTooltip: document.getElementById('tmTooltip'),
        tabSymbolsBtn: document.getElementById('tabSymbolsBtn'),
        tabStacksBtn: document.getElementById('tabStacksBtn'),
        moduleFilterPill: document.getElementById('moduleFilterPill'),
        moduleFilterText: document.getElementById('moduleFilterText'),
        clearFilterBtn: document.getElementById('clearFilterBtn'),
        searchInput: document.getElementById('searchInput'),
        symbolsTabPane: document.getElementById('symbolsTabPane'),
        stacksTabPane: document.getElementById('stacksTabPane'),
        symbolsBody: document.getElementById('symbolsBody'),
        stacksBody: document.getElementById('stacksBody'),
      };

      const PALETTE = [
        '#2b7de9',
        '#149e8a',
        '#8a63d2',
        '#d97706',
        '#2563eb',
        '#059669',
        '#db2777',
        '#0891b2',
      ];

      let currentState = null;
      let treemapMode = 'flash';
      let activeTab = 'symbols';
      let selectedModulePath = '';
      let searchQuery = '';
      let sortKey = 'sizeBytes';
      let sortAsc = false;

      function fmtBytes(b) {
        if (!Number.isFinite(b)) return '0 B';
        const abs = Math.abs(b);
        const sign = b < 0 ? '-' : '';
        if (abs >= 1048576) return sign + (abs / 1048576).toFixed(2) + ' MB';
        if (abs >= 1024) return sign + (abs / 1024).toFixed(1) + ' KB';
        return sign + Math.round(abs) + ' B';
      }

      function fmtDelta(d) {
        if (!d || !Number.isFinite(d)) return '±0 B';
        return (d > 0 ? '+' : '-') + fmtBytes(Math.abs(d));
      }

      function regionBarColor(pct, kind) {
        if (pct >= 92) return 'var(--vscode-errorForeground, #f14c4c)';
        if (pct >= 80) return 'var(--vscode-editorWarning-foreground, #cca700)';
        return kind === 'flash'
          ? 'var(--vscode-charts-blue, #3794ff)'
          : 'var(--vscode-charts-green, #4ec9b0)';
      }

      function colorForModule(path, idx) {
        const lower = String(path || '').toLowerCase();
        if (lower.startsWith('app') || lower.includes('samples/')) return '#2b7de9';
        if (lower.includes('ares') || lower.includes('mambo')) return '#149e8a';
        if (lower.includes('driver')) return '#8a63d2';
        if (lower.includes('kernel')) return '#d97706';
        if (lower.includes('hal') || lower.includes('stm32')) return '#0891b2';
        return PALETTE[idx % PALETTE.length];
      }

      els.reanalyzeBtn.addEventListener('click', () => vscode.postMessage({ type: 'reanalyze' }));
      els.tmFlashBtn.addEventListener('click', () => {
        treemapMode = 'flash';
        els.tmFlashBtn.classList.add('active');
        els.tmRamBtn.classList.remove('active');
        renderTreemap();
        renderSymbolsTable();
      });
      els.tmRamBtn.addEventListener('click', () => {
        treemapMode = 'ram';
        els.tmRamBtn.classList.add('active');
        els.tmFlashBtn.classList.remove('active');
        renderTreemap();
        renderSymbolsTable();
      });
      els.tabSymbolsBtn.addEventListener('click', () => {
        activeTab = 'symbols';
        syncTabs();
      });
      els.tabStacksBtn.addEventListener('click', () => {
        activeTab = 'stacks';
        syncTabs();
      });
      els.clearFilterBtn.addEventListener('click', () => {
        selectedModulePath = '';
        renderTreemap();
        renderSymbolsTable();
      });
      els.searchInput.addEventListener('input', () => {
        searchQuery = els.searchInput.value.trim().toLowerCase();
        renderSymbolsTable();
        renderStacksTable();
      });

      document.querySelectorAll('#symbolsTabPane th[data-sort]').forEach((th) => {
        th.addEventListener('click', () => {
          const k = th.dataset.sort;
          if (sortKey === k) sortAsc = !sortAsc;
          else {
            sortKey = k;
            sortAsc = k === 'name' || k === 'section' || k === 'modulePath';
          }
          renderSymbolsTable();
        });
      });

      function syncTabs() {
        els.tabSymbolsBtn.classList.toggle('active', activeTab === 'symbols');
        els.tabStacksBtn.classList.toggle('active', activeTab === 'stacks');
        els.symbolsTabPane.style.display = activeTab === 'symbols' ? 'block' : 'none';
        els.stacksTabPane.style.display = activeTab === 'stacks' ? 'block' : 'none';
      }

      function renderRegions() {
        els.regionsGrid.textContent = '';
        const regions = currentState && currentState.report ? currentState.report.regions || [] : [];
        if (regions.length === 0) {
          const div = document.createElement('div');
          div.style.opacity = '0.75';
          div.style.fontSize = '11.5px';
          div.textContent = '暂无内存分区报告，点击「重新分析」解析 zephyr.elf 内存分布。';
          els.regionsGrid.appendChild(div);
          return;
        }
        for (const r of regions) {
          const pct = r.totalBytes > 0 ? Math.min(100, (r.usedBytes / r.totalBytes) * 100) : 0;
          const card = document.createElement('div');
          card.className = 'region-card';

          const head = document.createElement('div');
          head.className = 'region-head';
          const name = document.createElement('span');
          name.className = 'region-name';
          name.textContent = r.name;

          const delta = document.createElement('span');
          const dVal = r.deltaBytes || 0;
          delta.className = 'delta-pill ' + (dVal > 0 ? 'inc' : dVal < 0 ? 'dec' : 'flat');
          delta.textContent = fmtDelta(dVal);
          head.appendChild(name);
          head.appendChild(delta);

          const track = document.createElement('div');
          track.className = 'progress-track';
          const fill = document.createElement('div');
          fill.className = 'progress-fill';
          fill.style.width = pct.toFixed(1) + '%';
          fill.style.background = regionBarColor(pct, r.kind);
          track.appendChild(fill);

          const meta = document.createElement('div');
          meta.className = 'region-meta';
          const left = document.createElement('span');
          left.textContent = fmtBytes(r.usedBytes) + ' / ' + fmtBytes(r.totalBytes);
          const right = document.createElement('span');
          right.style.fontWeight = '600';
          right.textContent = pct.toFixed(1) + '%';
          meta.appendChild(left);
          meta.appendChild(right);

          card.appendChild(head);
          card.appendChild(track);
          card.appendChild(meta);
          els.regionsGrid.appendChild(card);
        }
      }

      function renderTreemap() {
        const svgNS = 'http://www.w3.org/2000/svg';
        els.treemapSvg.textContent = '';
        const wrapW = Math.max(240, Math.round((els.treemapWrap && els.treemapWrap.clientWidth) || 1000));
        const wrapH = Math.max(120, Math.round((els.treemapWrap && els.treemapWrap.clientHeight) || 210));
        els.treemapSvg.setAttribute('viewBox', '0 0 ' + wrapW + ' ' + wrapH);

        const rects =
          currentState && currentState.treemap
            ? currentState.treemap[treemapMode] || []
            : [];

        if (rects.length === 0) {
          const t = document.createElementNS(svgNS, 'text');
          t.setAttribute('x', String(Math.round(wrapW / 2)));
          t.setAttribute('y', String(Math.round(wrapH / 2 + 5)));
          t.setAttribute('text-anchor', 'middle');
          t.setAttribute('fill', 'currentColor');
          t.setAttribute('opacity', '0.6');
          t.setAttribute('font-size', '13');
          t.textContent = '暂无模块 Treemap 数据';
          els.treemapSvg.appendChild(t);
          return;
        }

        const scaleX = wrapW / 1000;
        const scaleY = wrapH / 260;
        const defs = document.createElementNS(svgNS, 'defs');
        els.treemapSvg.appendChild(defs);

        rects.forEach((node, idx) => {
          const g = document.createElementNS(svgNS, 'g');
          const isSelected = selectedModulePath && selectedModulePath === node.path;
          const isDimmed = selectedModulePath && selectedModulePath !== node.path;
          g.setAttribute('class', 'tm-node' + (isDimmed ? ' dimmed' : ''));

          const pad = 1.5;
          const nx = node.x * scaleX;
          const ny = node.y * scaleY;
          const nw = node.width * scaleX;
          const nh = node.height * scaleY;
          const rx = nx + pad;
          const ry = ny + pad;
          const w = Math.max(1, nw - pad * 2);
          const h = Math.max(1, nh - pad * 2);

          const rect = document.createElementNS(svgNS, 'rect');
          rect.setAttribute('x', rx.toFixed(1));
          rect.setAttribute('y', ry.toFixed(1));
          rect.setAttribute('width', w.toFixed(1));
          rect.setAttribute('height', h.toFixed(1));
          rect.setAttribute('rx', '3');
          rect.setAttribute('fill', colorForModule(node.path, idx));
          rect.setAttribute('stroke', isSelected ? '#ffffff' : 'rgba(0,0,0,0.28)');
          rect.setAttribute('stroke-width', isSelected ? '2.5' : '1');
          g.appendChild(rect);

          if (w >= 54 && h >= 24) {
            const clipId = 'tm-clip-' + idx;
            const clip = document.createElementNS(svgNS, 'clipPath');
            clip.setAttribute('id', clipId);
            const clipRect = document.createElementNS(svgNS, 'rect');
            clipRect.setAttribute('x', (rx + 3).toFixed(1));
            clipRect.setAttribute('y', (ry + 2).toFixed(1));
            clipRect.setAttribute('width', Math.max(1, w - 6).toFixed(1));
            clipRect.setAttribute('height', Math.max(1, h - 4).toFixed(1));
            clip.appendChild(clipRect);
            defs.appendChild(clip);

            const txtGroup = document.createElementNS(svgNS, 'g');
            txtGroup.setAttribute('clip-path', 'url(#' + clipId + ')');

            const label = document.createElementNS(svgNS, 'text');
            label.setAttribute('x', (rx + 7).toFixed(1));
            label.setAttribute('y', (ry + 17).toFixed(1));
            label.setAttribute('fill', '#ffffff');
            label.setAttribute('font-size', '12');
            label.setAttribute('font-weight', '600');
            label.textContent = node.label;
            txtGroup.appendChild(label);

            if (h >= 40 && w >= 66) {
              const sub = document.createElementNS(svgNS, 'text');
              sub.setAttribute('x', (rx + 7).toFixed(1));
              sub.setAttribute('y', (ry + 33).toFixed(1));
              sub.setAttribute('fill', 'rgba(255,255,255,0.88)');
              sub.setAttribute('font-size', '11');
              sub.textContent = fmtBytes(node.value) + ' · ' + node.percent.toFixed(1) + '%';
              txtGroup.appendChild(sub);
            }
            g.appendChild(txtGroup);
          }

          g.addEventListener('mouseenter', (ev) => {
            els.tmTooltip.textContent =
              node.path +
              '  |  ' +
              fmtBytes(node.value) +
              ' (' +
              node.percent.toFixed(1) +
              '%)' +
              (node.deltaBytes ? '  Δ ' + fmtDelta(node.deltaBytes) : '');
            els.tmTooltip.style.display = 'block';
            els.tmTooltip.style.left = Math.max(8, Math.min(window.innerWidth - 350, ev.clientX + 12)) + 'px';
            els.tmTooltip.style.top = Math.max(8, Math.min(window.innerHeight - 60, ev.clientY + 12)) + 'px';
          });
          g.addEventListener('mousemove', (ev) => {
            els.tmTooltip.style.left = Math.max(8, Math.min(window.innerWidth - 350, ev.clientX + 12)) + 'px';
            els.tmTooltip.style.top = Math.max(8, Math.min(window.innerHeight - 60, ev.clientY + 12)) + 'px';
          });
          g.addEventListener('mouseleave', () => {
            els.tmTooltip.style.display = 'none';
          });
          g.addEventListener('click', () => {
            selectedModulePath = selectedModulePath === node.path ? '' : node.path;
            renderTreemap();
            renderSymbolsTable();
          });

          els.treemapSvg.appendChild(g);
        });
      }

      if (typeof ResizeObserver === 'function' && els.treemapWrap) {
        let tmResizeRaf = 0;
        const ro = new ResizeObserver(() => {
          if (tmResizeRaf) cancelAnimationFrame(tmResizeRaf);
          tmResizeRaf = requestAnimationFrame(() => {
            tmResizeRaf = 0;
            if (currentState) renderTreemap();
          });
        });
        ro.observe(els.treemapWrap);
      } else {
        window.addEventListener('resize', () => {
          if (currentState) renderTreemap();
        });
      }

      function renderSymbolsTable() {
        els.moduleFilterPill.classList.toggle('visible', Boolean(selectedModulePath));
        els.moduleFilterText.textContent = '模块筛选: ' + selectedModulePath;

        els.symbolsBody.textContent = '';
        const all = currentState && currentState.report ? currentState.report.symbols || [] : [];
        const filtered = all
          .filter((s) => s.region === treemapMode)
          .filter((s) => !selectedModulePath || s.modulePath === selectedModulePath)
          .filter((s) => {
            if (!searchQuery) return true;
            return (
              s.name.toLowerCase().includes(searchQuery) ||
              s.section.toLowerCase().includes(searchQuery) ||
              s.modulePath.toLowerCase().includes(searchQuery)
            );
          })
          .sort((a, b) => {
            let cmp = 0;
            if (sortKey === 'sizeBytes') cmp = a.sizeBytes - b.sizeBytes;
            else if (sortKey === 'deltaBytes') cmp = (a.deltaBytes || 0) - (b.deltaBytes || 0);
            else cmp = String(a[sortKey] || '').localeCompare(String(b[sortKey] || ''));
            return sortAsc ? cmp : -cmp;
          });

        if (filtered.length === 0) {
          const tr = document.createElement('tr');
          const td = document.createElement('td');
          td.colSpan = 5;
          td.className = 'empty-state';
          td.textContent = '没有匹配的符号记录';
          tr.appendChild(td);
          els.symbolsBody.appendChild(tr);
          return;
        }

        for (const sym of filtered.slice(0, 200)) {
          const tr = document.createElement('tr');

          const tdName = document.createElement('td');
          if (sym.file) {
            const btn = document.createElement('button');
            btn.className = 'link-btn';
            btn.textContent = sym.name;
            btn.title = sym.file + (sym.line ? ':' + sym.line : '');
            btn.addEventListener('click', () => {
              vscode.postMessage({ type: 'openLocation', file: sym.file, line: sym.line });
            });
            tdName.appendChild(btn);
          } else {
            tdName.className = 'mono';
            tdName.textContent = sym.name;
          }

          const tdSec = document.createElement('td');
          const secSpan = document.createElement('span');
          secSpan.className = 'sec-tag';
          secSpan.textContent = sym.section;
          tdSec.appendChild(secSpan);

          const tdMod = document.createElement('td');
          tdMod.className = 'mono';
          tdMod.textContent = sym.modulePath;

          const tdSize = document.createElement('td');
          tdSize.className = 'mono';
          tdSize.textContent = fmtBytes(sym.sizeBytes);

          const tdDelta = document.createElement('td');
          const dVal = sym.deltaBytes || 0;
          const dPill = document.createElement('span');
          dPill.className = 'delta-pill ' + (dVal > 0 ? 'inc' : dVal < 0 ? 'dec' : 'flat');
          dPill.textContent = fmtDelta(dVal);
          tdDelta.appendChild(dPill);

          tr.appendChild(tdName);
          tr.appendChild(tdSec);
          tr.appendChild(tdMod);
          tr.appendChild(tdSize);
          tr.appendChild(tdDelta);
          els.symbolsBody.appendChild(tr);
        }
      }

      function renderStacksTable() {
        els.stacksBody.textContent = '';
        const list = (currentState && currentState.stacks ? currentState.stacks : []).filter((s) => {
          if (!searchQuery) return true;
          return (
            s.name.toLowerCase().includes(searchQuery) ||
            (s.note && s.note.toLowerCase().includes(searchQuery))
          );
        });

        const highRiskCount = list.filter((s) => s.highRisk).length;
        els.tabStacksBtn.textContent =
          highRiskCount > 0 ? '栈水位与静态栈风险 (⚠ ' + highRiskCount + ')' : '栈水位与静态栈风险';

        if (list.length === 0) {
          const tr = document.createElement('tr');
          const td = document.createElement('td');
          td.colSpan = 6;
          td.className = 'empty-state';
          td.textContent = '暂无线程栈或静态栈分析数据';
          tr.appendChild(td);
          els.stacksBody.appendChild(tr);
          return;
        }

        const sourceMap = {
          static: '静态分析',
          runtime: '运行水位',
          combined: '联合评估',
        };

        for (const item of list) {
          const tr = document.createElement('tr');
          if (item.highRisk) tr.className = 'stack-danger';

          const tdName = document.createElement('td');
          tdName.className = 'mono';
          tdName.textContent = item.name;

          const tdSrc = document.createElement('td');
          tdSrc.textContent = sourceMap[item.source] || item.source;

          const tdUsed = document.createElement('td');
          tdUsed.className = 'mono';
          const parts = [];
          if (typeof item.staticBytes === 'number') parts.push('静 ' + item.staticBytes + ' B');
          if (typeof item.runtimeHighWaterBytes === 'number') {
            parts.push('水 ' + item.runtimeHighWaterBytes + ' B');
          }
          tdUsed.textContent = parts.length > 0 ? parts.join(' / ') : item.usedBytes + ' B';

          const tdCap = document.createElement('td');
          tdCap.className = 'mono';
          tdCap.textContent = item.stackSizeBytes + ' B';

          const tdPct = document.createElement('td');
          const rb = document.createElement('span');
          rb.className = 'risk-badge ' + (item.highRisk ? 'high' : 'ok');
          rb.textContent = item.percent.toFixed(1) + '%' + (item.highRisk ? ' ⚠ 高风险' : ' 安全');
          tdPct.appendChild(rb);

          const tdNote = document.createElement('td');
          tdNote.textContent = item.note || (item.highRisk ? '建议扩容 CONFIG_MAIN_STACK_SIZE / 线程栈' : '—');

          tr.appendChild(tdName);
          tr.appendChild(tdSrc);
          tr.appendChild(tdUsed);
          tr.appendChild(tdCap);
          tr.appendChild(tdPct);
          tr.appendChild(tdNote);
          els.stacksBody.appendChild(tr);
        }
      }

      window.addEventListener('message', (event) => {
        const msg = event.data;
        if (!msg || msg.type !== 'state' || !msg.state) return;
        currentState = msg.state;

        els.reanalyzeBtn.disabled = Boolean(currentState.analyzing);
        els.reanalyzeBtn.textContent = currentState.analyzing ? '分析中...' : '重新分析';

        if (currentState.report) {
          const r = currentState.report;
          els.targetBadge.textContent =
            (r.app || 'app') + ' · ' + (r.boardDisplayName || r.board);
        } else {
          els.targetBadge.textContent = '等待分析';
        }

        if (currentState.notice && currentState.notice.text) {
          els.noticeBar.className = 'notice visible ' + (currentState.notice.level || 'info');
          els.noticeBar.textContent = currentState.notice.text;
        } else {
          els.noticeBar.className = 'notice';
          els.noticeBar.textContent = '';
        }

        renderRegions();
        renderTreemap();
        renderSymbolsTable();
        renderStacksTable();
        syncTabs();
      });

      vscode.postMessage({ type: 'ready' });
    })();
  </script>
</body>
</html>`;
  }
}
