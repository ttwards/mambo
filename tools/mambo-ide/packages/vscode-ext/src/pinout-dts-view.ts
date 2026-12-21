// SPDX-License-Identifier: Apache-2.0

import * as vscode from 'vscode';
import type { SupportedBoardId } from './types';

export type PinPeripheralCategory =
  | 'SPI'
  | 'CAN'
  | 'UART'
  | 'I2C'
  | 'TIM'
  | 'ADC'
  | 'GPIO'
  | 'OTHER';

export interface PinoutPackagePinSpec {
  pos: string;
  name: string;
  gpio?: string;
  kind: 'gpio' | 'power' | 'control';
}

export interface PinoutPackageSpec {
  id: string;
  displayName: string;
  kind: 'BGA' | 'LQFP';
  nominalPinCount: number;
  totalPositions: number;
  gpioCount: number;
  rows?: string[];
  cols?: number;
  pinsPerSide?: number;
  pins: PinoutPackagePinSpec[];
}

export interface PinoutPinEntry {
  pin: string;
  port: string;
  pinNumber: number;
  packagePin?: number;
  /** 物理封装焊球位（如 M14）或 LQFP 脚号（如 53） */
  packagePosition?: string;
  peripheral: string;
  signal?: string;
  category: PinPeripheralCategory;
  altFunction?: string;
  deviceLabel?: string;
  status?: 'okay' | 'implicit-okay' | 'disabled';
  conflict?: boolean;
  conflictWith?: string[];
  dtsFile?: string;
  dtsLine?: number;
}

export interface PinoutPeripheralCard {
  id: string;
  name: string;
  category: PinPeripheralCategory;
  targetDevice?: string;
  summary: string;
  params: Array<{ key: string; value: string }>;
  pins: string[];
  dmaSummary?: string;
  status?: 'okay' | 'implicit-okay' | 'disabled' | 'conflict';
  dtsFile?: string;
  dtsLine?: number;
}

export interface PinoutDmaAllocation {
  controller: string;
  stream: string;
  channel?: string;
  peripheral: string;
  direction?: string;
  priority?: string;
  conflict?: boolean;
  dtsFile?: string;
  dtsLine?: number;
}

export interface PinoutConflictItem {
  kind?: 'pin-conflict' | 'dma-conflict';
  pin: string;
  packagePosition?: string;
  peripherals: string[];
  participants?: Array<{
    peripheral: string;
    signal?: string;
    line?: number;
    status?: 'okay' | 'implicit-okay';
  }>;
  reason?: string;
  dtsFile?: string;
  dtsLine?: number;
}

export interface PinoutDtsReport {
  board: SupportedBoardId;
  boardDisplayName?: string;
  mcu: string;
  packageType?: string;
  packageKind?: 'BGA' | 'LQFP';
  packageSpec?: PinoutPackageSpec;
  overlayApplied?: string[];
  dtsPath?: string;
  pins: PinoutPinEntry[];
  peripherals: PinoutPeripheralCard[];
  dmaAllocations: PinoutDmaAllocation[];
  conflicts?: PinoutConflictItem[];
}

export interface PinoutInspectorDeps {
  parsePinout: () => Promise<PinoutDtsReport | undefined>;
  getInitialReport?: () => PinoutDtsReport | undefined;
  openDtsLocation?: (file: string, line: number) => Promise<void>;
}

function makeNonce(): string {
  const chars = 'ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789';
  let out = '';
  for (let i = 0; i < 24; i++) {
    out += chars.charAt(Math.floor(Math.random() * chars.length));
  }
  return out;
}

export function buildPinoutCsp(cspSource: string, nonce: string): string {
  return [
    "default-src 'none'",
    `img-src ${cspSource} data:`,
    `style-src ${cspSource} 'unsafe-inline'`,
    `script-src 'nonce-${nonce}'`,
  ].join('; ');
}

export function detectPinConflicts(report: PinoutDtsReport): PinoutConflictItem[] {
  if (Array.isArray(report.conflicts) && report.conflicts.length > 0) {
    return report.conflicts;
  }
  const byPin = new Map<string, PinoutPinEntry[]>();
  for (const p of report.pins) {
    // 显式 disabled 的外设不占用物理引脚，不参与冲突检测
    if (p.status === 'disabled') continue;
    const key = p.pin.toUpperCase();
    const arr = byPin.get(key) ?? [];
    arr.push(p);
    byPin.set(key, arr);
  }
  const out: PinoutConflictItem[] = [];
  for (const [pin, entries] of byPin.entries()) {
    const flagged = entries.some((e) => e.conflict);
    const uniquePeriphs = Array.from(
      new Set(
        entries.flatMap((e) => [e.peripheral, ...(e.conflictWith ?? [])]).filter(Boolean)
      )
    );
    if (flagged || uniquePeriphs.length > 1) {
      out.push({
        kind: 'pin-conflict',
        pin,
        packagePosition: entries[0]?.packagePosition,
        peripherals: uniquePeriphs,
        participants: entries.map((e) => ({
          peripheral: e.peripheral,
          signal: e.signal,
          line: e.dtsLine,
          status: e.status === 'implicit-okay' ? 'implicit-okay' : 'okay',
        })),
        reason: `启用引脚 ${pin}${entries[0]?.packagePosition ? ` (${entries[0].packagePosition})` : ''} 被多个外设同时占用 (${uniquePeriphs.join(' vs ')})`,
        dtsFile: entries[0]?.dtsFile ?? report.dtsPath,
        dtsLine: entries[0]?.dtsLine,
      });
    }
  }
  return out;
}

/**
 * VS Code Editor Tab：`Mambo: Pinout & Devicetree Inspector` (`mambo.pinoutInspector`)
 * 左侧交互式 SVG LQFP / 端口芯片封装引脚分布图，右侧外设占用详情卡片与 DMA 分配矩阵，支持直跳 zephyr.dts。
 */
export class MamboPinoutInspectorPanel implements vscode.Disposable {
  static readonly viewType = 'mambo.pinoutInspector';

  private panel: vscode.WebviewPanel | undefined;
  private report: PinoutDtsReport | undefined;
  private loading = false;
  private notice: { level: 'info' | 'ok' | 'warn' | 'error'; text: string } | undefined;
  private readonly disposables: vscode.Disposable[] = [];

  constructor(private readonly deps: PinoutInspectorDeps) {
    this.report = deps.getInitialReport?.();
  }

  async openPanel(options?: { autoParse?: boolean }): Promise<void> {
    if (this.panel) {
      this.panel.reveal(vscode.ViewColumn.One, false);
    } else {
      const panel = vscode.window.createWebviewPanel(
        MamboPinoutInspectorPanel.viewType,
        'Mambo: Pinout & DTS Inspector',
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

    if (options?.autoParse || !this.report) {
      await this.refresh();
    } else {
      this.pushState();
    }
  }

  setReport(report: PinoutDtsReport): void {
    this.report = report;
    this.notice = undefined;
    this.pushState();
  }

  getReport(): PinoutDtsReport | undefined {
    return this.report;
  }

  async refresh(): Promise<PinoutDtsReport | undefined> {
    if (this.loading) return this.report;
    this.loading = true;
    this.pushState();
    try {
      const next = await this.deps.parsePinout();
      if (next) {
        this.report = next;
        const conflicts = detectPinConflicts(next);
        const pinConflicts = conflicts.filter((c) => c.kind !== 'dma-conflict').length;
        const dmaConflicts = conflicts.filter((c) => c.kind === 'dma-conflict').length;
        const uniquePins = new Set(next.pins.filter((p) => p.status !== 'disabled').map((p) => p.pin.toUpperCase())).size;
        const pkgLabel = next.packageType ? ` (${next.packageType})` : '';
        const overlaySuffix =
          next.overlayApplied && next.overlayApplied.length > 0
            ? ` · 已实时叠加 ${next.overlayApplied.join(', ')}`
            : '';
        this.notice =
          conflicts.length > 0
            ? {
                level: 'error',
                text: `检测到 ${pinConflicts} 处启用引脚冲突${dmaConflicts > 0 ? ` + ${dmaConflicts} 处 DMA 冲突` : ''}，请检查红色高亮球位/引脚！${overlaySuffix}`,
              }
            : {
                level: 'ok',
                text: `已解析 ${next.mcu}${pkgLabel}：${uniquePins} 个启用引脚，${next.peripherals.length} 个活跃外设，0 冲突${overlaySuffix}`,
              };
      } else {
        this.notice = { level: 'warn', text: '未找到可用的 zephyr.dts，请先执行构建或加载板卡基线。' };
      }
      return next;
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err);
      this.notice = { level: 'error', text: `Devicetree 引脚解析失败：${msg}` };
      return undefined;
    } finally {
      this.loading = false;
      this.pushState();
    }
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
      case 'openDtsLocation': {
        const file =
          typeof msg.file === 'string' && msg.file.trim()
            ? msg.file.trim()
            : this.report?.dtsPath ?? 'zephyr.dts';
        const line = typeof msg.line === 'number' && Number.isFinite(msg.line) ? Math.max(1, msg.line) : 1;
        if (this.deps.openDtsLocation) {
          await this.deps.openDtsLocation(file, line);
        }
        return;
      }
      default:
        return;
    }
  }

  pushState(): void {
    if (!this.panel) return;
    const conflicts = this.report ? detectPinConflicts(this.report) : [];
    void this.panel.webview.postMessage({
      type: 'state',
      state: {
        loading: this.loading,
        notice: this.notice,
        report: this.report,
        conflicts,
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
    const csp = buildPinoutCsp(webview.cspSource, nonce);

    return `<!DOCTYPE html>
<html lang="zh-CN">
<head>
  <meta charset="UTF-8" />
  <meta http-equiv="Content-Security-Policy" content="${csp}" />
  <meta name="viewport" content="width=device-width, initial-scale=1.0" />
  <title>Mambo: Pinout &amp; DTS Inspector</title>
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
      padding: 8px 14px;
      border-bottom: 1px solid var(--vscode-panel-border);
      background: var(--vscode-editorWidget-background, var(--vscode-sideBar-background));
      display: flex;
      flex-direction: column;
      gap: 7px;
      flex-shrink: 0;
    }
    .bar-row {
      display: flex;
      flex-wrap: wrap;
      align-items: center;
      justify-content: space-between;
      gap: 8px;
    }
    .group {
      display: flex;
      flex-wrap: wrap;
      align-items: center;
      gap: 6px;
    }
    .board-badge {
      padding: 2px 9px;
      border-radius: 10px;
      font-size: 11.5px;
      font-weight: 600;
      font-family: var(--mambo-mono-font);
      background: rgba(55, 148, 255, 0.16);
      color: var(--vscode-charts-blue, #3794ff);
      border: 1px solid rgba(55, 148, 255, 0.4);
    }
    .conflict-badge {
      padding: 2px 9px;
      border-radius: 10px;
      font-size: 11.5px;
      font-weight: 600;
    }
    .conflict-badge.ok {
      background: rgba(56, 161, 105, 0.18);
      border: 1px solid rgba(56, 161, 105, 0.55);
      color: var(--vscode-charts-green, #4ec9b0);
    }
    .conflict-badge.err {
      background: rgba(241, 76, 76, 0.2);
      border: 1px solid var(--vscode-errorForeground, #f14c4c);
      color: var(--vscode-errorForeground, #f14c4c);
    }
    button {
      height: 24px;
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
    .cat-chip {
      height: 22px;
      padding: 0 8px;
      border-radius: 11px;
      font-size: 11px;
      border: 1px solid var(--vscode-panel-border);
      background: var(--vscode-editor-background);
      color: var(--vscode-foreground);
    }
    .cat-chip.active {
      background: var(--vscode-button-background);
      color: var(--vscode-button-foreground);
      border-color: var(--vscode-button-background);
      font-weight: 600;
    }
    input[type="text"] {
      height: 24px;
      width: min(210px, 42vw);
      padding: 2px 8px;
      font-size: 12px;
      background: var(--vscode-input-background);
      color: var(--vscode-input-foreground);
      border: 1px solid var(--vscode-input-border, var(--vscode-panel-border));
      border-radius: 3px;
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
    .main-split {
      flex: 1;
      min-height: 0;
      overflow: hidden;
      display: grid;
      grid-template-columns: minmax(0, 1.2fr) minmax(280px, 0.8fr);
    }
    .left-pane {
      min-width: 0;
      min-height: 0;
      height: 100%;
      display: flex;
      flex-direction: column;
      border-right: 1px solid var(--vscode-panel-border);
      overflow: hidden;
      background: var(--vscode-editor-background);
    }
    .pane-subbar {
      padding: 7px 12px;
      border-bottom: 1px solid var(--vscode-panel-border);
      display: flex;
      align-items: center;
      justify-content: space-between;
      gap: 8px;
      font-size: 11.5px;
      flex-shrink: 0;
    }
    .svg-stage {
      flex: 1;
      min-height: 0;
      min-width: 0;
      overflow: auto;
      display: flex;
      align-items: flex-start;
      justify-content: flex-start;
      padding: 12px;
      user-select: none;
    }
    .svg-stage.pannable {
      cursor: grab;
    }
    .svg-stage.dragging {
      cursor: grabbing;
    }
    .chip-svg {
      display: block;
      margin: auto;
      flex-shrink: 0;
    }
    .legend-bar {
      padding: 5px 12px;
      border-bottom: 1px solid var(--vscode-panel-border);
      display: flex;
      flex-wrap: wrap;
      align-items: center;
      justify-content: space-between;
      gap: 8px;
      font-size: 10.5px;
      color: var(--vscode-descriptionForeground, var(--vscode-foreground));
      flex-shrink: 0;
    }
    .legend-items {
      display: flex;
      flex-wrap: wrap;
      align-items: center;
      gap: 10px;
    }
    .legend-item {
      display: inline-flex;
      align-items: center;
      gap: 4px;
    }
    .legend-swatch {
      width: 9px;
      height: 9px;
      border-radius: 50%;
      display: inline-block;
      border: 1px solid rgba(128,128,128,0.45);
    }
    .status-pill {
      padding: 1px 6px;
      border-radius: 9px;
      font-size: 10px;
      font-family: var(--mambo-mono-font);
      border: 1px solid transparent;
    }
    .status-pill.okay {
      background: rgba(56, 161, 105, 0.16);
      color: var(--vscode-charts-green, #4ec9b0);
      border-color: rgba(56, 161, 105, 0.45);
    }
    .status-pill.implicit {
      background: rgba(55, 148, 255, 0.14);
      color: var(--vscode-charts-blue, #3794ff);
      border-color: rgba(55, 148, 255, 0.4);
    }
    .status-pill.conflict {
      background: rgba(241, 76, 76, 0.2);
      color: var(--vscode-errorForeground, #f14c4c);
      border-color: var(--vscode-errorForeground, #f14c4c);
    }
    .pin-node { cursor: pointer; }
    .pin-node:hover .pin-pill { opacity: 0.92; stroke-width: 2; }
    @keyframes conflictRing {
      0% { stroke-opacity: 0.95; stroke-width: 2; }
      50% { stroke-opacity: 0.25; stroke-width: 5; }
      100% { stroke-opacity: 0.95; stroke-width: 2; }
    }
    .pin-conflict-ring {
      animation: conflictRing 1.3s ease-in-out infinite;
    }
    .pin-selection-bar {
      padding: 7px 12px;
      border-top: 1px solid var(--vscode-panel-border);
      background: var(--vscode-editorWidget-background);
      display: flex;
      align-items: center;
      justify-content: space-between;
      gap: 8px;
      font-size: 11.5px;
      flex-shrink: 0;
    }
    .right-pane {
      min-width: 0;
      min-height: 0;
      height: 100%;
      overflow-y: auto;
      padding: 10px 12px;
      background: var(--vscode-sideBar-background, var(--vscode-editor-background));
      display: flex;
      flex-direction: column;
      gap: 10px;
    }
    @media (max-width: 820px) {
      .main-split {
        grid-template-columns: 1fr;
        grid-template-rows: minmax(260px, 55%) 1fr;
      }
      .left-pane {
        border-right: none;
        border-bottom: 1px solid var(--vscode-panel-border);
      }
    }
    .section-title {
      font-size: 11.5px;
      font-weight: 600;
      text-transform: uppercase;
      letter-spacing: 0.04em;
      color: var(--vscode-descriptionForeground, var(--vscode-foreground));
      margin: 2px 0;
    }
    .card {
      border: 1px solid var(--vscode-panel-border);
      border-radius: 5px;
      padding: 9px 10px;
      background: var(--vscode-editor-background);
      transition: border-color 0.18s ease;
    }
    .card.highlighted {
      border-color: var(--vscode-focusBorder, #3794ff);
      box-shadow: 0 0 0 1px var(--vscode-focusBorder, #3794ff);
    }
    .card.conflict-card {
      border-color: var(--vscode-errorForeground, #f14c4c);
      background: rgba(241, 76, 76, 0.1);
    }
    .card-head {
      display: flex;
      align-items: center;
      justify-content: space-between;
      gap: 6px;
      margin-bottom: 5px;
    }
    .card-title {
      font-size: 12.5px;
      font-weight: 600;
      display: flex;
      align-items: center;
      gap: 6px;
    }
    .cat-dot {
      width: 8px;
      height: 8px;
      border-radius: 50%;
      display: inline-block;
      flex-shrink: 0;
    }
    .card-summary {
      font-size: 11.5px;
      color: var(--vscode-descriptionForeground, var(--vscode-foreground));
      margin-bottom: 6px;
    }
    .param-chips {
      display: flex;
      flex-wrap: wrap;
      gap: 5px;
      margin-bottom: 6px;
    }
    .param-chip {
      padding: 1px 6px;
      border-radius: 3px;
      font-size: 10.5px;
      font-family: var(--mambo-mono-font);
      background: rgba(128, 128, 128, 0.16);
    }
    .pin-chip {
      padding: 1px 6px;
      border-radius: 9px;
      font-size: 10.5px;
      font-family: var(--mambo-mono-font);
      border: 1px solid var(--vscode-panel-border);
      cursor: pointer;
    }
    .pin-chip.active {
      background: var(--vscode-button-background);
      color: var(--vscode-button-foreground);
      border-color: var(--vscode-button-background);
    }
    .dma-table {
      width: 100%;
      border-collapse: collapse;
      font-size: 11px;
      font-variant-numeric: tabular-nums;
      background: var(--vscode-editor-background);
      border: 1px solid var(--vscode-panel-border);
      border-radius: 4px;
      overflow: hidden;
    }
    .dma-table th, .dma-table td {
      text-align: left;
      padding: 5px 6px;
      border-bottom: 1px solid var(--vscode-panel-border);
    }
    .dma-table th {
      font-size: 10.5px;
      color: var(--vscode-descriptionForeground, var(--vscode-foreground));
      background: var(--vscode-editorWidget-background);
    }
    .dma-table tr.conflict {
      background: rgba(241, 76, 76, 0.18);
      color: var(--vscode-errorForeground, #f14c4c);
      font-weight: 600;
    }
    .mono { font-family: var(--mambo-mono-font); }
    .port-grid {
      width: 100%;
      display: grid;
      grid-template-columns: repeat(auto-fill, minmax(150px, 1fr));
      gap: 8px;
      align-self: flex-start;
    }
    .port-box {
      border: 1px solid var(--vscode-panel-border);
      border-radius: 5px;
      padding: 7px;
      background: var(--vscode-sideBar-background, var(--vscode-editor-background));
    }
    .port-box h4 {
      margin: 0 0 6px 0;
      font-size: 11.5px;
      font-family: var(--mambo-mono-font);
    }
    .port-pin-row {
      display: flex;
      align-items: center;
      justify-content: space-between;
      gap: 6px;
      padding: 3px 5px;
      margin-bottom: 3px;
      border-radius: 3px;
      font-size: 11px;
      cursor: pointer;
      border-left: 3px solid transparent;
    }
    .port-pin-row:hover { background: var(--vscode-list-hoverBackground); }
    .port-pin-row.selected {
      background: var(--vscode-list-activeSelectionBackground, #094771);
      color: var(--vscode-list-activeSelectionForeground, #ffffff);
    }
  </style>
</head>
<body>
  <div class="toolbar">
    <div class="bar-row">
      <div class="group">
        <span class="board-badge" id="boardBadge">等待解析板卡 DTS</span>
        <span class="conflict-badge ok" id="conflictBadge">0 冲突</span>
      </div>
      <div class="group">
        <input id="searchInput" type="text" placeholder="搜索引脚 / 外设 / 器件 (如 BMI088)" />
        <button id="refreshBtn" class="primary">刷新解析</button>
      </div>
    </div>
    <div class="bar-row">
      <div class="group" id="categoryChips">
        <button class="cat-chip active" data-cat="ALL">全部</button>
        <button class="cat-chip" data-cat="SPI">SPI</button>
        <button class="cat-chip" data-cat="CAN">CAN</button>
        <button class="cat-chip" data-cat="UART">UART</button>
        <button class="cat-chip" data-cat="I2C">I2C</button>
        <button class="cat-chip" data-cat="TIM">TIM</button>
        <button class="cat-chip" data-cat="ADC">ADC</button>
        <button class="cat-chip" data-cat="GPIO">GPIO</button>
      </div>
      <div class="group">
        <button id="modePkgBtn" class="primary">物理封装图</button>
        <button id="modePortBtn">PA..PI 端口图</button>
      </div>
    </div>
  </div>

  <div id="noticeBar" class="notice"></div>

  <div class="main-split">
    <div class="left-pane">
      <div class="pane-subbar">
        <span id="diagramTitle">交互式真实物理芯片封装图</span>
        <div class="group">
          <button id="zoomOutBtn" title="缩小封装图">-</button>
          <span id="zoomLabel" class="mono" style="min-width:38px;text-align:center;">100%</span>
          <button id="zoomInBtn" title="放大封装图">+</button>
          <button id="zoomResetBtn" title="重置缩放">适配</button>
        </div>
      </div>
      <div class="legend-bar">
        <div class="legend-items">
          <span class="legend-item"><span class="legend-swatch" style="background:#3b82f6;"></span>已启用外设 (okay)</span>
          <span class="legend-item"><span class="legend-swatch" style="background:#ef4444;"></span>启用引脚冲突</span>
          <span class="legend-item"><span class="legend-swatch" style="background:rgba(148,163,184,0.22);"></span>空闲 GPIO</span>
          <span class="legend-item"><span class="legend-swatch" style="background:rgba(100,116,139,0.55);"></span>电源 / GND / 控制</span>
        </div>
        <span style="opacity:0.78;">滚轮缩放 · 拖拽平移 · 点击球位定位 DTS</span>
      </div>
      <div class="svg-stage" id="diagramStage"></div>
      <div class="pin-selection-bar" id="pinSelectionBar">
        <span id="selectedPinInfo">点击芯片引脚查看复用功能与设备树定位</span>
        <button id="jumpPinDtsBtn" style="display:none;">跳转 zephyr.dts</button>
      </div>
    </div>

    <aside class="right-pane" id="rightPane">
      <div id="conflictsContainer"></div>
      <div class="section-title">外设占用详情</div>
      <div id="peripheralsContainer"></div>
      <div class="section-title" style="margin-top:6px;">DMA Stream / Channel 分配矩阵</div>
      <div id="dmaContainer"></div>
    </aside>
  </div>

  <script nonce="${nonce}">
    (function () {
      const vscode = acquireVsCodeApi();
      const CAT_COLORS = {
        SPI: '#3b82f6',
        CAN: '#a855f7',
        UART: '#06b6d4',
        I2C: '#10b981',
        TIM: '#f59e0b',
        ADC: '#ec4899',
        GPIO: '#64748b',
        OTHER: '#6b7280',
      };

      const els = {
        boardBadge: document.getElementById('boardBadge'),
        conflictBadge: document.getElementById('conflictBadge'),
        searchInput: document.getElementById('searchInput'),
        refreshBtn: document.getElementById('refreshBtn'),
        categoryChips: document.getElementById('categoryChips'),
        modePkgBtn: document.getElementById('modePkgBtn'),
        modePortBtn: document.getElementById('modePortBtn'),
        zoomOutBtn: document.getElementById('zoomOutBtn'),
        zoomInBtn: document.getElementById('zoomInBtn'),
        zoomResetBtn: document.getElementById('zoomResetBtn'),
        zoomLabel: document.getElementById('zoomLabel'),
        noticeBar: document.getElementById('noticeBar'),
        diagramTitle: document.getElementById('diagramTitle'),
        diagramStage: document.getElementById('diagramStage'),
        selectedPinInfo: document.getElementById('selectedPinInfo'),
        jumpPinDtsBtn: document.getElementById('jumpPinDtsBtn'),
        conflictsContainer: document.getElementById('conflictsContainer'),
        peripheralsContainer: document.getElementById('peripheralsContainer'),
        dmaContainer: document.getElementById('dmaContainer'),
      };

      let currentState = null;
      let activeCategory = 'ALL';
      let searchText = '';
      let layoutMode = 'package';
      let zoomScale = 1;
      let selectedPin = null;
      let selectedPinName = '';
      let selectedPeripheral = '';

      els.refreshBtn.addEventListener('click', () => vscode.postMessage({ type: 'refresh' }));
      els.searchInput.addEventListener('input', () => {
        searchText = els.searchInput.value.trim().toLowerCase();
        renderAll();
      });
      els.categoryChips.querySelectorAll('.cat-chip').forEach((btn) => {
        btn.addEventListener('click', () => {
          activeCategory = btn.dataset.cat || 'ALL';
          els.categoryChips.querySelectorAll('.cat-chip').forEach((b) => {
            b.classList.toggle('active', b === btn);
          });
          renderAll();
        });
      });
      els.modePkgBtn.addEventListener('click', () => {
        layoutMode = 'package';
        els.modePkgBtn.classList.add('primary');
        els.modePortBtn.classList.remove('primary');
        renderDiagram();
      });
      els.modePortBtn.addEventListener('click', () => {
        layoutMode = 'ports';
        els.modePortBtn.classList.add('primary');
        els.modePkgBtn.classList.remove('primary');
        renderDiagram();
      });
      function applySvgZoom(svg) {
        if (!svg) return;
        const baseW = Number(svg.dataset.baseW) || 640;
        const baseH = Number(svg.dataset.baseH) || 640;
        if (zoomScale === 1) {
          svg.style.width = '100%';
          svg.style.height = '100%';
          svg.style.maxWidth = '100%';
          svg.style.maxHeight = '100%';
        } else {
          svg.style.maxWidth = 'none';
          svg.style.maxHeight = 'none';
          svg.style.width = Math.round(baseW * zoomScale) + 'px';
          svg.style.height = Math.round(baseH * zoomScale) + 'px';
        }
      }
      function updateZoom(next, anchorEvent) {
        const prevScale = zoomScale;
        zoomScale = Math.max(0.6, Math.min(3.2, Math.round(next * 100) / 100));
        if (els.zoomLabel) els.zoomLabel.textContent = Math.round(zoomScale * 100) + '%';
        const svg = els.diagramStage.querySelector('svg');
        if (!svg) return;
        const stage = els.diagramStage;
        const rect = stage.getBoundingClientRect ? stage.getBoundingClientRect() : null;
        const prevW = svg.clientWidth || Number(svg.dataset.baseW) || 640;
        const prevH = svg.clientHeight || Number(svg.dataset.baseH) || 640;
        const anchorX = anchorEvent && rect ? anchorEvent.clientX - rect.left : stage.clientWidth / 2;
        const anchorY = anchorEvent && rect ? anchorEvent.clientY - rect.top : stage.clientHeight / 2;
        const ratioX = prevW > 0 ? (stage.scrollLeft + anchorX) / prevW : 0.5;
        const ratioY = prevH > 0 ? (stage.scrollTop + anchorY) / prevH : 0.5;

        applySvgZoom(svg);

        if (zoomScale !== 1 && prevScale !== zoomScale) {
          const nextW = svg.clientWidth || (Number(svg.dataset.baseW) || 640) * zoomScale;
          const nextH = svg.clientHeight || (Number(svg.dataset.baseH) || 640) * zoomScale;
          stage.scrollLeft = Math.max(0, Math.round(ratioX * nextW - anchorX));
          stage.scrollTop = Math.max(0, Math.round(ratioY * nextH - anchorY));
        }
      }
      els.zoomOutBtn.addEventListener('click', () => updateZoom(zoomScale - 0.2));
      els.zoomInBtn.addEventListener('click', () => updateZoom(zoomScale + 0.2));
      els.zoomResetBtn.addEventListener('click', () => updateZoom(1));

      // 画布左键/中键拖拽平移 + 滚轮缩放（物理封装图模式下激活，不干扰端口列表滚动与引脚点击）
      let dragActive = false;
      let dragMoved = false;
      let dragStartX = 0;
      let dragStartY = 0;
      let dragStartScrollLeft = 0;
      let dragStartScrollTop = 0;

      els.diagramStage.addEventListener('mousedown', (ev) => {
        if (ev.button !== 0 && ev.button !== 1) return;
        if (!els.diagramStage.querySelector('svg.chip-svg')) return;
        dragActive = true;
        dragMoved = false;
        dragStartX = ev.clientX;
        dragStartY = ev.clientY;
        dragStartScrollLeft = els.diagramStage.scrollLeft;
        dragStartScrollTop = els.diagramStage.scrollTop;
        els.diagramStage.classList.add('dragging');
        if (ev.button === 1) ev.preventDefault();
      });
      window.addEventListener('mousemove', (ev) => {
        if (!dragActive) return;
        const dx = ev.clientX - dragStartX;
        const dy = ev.clientY - dragStartY;
        if (!dragMoved && Math.hypot(dx, dy) >= 4) {
          dragMoved = true;
        }
        if (dragMoved) {
          els.diagramStage.scrollLeft = dragStartScrollLeft - dx;
          els.diagramStage.scrollTop = dragStartScrollTop - dy;
        }
      });
      window.addEventListener('mouseup', () => {
        if (!dragActive) return;
        dragActive = false;
        els.diagramStage.classList.remove('dragging');
      });
      els.diagramStage.addEventListener(
        'click',
        (ev) => {
          if (dragMoved) {
            ev.stopPropagation();
            ev.preventDefault();
            dragMoved = false;
          }
        },
        true
      );
      els.diagramStage.addEventListener(
        'wheel',
        (ev) => {
          const svg = els.diagramStage.querySelector('svg.chip-svg');
          if (!svg) return;
          ev.preventDefault();
          const delta = ev.deltaY < 0 ? 0.15 : -0.15;
          updateZoom(zoomScale + delta, ev);
        },
        { passive: false }
      );
      els.diagramStage.addEventListener('dblclick', (ev) => {
        if (!els.diagramStage.querySelector('svg.chip-svg')) return;
        if (ev.target && ev.target.closest && ev.target.closest('.pin-node')) return;
        updateZoom(1);
      });
      els.jumpPinDtsBtn.addEventListener('click', () => {
        if (!selectedPin) return;
        vscode.postMessage({
          type: 'openDtsLocation',
          file: selectedPin.dtsFile || (currentState && currentState.report && currentState.report.dtsPath) || 'zephyr.dts',
          line: selectedPin.dtsLine || 1,
        });
      });

      function matchesPin(p) {
        if (activeCategory !== 'ALL' && p.category !== activeCategory) return false;
        if (!searchText) return true;
        return (
          p.pin.toLowerCase().includes(searchText) ||
          (p.packagePosition && p.packagePosition.toLowerCase().includes(searchText)) ||
          p.peripheral.toLowerCase().includes(searchText) ||
          (p.signal && p.signal.toLowerCase().includes(searchText)) ||
          (p.deviceLabel && p.deviceLabel.toLowerCase().includes(searchText))
        );
      }

      function selectPinEntries(pinName, entries, pkgPos, rawLabel) {
        selectedPinName = pinName ? pinName.toUpperCase() : '';
        selectedPin = entries && entries.length > 0 ? entries[0] : {
          pin: pinName || rawLabel || '',
          packagePosition: pkgPos,
          peripheral: '空闲 / 非外设引脚',
          signal: rawLabel && rawLabel !== pinName ? rawLabel : '',
          category: 'OTHER',
        };
        selectedPeripheral = entries && entries.length > 0 ? entries[0].peripheral : '';
        renderSelectionBar(entries || []);
        renderDiagram();
        renderPeripherals();
      }

      function selectPinEntry(pinObj) {
        if (!pinObj) {
          selectPinEntries('', [], undefined, '');
          return;
        }
        const allForPin =
          currentState && currentState.report && Array.isArray(currentState.report.pins)
            ? currentState.report.pins.filter((x) => x.pin.toUpperCase() === pinObj.pin.toUpperCase())
            : [pinObj];
        selectPinEntries(pinObj.pin, allForPin.length > 0 ? allForPin : [pinObj], pinObj.packagePosition, pinObj.pin);
      }

      function renderSelectionBar(entriesOverride) {
        if (!selectedPin) {
          els.selectedPinInfo.textContent = '点击芯片球位/引脚查看复用功能、启用状态与设备树定位';
          els.jumpPinDtsBtn.style.display = 'none';
          return;
        }
        const entries = Array.isArray(entriesOverride)
          ? entriesOverride
          : currentState && currentState.report && selectedPinName
            ? currentState.report.pins.filter((x) => x.pin.toUpperCase() === selectedPinName)
            : [selectedPin];

        const posTag = selectedPin.packagePosition ? ' [' + selectedPin.packagePosition + ']' : '';
        if (entries.length === 0) {
          els.selectedPinInfo.textContent = selectedPin.pin + posTag + ' · 空闲可用 GPIO / 芯片控制电源引脚';
          els.jumpPinDtsBtn.style.display = 'none';
          return;
        }
        if (entries.length > 1) {
          const owners = entries
            .map((e) => e.peripheral + (e.signal ? '.' + e.signal : '') + (e.status === 'implicit-okay' ? ' [默认okay]' : ' [okay]'))
            .join(' vs ');
          els.selectedPinInfo.textContent = '⚠ 冲突 ' + selectedPin.pin + posTag + ' · ' + owners;
        } else {
          const e = entries[0];
          const stTag = e.status === 'implicit-okay' ? '[默认 okay]' : e.status === 'disabled' ? '[disabled]' : '[status="okay"]';
          const desc = [
            e.pin + posTag,
            e.peripheral + (e.signal ? '.' + e.signal : ''),
            stTag,
            e.altFunction || '',
            e.deviceLabel ? '→ ' + e.deviceLabel : '',
          ]
            .filter(Boolean)
            .join(' · ');
          els.selectedPinInfo.textContent = desc;
        }
        const line = entries[0] && entries[0].dtsLine;
        els.jumpPinDtsBtn.style.display = line ? 'inline-block' : 'none';
        if (line) {
          els.jumpPinDtsBtn.textContent = '跳转 zephyr.dts:' + line;
        }
      }

      function buildPinLookupMap(pins) {
        const byPin = new Map();
        for (const p of pins) {
          if (p.status === 'disabled') continue;
          const k = p.pin.toUpperCase();
          if (!byPin.has(k)) byPin.set(k, []);
          byPin.get(k).push(p);
        }
        return byPin;
      }

      function renderBgaSvg(report, pkgSpec, byPin, conflictPinSet, hasActiveFilter) {
        const svgNS = 'http://www.w3.org/2000/svg';
        const svg = document.createElementNS(svgNS, 'svg');
        svg.setAttribute('class', 'chip-svg');

        const rows = Array.isArray(pkgSpec.rows) && pkgSpec.rows.length > 0
          ? pkgSpec.rows
          : Array.from(new Set(pkgSpec.pins.map((p) => p.pos.replace(/[0-9]+$/, '')))).sort();
        const cols = pkgSpec.cols || Math.max(...pkgSpec.pins.map((p) => Number(p.pos.replace(/^[A-Z]+/, '')) || 1));

        const cell = 38;
        const marginLeft = 36;
        const marginTop = 58;
        const marginRight = 20;
        const marginBottom = 26;
        const gridW = cols * cell;
        const gridH = rows.length * cell;
        const totalW = marginLeft + gridW + marginRight;
        const totalH = marginTop + gridH + marginBottom;
        svg.setAttribute('viewBox', '0 0 ' + totalW + ' ' + totalH);
        svg.setAttribute('preserveAspectRatio', 'xMidYMid meet');
        svg.dataset.baseW = String(totalW);
        svg.dataset.baseH = String(totalH);

        // 顶部芯片丝印信息
        const titleTxt = document.createElementNS(svgNS, 'text');
        titleTxt.setAttribute('x', String(marginLeft + gridW / 2));
        titleTxt.setAttribute('y', '20');
        titleTxt.setAttribute('text-anchor', 'middle');
        titleTxt.setAttribute('fill', 'currentColor');
        titleTxt.setAttribute('font-size', '14');
        titleTxt.setAttribute('font-weight', '700');
        titleTxt.textContent = (report.mcu || 'STM32') + ' · ' + pkgSpec.displayName + ' (' + pkgSpec.totalPositions + ' 球 / ' + pkgSpec.gpioCount + ' GPIO)';
        svg.appendChild(titleTxt);

        // BGA 封装底板
        const boardRect = document.createElementNS(svgNS, 'rect');
        boardRect.setAttribute('x', String(marginLeft - 8));
        boardRect.setAttribute('y', String(marginTop - 8));
        boardRect.setAttribute('width', String(gridW + 16));
        boardRect.setAttribute('height', String(gridH + 16));
        boardRect.setAttribute('rx', '12');
        boardRect.setAttribute('fill', 'var(--vscode-editorWidget-background, #1a202c)');
        boardRect.setAttribute('stroke', 'var(--vscode-panel-border, #555)');
        boardRect.setAttribute('stroke-width', '2');
        svg.appendChild(boardRect);

        // A1 角定位金三角
        const a1Tri = document.createElementNS(svgNS, 'polygon');
        const ax = marginLeft - 6;
        const ay = marginTop - 6;
        a1Tri.setAttribute('points', ax + ',' + ay + ' ' + (ax + 16) + ',' + ay + ' ' + ax + ',' + (ay + 16));
        a1Tri.setAttribute('fill', '#f59e0b');
        svg.appendChild(a1Tri);

        // 列号 1..cols
        for (let c = 1; c <= cols; c++) {
          const cx = marginLeft + (c - 0.5) * cell;
          const lbl = document.createElementNS(svgNS, 'text');
          lbl.setAttribute('x', String(cx));
          lbl.setAttribute('y', String(marginTop - 14));
          lbl.setAttribute('text-anchor', 'middle');
          lbl.setAttribute('fill', 'currentColor');
          lbl.setAttribute('opacity', '0.68');
          lbl.setAttribute('font-size', '10.5');
          lbl.setAttribute('font-weight', '600');
          lbl.textContent = String(c);
          svg.appendChild(lbl);
        }

        // 行号 A..R
        const rowIndexMap = new Map();
        rows.forEach((r, idx) => {
          rowIndexMap.set(r, idx);
          const cy = marginTop + (idx + 0.5) * cell + 3.5;
          const lbl = document.createElementNS(svgNS, 'text');
          lbl.setAttribute('x', String(marginLeft - 16));
          lbl.setAttribute('y', String(cy));
          lbl.setAttribute('text-anchor', 'middle');
          lbl.setAttribute('fill', 'currentColor');
          lbl.setAttribute('opacity', '0.68');
          lbl.setAttribute('font-size', '10.5');
          lbl.setAttribute('font-weight', '600');
          lbl.textContent = r;
          svg.appendChild(lbl);
        });

        for (const ball of pkgSpec.pins) {
          const m = ball.pos.match(/^([A-Z]+)([0-9]+)$/i);
          if (!m) continue;
          const rIdx = rowIndexMap.get(m[1].toUpperCase());
          const cIdx = Number(m[2]) - 1;
          if (rIdx === undefined || cIdx < 0) continue;

          const cx = marginLeft + (cIdx + 0.5) * cell;
          const cy = marginTop + (rIdx + 0.5) * cell;
          const gpioKey = ball.gpio ? ball.gpio.toUpperCase() : '';
          const assigned = gpioKey ? byPin.get(gpioKey) || [] : [];
          const isAssigned = assigned.length > 0;
          const isConflict = Boolean(gpioKey && (conflictPinSet.has(gpioKey) || assigned.some((a) => a.conflict) || assigned.length > 1));
          const isSelected = Boolean(selectedPinName && gpioKey && selectedPinName === gpioKey) ||
            Boolean(selectedPin && selectedPin.packagePosition === ball.pos && !gpioKey);

          let matchedFilter = true;
          if (hasActiveFilter) {
            if (isAssigned) {
              matchedFilter = assigned.some(matchesPin);
            } else if (searchText) {
              matchedFilter =
                ball.name.toLowerCase().includes(searchText) ||
                ball.pos.toLowerCase().includes(searchText);
            } else {
              matchedFilter = false;
            }
          }

          const g = document.createElementNS(svgNS, 'g');
          g.setAttribute('class', 'pin-node');
          if (hasActiveFilter && !matchedFilter) {
            g.setAttribute('opacity', '0.22');
          }

          const r = ball.kind === 'gpio' ? 15.5 : 12;
          let fill = 'rgba(100, 116, 139, 0.28)';
          let stroke = 'rgba(148, 163, 184, 0.42)';
          let textFill = 'currentColor';

          if (isConflict) {
            fill = '#ef4444';
            stroke = '#fecaca';
            textFill = '#ffffff';
          } else if (isAssigned) {
            fill = CAT_COLORS[assigned[0].category] || CAT_COLORS.OTHER;
            stroke = 'rgba(255,255,255,0.45)';
            textFill = '#ffffff';
          } else if (ball.kind === 'gpio') {
            fill = 'rgba(148, 163, 184, 0.14)';
            stroke = 'rgba(148, 163, 184, 0.48)';
          } else if (ball.kind === 'power') {
            fill = ball.name.startsWith('VSS') ? 'rgba(51, 65, 85, 0.55)' : 'rgba(234, 179, 8, 0.22)';
            stroke = ball.name.startsWith('VSS') ? 'rgba(100, 116, 139, 0.4)' : 'rgba(234, 179, 8, 0.55)';
          } else {
            fill = 'rgba(168, 85, 247, 0.2)';
            stroke = 'rgba(168, 85, 247, 0.5)';
          }

          if (isConflict) {
            const ring = document.createElementNS(svgNS, 'circle');
            ring.setAttribute('cx', String(cx));
            ring.setAttribute('cy', String(cy));
            ring.setAttribute('r', String(r + 3.5));
            ring.setAttribute('fill', 'none');
            ring.setAttribute('stroke', '#ef4444');
            ring.setAttribute('class', 'pin-conflict-ring');
            g.appendChild(ring);
          }

          const circle = document.createElementNS(svgNS, 'circle');
          circle.setAttribute('class', 'pin-pill');
          circle.setAttribute('cx', String(cx));
          circle.setAttribute('cy', String(cy));
          circle.setAttribute('r', String(r));
          circle.setAttribute('fill', fill);
          circle.setAttribute('stroke', isSelected ? '#ffffff' : stroke);
          circle.setAttribute('stroke-width', isSelected ? '2.5' : '1.1');
          g.appendChild(circle);

          const label = document.createElementNS(svgNS, 'text');
          label.setAttribute('x', String(cx));
          label.setAttribute('y', String(isAssigned ? cy - 1 : cy + 3));
          label.setAttribute('text-anchor', 'middle');
          label.setAttribute('fill', textFill);
          label.setAttribute('font-size', ball.kind === 'gpio' ? '8.5' : '7');
          label.setAttribute('font-weight', isAssigned || isConflict ? '700' : '500');
          label.setAttribute('opacity', isAssigned || isConflict ? '1' : ball.kind === 'gpio' ? '0.72' : '0.6');
          const shortName = ball.kind === 'gpio'
            ? (ball.gpio || ball.name)
            : ball.name.replace(/^VSS.*/, 'GND').replace(/^VDDA/, 'VDDA').replace(/^VDD.*/, 'VDD').slice(0, 5);
          label.textContent = shortName;
          g.appendChild(label);

          if (isAssigned) {
            const sub = document.createElementNS(svgNS, 'text');
            sub.setAttribute('x', String(cx));
            sub.setAttribute('y', String(cy + 8.5));
            sub.setAttribute('text-anchor', 'middle');
            sub.setAttribute('fill', '#ffffff');
            sub.setAttribute('font-size', '6.5');
            sub.setAttribute('font-weight', '600');
            sub.textContent = isConflict ? '⚠冲突' : assigned[0].peripheral.slice(0, 6);
            g.appendChild(sub);
          }

          const title = document.createElementNS(svgNS, 'title');
          if (isAssigned) {
            const owners = assigned
              .map((a) => a.peripheral + (a.signal ? '.' + a.signal : '') + (a.status === 'implicit-okay' ? ' [默认okay]' : ' [okay]'))
              .join(' vs ');
            title.textContent = '球位 ' + ball.pos + ' · ' + ball.name + ' -> ' + owners + (isConflict ? ' [冲突]' : '');
          } else {
            title.textContent = '球位 ' + ball.pos + ' · ' + ball.name + (ball.kind === 'gpio' ? ' (空闲 GPIO)' : ' (' + ball.kind + ')');
          }
          g.appendChild(title);

          g.addEventListener('click', () => {
            selectPinEntries(ball.gpio || ball.name, assigned, ball.pos, ball.name);
          });
          svg.appendChild(g);
        }

        return svg;
      }

      function renderLqfpSvg(report, pkgSpec, byPin, conflictPinSet, hasActiveFilter) {
        const svgNS = 'http://www.w3.org/2000/svg';
        const svg = document.createElementNS(svgNS, 'svg');
        svg.setAttribute('class', 'chip-svg');

        const allPins = pkgSpec.pins;
        const perSide = pkgSpec.pinsPerSide || Math.max(4, Math.ceil(allPins.length / 4));
        const pitch = perSide >= 30 ? 15 : 20;
        const bodySide = Math.max(240, perSide * pitch + 28);
        const padX = 165;
        const padY = 120;
        const totalW = bodySide + padX * 2;
        const totalH = bodySide + padY * 2;
        svg.setAttribute('viewBox', '0 0 ' + totalW + ' ' + totalH);
        svg.setAttribute('preserveAspectRatio', 'xMidYMid meet');
        svg.dataset.baseW = String(totalW);
        svg.dataset.baseH = String(totalH);

        const bodyX = padX;
        const bodyY = padY;

        const body = document.createElementNS(svgNS, 'rect');
        body.setAttribute('x', String(bodyX));
        body.setAttribute('y', String(bodyY));
        body.setAttribute('width', String(bodySide));
        body.setAttribute('height', String(bodySide));
        body.setAttribute('rx', '12');
        body.setAttribute('fill', 'var(--vscode-editorWidget-background, #1e2430)');
        body.setAttribute('stroke', 'var(--vscode-panel-border, #555)');
        body.setAttribute('stroke-width', '2');
        svg.appendChild(body);

        // Pin 1 凹点标记（左上角，逆时针 1..N）
        const notch = document.createElementNS(svgNS, 'circle');
        notch.setAttribute('cx', String(bodyX + 22));
        notch.setAttribute('cy', String(bodyY + 22));
        notch.setAttribute('r', '6');
        notch.setAttribute('fill', '#f59e0b');
        notch.setAttribute('opacity', '0.85');
        svg.appendChild(notch);

        const mcuText = document.createElementNS(svgNS, 'text');
        mcuText.setAttribute('x', String(bodyX + bodySide / 2));
        mcuText.setAttribute('y', String(bodyY + bodySide / 2 - 12));
        mcuText.setAttribute('text-anchor', 'middle');
        mcuText.setAttribute('fill', 'currentColor');
        mcuText.setAttribute('font-size', '18');
        mcuText.setAttribute('font-weight', '700');
        mcuText.textContent = report.mcu || 'STM32';
        svg.appendChild(mcuText);

        const pkgText = document.createElementNS(svgNS, 'text');
        pkgText.setAttribute('x', String(bodyX + bodySide / 2));
        pkgText.setAttribute('y', String(bodyY + bodySide / 2 + 12));
        pkgText.setAttribute('text-anchor', 'middle');
        pkgText.setAttribute('fill', 'currentColor');
        pkgText.setAttribute('opacity', '0.78');
        pkgText.setAttribute('font-size', '12.5');
        pkgText.textContent = pkgSpec.displayName + ' · ' + pkgSpec.totalPositions + ' pins (' + pkgSpec.gpioCount + ' GPIO)';
        svg.appendChild(pkgText);

        const usedText = document.createElementNS(svgNS, 'text');
        usedText.setAttribute('x', String(bodyX + bodySide / 2));
        usedText.setAttribute('y', String(bodyY + bodySide / 2 + 32));
        usedText.setAttribute('text-anchor', 'middle');
        usedText.setAttribute('fill', 'currentColor');
        usedText.setAttribute('opacity', '0.62');
        usedText.setAttribute('font-size', '11');
        usedText.textContent = '已启用 ' + byPin.size + ' GPIO · 空闲 ' + Math.max(0, pkgSpec.gpioCount - byPin.size) + ' GPIO';
        svg.appendChild(usedText);

        allPins.forEach((pinSpec, i) => {
          // 标准 JEDEC LQFP 逆时针顺序：
          // 0=左侧(从上到下), 1=底侧(从左到右), 2=右侧(从下到上), 3=顶侧(从右到左)
          const side = Math.floor(i / perSide) % 4;
          const idxInSide = i % perSide;
          const offset =
            side === 0 || side === 1
              ? 16 + idxInSide * pitch
              : 16 + (perSide - 1 - idxInSide) * pitch;

          const gpioKey = pinSpec.gpio ? pinSpec.gpio.toUpperCase() : '';
          const assigned = gpioKey ? byPin.get(gpioKey) || [] : [];
          const isAssigned = assigned.length > 0;
          const isConflict = Boolean(gpioKey && (conflictPinSet.has(gpioKey) || assigned.some((a) => a.conflict) || assigned.length > 1));
          const isSelected = Boolean(selectedPinName && gpioKey && selectedPinName === gpioKey) ||
            Boolean(selectedPin && selectedPin.packagePosition === pinSpec.pos && !gpioKey);

          let matchedFilter = true;
          if (hasActiveFilter) {
            if (isAssigned) matchedFilter = assigned.some(matchesPin);
            else if (searchText) {
              matchedFilter =
                pinSpec.name.toLowerCase().includes(searchText) ||
                pinSpec.pos.toLowerCase().includes(searchText);
            } else {
              matchedFilter = false;
            }
          }

          let color = 'rgba(148, 163, 184, 0.28)';
          if (isConflict) color = '#ef4444';
          else if (isAssigned) color = CAT_COLORS[assigned[0].category] || CAT_COLORS.OTHER;
          else if (pinSpec.kind === 'power') color = pinSpec.name.startsWith('VSS') ? '#475569' : '#ca8a04';
          else if (pinSpec.kind === 'control') color = '#7c3aed';

          const g = document.createElementNS(svgNS, 'g');
          g.setAttribute('class', 'pin-node');
          if (hasActiveFilter && !matchedFilter) {
            g.setAttribute('opacity', '0.22');
          }

          let px = 0;
          let py = 0;
          let lx = 0;
          let ly = 0;
          let anchor = 'end';
          let pillW = 20;
          let pillH = Math.max(8, pitch - 6);
          let rotate = '';

          if (side === 0) {
            px = bodyX - pillW;
            py = bodyY + offset;
            lx = px - 5;
            ly = py + pillH * 0.78;
            anchor = 'end';
          } else if (side === 2) {
            px = bodyX + bodySide;
            py = bodyY + offset;
            lx = px + pillW + 5;
            ly = py + pillH * 0.78;
            anchor = 'start';
          } else if (side === 1) {
            pillW = Math.max(8, pitch - 6);
            pillH = 20;
            px = bodyX + offset;
            py = bodyY + bodySide;
            lx = px + pillW * 0.75;
            ly = py + pillH + 6;
            anchor = 'start';
            rotate = 'rotate(90 ' + lx + ' ' + ly + ')';
          } else {
            pillW = Math.max(8, pitch - 6);
            pillH = 20;
            px = bodyX + offset;
            py = bodyY - pillH;
            lx = px + pillW * 0.75;
            ly = py - 6;
            anchor = 'start';
            rotate = 'rotate(-90 ' + lx + ' ' + ly + ')';
          }

          if (isConflict) {
            const ring = document.createElementNS(svgNS, 'rect');
            ring.setAttribute('x', String(px - 2.5));
            ring.setAttribute('y', String(py - 2.5));
            ring.setAttribute('width', String(pillW + 5));
            ring.setAttribute('height', String(pillH + 5));
            ring.setAttribute('rx', '3');
            ring.setAttribute('fill', 'none');
            ring.setAttribute('stroke', '#ef4444');
            ring.setAttribute('class', 'pin-conflict-ring');
            g.appendChild(ring);
          }

          const pill = document.createElementNS(svgNS, 'rect');
          pill.setAttribute('class', 'pin-pill');
          pill.setAttribute('x', String(px));
          pill.setAttribute('y', String(py));
          pill.setAttribute('width', String(pillW));
          pill.setAttribute('height', String(pillH));
          pill.setAttribute('rx', '2');
          pill.setAttribute('fill', color);
          pill.setAttribute('stroke', isSelected ? '#ffffff' : 'rgba(0,0,0,0.35)');
          pill.setAttribute('stroke-width', isSelected ? '2' : '0.8');
          g.appendChild(pill);

          const text = document.createElementNS(svgNS, 'text');
          text.setAttribute('x', String(lx));
          text.setAttribute('y', String(ly));
          text.setAttribute('text-anchor', anchor);
          if (rotate) text.setAttribute('transform', rotate);
          text.setAttribute('fill', isConflict ? '#f87171' : 'currentColor');
          text.setAttribute('opacity', isAssigned || isConflict ? '1' : '0.62');
          text.setAttribute('font-size', '9.5');
          text.setAttribute('font-weight', isSelected || isConflict || isAssigned ? '700' : '400');
          const pinLabel = pinSpec.gpio || pinSpec.name;
          const shortLbl = isAssigned
            ? '#' + pinSpec.pos + ' ' + pinLabel + ' ' + (isConflict ? '⚠冲突' : assigned[0].peripheral + (assigned[0].signal ? ':' + assigned[0].signal : ''))
            : '#' + pinSpec.pos + ' ' + pinLabel;
          text.textContent = shortLbl.slice(0, side === 1 || side === 3 ? 16 : 24);
          g.appendChild(text);

          const title = document.createElementNS(svgNS, 'title');
          if (isAssigned) {
            const owners = assigned
              .map((a) => a.peripheral + (a.signal ? '.' + a.signal : '') + (a.status === 'implicit-okay' ? ' [默认okay]' : ' [okay]'))
              .join(' vs ');
            title.textContent = '脚 #' + pinSpec.pos + ' · ' + pinSpec.name + ' -> ' + owners + (isConflict ? ' [冲突]' : '');
          } else {
            title.textContent = '脚 #' + pinSpec.pos + ' · ' + pinSpec.name + (pinSpec.kind === 'gpio' ? ' (空闲 GPIO)' : ' (' + pinSpec.kind + ')');
          }
          g.appendChild(title);

          g.addEventListener('click', () => {
            selectPinEntries(pinSpec.gpio || pinSpec.name, assigned, pinSpec.pos, pinSpec.name);
          });
          svg.appendChild(g);
        });

        return svg;
      }

      function renderPortMatrix(pins) {
        const grid = document.createElement('div');
        grid.className = 'port-grid';
        const byPort = new Map();
        for (const p of pins) {
          const port = (p.port || p.pin.slice(0, 2)).toUpperCase();
          if (!byPort.has(port)) byPort.set(port, []);
          byPort.get(port).push(p);
        }
        const ports = Array.from(byPort.keys()).sort();
        for (const port of ports) {
          const box = document.createElement('div');
          box.className = 'port-box';
          const h4 = document.createElement('h4');
          h4.textContent = 'Port ' + port;
          box.appendChild(h4);

          const list = byPort.get(port).sort((a, b) => a.pinNumber - b.pinNumber);
          for (const p of list) {
            const row = document.createElement('div');
            const isSel = selectedPin && selectedPin.pin === p.pin;
            row.className = 'port-pin-row' + (isSel ? ' selected' : '');
            row.style.borderLeftColor = p.conflict ? '#ef4444' : CAT_COLORS[p.category] || '#6b7280';

            const left = document.createElement('span');
            left.className = 'mono';
            left.textContent = p.pin;
            const right = document.createElement('span');
            right.textContent = p.peripheral + (p.signal ? '.' + p.signal : '');
            row.appendChild(left);
            row.appendChild(right);
            row.addEventListener('click', () => selectPinEntry(p));
            box.appendChild(row);
          }
          grid.appendChild(box);
        }
        return grid;
      }

      function renderDiagram() {
        els.diagramStage.textContent = '';
        const report = currentState && currentState.report;
        if (!report || !Array.isArray(report.pins) || report.pins.length === 0) {
          const msg = document.createElement('div');
          msg.style.opacity = '0.7';
          msg.textContent = '暂无引脚数据，点击「刷新解析」读取板卡 zephyr.dts 引脚复用。';
          els.diagramStage.appendChild(msg);
          return;
        }
        const pkgSpec = report.packageSpec;
        const hasRealPkg = Boolean(pkgSpec && Array.isArray(pkgSpec.pins) && pkgSpec.pins.length > 0);
        if (hasRealPkg) {
          els.modePkgBtn.textContent = pkgSpec.kind === 'BGA'
            ? pkgSpec.displayName + ' 球阵图'
            : pkgSpec.displayName + ' 封装图';
          els.modePkgBtn.disabled = false;
        } else {
          els.modePkgBtn.textContent = '无物理封装表';
          els.modePkgBtn.disabled = true;
        }

        const effectiveMode = layoutMode === 'package' && hasRealPkg ? 'package' : 'ports';
        els.modePkgBtn.classList.toggle('primary', effectiveMode === 'package');
        els.modePortBtn.classList.toggle('primary', effectiveMode === 'ports');

        const byPin = buildPinLookupMap(report.pins);
        const filtered = report.pins.filter(matchesPin);
        const conflictPinSet = new Set(
          ((currentState && currentState.conflicts) || [])
            .filter((c) => c.kind !== 'dma-conflict')
            .map((c) => c.pin.toUpperCase())
        );
        const hasActiveFilter = activeCategory !== 'ALL' || Boolean(searchText);

        if (effectiveMode === 'package' && pkgSpec) {
          els.diagramTitle.textContent =
            (pkgSpec.kind === 'BGA' ? pkgSpec.displayName + ' BGA 焊球分布图' : pkgSpec.displayName + ' 物理封装图') +
            ' (已启用 ' + byPin.size + ' / ' + pkgSpec.gpioCount + ' GPIO · 共 ' + pkgSpec.totalPositions + (pkgSpec.kind === 'BGA' ? ' 球)' : ' 脚)');
          const svg = pkgSpec.kind === 'BGA'
            ? renderBgaSvg(report, pkgSpec, byPin, conflictPinSet, hasActiveFilter)
            : renderLqfpSvg(report, pkgSpec, byPin, conflictPinSet, hasActiveFilter);
          applySvgZoom(svg);
          els.diagramStage.classList.add('pannable');
          els.diagramStage.appendChild(svg);
          return;
        }

        els.diagramStage.classList.remove('pannable');

        els.diagramTitle.textContent =
          'PA..PK 端口引脚矩阵 (' + filtered.length + ' / ' + report.pins.length + ' 条启用分配)' +
          (!hasRealPkg ? ' · 当前芯片无离线物理封装表' : '');
        if (filtered.length === 0) {
          const msg = document.createElement('div');
          msg.style.opacity = '0.7';
          msg.textContent = '当前筛选条件下无匹配引脚';
          els.diagramStage.appendChild(msg);
          return;
        }
        els.diagramStage.appendChild(renderPortMatrix(filtered));
      }

      function renderConflicts() {
        els.conflictsContainer.textContent = '';
        const conflicts = (currentState && currentState.conflicts) || [];
        if (conflicts.length === 0) return;

        const card = document.createElement('div');
        card.className = 'card conflict-card';
        const head = document.createElement('div');
        head.className = 'card-head';
        const pinConflicts = conflicts.filter((c) => c.kind !== 'dma-conflict');
        const dmaConflicts = conflicts.filter((c) => c.kind === 'dma-conflict');
        const title = document.createElement('span');
        title.className = 'card-title';
        title.textContent =
          '⚠ 检测到 ' +
          (pinConflicts.length > 0 ? pinConflicts.length + ' 处启用引脚冲突' : '') +
          (pinConflicts.length > 0 && dmaConflicts.length > 0 ? ' + ' : '') +
          (dmaConflicts.length > 0 ? dmaConflicts.length + ' 处 DMA 冲突' : '');
        head.appendChild(title);
        card.appendChild(head);

        for (const c of conflicts) {
          const row = document.createElement('div');
          row.style.display = 'flex';
          row.style.justifyContent = 'space-between';
          row.style.alignItems = 'center';
          row.style.gap = '6px';
          row.style.marginTop = '4px';
          const txt = document.createElement('span');
          txt.style.fontSize = '11.5px';
          txt.textContent = c.reason || c.pin + ': ' + (c.peripherals || []).join(' vs ');
          row.appendChild(txt);
          if (c.dtsLine) {
            const jump = document.createElement('button');
            jump.textContent = 'L' + c.dtsLine;
            jump.addEventListener('click', () => {
              vscode.postMessage({
                type: 'openDtsLocation',
                file: c.dtsFile || (currentState.report && currentState.report.dtsPath) || 'zephyr.dts',
                line: c.dtsLine,
              });
            });
            row.appendChild(jump);
          }
          card.appendChild(row);
        }
        els.conflictsContainer.appendChild(card);
      }

      function renderPeripherals() {
        els.peripheralsContainer.textContent = '';
        const list =
          currentState && currentState.report && Array.isArray(currentState.report.peripherals)
            ? currentState.report.peripherals
            : [];

        const filtered = list.filter((card) => {
          if (activeCategory !== 'ALL' && card.category !== activeCategory) return false;
          if (!searchText) return true;
          return (
            card.name.toLowerCase().includes(searchText) ||
            (card.targetDevice && card.targetDevice.toLowerCase().includes(searchText)) ||
            card.summary.toLowerCase().includes(searchText) ||
            card.pins.some((p) => p.toLowerCase().includes(searchText))
          );
        });

        if (filtered.length === 0) {
          const empty = document.createElement('div');
          empty.style.opacity = '0.7';
          empty.style.fontSize = '11.5px';
          empty.textContent = '无匹配的外设配置卡片';
          els.peripheralsContainer.appendChild(empty);
          return;
        }

        for (const item of filtered) {
          const card = document.createElement('div');
          const isHl =
            selectedPeripheral &&
            (item.name === selectedPeripheral ||
              (selectedPin && item.pins.includes(selectedPin.pin)));
          card.className =
            'card' +
            (item.status === 'conflict' ? ' conflict-card' : '') +
            (isHl ? ' highlighted' : '');
          card.style.marginBottom = '8px';

          const head = document.createElement('div');
          head.className = 'card-head';

          const title = document.createElement('span');
          title.className = 'card-title';
          const dot = document.createElement('span');
          dot.className = 'cat-dot';
          dot.style.background = CAT_COLORS[item.category] || CAT_COLORS.OTHER;
          const nameSpan = document.createElement('span');
          nameSpan.textContent = item.targetDevice
            ? item.name + ' → ' + item.targetDevice
            : item.name;
          title.appendChild(dot);
          title.appendChild(nameSpan);
          const stPill = document.createElement('span');
          if (item.status === 'conflict') {
            stPill.className = 'status-pill conflict';
            stPill.textContent = '冲突';
          } else if (item.status === 'implicit-okay') {
            stPill.className = 'status-pill implicit';
            stPill.textContent = '默认 okay';
          } else if (item.status === 'disabled') {
            stPill.className = 'status-pill';
            stPill.textContent = 'disabled';
          } else {
            stPill.className = 'status-pill okay';
            stPill.textContent = 'okay';
          }
          title.appendChild(stPill);
          head.appendChild(title);

          if (item.dtsLine) {
            const jumpBtn = document.createElement('button');
            jumpBtn.textContent = 'DTS:' + item.dtsLine;
            jumpBtn.title = '跳转到 zephyr.dts 对应外设节点定义';
            jumpBtn.addEventListener('click', () => {
              vscode.postMessage({
                type: 'openDtsLocation',
                file: item.dtsFile || (currentState.report && currentState.report.dtsPath) || 'zephyr.dts',
                line: item.dtsLine,
              });
            });
            head.appendChild(jumpBtn);
          }

          const summary = document.createElement('div');
          summary.className = 'card-summary';
          summary.textContent = item.summary;

          const paramsWrap = document.createElement('div');
          paramsWrap.className = 'param-chips';
          for (const kv of item.params || []) {
            const chip = document.createElement('span');
            chip.className = 'param-chip';
            chip.textContent = kv.key + ': ' + kv.value;
            paramsWrap.appendChild(chip);
          }
          if (item.dmaSummary) {
            const dChip = document.createElement('span');
            dChip.className = 'param-chip';
            dChip.textContent = 'DMA: ' + item.dmaSummary;
            paramsWrap.appendChild(dChip);
          }

          const pinsWrap = document.createElement('div');
          pinsWrap.className = 'param-chips';
          for (const pinName of item.pins || []) {
            const pChip = document.createElement('span');
            pChip.className = 'pin-chip' + (selectedPin && selectedPin.pin === pinName ? ' active' : '');
            pChip.textContent = pinName;
            pChip.addEventListener('click', () => {
              const found =
                currentState.report &&
                currentState.report.pins.find((x) => x.pin === pinName);
              if (found) selectPinEntry(found);
            });
            pinsWrap.appendChild(pChip);
          }

          card.appendChild(head);
          card.appendChild(summary);
          if (paramsWrap.childNodes.length > 0) card.appendChild(paramsWrap);
          if (pinsWrap.childNodes.length > 0) card.appendChild(pinsWrap);
          els.peripheralsContainer.appendChild(card);
        }
      }

      function renderDmaMatrix() {
        els.dmaContainer.textContent = '';
        const list =
          currentState && currentState.report && Array.isArray(currentState.report.dmaAllocations)
            ? currentState.report.dmaAllocations
            : [];
        if (list.length === 0) {
          const empty = document.createElement('div');
          empty.style.opacity = '0.7';
          empty.style.fontSize = '11.5px';
          empty.textContent = '当前未分配 DMA 通道';
          els.dmaContainer.appendChild(empty);
          return;
        }

        const table = document.createElement('table');
        table.className = 'dma-table';
        const thead = document.createElement('thead');
        const htr = document.createElement('tr');
        ['控制器', 'Stream / Ch', '外设', '方向'].forEach((h) => {
          const th = document.createElement('th');
          th.textContent = h;
          htr.appendChild(th);
        });
        thead.appendChild(htr);
        table.appendChild(thead);

        const tbody = document.createElement('tbody');
        for (const row of list) {
          const tr = document.createElement('tr');
          if (row.conflict) tr.className = 'conflict';
          const c1 = document.createElement('td');
          c1.className = 'mono';
          c1.textContent = row.controller;
          const c2 = document.createElement('td');
          c2.className = 'mono';
          c2.textContent = row.stream + (row.channel ? ' / ' + row.channel : '');
          const c3 = document.createElement('td');
          c3.className = 'mono';
          c3.textContent = row.peripheral + (row.conflict ? ' ⚠' : '');
          const c4 = document.createElement('td');
          c4.textContent = row.direction || '—';
          tr.appendChild(c1);
          tr.appendChild(c2);
          tr.appendChild(c3);
          tr.appendChild(c4);
          tbody.appendChild(tr);
        }
        table.appendChild(tbody);
        els.dmaContainer.appendChild(table);
      }

      function renderAll() {
        renderDiagram();
        renderConflicts();
        renderPeripherals();
        renderDmaMatrix();
        renderSelectionBar();
      }

      window.addEventListener('message', (event) => {
        const msg = event.data;
        if (!msg || msg.type !== 'state' || !msg.state) return;
        currentState = msg.state;

        els.refreshBtn.disabled = Boolean(currentState.loading);
        els.refreshBtn.textContent = currentState.loading ? '解析中...' : '刷新解析';

        if (currentState.report) {
          const r = currentState.report;
          const pkgPart = r.packageType ? ' · ' + r.packageType : '';
          els.boardBadge.textContent = (r.boardDisplayName || r.board) + ' · ' + r.mcu + pkgPart;
        }

        const allConflicts = currentState.conflicts || [];
        const pinC = allConflicts.filter((c) => c.kind !== 'dma-conflict').length;
        const dmaC = allConflicts.filter((c) => c.kind === 'dma-conflict').length;
        els.conflictBadge.className = 'conflict-badge ' + (allConflicts.length > 0 ? 'err' : 'ok');
        if (allConflicts.length === 0) {
          els.conflictBadge.textContent = '0 冲突 ✓';
        } else {
          const parts = [];
          if (pinC > 0) parts.push(pinC + ' 引脚冲突');
          if (dmaC > 0) parts.push(dmaC + ' DMA 冲突');
          els.conflictBadge.textContent = parts.join(' · ') + ' ⚠';
        }

        if (currentState.notice && currentState.notice.text) {
          els.noticeBar.className = 'notice visible ' + (currentState.notice.level || 'info');
          els.noticeBar.textContent = currentState.notice.text;
        } else {
          els.noticeBar.className = 'notice';
          els.noticeBar.textContent = '';
        }

        renderAll();
      });

      vscode.postMessage({ type: 'ready' });
    })();
  </script>
</body>
</html>`;
  }
}
