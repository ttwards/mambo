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

export interface PinoutPinEntry {
  pin: string;
  port: string;
  pinNumber: number;
  packagePin?: number;
  peripheral: string;
  signal?: string;
  category: PinPeripheralCategory;
  altFunction?: string;
  deviceLabel?: string;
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
  status?: 'okay' | 'disabled' | 'conflict';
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
  pin: string;
  peripherals: string[];
  reason?: string;
  dtsFile?: string;
  dtsLine?: number;
}

export interface PinoutDtsReport {
  board: SupportedBoardId;
  boardDisplayName?: string;
  mcu: string;
  packageType?: string;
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
        pin,
        peripherals: uniquePeriphs,
        reason: `引脚 ${pin} 被多个外设同时占用 (${uniquePeriphs.join(' vs ')})`,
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
        this.notice =
          conflicts.length > 0
            ? { level: 'error', text: `检测到 ${conflicts.length} 处引脚/外设复用冲突，请检查高亮引脚！` }
            : {
                level: 'ok',
                text: `已解析 ${next.mcu}：${next.pins.length} 个已分配引脚，${next.peripherals.length} 个活跃外设，0 冲突`,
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
      width: 210px;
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
      display: grid;
      grid-template-columns: minmax(420px, 1.15fr) minmax(340px, 0.85fr);
    }
    .left-pane {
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
      overflow: auto;
      display: flex;
      align-items: center;
      justify-content: center;
      padding: 12px;
    }
    .chip-svg {
      width: 100%;
      max-width: 680px;
      height: auto;
      max-height: 100%;
      display: block;
    }
    .pin-node { cursor: pointer; }
    .pin-node:hover .pin-pill { opacity: 0.9; stroke-width: 2; }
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
      overflow-y: auto;
      padding: 10px 12px;
      background: var(--vscode-sideBar-background, var(--vscode-editor-background));
      display: flex;
      flex-direction: column;
      gap: 10px;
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
        <button id="modeLqfpBtn" class="primary">LQFP 封装图</button>
        <button id="modePortBtn">PA..PI 端口图</button>
      </div>
    </div>
  </div>

  <div id="noticeBar" class="notice"></div>

  <div class="main-split">
    <div class="left-pane">
      <div class="pane-subbar">
        <span id="diagramTitle">交互式芯片引脚封装分布图</span>
        <span style="opacity:0.75;">点击任意引脚定位右侧外设与 DTS 行</span>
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
        modeLqfpBtn: document.getElementById('modeLqfpBtn'),
        modePortBtn: document.getElementById('modePortBtn'),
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
      let layoutMode = 'lqfp';
      let selectedPin = null;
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
      els.modeLqfpBtn.addEventListener('click', () => {
        layoutMode = 'lqfp';
        els.modeLqfpBtn.classList.add('primary');
        els.modePortBtn.classList.remove('primary');
        renderDiagram();
      });
      els.modePortBtn.addEventListener('click', () => {
        layoutMode = 'ports';
        els.modePortBtn.classList.add('primary');
        els.modeLqfpBtn.classList.remove('primary');
        renderDiagram();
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
          p.peripheral.toLowerCase().includes(searchText) ||
          (p.signal && p.signal.toLowerCase().includes(searchText)) ||
          (p.deviceLabel && p.deviceLabel.toLowerCase().includes(searchText))
        );
      }

      function selectPinEntry(pinObj) {
        selectedPin = pinObj;
        selectedPeripheral = pinObj ? pinObj.peripheral : '';
        renderSelectionBar();
        renderDiagram();
        renderPeripherals();
      }

      function renderSelectionBar() {
        if (!selectedPin) {
          els.selectedPinInfo.textContent = '点击芯片引脚查看复用功能与设备树定位';
          els.jumpPinDtsBtn.style.display = 'none';
          return;
        }
        const desc = [
          selectedPin.pin,
          selectedPin.peripheral + (selectedPin.signal ? '.' + selectedPin.signal : ''),
          selectedPin.altFunction || '',
          selectedPin.deviceLabel ? '→ ' + selectedPin.deviceLabel : '',
          selectedPin.conflict ? '⚠ 引脚冲突' : '',
        ]
          .filter(Boolean)
          .join(' · ');
        els.selectedPinInfo.textContent = desc;
        els.jumpPinDtsBtn.style.display = selectedPin.dtsLine ? 'inline-block' : 'none';
        if (selectedPin.dtsLine) {
          els.jumpPinDtsBtn.textContent = '跳转 zephyr.dts:' + selectedPin.dtsLine;
        }
      }

      function renderLqfpSvg(report, pins) {
        const svgNS = 'http://www.w3.org/2000/svg';
        const svg = document.createElementNS(svgNS, 'svg');
        svg.setAttribute('class', 'chip-svg');

        const perSide = Math.max(4, Math.ceil(pins.length / 4));
        const pitch = 28;
        const bodySide = Math.max(180, perSide * pitch + 24);
        const padX = 165;
        const padY = 95;
        const totalW = bodySide + padX * 2;
        const totalH = bodySide + padY * 2;
        svg.setAttribute('viewBox', '0 0 ' + totalW + ' ' + totalH);

        const bodyX = padX;
        const bodyY = padY;

        // 芯片本体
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

        // Pin 1 凹点标记
        const notch = document.createElementNS(svgNS, 'circle');
        notch.setAttribute('cx', String(bodyX + 20));
        notch.setAttribute('cy', String(bodyY + 20));
        notch.setAttribute('r', '5');
        notch.setAttribute('fill', 'var(--vscode-charts-blue, #3794ff)');
        notch.setAttribute('opacity', '0.75');
        svg.appendChild(notch);

        // 丝印型号
        const mcuText = document.createElementNS(svgNS, 'text');
        mcuText.setAttribute('x', String(bodyX + bodySide / 2));
        mcuText.setAttribute('y', String(bodyY + bodySide / 2 - 8));
        mcuText.setAttribute('text-anchor', 'middle');
        mcuText.setAttribute('fill', 'currentColor');
        mcuText.setAttribute('font-size', '15');
        mcuText.setAttribute('font-weight', '700');
        mcuText.textContent = report.mcu || 'STM32';
        svg.appendChild(mcuText);

        const pkgText = document.createElementNS(svgNS, 'text');
        pkgText.setAttribute('x', String(bodyX + bodySide / 2));
        pkgText.setAttribute('y', String(bodyY + bodySide / 2 + 12));
        pkgText.setAttribute('text-anchor', 'middle');
        pkgText.setAttribute('fill', 'currentColor');
        pkgText.setAttribute('opacity', '0.7');
        pkgText.setAttribute('font-size', '11');
        pkgText.textContent = (report.packageType || 'LQFP') + ' · ' + pins.length + ' pins';
        svg.appendChild(pkgText);

        const conflictSet = new Set(
          (currentState && currentState.conflicts ? currentState.conflicts : []).map((c) => c.pin.toUpperCase())
        );

        pins.forEach((p, i) => {
          const side = Math.floor(i / perSide) % 4; // 0:left, 1:bottom, 2:right, 3:top
          const idxInSide = i % perSide;
          const offset = 18 + idxInSide * pitch;
          const isConflict = Boolean(p.conflict || conflictSet.has(p.pin.toUpperCase()));
          const color = isConflict ? '#ef4444' : CAT_COLORS[p.category] || CAT_COLORS.OTHER;
          const isSelected = selectedPin && selectedPin.pin === p.pin;

          const g = document.createElementNS(svgNS, 'g');
          g.setAttribute('class', 'pin-node');

          let px = 0;
          let py = 0;
          let lx = 0;
          let ly = 0;
          let anchor = 'end';
          let pillW = 22;
          let pillH = 12;

          if (side === 0) {
            px = bodyX - pillW;
            py = bodyY + offset;
            lx = px - 7;
            ly = py + 9;
            anchor = 'end';
          } else if (side === 2) {
            px = bodyX + bodySide;
            py = bodyY + offset;
            lx = px + pillW + 7;
            ly = py + 9;
            anchor = 'start';
          } else if (side === 1) {
            pillW = 12;
            pillH = 22;
            px = bodyX + offset;
            py = bodyY + bodySide;
            lx = px + 6;
            ly = py + pillH + 14;
            anchor = 'middle';
          } else {
            pillW = 12;
            pillH = 22;
            px = bodyX + offset;
            py = bodyY - pillH;
            lx = px + 6;
            ly = py - 8;
            anchor = 'middle';
          }

          if (isConflict) {
            const ring = document.createElementNS(svgNS, 'rect');
            ring.setAttribute('x', String(px - 3));
            ring.setAttribute('y', String(py - 3));
            ring.setAttribute('width', String(pillW + 6));
            ring.setAttribute('height', String(pillH + 6));
            ring.setAttribute('rx', '4');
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
          pill.setAttribute('stroke-width', isSelected ? '2.2' : '1');
          g.appendChild(pill);

          const text = document.createElementNS(svgNS, 'text');
          text.setAttribute('x', String(lx));
          text.setAttribute('y', String(ly));
          text.setAttribute('text-anchor', anchor);
          text.setAttribute('fill', isConflict ? '#f87171' : 'currentColor');
          text.setAttribute('font-size', '10.5');
          text.setAttribute('font-weight', isSelected || isConflict ? '700' : '500');
          const shortLbl = p.pin + ' ' + p.peripheral + (p.signal ? ':' + p.signal : '');
          text.textContent = side === 1 || side === 3 ? p.pin : shortLbl.slice(0, 22);
          g.appendChild(text);

          const title = document.createElementNS(svgNS, 'title');
          title.textContent =
            p.pin +
            ' -> ' +
            p.peripheral +
            (p.signal ? '.' + p.signal : '') +
            (p.deviceLabel ? ' (' + p.deviceLabel + ')' : '') +
            (isConflict ? ' [冲突]' : '');
          g.appendChild(title);

          g.addEventListener('click', () => selectPinEntry(p));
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
        const filtered = report.pins.filter(matchesPin);
        els.diagramTitle.textContent =
          (layoutMode === 'lqfp' ? 'LQFP 芯片封装分布图' : 'PA..PI 端口引脚矩阵') +
          ' (' +
          filtered.length +
          ' / ' +
          report.pins.length +
          ' 引脚)';

        if (filtered.length === 0) {
          const msg = document.createElement('div');
          msg.style.opacity = '0.7';
          msg.textContent = '当前筛选条件下无匹配引脚';
          els.diagramStage.appendChild(msg);
          return;
        }

        if (layoutMode === 'lqfp') {
          els.diagramStage.appendChild(renderLqfpSvg(report, filtered));
        } else {
          els.diagramStage.appendChild(renderPortMatrix(filtered));
        }
      }

      function renderConflicts() {
        els.conflictsContainer.textContent = '';
        const conflicts = (currentState && currentState.conflicts) || [];
        if (conflicts.length === 0) return;

        const card = document.createElement('div');
        card.className = 'card conflict-card';
        const head = document.createElement('div');
        head.className = 'card-head';
        const title = document.createElement('span');
        title.className = 'card-title';
        title.textContent = '⚠ 检测到 ' + conflicts.length + ' 处引脚复用冲突';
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
          els.boardBadge.textContent = (r.boardDisplayName || r.board) + ' · ' + r.mcu;
        }

        const cCount = (currentState.conflicts || []).length;
        els.conflictBadge.className = 'conflict-badge ' + (cCount > 0 ? 'err' : 'ok');
        els.conflictBadge.textContent = cCount > 0 ? cCount + ' 冲突 ⚠' : '0 冲突 ✓';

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
