// SPDX-License-Identifier: Apache-2.0

import * as vscode from 'vscode';
import {
  applyFieldValue,
  extractFieldValue,
  findEnumeratedValue,
  formatBitRange,
  formatFieldValue,
  formatRegisterValue,
  parseSvd,
  parseSvdNumber,
  type SvdDevice,
  type SvdField,
  type SvdPeripheral,
  type SvdRegister,
  type SvdValueFormat,
} from '../../core/src/svd-parser.ts';
import type { SupportedBoardId } from './types';

export interface SvdPeripheralHostCallbacks {
  getBoard(): SupportedBoardId;
  loadSvdText(board: SupportedBoardId): Promise<string | null>;
  /** 优先走当前活跃 Debug Session 读内存；未调试时可选走 SWD 实时读 */
  readMemoryU32(address: number): Promise<number | null>;
  readMemoryBlock?(address: number, length: number): Promise<Uint8Array | null>;
  /** 写寄存器（由宿主执行 Level 2 安全门禁检查） */
  writeMemoryU32(address: number, value: number, label: string): Promise<boolean>;
}

export interface SvdPeripheralNode {
  readonly kind: 'peripheral';
  readonly peripheral: SvdPeripheral;
}

export interface SvdRegisterNode {
  readonly kind: 'register';
  readonly peripheral: SvdPeripheral;
  readonly register: SvdRegister;
}

export interface SvdFieldNode {
  readonly kind: 'field';
  readonly peripheral: SvdPeripheral;
  readonly register: SvdRegister;
  readonly field: SvdField;
}

export interface SvdInfoNode {
  readonly kind: 'info';
  readonly id: string;
  readonly label: string;
  readonly description?: string;
  readonly tooltip?: string;
  readonly icon?: string;
}

export type SvdTreeNode = SvdPeripheralNode | SvdRegisterNode | SvdFieldNode | SvdInfoNode;

const DEFAULT_PINNED_PERIPHERALS: readonly string[] = [
  'SPI1',
  'GPIOA',
  'GPIOB',
  'PWR',
  'RCC',
  'TIM1',
  'CAN1',
  'FDCAN1',
];

const FORMAT_CYCLE: readonly SvdValueFormat[] = ['hex', 'bin', 'dec'];
const MAX_BLOCK_READ_BYTES = 256;

interface MemoryReadBlock {
  startAddress: number;
  length: number;
  addresses: number[];
}

function isWriteOnlyAccess(access: string): boolean {
  const lower = access.trim().toLowerCase();
  return lower === 'write-only' || lower === 'wo';
}

function isReadOnlyAccess(access: string): boolean {
  const lower = access.trim().toLowerCase();
  return lower === 'read-only' || lower === 'ro';
}

function formatHexAddress(address: number): string {
  return `0x${(address >>> 0).toString(16).toUpperCase().padStart(8, '0')}`;
}

function formatHexOffset(offset: number): string {
  const hex = (offset >>> 0).toString(16).toUpperCase();
  return `+0x${hex.length < 2 ? hex.padStart(2, '0') : hex}`;
}

function maskBySizeBits(value: number, sizeBits: number): number {
  const bits = Math.max(1, Math.min(32, sizeBits));
  const mask = bits >= 32 ? 0xffffffff : ((1 << bits) - 1) >>> 0;
  return ((value >>> 0) & mask) >>> 0;
}

function registerCacheKey(peripheral: SvdPeripheral, register: SvdRegister): string {
  return `${peripheral.name}.${register.name}@${register.addressOffset}`;
}

/**
 * 将外设内严格连续的 32-bit 对齐可读寄存器地址合并为块读取计划。
 * - 自动排除 `write-only` 寄存器，避免硬件 BusFault 或误触发副作用
 * - 不跨越地址空洞（未定义保留偏移或被排除的只写寄存器），保证总线访问安全
 */
function buildReadableReadBlocks(registers: readonly SvdRegister[]): MemoryReadBlock[] {
  const addrSet = new Set<number>();
  for (const reg of registers) {
    if (isWriteOnlyAccess(reg.access)) continue;
    addrSet.add(reg.address);
  }
  const sorted = Array.from(addrSet).sort((a, b) => a - b);
  const blocks: MemoryReadBlock[] = [];

  for (const addr of sorted) {
    const aligned = (addr & 3) === 0;
    const prev = blocks[blocks.length - 1];
    if (
      aligned &&
      prev &&
      (prev.startAddress & 3) === 0 &&
      addr === prev.startAddress + prev.length &&
      prev.length + 4 <= MAX_BLOCK_READ_BYTES
    ) {
      prev.length += 4;
      prev.addresses.push(addr);
    } else {
      blocks.push({
        startAddress: addr,
        length: 4,
        addresses: [addr],
      });
    }
  }
  return blocks;
}

/**
 * VS Code 原生 Run & Debug 外设寄存器树视图提供者 (`mambo.peripherals`)。
 *
 * 三层结构：
 * 1. 外设节点（置顶 `★`、过滤搜索、展开自动批量块读）
 * 2. 寄存器节点（变更 `●` 蓝点高亮与 `was 0x...` 对比、完整 Markdown Tooltip）
 * 3. 位域节点（`[msb:lsb]` 范围、多进制与枚举名称解码、QuickPick/InputBox 写回）
 */
export class SvdPeripheralViewProvider
  implements vscode.TreeDataProvider<SvdTreeNode>, vscode.Disposable
{
  static readonly viewType = 'mambo.peripherals';

  private readonly callbacks: SvdPeripheralHostCallbacks;
  private readonly _onDidChangeTreeData = new vscode.EventEmitter<
    SvdTreeNode | undefined | void
  >();
  readonly onDidChangeTreeData: vscode.Event<SvdTreeNode | undefined | void> =
    this._onDidChangeTreeData.event;

  private device: SvdDevice | null = null;
  private loadedBoard: SupportedBoardId | null = null;
  private loadError: string | null = null;
  private filterText = '';
  private valueFormat: SvdValueFormat = 'hex';
  private userCustomizedPins = false;
  private debugActive = false;

  private readonly pinnedPeripherals = new Set<string>();
  private readonly expandedPeripherals = new Set<string>();
  private readonly regValues = new Map<string, number>();
  private readonly prevRegValues = new Map<string, number>();
  private readonly changedRegs = new Set<string>();
  private readonly peripheralReadInFlight = new Map<string, Promise<void>>();

  private treeView: vscode.TreeView<SvdTreeNode> | null = null;
  private readonly disposables: vscode.Disposable[] = [];

  constructor(callbacks: SvdPeripheralHostCallbacks) {
    this.callbacks = callbacks;
  }

  /**
   * 可选：绑定 `vscode.window.createTreeView` 返回实例，
   * 用于追踪节点折叠/展开并自动更新视图标题副描述（板卡/格式/过滤词）。
   */
  bindTreeView(treeView: vscode.TreeView<SvdTreeNode>): vscode.Disposable {
    this.treeView = treeView;
    this.updateViewDescription();
    const d1 = treeView.onDidExpandElement((ev) => {
      if (ev.element.kind === 'peripheral') {
        this.expandedPeripherals.add(ev.element.peripheral.name);
      }
    });
    const d2 = treeView.onDidCollapseElement((ev) => {
      if (ev.element.kind === 'peripheral') {
        this.expandedPeripherals.delete(ev.element.peripheral.name);
      }
    });
    const combined = vscode.Disposable.from(d1, d2);
    this.disposables.push(combined);
    return combined;
  }

  getDevice(): SvdDevice | null {
    return this.device;
  }

  getFormat(): SvdValueFormat {
    return this.valueFormat;
  }

  setFormat(format: SvdValueFormat): void {
    if (this.valueFormat === format) return;
    this.valueFormat = format;
    this.updateViewDescription();
    this._onDidChangeTreeData.fire();
  }

  getFilter(): string {
    return this.filterText;
  }

  getExpandedPeripherals(): string[] {
    return Array.from(this.expandedPeripherals);
  }

  /**
   * 同步 Web GDB 调试会话生命周期：
   * - 退出调试时立即清空所有寄存器/位域缓存值与变化高亮，避免显示已过期的硬件状态；
   * - 非调试态下视图作为离线芯片寄存器速查手册，绝不私自打开 USB 探针。
   */
  setDebugSessionActive(active: boolean): void {
    this.debugActive = active;
    if (!active) {
      this.clearLiveValues();
    } else {
      this.updateViewDescription();
      this._onDidChangeTreeData.fire();
    }
  }

  clearLiveValues(): void {
    this.regValues.clear();
    this.prevRegValues.clear();
    this.changedRegs.clear();
    this.peripheralReadInFlight.clear();
    this.updateViewDescription();
    this._onDidChangeTreeData.fire();
  }

  /**
   * 按外设名 / 分组 / 描述过滤外设列表（传入空字符串清除过滤）。
   */
  filterPeripherals(query: string): void {
    this.filterText = query.trim();
    this.updateViewDescription();
    this._onDidChangeTreeData.fire();
  }

  /**
   * 加载并解析指定开发板的 CMSIS-SVD 定义。
   */
  async loadForBoard(board: SupportedBoardId): Promise<void> {
    this.loadedBoard = board;
    this.loadError = null;
    this.regValues.clear();
    this.prevRegValues.clear();
    this.changedRegs.clear();
    this.expandedPeripherals.clear();
    this.peripheralReadInFlight.clear();

    try {
      const svdText = await this.callbacks.loadSvdText(board);
      if (!svdText) {
        this.device = null;
        this.loadError = `未找到开发板 ${board} 的 CMSIS-SVD 文件`;
        this.updateViewDescription();
        this._onDidChangeTreeData.fire();
        return;
      }

      const parsed = parseSvd(svdText);
      this.device = parsed;
      this.applyDefaultPinsIfUnset(parsed);
      this.updateViewDescription();
      this._onDidChangeTreeData.fire();
    } catch (err) {
      this.device = null;
      this.loadError = err instanceof Error ? err.message : String(err);
      this.updateViewDescription();
      this._onDidChangeTreeData.fire();
    }
  }

  /**
   * 批量刷新当前所有已展开外设的寄存器值（供 Debug 每次停核 / 单步自动调用）。
   */
  async refreshAllExpanded(): Promise<void> {
    if (!this.debugActive) {
      return;
    }
    const currentBoard = this.callbacks.getBoard();
    if (!this.device || this.loadedBoard !== currentBoard) {
      await this.loadForBoard(currentBoard);
    }
    if (!this.device || this.expandedPeripherals.size === 0) {
      return;
    }

    const periphByName = new Map<string, SvdPeripheral>();
    for (const p of this.device.peripherals) {
      periphByName.set(p.name, p);
    }

    for (const name of this.expandedPeripherals) {
      const periph = periphByName.get(name);
      if (!periph) continue;
      await this.readPeripheralRegisters(periph);
    }

    this._onDidChangeTreeData.fire();
  }

  /**
   * 刷新指定树节点；省略参数时刷新全部已展开外设（若尚未加载 SVD 则自动加载）。
   */
  async refreshNode(node?: SvdTreeNode): Promise<void> {
    if (!this.debugActive) {
      const currentBoard = this.callbacks.getBoard();
      if (!this.device || this.loadedBoard !== currentBoard) {
        await this.loadForBoard(currentBoard);
      } else {
        this.clearLiveValues();
      }
      vscode.window.setStatusBarMessage(
        'Mambo Peripherals (SVD): 当前未在调试中，启动 Web GDB (F5) 暂停后将自动实时读取硬件寄存器',
        5000
      );
      return;
    }

    if (!node || node.kind === 'info') {
      const currentBoard = this.callbacks.getBoard();
      if (!this.device || this.loadedBoard !== currentBoard) {
        await this.loadForBoard(currentBoard);
        return;
      }
      if (this.expandedPeripherals.size > 0) {
        await this.refreshAllExpanded();
      } else {
        this._onDidChangeTreeData.fire();
      }
      return;
    }

    if (node.kind === 'peripheral') {
      this.expandedPeripherals.add(node.peripheral.name);
      await this.readPeripheralRegisters(node.peripheral);
      this._onDidChangeTreeData.fire(node);
      return;
    }

    if (node.kind === 'register') {
      await this.readSingleRegister(node.peripheral, node.register);
      this._onDidChangeTreeData.fire(node);
      return;
    }

    // field 节点：刷新其所属寄存器并重绘整棵父寄存器子树
    await this.readSingleRegister(node.peripheral, node.register);
    this._onDidChangeTreeData.fire();
  }

  /**
   * 弹出输入框按外设名/分组/描述搜索过滤（清空输入取消过滤）。
   */
  async promptFilter(): Promise<void> {
    const input = await vscode.window.showInputBox({
      title: 'Filter Peripherals',
      prompt: '输入外设名、分组或关键词（留空清除过滤）',
      placeHolder: '例如：SPI1、GPIO、CAN、RCC、TIM',
      value: this.filterText,
    });
    if (input === undefined) return;
    this.filterPeripherals(input);
  }

  /**
   * 循环切换寄存器与位域显示格式：`hex` → `bin` → `dec` → `hex`。
   */
  cycleFormat(): void {
    const idx = FORMAT_CYCLE.indexOf(this.valueFormat);
    const next = FORMAT_CYCLE[(idx + 1) % FORMAT_CYCLE.length];
    this.valueFormat = next;
    this.updateViewDescription();
    this._onDidChangeTreeData.fire();
    vscode.window.setStatusBarMessage(`Mambo Peripherals: 显示格式切换为 ${next.toUpperCase()}`, 2500);
  }

  /**
   * 置顶 / 取消置顶外设节点。
   */
  togglePin(node: SvdTreeNode): void {
    if (node.kind === 'info') return;
    const periphName = node.peripheral.name;
    this.userCustomizedPins = true;
    if (this.pinnedPeripherals.has(periphName)) {
      this.pinnedPeripherals.delete(periphName);
    } else {
      this.pinnedPeripherals.add(periphName);
    }
    this._onDidChangeTreeData.fire();
  }

  /**
   * 编辑寄存器或位域值并写回目标芯片（经宿主 Level 2 安全门禁检查），成功后立即刷新。
   */
  async editNodeValue(node: SvdTreeNode): Promise<void> {
    if (!this.debugActive) {
      void vscode.window.showInformationMessage(
        '当前未处于 Web GDB 调试会话，无法向芯片写入外设寄存器。请先点击 Run and Debug (F5) 启动调试并在断点暂停后再修改。'
      );
      return;
    }
    if (node.kind === 'register') {
      await this.editRegisterNode(node);
      return;
    }
    if (node.kind === 'field') {
      await this.editFieldNode(node);
      return;
    }
  }

  /**
   * `editNodeValue` 的便捷别名。
   */
  async editValue(node: SvdTreeNode): Promise<void> {
    await this.editNodeValue(node);
  }

  /**
   * 复制当前外设基地址 / 寄存器值 / 位域值到系统剪贴板。
   */
  async copyValue(node: SvdTreeNode): Promise<void> {
    let text: string | null = null;
    let label = '';

    if (node.kind === 'peripheral') {
      text = formatHexAddress(node.peripheral.baseAddress);
      label = `${node.peripheral.name} 基地址`;
    } else if (node.kind === 'register') {
      const key = registerCacheKey(node.peripheral, node.register);
      const val = this.regValues.get(key);
      text =
        val !== undefined
          ? formatRegisterValue(val, node.register.size, this.valueFormat)
          : formatHexAddress(node.register.address);
      label = `${node.peripheral.name}.${node.register.name}`;
    } else if (node.kind === 'field') {
      const key = registerCacheKey(node.peripheral, node.register);
      const regVal = this.regValues.get(key);
      if (regVal !== undefined) {
        const fVal = extractFieldValue(regVal, node.field);
        text = formatFieldValue(fVal, node.field, this.valueFormat);
      } else {
        text = formatBitRange(node.field);
      }
      label = `${node.peripheral.name}.${node.register.name}.${node.field.name}`;
    }

    if (text === null) return;
    await vscode.env.clipboard.writeText(text);
    vscode.window.setStatusBarMessage(`已复制 ${label}: ${text}`, 2500);
  }

  // ==================== vscode.TreeDataProvider 实现 ====================

  getTreeItem(element: SvdTreeNode): vscode.TreeItem {
    if (element.kind === 'info') {
      const item = new vscode.TreeItem(element.label, vscode.TreeItemCollapsibleState.None);
      item.id = `info:${element.id}`;
      item.description = element.description;
      item.tooltip = element.tooltip ?? element.label;
      if (element.icon) {
        item.iconPath = new vscode.ThemeIcon(element.icon);
      }
      item.contextValue = 'mambo.svd.info';
      return item;
    }

    const boardTag = this.loadedBoard ?? 'default';

    if (element.kind === 'peripheral') {
      const p = element.peripheral;
      const pinned = this.pinnedPeripherals.has(p.name);
      const hasChanges = this.peripheralHasChanges(p);

      const label = pinned ? `★ ${p.name}` : p.name;
      const item = new vscode.TreeItem(label, vscode.TreeItemCollapsibleState.Collapsed);
      item.id = `periph:${boardTag}:${p.name}`;
      item.description = `${formatHexAddress(p.baseAddress)}${hasChanges ? ' ●' : ''}`;
      item.contextValue = pinned ? 'mambo.svd.peripheral.pinned' : 'mambo.svd.peripheral';
      item.iconPath = pinned
        ? new vscode.ThemeIcon('pinned', new vscode.ThemeColor('charts.yellow'))
        : hasChanges
          ? new vscode.ThemeIcon('circuit-board', new vscode.ThemeColor('charts.blue'))
          : new vscode.ThemeIcon('circuit-board');
      item.tooltip = this.buildPeripheralTooltip(p, pinned);
      return item;
    }

    if (element.kind === 'register') {
      const { peripheral, register } = element;
      const key = registerCacheKey(peripheral, register);
      const writeOnly = isWriteOnlyAccess(register.access);
      const readOnly = isReadOnlyAccess(register.access);
      const val = this.regValues.get(key);
      const prevVal = this.prevRegValues.get(key);
      const changed = this.changedRegs.has(key) && prevVal !== undefined;
      const offsetStr = formatHexOffset(register.addressOffset);

      const collapsible =
        register.fields.length > 0
          ? vscode.TreeItemCollapsibleState.Collapsed
          : vscode.TreeItemCollapsibleState.None;

      const label = changed ? `● ${register.name}` : register.name;
      const item = new vscode.TreeItem(label, collapsible);
      item.id = `reg:${boardTag}:${peripheral.name}:${register.name}:${register.addressOffset}`;

      if (writeOnly) {
        item.description = `<write-only> (${offsetStr})`;
      } else if (val !== undefined) {
        const formatted = formatRegisterValue(val, register.size, this.valueFormat);
        if (changed && prevVal !== undefined) {
          const prevFormatted = formatRegisterValue(prevVal, register.size, this.valueFormat);
          item.description = `${formatted} (${offsetStr}) was ${prevFormatted}`;
        } else {
          item.description = `${formatted} (${offsetStr})`;
        }
      } else {
        item.description = `— (${offsetStr})`;
      }

      item.contextValue = readOnly ? 'mambo.svd.register.readonly' : 'mambo.svd.register.writable';
      item.iconPath = changed
        ? new vscode.ThemeIcon('symbol-property', new vscode.ThemeColor('charts.blue'))
        : writeOnly
          ? new vscode.ThemeIcon('edit')
          : readOnly
            ? new vscode.ThemeIcon('lock')
            : new vscode.ThemeIcon('symbol-field');
      item.tooltip = this.buildRegisterTooltip(peripheral, register, val, changed ? prevVal : undefined);
      return item;
    }

    // 位域节点
    const { peripheral, register, field } = element;
    const key = registerCacheKey(peripheral, register);
    const val = this.regValues.get(key);
    const prevVal = this.prevRegValues.get(key);
    const effectiveAccess = field.access ?? register.access;
    const readOnly = isReadOnlyAccess(effectiveAccess);
    const writeOnly = isWriteOnlyAccess(effectiveAccess);

    const curFieldVal = val !== undefined ? extractFieldValue(val, field) : undefined;
    const prevFieldVal =
      this.changedRegs.has(key) && prevVal !== undefined
        ? extractFieldValue(prevVal, field)
        : undefined;
    const fieldChanged =
      curFieldVal !== undefined && prevFieldVal !== undefined && curFieldVal !== prevFieldVal;

    const range = formatBitRange(field);
    const label = `${fieldChanged ? '● ' : ''}${field.name} ${range}`;
    const item = new vscode.TreeItem(label, vscode.TreeItemCollapsibleState.None);
    item.id = `field:${boardTag}:${peripheral.name}:${register.name}:${field.name}:${field.bitOffset}`;

    if (writeOnly) {
      item.description = '= <write-only>';
    } else if (curFieldVal !== undefined) {
      const formatted = formatFieldValue(curFieldVal, field, this.valueFormat);
      if (fieldChanged && prevFieldVal !== undefined) {
        const prevFormatted = formatFieldValue(prevFieldVal, field, this.valueFormat);
        item.description = `= ${formatted} (was ${prevFormatted})`;
      } else {
        item.description = `= ${formatted}`;
      }
    } else {
      item.description = '= —';
    }

    item.contextValue = readOnly ? 'mambo.svd.field.readonly' : 'mambo.svd.field.writable';
    item.iconPath = fieldChanged
      ? new vscode.ThemeIcon('symbol-enum-member', new vscode.ThemeColor('charts.blue'))
      : field.enumeratedValues && field.enumeratedValues.length > 0
        ? new vscode.ThemeIcon('symbol-enum')
        : new vscode.ThemeIcon('symbol-variable');
    item.tooltip = this.buildFieldTooltip(
      peripheral,
      register,
      field,
      curFieldVal,
      fieldChanged ? prevFieldVal : undefined
    );
    return item;
  }

  async getChildren(element?: SvdTreeNode): Promise<SvdTreeNode[]> {
    // 根节点：懒加载当前开发板 SVD 并返回置顶 + 过滤后的外设列表
    if (!element) {
      const currentBoard = this.callbacks.getBoard();
      if (!this.device && !this.loadError) {
        await this.loadForBoard(currentBoard);
      } else if (this.loadedBoard !== currentBoard) {
        await this.loadForBoard(currentBoard);
      }

      if (this.loadError) {
        return [
          {
            kind: 'info',
            id: 'load-error',
            label: '无法加载外设 SVD 定义',
            description: this.loadError,
            tooltip: this.loadError,
            icon: 'warning',
          },
        ];
      }

      if (!this.device || this.device.peripherals.length === 0) {
        return [
          {
            kind: 'info',
            id: 'empty',
            label: '暂无外设定义',
            description: '点击刷新加载目标板 SVD',
            icon: 'info',
          },
        ];
      }

      const filtered = this.getOrderedFilteredPeripherals();
      if (filtered.length === 0) {
        return [
          {
            kind: 'info',
            id: 'no-match',
            label: `无匹配外设: "${this.filterText}"`,
            description: '点击过滤按钮清除条件',
            icon: 'filter',
          },
        ];
      }

      return filtered.map((peripheral): SvdPeripheralNode => ({
        kind: 'peripheral',
        peripheral,
      }));
    }

    // 外设节点展开：记录展开状态；仅在活跃调试会话中自动批量块读可读寄存器，未调试时作为离线手册绝不占 USB
    if (element.kind === 'peripheral') {
      this.expandedPeripherals.add(element.peripheral.name);
      if (this.debugActive) {
        await this.readPeripheralRegisters(element.peripheral);
      }
      if (element.peripheral.registers.length === 0) {
        return [
          {
            kind: 'info',
            id: `empty-periph-${element.peripheral.name}`,
            label: '该外设无寄存器定义',
            icon: 'info',
          },
        ];
      }
      return element.peripheral.registers.map((register): SvdRegisterNode => ({
        kind: 'register',
        peripheral: element.peripheral,
        register,
      }));
    }

    // 寄存器节点展开：返回全部位域节点
    if (element.kind === 'register') {
      return element.register.fields.map((field): SvdFieldNode => ({
        kind: 'field',
        peripheral: element.peripheral,
        register: element.register,
        field,
      }));
    }

    return [];
  }

  dispose(): void {
    this._onDidChangeTreeData.dispose();
    for (const d of this.disposables) {
      d.dispose();
    }
    this.disposables.length = 0;
  }

  // ==================== 内部读写与辅助方法 ====================

  private applyDefaultPinsIfUnset(device: SvdDevice): void {
    if (this.userCustomizedPins) return;
    this.pinnedPeripherals.clear();
    const existing = new Set(device.peripherals.map((p) => p.name));
    for (const name of DEFAULT_PINNED_PERIPHERALS) {
      if (existing.has(name)) {
        this.pinnedPeripherals.add(name);
      }
    }
  }

  private getOrderedFilteredPeripherals(): SvdPeripheral[] {
    if (!this.device) return [];
    const q = this.filterText.toLowerCase();
    const list = q
      ? this.device.peripherals.filter(
          (p) =>
            p.name.toLowerCase().includes(q) ||
            p.groupName.toLowerCase().includes(q) ||
            p.description.toLowerCase().includes(q)
        )
      : [...this.device.peripherals];

    const priorityIndex = new Map<string, number>();
    DEFAULT_PINNED_PERIPHERALS.forEach((n, i) => priorityIndex.set(n, i));

    list.sort((a, b) => {
      const aPinned = this.pinnedPeripherals.has(a.name);
      const bPinned = this.pinnedPeripherals.has(b.name);
      if (aPinned !== bPinned) return aPinned ? -1 : 1;
      if (aPinned && bPinned) {
        const ai = priorityIndex.get(a.name);
        const bi = priorityIndex.get(b.name);
        if (ai !== undefined && bi !== undefined && ai !== bi) return ai - bi;
        if (ai !== undefined && bi === undefined) return -1;
        if (ai === undefined && bi !== undefined) return 1;
      }
      return a.name.localeCompare(b.name, undefined, { numeric: true });
    });

    return list;
  }

  private peripheralHasChanges(peripheral: SvdPeripheral): boolean {
    for (const reg of peripheral.registers) {
      if (this.changedRegs.has(registerCacheKey(peripheral, reg))) {
        return true;
      }
    }
    return false;
  }

  private recordRegisterValue(peripheral: SvdPeripheral, register: SvdRegister, rawVal: number): void {
    const key = registerCacheKey(peripheral, register);
    const masked = maskBySizeBits(rawVal, register.size);
    const prev = this.regValues.get(key);
    if (prev === undefined) {
      this.regValues.set(key, masked);
      this.changedRegs.delete(key);
      this.prevRegValues.delete(key);
    } else if (prev !== masked) {
      this.prevRegValues.set(key, prev);
      this.regValues.set(key, masked);
      this.changedRegs.add(key);
    } else {
      this.changedRegs.delete(key);
      this.prevRegValues.delete(key);
    }
  }

  private async readPeripheralRegisters(peripheral: SvdPeripheral): Promise<void> {
    const existing = this.peripheralReadInFlight.get(peripheral.name);
    if (existing) return existing;

    const task = this.executePeripheralRead(peripheral).finally(() => {
      this.peripheralReadInFlight.delete(peripheral.name);
    });
    this.peripheralReadInFlight.set(peripheral.name, task);
    return task;
  }

  private async executePeripheralRead(peripheral: SvdPeripheral): Promise<void> {
    const blocks = buildReadableReadBlocks(peripheral.registers);
    if (blocks.length === 0) return;

    const addrValues = new Map<number, number>();
    const readBlock = this.callbacks.readMemoryBlock;

    for (const block of blocks) {
      let blockSucceeded = false;
      if (typeof readBlock === 'function' && block.addresses.length > 1) {
        try {
          const bytes = await readBlock(block.startAddress, block.length);
          if (bytes && bytes.byteLength >= block.length) {
            const dv = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
            for (const addr of block.addresses) {
              const rel = addr - block.startAddress;
              addrValues.set(addr, dv.getUint32(rel, true));
            }
            blockSucceeded = true;
          }
        } catch {
          blockSucceeded = false;
        }
      }

      if (!blockSucceeded) {
        for (const addr of block.addresses) {
          try {
            const val = await this.callbacks.readMemoryU32(addr);
            if (val !== null && Number.isFinite(val)) {
              addrValues.set(addr, val >>> 0);
            }
          } catch {
            // 单寄存器读取异常不中断整个外设其余寄存器读取
          }
        }
      }
    }

    for (const reg of peripheral.registers) {
      if (isWriteOnlyAccess(reg.access)) continue;
      const readVal = addrValues.get(reg.address);
      if (readVal !== undefined) {
        this.recordRegisterValue(peripheral, reg, readVal);
      }
    }
  }

  private async readSingleRegister(peripheral: SvdPeripheral, register: SvdRegister): Promise<void> {
    if (isWriteOnlyAccess(register.access)) return;
    try {
      const val = await this.callbacks.readMemoryU32(register.address);
      if (val !== null && Number.isFinite(val)) {
        this.recordRegisterValue(peripheral, register, val >>> 0);
      }
    } catch {
      // 目标未连接或总线不可访问时保留上次值
    }
  }

  private async editRegisterNode(node: SvdRegisterNode): Promise<void> {
    const { peripheral, register } = node;
    if (isReadOnlyAccess(register.access)) {
      vscode.window.showWarningMessage(
        `${peripheral.name}.${register.name} 为只读寄存器 (${register.access})，不可写入。`
      );
      return;
    }

    const key = registerCacheKey(peripheral, register);
    const current = this.regValues.get(key);
    const maxVal = register.size >= 32 ? 0xffffffff : ((1 << register.size) - 1) >>> 0;

    const rawInput = await vscode.window.showInputBox({
      title: `Write ${peripheral.name}.${register.name} (${formatHexAddress(register.address)})`,
      prompt: `输入新值（支持 0x 十六进制、0b/# 二进制或十进制，范围 0..${formatRegisterValue(maxVal, register.size, 'hex')}）`,
      value:
        current !== undefined
          ? formatRegisterValue(current, register.size, this.valueFormat)
          : formatRegisterValue(register.resetValue, register.size, 'hex'),
      validateInput: (val) => {
        const n = parseSvdNumber(val);
        if (!Number.isFinite(n) || n < 0 || n > maxVal) {
          return `无效数值：请输入 0 到 ${formatRegisterValue(maxVal, register.size, 'hex')} 之间的整数`;
        }
        return undefined;
      },
    });

    if (rawInput === undefined) return;
    const nextVal = parseSvdNumber(rawInput) >>> 0;
    const label = `${peripheral.name}.${register.name} (${formatHexAddress(register.address)})`;
    const ok = await this.callbacks.writeMemoryU32(register.address, nextVal, label);
    if (!ok) return;

    if (isWriteOnlyAccess(register.access)) {
      this._onDidChangeTreeData.fire(node);
    } else {
      await this.readSingleRegister(peripheral, register);
      this._onDidChangeTreeData.fire();
    }
  }

  private async editFieldNode(node: SvdFieldNode): Promise<void> {
    const { peripheral, register, field } = node;
    const effectiveAccess = field.access ?? register.access;
    if (isReadOnlyAccess(effectiveAccess)) {
      vscode.window.showWarningMessage(
        `${peripheral.name}.${register.name}.${field.name} 为只读位域 (${effectiveAccess})，不可写入。`
      );
      return;
    }

    const key = registerCacheKey(peripheral, register);
    let baseRegVal = this.regValues.get(key);
    if (baseRegVal === undefined && !isWriteOnlyAccess(register.access)) {
      await this.readSingleRegister(peripheral, register);
      baseRegVal = this.regValues.get(key);
    }
    const effectiveBase = baseRegVal ?? (isWriteOnlyAccess(register.access) ? 0 : register.resetValue);
    const curFieldVal = extractFieldValue(effectiveBase, field);
    const maxFieldVal = field.bitWidth >= 32 ? 0xffffffff : ((1 << field.bitWidth) - 1) >>> 0;

    let selectedFieldVal: number | undefined;

    // 若位域定义了枚举值，优先提供 QuickPick（同时保留自定义输入入口）
    if (field.enumeratedValues && field.enumeratedValues.length > 0) {
      type EnumPickItem = vscode.QuickPickItem & { enumValue?: number; isCustom?: boolean };
      const items: EnumPickItem[] = field.enumeratedValues.map((e) => {
        const isCurrent = (e.value >>> 0) === curFieldVal;
        return {
          label: `${isCurrent ? '$(check) ' : ''}${e.name}`,
          description: `${formatFieldValue(e.value, { bitWidth: field.bitWidth }, this.valueFormat)} (0x${(e.value >>> 0).toString(16).toUpperCase()})`,
          detail: e.description,
          enumValue: e.value >>> 0,
        };
      });
      items.push({
        label: '$(edit) Custom value...',
        description: `手动输入 0..${maxFieldVal}（支持 0x / 0b / 十进制）`,
        isCustom: true,
      });

      const picked = await vscode.window.showQuickPick(items, {
        title: `Edit ${peripheral.name}.${register.name}.${field.name} ${formatBitRange(field)}`,
        placeHolder: `当前值: ${formatFieldValue(curFieldVal, field, this.valueFormat)}`,
      });
      if (!picked) return;
      if (!picked.isCustom && picked.enumValue !== undefined) {
        selectedFieldVal = picked.enumValue;
      }
    }

    if (selectedFieldVal === undefined) {
      const rawInput = await vscode.window.showInputBox({
        title: `Edit ${peripheral.name}.${register.name}.${field.name} ${formatBitRange(field)}`,
        prompt: `输入 ${field.bitWidth}-bit 位域值（支持 0x / 0b / # / 十进制，范围 0..${maxFieldVal}）`,
        value: formatFieldValue(curFieldVal, { bitWidth: field.bitWidth }, this.valueFormat),
        validateInput: (val) => {
          const n = parseSvdNumber(val);
          if (!Number.isFinite(n) || n < 0 || n > maxFieldVal) {
            return `无效位域值：范围应为 0..${maxFieldVal} (0x${maxFieldVal.toString(16).toUpperCase()})`;
          }
          return undefined;
        },
      });
      if (rawInput === undefined) return;
      selectedFieldVal = parseSvdNumber(rawInput) >>> 0;
    }

    const mergedRegVal = applyFieldValue(effectiveBase, field, selectedFieldVal);
    const label = `${peripheral.name}.${register.name}.${field.name} ${formatBitRange(field)} = ${selectedFieldVal}`;
    const ok = await this.callbacks.writeMemoryU32(register.address, mergedRegVal, label);
    if (!ok) return;

    if (!isWriteOnlyAccess(register.access)) {
      await this.readSingleRegister(peripheral, register);
    }
    this._onDidChangeTreeData.fire();
  }

  private updateViewDescription(): void {
    if (!this.treeView) return;
    const parts: string[] = [];
    if (this.device?.name) parts.push(this.device.name);
    parts.push(this.valueFormat.toUpperCase());
    parts.push(this.debugActive ? '调试中' : '未调试');
    if (this.filterText) parts.push(`filter:${this.filterText}`);
    this.treeView.description = parts.join(' · ');
  }

  private buildPeripheralTooltip(peripheral: SvdPeripheral, pinned: boolean): vscode.MarkdownString {
    const md = new vscode.MarkdownString(undefined, true);
    md.appendMarkdown(`**${peripheral.name}**${pinned ? ' *(Pinned)*' : ''}\n\n`);
    md.appendMarkdown(`- **Base Address**: \`${formatHexAddress(peripheral.baseAddress)}\`\n`);
    md.appendMarkdown(`- **Group**: \`${peripheral.groupName}\`\n`);
    md.appendMarkdown(`- **Registers**: ${peripheral.registers.length}\n`);
    if (peripheral.description) {
      md.appendMarkdown(`\n${peripheral.description}`);
    }
    return md;
  }

  private buildRegisterTooltip(
    peripheral: SvdPeripheral,
    register: SvdRegister,
    currentVal?: number,
    prevVal?: number
  ): vscode.MarkdownString {
    const md = new vscode.MarkdownString(undefined, true);
    const title =
      register.displayName && register.displayName !== register.name
        ? `${peripheral.name}.${register.name} (${register.displayName})`
        : `${peripheral.name}.${register.name}`;
    md.appendMarkdown(`**${title}**\n\n`);
    md.appendMarkdown(
      `- **Address**: \`${formatHexAddress(register.address)}\` (${formatHexOffset(register.addressOffset)})\n`
    );
    md.appendMarkdown(`- **Access**: \`${register.access}\` · **Size**: ${register.size}-bit\n`);
    md.appendMarkdown(
      `- **Reset Value**: \`${formatRegisterValue(register.resetValue, register.size, 'hex')}\`\n`
    );
    if (currentVal !== undefined) {
      md.appendMarkdown(
        `- **Current**: \`${formatRegisterValue(currentVal, register.size, 'hex')}\` | \`${formatRegisterValue(currentVal, register.size, 'bin')}\` | \`${formatRegisterValue(currentVal, register.size, 'dec')}\`\n`
      );
      if (prevVal !== undefined) {
        md.appendMarkdown(
          `- **Previous**: \`${formatRegisterValue(prevVal, register.size, 'hex')}\` *(changed)*\n`
        );
      }
    }
    if (register.description) {
      md.appendMarkdown(`\n${register.description}`);
    }
    return md;
  }

  private buildFieldTooltip(
    peripheral: SvdPeripheral,
    register: SvdRegister,
    field: SvdField,
    currentVal?: number,
    prevVal?: number
  ): vscode.MarkdownString {
    const md = new vscode.MarkdownString(undefined, true);
    const access = field.access ?? register.access;
    md.appendMarkdown(
      `**${peripheral.name}.${register.name}.${field.name}** \`${formatBitRange(field)}\`\n\n`
    );
    md.appendMarkdown(`- **Bits**: offset ${field.bitOffset}, width ${field.bitWidth}\n`);
    md.appendMarkdown(`- **Access**: \`${access}\`\n`);
    if (currentVal !== undefined) {
      const matched = findEnumeratedValue(currentVal, field);
      md.appendMarkdown(
        `- **Value**: \`${formatFieldValue(currentVal, { bitWidth: field.bitWidth }, 'hex')}\` | \`${formatFieldValue(currentVal, { bitWidth: field.bitWidth }, 'bin')}\` | \`${currentVal}\`${matched ? ` — **${matched.name}**` : ''}\n`
      );
      if (matched?.description) {
        md.appendMarkdown(`- **Enum Meaning**: ${matched.description}\n`);
      }
      if (prevVal !== undefined) {
        md.appendMarkdown(
          `- **Previous**: \`${formatFieldValue(prevVal, field, this.valueFormat)}\` *(changed)*\n`
        );
      }
    }
    if (field.description) {
      md.appendMarkdown(`\n${field.description}\n`);
    }
    if (field.enumeratedValues && field.enumeratedValues.length > 0) {
      md.appendMarkdown('\n**Enumerated Values:**\n');
      const limit = Math.min(field.enumeratedValues.length, 16);
      for (let i = 0; i < limit; i++) {
        const e = field.enumeratedValues[i];
        const desc = e.description ? ` — ${e.description}` : '';
        md.appendMarkdown(`- \`${e.value}\` (**${e.name}**)${desc}\n`);
      }
      if (field.enumeratedValues.length > limit) {
        md.appendMarkdown(`- *... (${field.enumeratedValues.length - limit} more)*\n`);
      }
    }
    return md;
  }
}
