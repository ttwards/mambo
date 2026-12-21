// SPDX-License-Identifier: Apache-2.0

import * as vscode from 'vscode';
import type { SupportedBoardId } from './types';

export type HexMemoryWriteType = 'u8' | 'i8' | 'u16' | 'i16' | 'u32' | 'i32' | 'f32' | 'hex';

export interface HexMemoryPreset {
  id: string;
  label: string;
  address: number;
  description: string;
}

export interface HexMemoryReadResult {
  address: number;
  bytes: Uint8Array;
  symbolName?: string;
  board?: SupportedBoardId;
  probeName?: string;
  timestamp?: number;
}

export interface HexMemoryWriteRequest {
  address: number;
  valueType: HexMemoryWriteType;
  value: string;
  rawBytes: Uint8Array;
}

export interface HexMemoryWriteResult {
  ok: boolean;
  cancelled?: boolean;
  message?: string;
}

export interface HexMemoryDecodedValues {
  offset: number;
  address: number;
  addressHex: string;
  u8: string;
  i8: string;
  u16: string;
  i16: string;
  u32: string;
  i32: string;
  f32: string;
  hex: string;
  bin: string;
  ascii: string;
}

export interface HexMemoryViewDeps {
  getBoard?: () => SupportedBoardId;
  readMemory: (address: number, length: number) => Promise<HexMemoryReadResult | Uint8Array>;
  resolveSymbol?: (
    query: string
  ) => Promise<{ name: string; address: number; size?: number } | undefined>;
  listSymbols?: () => Promise<Array<{ name: string; address: number; size?: number }>>;
  writeMemory?: (req: HexMemoryWriteRequest) => Promise<HexMemoryWriteResult>;
  getPresets?: (board?: SupportedBoardId) => HexMemoryPreset[];
  isDebugSessionActive?: () => boolean;
  onReleaseProbe?: () => Promise<void>;
  autoTrackIntervalMs?: number;
}

const VALID_LENGTHS = new Set([128, 256, 512, 1024]);
const VALID_WRITE_TYPES = new Set<HexMemoryWriteType>([
  'u8',
  'i8',
  'u16',
  'i16',
  'u32',
  'i32',
  'f32',
  'hex',
]);

function makeNonce(): string {
  const chars = 'ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789';
  let out = '';
  for (let i = 0; i < 24; i++) {
    out += chars.charAt(Math.floor(Math.random() * chars.length));
  }
  return out;
}

export function buildHexMemoryCsp(cspSource: string, nonce: string): string {
  return [
    "default-src 'none'",
    `img-src ${cspSource} data:`,
    `style-src ${cspSource} 'unsafe-inline'`,
    `script-src 'nonce-${nonce}'`,
  ].join('; ');
}

export function getDefaultMemoryPresets(board?: SupportedBoardId): HexMemoryPreset[] {
  if (board === 'dm_mc02') {
    return [
      { id: 'sram', label: 'SRAM', address: 0x24000000, description: 'AXI SRAM (STM32H723)' },
      { id: 'dtcm', label: 'CCM/DTCM', address: 0x20000000, description: 'DTCM 128 KB' },
      { id: 'flash', label: 'FLASH', address: 0x08000000, description: 'Flash Bank 1' },
      { id: 'rcc', label: 'RCC', address: 0x58024400, description: 'Reset & Clock Control' },
      { id: 'can1', label: 'CAN1', address: 0x4000a000, description: 'FDCAN1 Base' },
      { id: 'tim1', label: 'TIM1', address: 0x40010000, description: 'TIM1 Advanced Timer' },
      { id: 'spi1', label: 'SPI1', address: 0x40013000, description: 'SPI1 Base' },
    ];
  }
  return [
    { id: 'sram', label: 'SRAM', address: 0x20000000, description: 'Main SRAM' },
    { id: 'ccm', label: 'CCM/DTCM', address: 0x10000000, description: 'CCM RAM 64 KB' },
    { id: 'flash', label: 'FLASH', address: 0x08000000, description: 'Internal Flash' },
    { id: 'rcc', label: 'RCC', address: 0x40023800, description: 'Reset & Clock Control' },
    { id: 'can1', label: 'CAN1', address: 0x40006400, description: 'bxCAN1 Base' },
    { id: 'tim1', label: 'TIM1', address: 0x40010000, description: 'TIM1 Advanced Timer' },
    { id: 'spi1', label: 'SPI1', address: 0x40013000, description: 'SPI1 Base' },
  ];
}

export function decodeMemoryAtOffset(
  bytes: Uint8Array,
  offset: number,
  baseAddress: number,
  littleEndian = true
): HexMemoryDecodedValues | undefined {
  if (offset < 0 || offset >= bytes.byteLength) return undefined;
  const dv = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  const absAddr = (baseAddress + offset) >>> 0;
  const b0 = bytes[offset];
  const has2 = offset + 2 <= bytes.byteLength;
  const has4 = offset + 4 <= bytes.byteLength;

  const u8 = String(b0);
  const i8 = String(dv.getInt8(offset));
  const u16 = has2 ? String(dv.getUint16(offset, littleEndian)) : '—';
  const i16 = has2 ? String(dv.getInt16(offset, littleEndian)) : '—';
  const u32 = has4 ? String(dv.getUint32(offset, littleEndian)) : '—';
  const i32 = has4 ? String(dv.getInt32(offset, littleEndian)) : '—';
  const f32Val = has4 ? dv.getFloat32(offset, littleEndian) : undefined;
  const f32 =
    f32Val === undefined
      ? '—'
      : Number.isFinite(f32Val)
        ? Math.abs(f32Val) >= 1e6 || (f32Val !== 0 && Math.abs(f32Val) < 1e-4)
          ? f32Val.toExponential(4)
          : Number(f32Val.toFixed(6)).toString()
        : String(f32Val);
  const hex = '0x' + b0.toString(16).toUpperCase().padStart(2, '0');
  const bin = '0b' + b0.toString(2).padStart(8, '0');
  const ascii = b0 >= 0x20 && b0 <= 0x7e ? `'${String.fromCharCode(b0)}'` : `. (0x${b0.toString(16).toUpperCase().padStart(2, '0')})`;

  return {
    offset,
    address: absAddr,
    addressHex: '0x' + absAddr.toString(16).toUpperCase().padStart(8, '0'),
    u8,
    i8,
    u16,
    i16,
    u32,
    i32,
    f32,
    hex,
    bin,
    ascii,
  };
}

export function encodeValueForMemoryWrite(
  valueType: HexMemoryWriteType,
  rawInput: string,
  littleEndian = true
): Uint8Array {
  const trimmed = rawInput.trim();
  if (!trimmed) {
    throw new Error('写入值不能为空');
  }
  if (valueType === 'hex') {
    const clean = trimmed.replace(/^0x/i, '').replace(/[\s_]+/g, '');
    if (clean.length === 0 || clean.length % 2 !== 0 || !/^[0-9a-f]+$/i.test(clean)) {
      throw new Error('Hex 字节序列格式无效，需为偶数位十六进制字符（如 DE AD BE EF）');
    }
    const out = new Uint8Array(clean.length / 2);
    for (let i = 0; i < out.length; i++) {
      out[i] = parseInt(clean.slice(i * 2, i * 2 + 2), 16);
    }
    return out;
  }

  const num = Number(trimmed);
  if (!Number.isFinite(num)) {
    throw new Error(`无效数值: "${trimmed}"`);
  }

  switch (valueType) {
    case 'u8': {
      const buf = new Uint8Array(1);
      new DataView(buf.buffer).setUint8(0, num & 0xff);
      return buf;
    }
    case 'i8': {
      const buf = new Uint8Array(1);
      new DataView(buf.buffer).setInt8(0, num);
      return buf;
    }
    case 'u16': {
      const buf = new Uint8Array(2);
      new DataView(buf.buffer).setUint16(0, num & 0xffff, littleEndian);
      return buf;
    }
    case 'i16': {
      const buf = new Uint8Array(2);
      new DataView(buf.buffer).setInt16(0, num, littleEndian);
      return buf;
    }
    case 'u32': {
      const buf = new Uint8Array(4);
      new DataView(buf.buffer).setUint32(0, num >>> 0, littleEndian);
      return buf;
    }
    case 'i32': {
      const buf = new Uint8Array(4);
      new DataView(buf.buffer).setInt32(0, num | 0, littleEndian);
      return buf;
    }
    case 'f32': {
      const buf = new Uint8Array(4);
      new DataView(buf.buffer).setFloat32(0, num, littleEndian);
      return buf;
    }
  }
}

export function computeChangedOffsets(
  prevAddress: number | undefined,
  prevBytes: Uint8Array | undefined,
  nextAddress: number,
  nextBytes: Uint8Array
): number[] {
  if (prevAddress === undefined || !prevBytes || prevAddress !== nextAddress) {
    return [];
  }
  const len = Math.min(prevBytes.byteLength, nextBytes.byteLength);
  const changed: number[] = [];
  for (let i = 0; i < len; i++) {
    if (prevBytes[i] !== nextBytes[i]) {
      changed.push(i);
    }
  }
  return changed;
}

/**
 * VS Code 下边栏 Panel（Debug 专属 Tab）与可选独立面板：`Mambo: Hex Memory` (`mambo.hexMemory`)
 * 16 字节/行等宽 Hex + ASCII 网格、单步变更琥珀色高亮、多类型实时解码检视与受安全门禁保护的内存写入。
 */
export class MamboHexMemoryPanel implements vscode.WebviewViewProvider, vscode.Disposable {
  static readonly viewType = 'mambo.hexMemory';

  private view: vscode.WebviewView | undefined;
  private viewProviderRegistered = false;
  private panel: vscode.WebviewPanel | undefined;
  private address = 0x20000000;
  private length = 256;
  private queryInput = '0x20000000';
  private activeSymbol: string | undefined;
  private bytes: Uint8Array = new Uint8Array(0);
  private changedOffsets: number[] = [];
  private selectedOffset = 0;
  private littleEndian = true;
  private autoTrack = false;
  private autoTimer: ReturnType<typeof setInterval> | undefined;
  private readInFlight = false;
  private probeName = 'Web GDB (Debug)';
  private debugSessionActive = false;
  private notice: { level: 'info' | 'ok' | 'warn' | 'error'; text: string } | undefined;
  private readonly disposables: vscode.Disposable[] = [];

  constructor(private readonly deps: HexMemoryViewDeps) {}

  /** 标记已注册为下边栏 WebviewViewProvider，后续 openPanel 优先聚焦下边栏 Tab 而非新开编辑器页签 */
  markViewProviderRegistered(): void {
    this.viewProviderRegistered = true;
  }

  resolveWebviewView(webviewView: vscode.WebviewView): void {
    this.view = webviewView;
    this.viewProviderRegistered = true;
    webviewView.webview.options = { enableScripts: true };
    webviewView.webview.html = this.renderHtml(webviewView.webview);

    const msgDisp = webviewView.webview.onDidReceiveMessage((msg: Record<string, unknown>) => {
      void this.handleWebviewMessage(msg);
    });
    const visDisp = webviewView.onDidChangeVisibility?.(() => {
      if (webviewView.visible) {
        const inDebug = this.deps.isDebugSessionActive ? this.deps.isDebugSessionActive() : this.debugSessionActive;
        this.debugSessionActive = inDebug;
        if (this.bytes.byteLength === 0 && !this.notice) {
          this.notice = inDebug
            ? {
                level: 'info',
                text: '已挂载于下边栏并复用当前 Web GDB 调试会话。点击「读取」或芯片段即可查看实时内存。',
              }
            : {
                level: 'info',
                text: 'Hex Memory 为 Debug 模式专用下边栏视图：请按 F5 启动 Web GDB 调试会话后点击「读取」。',
              };
        }
        this.pushState();
      }
    });
    const dispDisp = webviewView.onDidDispose(() => {
      this.stopAutoTrack();
      if (this.view === webviewView) {
        this.view = undefined;
      }
      msgDisp.dispose();
      visDisp?.dispose();
      dispDisp.dispose();
    });
    this.disposables.push(msgDisp, dispDisp);
    if (visDisp) this.disposables.push(visDisp);

    const inDebug = this.deps.isDebugSessionActive ? this.deps.isDebugSessionActive() : this.debugSessionActive;
    this.debugSessionActive = inDebug;
    if (this.bytes.byteLength === 0 && !this.notice) {
      this.notice = inDebug
        ? {
            level: 'info',
            text: '已复用当前 Web GDB 调试会话（不会额外打开 USB 句柄）。点击「读取」或下方芯片段即可查看实时内存。',
          }
        : {
            level: 'info',
            text: 'Hex Memory 为 Debug 模式专用工具：不会自动抢占 ST-Link / CMSIS-DAP。请按 F5 启动 Web GDB 调试会话后点击「读取」。',
          };
    }
    this.pushState();
  }

  async openPanel(initial?: { addressOrSymbol?: string; length?: number }): Promise<void> {
    if (initial?.length && VALID_LENGTHS.has(initial.length)) {
      this.length = initial.length;
    }

    const inDebug = this.deps.isDebugSessionActive ? this.deps.isDebugSessionActive() : true;
    this.debugSessionActive = inDebug;

    // 生产宿主已注册为下边栏 Debug 专属 Tab 时，优先直接聚焦下边栏视图，绝不另开编辑器页签遮挡代码/反汇编视图
    if (this.viewProviderRegistered) {
      if (this.view) {
        this.view.show?.(false);
      } else if (inDebug && typeof vscode.commands?.executeCommand === 'function') {
        await Promise.resolve(vscode.commands.executeCommand('mambo.hexMemory.focus')).catch(() => undefined);
      } else if (!inDebug && !initial?.addressOrSymbol) {
        if (typeof vscode.window?.showInformationMessage === 'function') {
          void vscode.window.showInformationMessage(
            'Hex Memory 为 Debug 专属下边栏视图：请按 F5 启动 Web GDB 调试后在下边栏「Hex Memory」标签页查看实时内存。'
          );
        }
        return;
      }

      if (initial?.addressOrSymbol) {
        await this.jumpAndRead(initial.addressOrSymbol, this.length);
      } else {
        if (this.bytes.byteLength === 0) {
          this.notice = {
            level: 'info',
            text: '已复用当前 Web GDB 调试会话（不会额外打开 USB 句柄）。点击「读取」或下方芯片段即可查看实时内存。',
          };
        }
        this.pushState();
      }
      return;
    }

    if (this.panel) {
      this.panel.reveal(vscode.ViewColumn.One, false);
    } else {
      const panel = vscode.window.createWebviewPanel(
        MamboHexMemoryPanel.viewType,
        'Mambo: Hex Memory Inspector',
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
        this.stopAutoTrack();
        this.panel = undefined;
        msgDisp.dispose();
        dispDisp.dispose();
      });
      this.disposables.push(msgDisp, dispDisp);
    }

    if (initial?.addressOrSymbol) {
      await this.jumpAndRead(initial.addressOrSymbol, this.length);
    } else if (!inDebug && this.bytes.byteLength === 0) {
      this.notice = {
        level: 'info',
        text: 'Hex Memory 为 Debug 模式专用工具：不会自动抢占 ST-Link / CMSIS-DAP。请按 F5 启动 Web GDB 调试会话后点击「读取」。',
      };
      this.pushState();
    } else {
      if (this.bytes.byteLength === 0) {
        this.notice = {
          level: 'info',
          text: '已复用当前 Web GDB 调试会话（不会额外打开 USB 句柄）。点击「读取」或下方芯片段即可查看实时内存。',
        };
      }
      this.pushState();
    }
  }

  setDebugSessionActive(active: boolean): void {
    this.debugSessionActive = active;
    if (!active) {
      this.stopAutoTrack();
      this.notice = {
        level: 'info',
        text: 'Web GDB 调试会话已结束，已停止自动追踪并释放探针复用。',
      };
    } else {
      this.probeName = 'Web GDB 会话复用';
      this.notice = {
        level: 'ok',
        text: 'Web GDB 调试会话已连接，Hex Memory 现可直接复用调试通道读写目标内存。',
      };
    }
    this.pushState();
  }

  async jumpAndRead(addressOrSymbol: string, length?: number): Promise<void> {
    const query = addressOrSymbol.trim();
    if (!query) return;
    if (length && VALID_LENGTHS.has(length)) {
      this.length = length;
    }
    this.queryInput = query;

    if (/^0x[0-9a-f]+$/i.test(query)) {
      this.address = parseInt(query, 16) >>> 0;
      this.activeSymbol = undefined;
    } else if (/^\d+$/.test(query)) {
      this.address = Number(query) >>> 0;
      this.activeSymbol = undefined;
    } else if (this.deps.resolveSymbol) {
      const sym = await this.deps.resolveSymbol(query);
      if (!sym) {
        this.notice = { level: 'warn', text: `未在 ELF 符号表中找到 "${query}"` };
        this.pushState();
        return;
      }
      this.address = sym.address >>> 0;
      this.activeSymbol = sym.name;
    } else {
      this.notice = { level: 'warn', text: `无法解析符号 "${query}"（请输入十六进制地址如 0x20000000）` };
      this.pushState();
      return;
    }

    this.selectedOffset = 0;
    await this.refresh();
  }

  async refresh(): Promise<void> {
    if (this.readInFlight) return;
    this.readInFlight = true;
    try {
      const prevAddr = this.bytes.byteLength > 0 ? this.address : undefined;
      const prevBytes = this.bytes.byteLength > 0 ? new Uint8Array(this.bytes) : undefined;
      const raw = await this.deps.readMemory(this.address, this.length);
      let nextBytes: Uint8Array;
      if (raw instanceof Uint8Array) {
        nextBytes = new Uint8Array(raw);
      } else {
        nextBytes = new Uint8Array(raw.bytes);
        this.address = raw.address >>> 0;
        if (raw.symbolName !== undefined) this.activeSymbol = raw.symbolName;
        if (raw.probeName) this.probeName = raw.probeName;
      }
      this.changedOffsets = computeChangedOffsets(prevAddr, prevBytes, this.address, nextBytes);
      this.bytes = nextBytes;
      if (this.selectedOffset >= this.bytes.byteLength) {
        this.selectedOffset = 0;
      }
      this.notice =
        this.changedOffsets.length > 0
          ? { level: 'info', text: `已读取 ${this.bytes.byteLength} B，检测到 ${this.changedOffsets.length} 字节发生变化` }
          : undefined;
      this.pushState();
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err);
      this.notice = { level: 'error', text: `内存读取失败：${msg}` };
      this.pushState();
    } finally {
      this.readInFlight = false;
    }
  }

  async writeAtOffset(
    offset: number,
    valueType: HexMemoryWriteType,
    valueStr: string
  ): Promise<HexMemoryWriteResult> {
    if (!VALID_WRITE_TYPES.has(valueType)) {
      return { ok: false, message: `不支持的写入类型：${valueType}` };
    }
    if (!this.deps.writeMemory) {
      const res: HexMemoryWriteResult = {
        ok: false,
        message: '未配置 SWD 内存写入门禁处理器',
      };
      this.notice = { level: 'warn', text: res.message ?? '' };
      this.pushState();
      return res;
    }
    let rawBytes: Uint8Array;
    try {
      rawBytes = encodeValueForMemoryWrite(valueType, valueStr, this.littleEndian);
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err);
      this.notice = { level: 'error', text: msg };
      this.pushState();
      return { ok: false, message: msg };
    }

    const targetAddress = (this.address + Math.max(0, offset)) >>> 0;
    try {
      const res = await this.deps.writeMemory({
        address: targetAddress,
        valueType,
        value: valueStr,
        rawBytes,
      });
      if (res.cancelled) {
        this.notice = { level: 'info', text: '已取消内存写入（安全门禁）' };
        this.pushState();
      } else if (res.ok) {
        this.notice = {
          level: 'ok',
          text:
            res.message ??
            `已安全写入 0x${targetAddress.toString(16).toUpperCase().padStart(8, '0')} (${rawBytes.byteLength} B)`,
        };
        await this.refresh();
      } else {
        this.notice = { level: 'error', text: res.message ?? '内存写入失败' };
        this.pushState();
      }
      return res;
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err);
      this.notice = { level: 'error', text: `内存写入异常：${msg}` };
      this.pushState();
      return { ok: false, message: msg };
    }
  }

  setAutoTrack(enabled: boolean): void {
    if (enabled === this.autoTrack) return;
    this.autoTrack = enabled;
    if (enabled) {
      const ms = Math.max(150, this.deps.autoTrackIntervalMs ?? 500);
      this.autoTimer = setInterval(() => {
        void this.refresh();
      }, ms);
    } else {
      this.stopAutoTrack();
    }
    this.pushState();
  }

  isOpen(): boolean {
    return Boolean(this.panel || (this.view && this.view.visible !== false));
  }

  stopAutoTrack(): void {
    this.autoTrack = false;
    if (this.autoTimer) {
      clearInterval(this.autoTimer);
      this.autoTimer = undefined;
    }
  }

  async pickSymbol(): Promise<void> {
    if (!this.deps.listSymbols) {
      this.notice = { level: 'warn', text: '当前无可用 ELF 符号表' };
      this.pushState();
      return;
    }
    const list = await this.deps.listSymbols();
    if (!list.length) {
      this.notice = { level: 'warn', text: 'ELF 符号表为空' };
      this.pushState();
      return;
    }
    const picked = await vscode.window.showQuickPick(
      list.map((s) => ({
        label: s.name,
        description: `0x${(s.address >>> 0).toString(16).toUpperCase().padStart(8, '0')}`,
        detail: s.size ? `大小 ${s.size} B` : undefined,
        sym: s,
      })),
      { placeHolder: '选择 ELF 符号跳转到其内存地址' }
    );
    if (!picked) return;
    this.activeSymbol = picked.sym.name;
    this.queryInput = picked.sym.name;
    this.address = picked.sym.address >>> 0;
    this.selectedOffset = 0;
    await this.refresh();
  }

  async handleWebviewMessage(msg: Record<string, unknown>): Promise<void> {
    const type = typeof msg.type === 'string' ? msg.type : '';
    switch (type) {
      case 'ready':
        this.pushState();
        return;
      case 'readAddress': {
        const query = typeof msg.query === 'string' ? msg.query : '';
        const len = typeof msg.length === 'number' ? msg.length : this.length;
        await this.jumpAndRead(query, len);
        return;
      }
      case 'setLength': {
        const len = Number(msg.length);
        if (VALID_LENGTHS.has(len)) {
          this.length = len;
          await this.refresh();
        }
        return;
      }
      case 'jumpPreset': {
        const addr = Number(msg.address);
        if (Number.isFinite(addr)) {
          this.address = addr >>> 0;
          this.activeSymbol = typeof msg.label === 'string' ? msg.label : undefined;
          this.queryInput = '0x' + this.address.toString(16).toUpperCase().padStart(8, '0');
          this.selectedOffset = 0;
          await this.refresh();
        }
        return;
      }
      case 'refresh':
        await this.refresh();
        return;
      case 'toggleAutoTrack':
        this.setAutoTrack(Boolean(msg.enabled));
        return;
      case 'releaseProbe':
        this.stopAutoTrack();
        if (this.deps.onReleaseProbe) {
          await this.deps.onReleaseProbe();
        }
        this.notice = { level: 'ok', text: '已停止内存自动追踪并释放硬件探针。' };
        this.pushState();
        return;
      case 'selectOffset': {
        const off = Number(msg.offset);
        if (Number.isInteger(off) && off >= 0 && off < this.bytes.byteLength) {
          this.selectedOffset = off;
          this.pushState();
        }
        return;
      }
      case 'setEndian':
        this.littleEndian = msg.littleEndian !== false;
        this.pushState();
        return;
      case 'pickSymbol':
        await this.pickSymbol();
        return;
      case 'writeMemory': {
        const offset = Number(msg.offset);
        const valueType = String(msg.valueType ?? 'u32') as HexMemoryWriteType;
        const value = String(msg.value ?? '');
        await this.writeAtOffset(Number.isFinite(offset) ? offset : this.selectedOffset, valueType, value);
        return;
      }
      default:
        return;
    }
  }

  pushState(): void {
    const targets: vscode.Webview[] = [];
    if (this.view) targets.push(this.view.webview);
    if (this.panel) targets.push(this.panel.webview);
    if (targets.length === 0) return;
    const board = this.deps.getBoard?.();
    const presets = this.deps.getPresets ? this.deps.getPresets(board) : getDefaultMemoryPresets(board);
    const decoded = decodeMemoryAtOffset(this.bytes, this.selectedOffset, this.address, this.littleEndian);
    const payload = {
      type: 'state',
      state: {
        board: board ?? 'robomaster_board_c',
        address: this.address,
        addressHex: '0x' + (this.address >>> 0).toString(16).toUpperCase().padStart(8, '0'),
        queryInput: this.queryInput,
        activeSymbol: this.activeSymbol ?? '',
        length: this.length,
        bytes: Array.from(this.bytes),
        changedOffsets: this.changedOffsets,
        selectedOffset: this.selectedOffset,
        littleEndian: this.littleEndian,
        autoTrack: this.autoTrack,
        debugSessionActive: this.deps.isDebugSessionActive ? this.deps.isDebugSessionActive() : this.debugSessionActive,
        probeName: this.probeName,
        presets,
        decoded,
        notice: this.notice,
      },
    };
    for (const webview of targets) {
      void webview.postMessage(payload);
    }
  }

  dispose(): void {
    this.stopAutoTrack();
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
    const csp = buildHexMemoryCsp(webview.cspSource, nonce);

    return `<!DOCTYPE html>
<html lang="zh-CN">
<head>
  <meta charset="UTF-8" />
  <meta http-equiv="Content-Security-Policy" content="${csp}" />
  <meta name="viewport" content="width=device-width, initial-scale=1.0" />
  <title>Mambo: Hex Memory Inspector</title>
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
      flex-direction: column;
      gap: 4px;
      padding: 6px 10px;
      border-bottom: 1px solid var(--vscode-panel-border);
      background: var(--vscode-editorWidget-background, var(--vscode-sideBar-background));
      flex-shrink: 0;
    }
    .bar-row {
      display: flex;
      flex-wrap: wrap;
      align-items: center;
      gap: 6px;
    }
    .field-label {
      font-size: 11px;
      color: var(--vscode-descriptionForeground, var(--vscode-foreground));
      white-space: nowrap;
    }
    input[type="text"], select {
      height: 25px;
      padding: 2px 7px;
      font-size: 12px;
      background: var(--vscode-input-background);
      color: var(--vscode-input-foreground);
      border: 1px solid var(--vscode-input-border, var(--vscode-panel-border));
      border-radius: 3px;
      outline: none;
    }
    input[type="text"]:focus, select:focus {
      border-color: var(--vscode-focusBorder, #007acc);
    }
    #addrInput {
      width: min(220px, 42vw);
      font-family: var(--mambo-mono-font);
    }
    button {
      height: 25px;
      padding: 0 9px;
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
    button.danger:hover {
      background: var(--vscode-errorForeground, #f14c4c);
      color: #ffffff;
    }
    .preset-chip {
      height: 22px;
      padding: 0 8px;
      border-radius: 11px;
      font-size: 11px;
      font-family: var(--mambo-mono-font);
      background: var(--vscode-editor-background);
      border: 1px solid var(--vscode-panel-border);
      color: var(--vscode-foreground);
    }
    .preset-chip.active {
      border-color: var(--vscode-focusBorder, #007acc);
      background: rgba(55, 148, 255, 0.16);
      color: var(--vscode-charts-blue, #3794ff);
      font-weight: 600;
    }
    .toggle-label {
      display: inline-flex;
      align-items: center;
      gap: 5px;
      font-size: 11.5px;
      cursor: pointer;
      padding: 0 4px;
    }
    .notice {
      display: none;
      padding: 5px 12px;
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
      grid-template-columns: minmax(0, 1fr) minmax(240px, 315px);
    }
    .hex-pane {
      min-width: 0;
      min-height: 0;
      overflow: auto;
      padding: 6px 10px;
      border-right: 1px solid var(--vscode-panel-border);
      font-family: var(--mambo-mono-font);
      font-size: 12px;
      line-height: 1.5;
      font-variant-numeric: tabular-nums;
      outline: none;
    }
    @media (max-width: 780px) {
      .workspace {
        grid-template-columns: 1fr;
        grid-template-rows: minmax(220px, 1fr) minmax(180px, 42%);
      }
      .hex-pane {
        border-right: none;
        border-bottom: 1px solid var(--vscode-panel-border);
      }
    }
    .hex-header, .hex-row {
      display: grid;
      grid-template-columns: 98px 1fr 158px;
      align-items: center;
      gap: 14px;
      white-space: nowrap;
    }
    .hex-header {
      position: sticky;
      top: 0;
      z-index: 2;
      padding: 4px 6px 6px 6px;
      margin-bottom: 4px;
      background: var(--vscode-editor-background);
      border-bottom: 1px solid var(--vscode-panel-border);
      color: var(--vscode-descriptionForeground, var(--vscode-foreground));
      font-size: 11px;
      font-weight: 600;
    }
    .hex-row {
      padding: 1px 6px;
      border-radius: 3px;
    }
    .hex-row:hover {
      background: var(--vscode-list-hoverBackground);
    }
    .hex-addr {
      color: var(--vscode-charts-blue, #3794ff);
      opacity: 0.9;
      user-select: text;
    }
    .hex-bytes {
      display: inline-flex;
      align-items: center;
      gap: 4px;
    }
    .hex-byte {
      display: inline-block;
      width: 22px;
      text-align: center;
      border-radius: 3px;
      cursor: pointer;
      user-select: none;
      transition: background-color 0.25s ease;
    }
    .hex-byte.gap-right { margin-right: 7px; }
    .hex-byte.zero { opacity: 0.48; }
    .hex-byte.changed {
      background: rgba(245, 158, 11, 0.34);
      color: var(--vscode-editorWarning-foreground, #f5b942);
      font-weight: 700;
    }
    .hex-byte.word-hl {
      background: rgba(55, 148, 255, 0.14);
    }
    .hex-byte.selected {
      background: var(--vscode-list-activeSelectionBackground, #094771);
      color: var(--vscode-list-activeSelectionForeground, #ffffff);
      outline: 1px solid var(--vscode-focusBorder, #3794ff);
      opacity: 1;
      font-weight: 700;
    }
    .ascii-col {
      display: inline-flex;
      letter-spacing: 0.5px;
      padding-left: 8px;
      border-left: 1px solid var(--vscode-panel-border);
    }
    .ascii-char {
      display: inline-block;
      width: 8.5px;
      text-align: center;
      cursor: pointer;
      border-radius: 2px;
    }
    .ascii-char.non-print { opacity: 0.42; }
    .ascii-char.changed {
      background: rgba(245, 158, 11, 0.32);
      color: var(--vscode-editorWarning-foreground, #f5b942);
    }
    .ascii-char.selected {
      background: var(--vscode-list-activeSelectionBackground, #094771);
      color: var(--vscode-list-activeSelectionForeground, #ffffff);
      opacity: 1;
    }
    .inspector-pane {
      min-width: 0;
      min-height: 0;
      overflow-y: auto;
      padding: 10px 12px;
      background: var(--vscode-sideBar-background, var(--vscode-editor-background));
      display: flex;
      flex-direction: column;
      gap: 10px;
    }
    .card {
      border: 1px solid var(--vscode-panel-border);
      border-radius: 5px;
      padding: 9px 10px;
      background: var(--vscode-editor-background);
    }
    .card-head {
      display: flex;
      align-items: center;
      justify-content: space-between;
      gap: 6px;
      margin-bottom: 8px;
    }
    .card-title {
      font-size: 11.5px;
      font-weight: 600;
      letter-spacing: 0.02em;
    }
    .addr-badge {
      font-family: var(--mambo-mono-font);
      font-size: 11.5px;
      padding: 1px 6px;
      border-radius: 3px;
      background: rgba(55, 148, 255, 0.16);
      color: var(--vscode-charts-blue, #3794ff);
      font-weight: 600;
    }
    .decode-table {
      width: 100%;
      border-collapse: collapse;
      font-variant-numeric: tabular-nums;
      font-size: 11.5px;
    }
    .decode-table td {
      padding: 4px 4px;
      border-bottom: 1px solid var(--vscode-panel-border);
    }
    .decode-table td:first-child {
      width: 60px;
      color: var(--vscode-descriptionForeground, var(--vscode-foreground));
      font-family: var(--mambo-mono-font);
      font-weight: 600;
    }
    .decode-table td:last-child {
      font-family: var(--mambo-mono-font);
      text-align: right;
      user-select: text;
      word-break: break-all;
    }
    .write-form {
      display: flex;
      flex-direction: column;
      gap: 7px;
    }
    .write-row {
      display: flex;
      gap: 6px;
    }
    .write-row select { width: 82px; }
    .write-row input { flex: 1; min-width: 0; font-family: var(--mambo-mono-font); }
    .gate-hint {
      font-size: 10.5px;
      line-height: 1.45;
      color: var(--vscode-editorWarning-foreground, #cca700);
    }
    .empty-msg {
      padding: 36px 20px;
      text-align: center;
      color: var(--vscode-descriptionForeground, var(--vscode-foreground));
    }
  </style>
</head>
<body>
  <div class="toolbar">
    <div class="bar-row">
      <span class="field-label">地址 / 符号</span>
      <input id="addrInput" type="text" placeholder="0x20000000 或 ELF 符号名" />
      <button id="goBtn" class="primary">读取</button>
      <button id="pickSymBtn">符号列表</button>
      <span class="field-label">长度</span>
      <select id="lenSelect" aria-label="字节长度">
        <option value="128">128 B</option>
        <option value="256" selected>256 B</option>
        <option value="512">512 B</option>
        <option value="1024">1024 B</option>
      </select>
      <button id="refreshBtn">刷新</button>
      <label class="toggle-label" title="开启后在 Debug 会话期间按周期读取并琥珀色高亮变化字节">
        <input id="autoTrackChk" type="checkbox" />
        自动追踪
      </label>
      <span class="addr-badge" id="probeModeBadge" title="当前硬件会话来源">待机</span>
      <button id="releaseBtn" title="停止自动追踪并释放所有 USB/HID 探针句柄">停止/释放</button>
    </div>
    <div class="bar-row" id="presetsRow">
      <span class="field-label">芯片段快捷跳转:</span>
    </div>
  </div>

  <div id="noticeBar" class="notice"></div>

  <div class="workspace">
    <div class="hex-pane" id="hexPane" tabindex="0"></div>
    <aside class="inspector-pane">
      <div class="card">
        <div class="card-head">
          <span class="card-title">实时解码检视</span>
          <span class="addr-badge" id="selAddrBadge">0x20000000</span>
        </div>
        <div class="bar-row" style="margin-bottom: 6px; justify-content: space-between;">
          <span class="field-label" id="selOffsetMeta">偏移 +0x00</span>
          <select id="endianSelect" style="height:21px;font-size:11px;">
            <option value="le" selected>Little Endian</option>
            <option value="be">Big Endian</option>
          </select>
        </div>
        <table class="decode-table" id="decodeTable"></table>
      </div>

      <div class="card">
        <div class="card-head">
          <span class="card-title">写入新值（安全门禁保护）</span>
        </div>
        <div class="write-form">
          <div class="write-row">
            <select id="writeTypeSelect" aria-label="写入数据类型">
              <option value="u8">u8</option>
              <option value="i8">i8</option>
              <option value="u16">u16</option>
              <option value="i16">i16</option>
              <option value="u32" selected>u32</option>
              <option value="i32">i32</option>
              <option value="f32">f32</option>
              <option value="hex">hex</option>
            </select>
            <input id="writeValueInput" type="text" placeholder="输入新值，如 0x1234 或 3.14" />
          </div>
          <button id="writeBtn" class="danger">写入目标内存 (Level 2)</button>
          <div class="gate-hint">
            直接改写目标 MCU SRAM/外设寄存器可能改变电机或外设状态，提交后将触发 Level 2 物理安全确认门禁。
          </div>
        </div>
      </div>
    </aside>
  </div>

  <script nonce="${nonce}">
    (function () {
      const vscode = acquireVsCodeApi();
      const els = {
        addrInput: document.getElementById('addrInput'),
        goBtn: document.getElementById('goBtn'),
        pickSymBtn: document.getElementById('pickSymBtn'),
        lenSelect: document.getElementById('lenSelect'),
        refreshBtn: document.getElementById('refreshBtn'),
        autoTrackChk: document.getElementById('autoTrackChk'),
        probeModeBadge: document.getElementById('probeModeBadge'),
        releaseBtn: document.getElementById('releaseBtn'),
        presetsRow: document.getElementById('presetsRow'),
        noticeBar: document.getElementById('noticeBar'),
        hexPane: document.getElementById('hexPane'),
        selAddrBadge: document.getElementById('selAddrBadge'),
        selOffsetMeta: document.getElementById('selOffsetMeta'),
        endianSelect: document.getElementById('endianSelect'),
        decodeTable: document.getElementById('decodeTable'),
        writeTypeSelect: document.getElementById('writeTypeSelect'),
        writeValueInput: document.getElementById('writeValueInput'),
        writeBtn: document.getElementById('writeBtn'),
      };

      let currentState = null;

      function submitAddress() {
        const q = els.addrInput.value.trim();
        if (!q) return;
        vscode.postMessage({
          type: 'readAddress',
          query: q,
          length: Number(els.lenSelect.value),
        });
      }

      els.goBtn.addEventListener('click', submitAddress);
      els.addrInput.addEventListener('keydown', (e) => {
        if (e.key === 'Enter') submitAddress();
      });
      els.pickSymBtn.addEventListener('click', () => vscode.postMessage({ type: 'pickSymbol' }));
      els.lenSelect.addEventListener('change', () => {
        vscode.postMessage({ type: 'setLength', length: Number(els.lenSelect.value) });
      });
      els.refreshBtn.addEventListener('click', () => vscode.postMessage({ type: 'refresh' }));
      els.autoTrackChk.addEventListener('change', () => {
        vscode.postMessage({ type: 'toggleAutoTrack', enabled: els.autoTrackChk.checked });
      });
      els.releaseBtn.addEventListener('click', () => {
        vscode.postMessage({ type: 'releaseProbe' });
      });
      els.endianSelect.addEventListener('change', () => {
        vscode.postMessage({ type: 'setEndian', littleEndian: els.endianSelect.value === 'le' });
      });
      els.writeBtn.addEventListener('click', () => {
        if (!currentState) return;
        const val = els.writeValueInput.value.trim();
        if (!val) return;
        vscode.postMessage({
          type: 'writeMemory',
          offset: currentState.selectedOffset || 0,
          valueType: els.writeTypeSelect.value,
          value: val,
        });
      });

      els.hexPane.addEventListener('keydown', (e) => {
        if (!currentState || !Array.isArray(currentState.bytes) || currentState.bytes.length === 0) return;
        let next = currentState.selectedOffset || 0;
        if (e.key === 'ArrowRight') next += 1;
        else if (e.key === 'ArrowLeft') next -= 1;
        else if (e.key === 'ArrowDown') next += 16;
        else if (e.key === 'ArrowUp') next -= 16;
        else return;
        e.preventDefault();
        next = Math.max(0, Math.min(currentState.bytes.length - 1, next));
        vscode.postMessage({ type: 'selectOffset', offset: next });
      });

      function renderPresets(presets, activeAddress) {
        els.presetsRow.textContent = '';
        const lbl = document.createElement('span');
        lbl.className = 'field-label';
        lbl.textContent = '芯片段快捷跳转:';
        els.presetsRow.appendChild(lbl);

        for (const p of presets || []) {
          const btn = document.createElement('button');
          btn.className = 'preset-chip' + (p.address === activeAddress ? ' active' : '');
          btn.textContent = p.label;
          btn.title = p.description + ' (0x' + (p.address >>> 0).toString(16).toUpperCase().padStart(8, '0') + ')';
          btn.addEventListener('click', () => {
            vscode.postMessage({ type: 'jumpPreset', address: p.address, label: p.label });
          });
          els.presetsRow.appendChild(btn);
        }
      }

      function renderHexGrid(st) {
        els.hexPane.textContent = '';
        const bytes = Array.isArray(st.bytes) ? st.bytes : [];
        if (bytes.length === 0) {
          const empty = document.createElement('div');
          empty.className = 'empty-msg';
          empty.textContent = '暂无内存快照。请输入地址/符号或点击上方芯片段按钮读取目标内存。';
          els.hexPane.appendChild(empty);
          return;
        }

        const changedSet = new Set(Array.isArray(st.changedOffsets) ? st.changedOffsets : []);
        const sel = st.selectedOffset || 0;
        const wordStart = sel - (sel % 4);

        const header = document.createElement('div');
        header.className = 'hex-header';
        const hAddr = document.createElement('span');
        hAddr.textContent = 'Address';
        const hBytes = document.createElement('span');
        hBytes.className = 'hex-bytes';
        for (let c = 0; c < 16; c++) {
          const sp = document.createElement('span');
          sp.className = 'hex-byte' + (c === 7 ? ' gap-right' : '');
          sp.textContent = c.toString(16).toUpperCase().padStart(2, '0');
          hBytes.appendChild(sp);
        }
        const hAscii = document.createElement('span');
        hAscii.textContent = 'ASCII';
        header.appendChild(hAddr);
        header.appendChild(hBytes);
        header.appendChild(hAscii);
        els.hexPane.appendChild(header);

        for (let rowOff = 0; rowOff < bytes.length; rowOff += 16) {
          const row = document.createElement('div');
          row.className = 'hex-row';

          const addrSpan = document.createElement('span');
          addrSpan.className = 'hex-addr';
          addrSpan.textContent =
            '0x' + ((st.address + rowOff) >>> 0).toString(16).toUpperCase().padStart(8, '0');

          const bytesWrap = document.createElement('span');
          bytesWrap.className = 'hex-bytes';

          const asciiWrap = document.createElement('span');
          asciiWrap.className = 'ascii-col';

          for (let col = 0; col < 16; col++) {
            const off = rowOff + col;
            if (off >= bytes.length) break;
            const b = bytes[off];
            const isSel = off === sel;
            const isWord = off >= wordStart && off < wordStart + 4;
            const isChg = changedSet.has(off);

            const bSpan = document.createElement('span');
            bSpan.className =
              'hex-byte' +
              (col === 7 ? ' gap-right' : '') +
              (b === 0 ? ' zero' : '') +
              (isWord ? ' word-hl' : '') +
              (isChg ? ' changed' : '') +
              (isSel ? ' selected' : '');
            bSpan.textContent = b.toString(16).toUpperCase().padStart(2, '0');
            bSpan.addEventListener('click', () => {
              vscode.postMessage({ type: 'selectOffset', offset: off });
            });
            bytesWrap.appendChild(bSpan);

            const printable = b >= 0x20 && b <= 0x7e;
            const aSpan = document.createElement('span');
            aSpan.className =
              'ascii-char' +
              (!printable ? ' non-print' : '') +
              (isChg ? ' changed' : '') +
              (isSel ? ' selected' : '');
            aSpan.textContent = printable ? String.fromCharCode(b) : '.';
            aSpan.addEventListener('click', () => {
              vscode.postMessage({ type: 'selectOffset', offset: off });
            });
            asciiWrap.appendChild(aSpan);
          }

          row.appendChild(addrSpan);
          row.appendChild(bytesWrap);
          row.appendChild(asciiWrap);
          els.hexPane.appendChild(row);
        }
      }

      function renderInspector(st) {
        const d = st.decoded;
        els.decodeTable.textContent = '';
        if (!d) {
          els.selAddrBadge.textContent = st.addressHex || '—';
          els.selOffsetMeta.textContent = '未选中字节';
          return;
        }
        els.selAddrBadge.textContent = d.addressHex;
        const symSuffix = st.activeSymbol ? ' · ' + st.activeSymbol : '';
        els.selOffsetMeta.textContent =
          '偏移 +0x' + d.offset.toString(16).toUpperCase().padStart(2, '0') + symSuffix;

        const fields = [
          ['u8', d.u8],
          ['i8', d.i8],
          ['u16', d.u16],
          ['i16', d.i16],
          ['u32', d.u32],
          ['i32', d.i32],
          ['f32', d.f32],
          ['hex', d.hex],
          ['bin', d.bin],
          ['ASCII', d.ascii],
        ];
        for (const [k, v] of fields) {
          const tr = document.createElement('tr');
          const tdK = document.createElement('td');
          tdK.textContent = k;
          const tdV = document.createElement('td');
          tdV.textContent = v;
          tr.appendChild(tdK);
          tr.appendChild(tdV);
          els.decodeTable.appendChild(tr);
        }
      }

      window.addEventListener('message', (event) => {
        const msg = event.data;
        if (!msg || msg.type !== 'state' || !msg.state) return;
        const st = msg.state;
        currentState = st;

        if (document.activeElement !== els.addrInput) {
          els.addrInput.value = st.queryInput || st.addressHex || '';
        }
        els.lenSelect.value = String(st.length || 256);
        els.autoTrackChk.checked = Boolean(st.autoTrack);
        els.endianSelect.value = st.littleEndian === false ? 'be' : 'le';
        if (els.probeModeBadge) {
          els.probeModeBadge.textContent = st.debugSessionActive
            ? 'Debug 复用 (' + (st.probeName || 'GDB') + ')'
            : '未连 Debug (不占探针)';
        }

        if (st.notice && st.notice.text) {
          els.noticeBar.className = 'notice visible ' + (st.notice.level || 'info');
          els.noticeBar.textContent = st.notice.text;
        } else {
          els.noticeBar.className = 'notice';
          els.noticeBar.textContent = '';
        }

        renderPresets(st.presets, st.address);
        renderHexGrid(st);
        renderInspector(st);
      });

      vscode.postMessage({ type: 'ready' });
    })();
  </script>
</body>
</html>`;
  }
}
