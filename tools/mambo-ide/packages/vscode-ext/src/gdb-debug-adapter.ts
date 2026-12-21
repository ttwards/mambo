// SPDX-License-Identifier: Apache-2.0

import * as vscode from 'vscode';
import {
  miArray,
  miListItems,
  miNumber,
  miString,
  miTuple,
  parseMiLine,
  quoteMiString,
  type MiExecAsyncRecord,
  type MiNotifyAsyncRecord,
  type MiResultRecord,
  type MiTuple,
  type MiValue,
} from './gdb-mi-parser';
import { HardwareArbiter } from './hardware-arbiter';
import { MamboFsProvider, normalizeMamboPath } from './mambo-fs-provider';
import type {
  FlashRunnerId,
  RtosThreadSnapshot,
  SerialPlotterExtensionApi,
  SupportedBoardId,
} from './types';

// ============================================================================
// 外部解耦依赖接口（与 CortexMRspServer / GdbWasmHost 零耦合）
// ============================================================================

export interface GdbProcessHandle {
  stdin(text: string): void;
  remote(bytes: Uint8Array): void;
  exited: Promise<unknown>;
  terminate?(): void;
}

export interface RspSessionHandle {
  feedBytes(bytes: Uint8Array): void;
  readTargetMemory(addr: number, length: number): Promise<Uint8Array>;
  writeTargetU32(addr: number, value: number): Promise<void>;
  listRtosThreads?(forceRefresh?: boolean): Promise<readonly RtosThreadSnapshot[]>;
  dispose(): Promise<void>;
}

export interface MamboGdbDebugDeps {
  fs: MamboFsProvider;
  arbiter: HardwareArbiter;
  getDefaults(): {
    app: string;
    board: SupportedBoardId;
    runner: FlashRunnerId;
    swdSpeedKhz?: number;
  };
  hasJspi(): boolean;
  /** 触发前置构建或烧录（可选） */
  ensureBuiltElf?(opts: {
    board: SupportedBoardId;
    app: string;
    debug: boolean;
    flashBeforeDebug?: boolean;
    runner: FlashRunnerId;
  }): Promise<{ elfBytes: Uint8Array; elfPath: string }>;
  /** 连接物理调试器并创建 RSP 会话 */
  openRspSession(opts: {
    board: SupportedBoardId;
    runner: FlashRunnerId;
    swdSpeedKhz?: number;
    elfBytes?: Uint8Array;
    onReply: (bytes: Uint8Array) => void;
    onLog?: (msg: string) => void;
  }): Promise<RspSessionHandle>;
  /** 按需下载并启动 arm-none-eabi-gdb-wasm 实例 */
  startGdb(opts: {
    files: Record<string, Uint8Array>;
    args: string[];
    onStdout: (text: string) => void;
    onStderr: (text: string) => void;
    onRemote: (bytes: Uint8Array) => void;
    onProgress?: (msg: string) => void;
  }): Promise<GdbProcessHandle>;
  /** 按需解析本地工作区外（如 Zephyr 内核 / Board SDK）的只读调试源码 */
  resolveExternalSource?(
    board: SupportedBoardId,
    rawPath: string
  ): Promise<{ content: string; origin?: string; mimeType?: string } | null>;
  /** 停核时通知 SVD 外设视图等订阅者刷新 */
  onTargetStopped?(reason: string): void;
  onSessionStateChange?(active: boolean, adapter: MamboGdbDebugAdapter | null): void;
}

/** 兼容别名 */
export type GdbDebugSessionDeps = MamboGdbDebugDeps;

export interface MamboGdbLaunchConfig {
  type?: string;
  request?: 'launch' | 'attach';
  name?: string;
  board?: SupportedBoardId;
  app?: string;
  runner?: FlashRunnerId;
  swdSpeedKhz?: number;
  program?: string;
  elfPath?: string;
  buildBeforeDebug?: boolean;
  flashBeforeDebug?: boolean;
  stopAtEntry?: boolean;
  runToEntryPoint?: string | false;
  powerDisconnectedConfirmed?: boolean;
  initiator?: 'user' | 'agent';
  gdbInitCommands?: string[];
  miTimeoutMs?: number;
}

// ============================================================================
// 标准 DAP 协议轻量类型定义（零第三方依赖，Node/Browser 通用）
// ============================================================================

interface DapProtocolMessage {
  seq: number;
  type: 'request' | 'response' | 'event';
}

interface DapRequest extends DapProtocolMessage {
  type: 'request';
  command: string;
  arguments?: Record<string, unknown>;
}

interface DapResponse extends DapProtocolMessage {
  type: 'response';
  request_seq: number;
  success: boolean;
  command: string;
  message?: string;
  body?: Record<string, unknown>;
}

interface DapEvent extends DapProtocolMessage {
  type: 'event';
  event: string;
  body?: Record<string, unknown>;
}

interface DapSource {
  name?: string;
  path?: string;
  sourceReference?: number;
  origin?: string;
  presentationHint?: 'normal' | 'emphasize' | 'deemphasize';
}

interface DapSourceBreakpoint {
  line: number;
  column?: number;
  condition?: string;
  hitCondition?: string;
  logMessage?: string;
}

interface DapFunctionBreakpoint {
  name: string;
  condition?: string;
  hitCondition?: string;
}

interface DapBreakpoint {
  id?: number;
  verified: boolean;
  message?: string;
  source?: DapSource;
  line?: number;
  instructionReference?: string;
}

interface DapStackFrame {
  id: number;
  name: string;
  source?: DapSource;
  line: number;
  column: number;
  instructionPointerReference?: string;
}

interface DapScope {
  name: string;
  presentationHint?: 'arguments' | 'locals' | 'registers';
  variablesReference: number;
  expensive: boolean;
}

interface DapVariable {
  name: string;
  value: string;
  type?: string;
  evaluateName?: string;
  variablesReference: number;
}

// ============================================================================
// 内部句柄与辅助工具
// ============================================================================

interface PendingMiCommand {
  command: string;
  resolve: (rec: MiResultRecord) => void;
  reject: (err: Error) => void;
  timer: ReturnType<typeof setTimeout>;
}

interface FrameHandle {
  level: number;
  threadId: number;
}

type VariableHandle =
  | {
      kind: 'locals';
      frame: FrameHandle;
      localVarNames: Map<string, string>;
    }
  | {
      kind: 'registers';
      frame: FrameHandle;
    }
  | {
      kind: 'varobj';
      varName: string;
      evaluateName: string;
      type?: string;
      childVarNames: Map<string, string>;
    };

const DEFAULT_ELF_WORKSPACE_PATH = 'build/zephyr/zephyr.elf';
const GDB_VIRTUAL_ELF_PATH = '/build/zephyr/zephyr.elf';
const DEFAULT_MI_TIMEOUT_MS = 15000;

const CORTEX_M_REGISTER_PRIORITY = new Map<string, number>([
  ['r0', 0],
  ['r1', 1],
  ['r2', 2],
  ['r3', 3],
  ['r4', 4],
  ['r5', 5],
  ['r6', 6],
  ['r7', 7],
  ['r8', 8],
  ['r9', 9],
  ['r10', 10],
  ['r11', 11],
  ['r12', 12],
  ['sp', 13],
  ['r13', 13],
  ['lr', 14],
  ['r14', 14],
  ['pc', 15],
  ['r15', 15],
  ['xpsr', 16],
  ['cpsr', 17],
  ['msp', 18],
  ['psp', 19],
  ['primask', 20],
  ['basepri', 21],
  ['faultmask', 22],
  ['control', 23],
  ['fpscr', 24],
]);

/** 模块级单活物理硬件调试锁，防止两个调试会话并发抢占同一 ST-Link / CMSIS-DAP 探针 */
let activeHardwareDebugOwner: MamboGdbDebugAdapter | null = null;

const BASE64_CHARS = 'ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/';

function encodeBase64(bytes: Uint8Array): string {
  if (typeof globalThis.btoa === 'function') {
    let bin = '';
    const chunk = 0x8000;
    for (let i = 0; i < bytes.byteLength; i += chunk) {
      const sub = bytes.subarray(i, Math.min(i + chunk, bytes.byteLength));
      bin += String.fromCharCode(...sub);
    }
    return globalThis.btoa(bin);
  }
  let out = '';
  for (let i = 0; i < bytes.byteLength; i += 3) {
    const b0 = bytes[i];
    const has1 = i + 1 < bytes.byteLength;
    const has2 = i + 2 < bytes.byteLength;
    const b1 = has1 ? bytes[i + 1] : 0;
    const b2 = has2 ? bytes[i + 2] : 0;
    const triple = (b0 << 16) | (b1 << 8) | b2;
    out += BASE64_CHARS[(triple >>> 18) & 0x3f];
    out += BASE64_CHARS[(triple >>> 12) & 0x3f];
    out += has1 ? BASE64_CHARS[(triple >>> 6) & 0x3f] : '=';
    out += has2 ? BASE64_CHARS[triple & 0x3f] : '=';
  }
  return out;
}

function decodeBase64(b64: string): Uint8Array {
  const cleaned = b64.replace(/\s+/g, '');
  if (!cleaned) return new Uint8Array(0);
  if (typeof globalThis.atob === 'function') {
    const bin = globalThis.atob(cleaned);
    const out = new Uint8Array(bin.length);
    for (let i = 0; i < bin.length; i++) {
      out[i] = bin.charCodeAt(i);
    }
    return out;
  }
  const bytes: number[] = [];
  for (let i = 0; i < cleaned.length; i += 4) {
    const c0 = BASE64_CHARS.indexOf(cleaned[i]);
    const c1 = BASE64_CHARS.indexOf(cleaned[i + 1]);
    const c2 = cleaned[i + 2] === '=' ? -1 : BASE64_CHARS.indexOf(cleaned[i + 2]);
    const c3 = cleaned[i + 3] === '=' ? -1 : BASE64_CHARS.indexOf(cleaned[i + 3]);
    if (c0 < 0 || c1 < 0) break;
    bytes.push((c0 << 2) | (c1 >>> 4));
    if (c2 >= 0) {
      bytes.push(((c1 & 0x0f) << 4) | (c2 >>> 2));
      if (c3 >= 0) {
        bytes.push(((c2 & 0x03) << 6) | c3);
      }
    }
  }
  return new Uint8Array(bytes);
}

function parseMemoryAddress(raw: string): number {
  const s = raw.trim();
  if (/^0x[0-9a-fA-F]+$/i.test(s)) {
    return Number.parseInt(s.slice(2), 16) >>> 0;
  }
  if (/^\d+$/.test(s)) {
    return Number.parseInt(s, 10) >>> 0;
  }
  throw new Error(`无效的内存地址引用: "${raw}"`);
}

function formatHex32(addr: number): string {
  return `0x${(addr >>> 0).toString(16).padStart(8, '0')}`;
}

function formatMiArg(arg: string): string {
  if (/^[A-Za-z0-9_./:@+-]+$/.test(arg)) {
    return arg;
  }
  return quoteMiString(arg);
}

function basenamePosix(path: string): string {
  const cleaned = path.replace(/\\/g, '/').replace(/\/+$/, '');
  const idx = cleaned.lastIndexOf('/');
  return idx >= 0 ? cleaned.slice(idx + 1) : cleaned;
}

/**
 * 从 GDB DWARF 返回的 `fullname` / `file` 中提取剥离 CI / 容器前缀后的
 * `zephyr/...`、`modules/...`、`sdk/generated/...` 候选相对路径列表。
 */
function extractOverlaySourceCandidates(rawPaths: Array<string | undefined>): string[] {
  const out: string[] = [];
  const push = (candidate: string | undefined) => {
    if (!candidate) return;
    const cleaned = candidate.replace(/^\/+/, '').replace(/\/+/g, '/');
    if (cleaned && !out.includes(cleaned)) {
      out.push(cleaned);
    }
  };

  const prefixStrippers: RegExp[] = [
    /^\/+__w\/[^/]+\/[^/]+\//i,
    /^\/+__w\/[^/]+\//i,
    /^\/+home\/runner\/work\/[^/]+\/[^/]+\//i,
    /^\/+home\/runner\/work\/[^/]+\//i,
    /^\/+workspace\/sdk\//i,
    /^\/+workspace\//i,
    /^\/+workdir\//i,
    /^\/+sdk\//i,
  ];

  const anchorRe = /(?:^|\/)((?:zephyr|modules|sdk\/generated|build\/zephyr)\/.+)$/i;

  for (const raw of rawPaths) {
    if (!raw) continue;
    // 统一 POSIX 风格并清理 `.` / `..` 与盘符
    const normalizedSlashes = raw
      .replace(/\\/g, '/')
      .replace(/^mambo-fs:\/\/[^/]*/i, '')
      .replace(/^mambo-fs:/i, '')
      .replace(/^[A-Za-z]:/, '')
      .replace(/\/+/g, '/');

    const leadingSlash = normalizedSlashes.startsWith('/');
    const stack: string[] = [];
    for (const seg of normalizedSlashes.split('/')) {
      if (!seg || seg === '.') continue;
      if (seg === '..') {
        if (stack.length > 0) stack.pop();
      } else {
        stack.push(seg);
      }
    }
    const posix = `${leadingSlash ? '/' : ''}${stack.join('/')}`;
    if (!posix || posix === '/') continue;

    // 1. 尝试显式剥离已知 CI / 工作区前缀
    for (const re of prefixStrippers) {
      if (re.test(posix)) {
        const stripped = posix.replace(re, '');
        if (/^(?:zephyr|modules|sdk\/generated|build\/zephyr)\//i.test(stripped)) {
          push(stripped);
        }
      }
    }

    // 2. 扫描路径内所有 zephyr/、modules/、sdk/generated/、build/zephyr/ 锚点
    //    （兼容如 `/__w/zephyr/zephyr/include/zephyr/kernel.h` 多重嵌套）
    let scan = posix;
    let guard = 0;
    while (scan && guard++ < 8) {
      const m = anchorRe.exec(scan);
      if (!m) break;
      const tail = m[1];
      push(tail);
      const nextSlash = tail.indexOf('/');
      if (nextSlash < 0) break;
      scan = tail.slice(nextSlash + 1);
    }
  }

  return out;
}

function shouldCreateVarObj(type: string | undefined, value: string | undefined): boolean {
  const t = (type ?? '').trim();
  const v = (value ?? '').trim();
  if (!v) return true;
  if (v.startsWith('{') || v.startsWith('[')) return true;
  if (t.includes('*') || t.includes('[') || /\b(?:struct|union|class)\b/.test(t)) return true;
  return false;
}

function buildChildEvaluateName(parentExpr: string, childExp: string, parentType?: string): string {
  if (!parentExpr) return childExp;
  if (/^\d+$/.test(childExp)) {
    return `${parentExpr}[${childExp}]`;
  }
  if (childExp.startsWith('*')) {
    return `*(${parentExpr})`;
  }
  if (childExp === 'public' || childExp === 'private' || childExp === 'protected') {
    return parentExpr;
  }
  const isPointer = Boolean(parentType && parentType.trim().endsWith('*'));
  return isPointer ? `(${parentExpr})->${childExp}` : `${parentExpr}.${childExp}`;
}

export interface DapDisassembledInstruction {
  address: string;
  instructionBytes?: string;
  instruction: string;
  symbol?: string;
  location?: DapSource;
  line?: number;
  endLine?: number;
}

export interface CoreRegisterSnapshotEntry {
  readonly name: string;
  readonly rawHex: string;
  readonly numericValue?: number;
  readonly group: 'core' | 'special' | 'fpu';
}

/**
 * 解析 GDB MI `-data-disassemble` 输出（同时兼容 `-- 5` / `-- 1` 源码混合结构 `src_and_asm_line`
 * 与 `-- 4` / `-- 0` 平铺汇编指令），将每段对应 C 源码仅在首条指令上标注 `location` / `line`，
 * 严格遵循 DAP 规范，使 VS Code Disassembly View 与 C 代码视图实时同步高亮而不重复插行。
 */
export function parseMiDisassembleResult(
  asmInsns: MiValue | undefined,
  resolveSource: (file?: string, fullname?: string) => DapSource | undefined,
  maxCount: number,
  resolveSymbols = true,
  fallbackAddr = '0x00000000'
): DapDisassembledInstruction[] {
  const out: DapDisassembledInstruction[] = [];
  const rawList = miArray(asmInsns);
  let lastSourceLineKey = '';

  const pushInstructionTuple = (
    tup: MiTuple,
    groupSource?: DapSource,
    groupLine?: number
  ): boolean => {
    if (out.length >= maxCount) return false;
    const addr = miString(tup.address) ?? fallbackAddr;
    const inst = miString(tup.inst) ?? '';
    const opcodes = miString(tup.opcodes)?.trim();
    const funcName = miString(tup['func-name']);
    const off = miString(tup.offset);
    const entry: DapDisassembledInstruction = {
      address: addr,
      instruction: inst,
      ...(opcodes ? { instructionBytes: opcodes } : {}),
      ...(resolveSymbols && funcName
        ? { symbol: off && off !== '0' ? `${funcName}+${off}` : funcName }
        : {}),
    };

    if (groupSource && groupLine !== undefined && groupLine > 0) {
      const srcKey = `${groupSource.path ?? groupSource.sourceReference ?? groupSource.name ?? ''}:${groupLine}`;
      if (srcKey !== lastSourceLineKey) {
        entry.location = groupSource;
        entry.line = groupLine;
        entry.endLine = groupLine;
        lastSourceLineKey = srcKey;
      }
    } else if (groupSource === undefined && groupLine === undefined) {
      lastSourceLineKey = '';
    }

    out.push(entry);
    return out.length < maxCount;
  };

  for (const item of rawList) {
    if (out.length >= maxCount) break;
    const tup = miTuple(item);
    if (!tup) continue;

    const srcGroup = miTuple(tup.src_and_asm_line) ?? ('line_asm_insn' in tup ? tup : undefined);
    if (srcGroup && 'line_asm_insn' in srcGroup) {
      const file = miString(srcGroup.file);
      const fullname = miString(srcGroup.fullname);
      const lineNum = miNumber(srcGroup.line);
      const source = lineNum && lineNum > 0 ? resolveSource(file, fullname) : undefined;
      const groupInsns = miArray(srcGroup.line_asm_insn);
      for (const insnVal of groupInsns) {
        const insnTup = miTuple(insnVal);
        if (!insnTup) continue;
        if (!pushInstructionTuple(insnTup, source, lineNum)) break;
      }
      continue;
    }

    pushInstructionTuple(tup);
  }

  return out;
}

function classifyCortexRegisterGroup(regName: string): 'core' | 'special' | 'fpu' {
  const lower = regName.toLowerCase();
  if (/^(?:r\d{1,2}|sp|lr|pc)$/.test(lower)) return 'core';
  if (/^(?:s\d{1,2}|d\d{1,2}|fpscr|f\d)$/.test(lower)) return 'fpu';
  return 'special';
}

function mapMiStopReasonToDap(miReason: string | undefined, signalName?: string): {
  dapReason: string;
  description?: string;
} {
  switch (miReason) {
    case 'breakpoint-hit':
      return { dapReason: 'breakpoint' };
    case 'watchpoint-trigger':
    case 'read-watchpoint-trigger':
    case 'access-watchpoint-trigger':
      return { dapReason: 'data breakpoint' };
    case 'end-stepping-range':
    case 'function-finished':
    case 'location-reached':
      return { dapReason: 'step' };
    case 'signal-received':
      if (signalName === 'SIGINT') {
        return { dapReason: 'pause' };
      }
      return {
        dapReason: 'exception',
        description: signalName ? `Target halted by signal ${signalName}` : 'Target exception',
      };
    default:
      return { dapReason: 'pause' };
  }
}

// ============================================================================
// VS Code 原生内联 GDB Debug Adapter
// ============================================================================

export class MamboGdbDebugAdapter implements vscode.DebugAdapter {
  private readonly _onDidSendMessage = new vscode.EventEmitter<vscode.DebugProtocolMessage>();
  readonly onDidSendMessage: vscode.Event<vscode.DebugProtocolMessage> = this._onDidSendMessage.event;

  private readonly deps: MamboGdbDebugDeps;
  private dapSeq = 1;
  private nextMiToken = 1;
  private miTimeoutMs = DEFAULT_MI_TIMEOUT_MS;

  private gdbProcess: GdbProcessHandle | null = null;
  private rspSession: RspSessionHandle | null = null;
  private plotterApi: SerialPlotterExtensionApi | undefined;
  private probeSuspended = false;

  private stdoutBuffer = '';
  private readonly pendingCommands = new Map<number, PendingMiCommand>();

  private sessionActive = false;
  private disposed = false;
  private targetRunning = false;
  private isAttachMode = false;
  private currentThreadId = 1;
  private currentApp = '';
  private currentBoard: SupportedBoardId = 'robomaster_board_c';
  private nextSourceRef = 1;
  private readonly sourceRefByKey = new Map<string, number>();
  private readonly sourceMetaByRef = new Map<number, { rawPath: string; relPath: string }>();
  private plotterWasConnectedBeforeDebug = false;
  private entryPoint: string | undefined;
  private stopAtEntry = false;
  private shouldContinueOnConfigDone = false;

  private launchInFlight = false;
  private launchReadyResolve: (() => void) | null = null;
  private launchReadyReject: ((err: Error) => void) | null = null;
  private launchReadyPromise: Promise<void> | null = null;

  /** 双向路径映射缓存：相对路径 -> VS Code 传入的原始 URI 字符串 */
  private readonly sourceUriCache = new Map<string, string>();
  /** 源文件相对路径 -> GDB 断点编号列表 */
  private readonly sourceBreakpointIds = new Map<string, number[]>();
  /** 函数断点 GDB 编号列表 */
  private functionBreakpointIds: number[] = [];
  /** 若 `setBreakpoints` 早于 `launch` 到达，暂存并在初始化完成后补发 */
  private readonly pendingSourceBreakpoints = new Map<
    string,
    { rawPath: string; breakpoints: DapSourceBreakpoint[] }
  >();
  private pendingFunctionBreakpoints: DapFunctionBreakpoint[] | null = null;

  /** 停核周期内分配的栈帧 / 作用域 / 变量句柄 */
  private nextHandleId = 1;
  private readonly frameHandles = new Map<number, FrameHandle>();
  private readonly variableHandles = new Map<number, VariableHandle>();
  private readonly createdVarObjs = new Set<string>();
  private registerNamesCache: string[] | null = null;

  /** 串行化 SWD 内存访问队列，确保 SVD 外设视图与 DAP readMemory/writeMemory 零冲突 */
  private memOpQueue: Promise<unknown> = Promise.resolve();

  constructor(deps: MamboGdbDebugDeps) {
    this.deps = deps;
  }

  /** 当前会话是否处于活跃状态 */
  isActive(): boolean {
    return this.sessionActive && !this.disposed;
  }

  /** 目标 CPU 当前是否处于停核状态 */
  isTargetStopped(): boolean {
    return this.sessionActive && !this.disposed && !this.targetRunning;
  }

  // --------------------------------------------------------------------------
  // 公共内存读写 API（供 SvdPeripheralViewProvider 在停核时零冲突共享调试连接）
  // --------------------------------------------------------------------------

  async readMemoryBlock(addr: number, length: number): Promise<Uint8Array> {
    if (length <= 0) return new Uint8Array(0);
    return this.enqueueMemoryOp(async () => {
      const rsp = this.requireRspSession();
      return rsp.readTargetMemory(addr >>> 0, length);
    });
  }

  async readMemoryU32(addr: number): Promise<number> {
    const bytes = await this.readMemoryBlock(addr >>> 0, 4);
    if (bytes.byteLength < 4) {
      throw new Error(`读取 32 位内存失败 (${formatHex32(addr)}): 仅返回 ${bytes.byteLength} 字节`);
    }
    const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
    return view.getUint32(0, true) >>> 0;
  }

  async writeMemoryU32(addr: number, value: number): Promise<void> {
    await this.enqueueMemoryOp(async () => {
      const rsp = this.requireRspSession();
      await rsp.writeTargetU32(addr >>> 0, value >>> 0);
    });
  }

  async getRtosThreads(forceRefresh = false): Promise<readonly RtosThreadSnapshot[]> {
    return this.enqueueMemoryOp(async () => {
      const rsp = this.requireRspSession();
      if (!rsp.listRtosThreads) return [];
      return rsp.listRtosThreads(forceRefresh);
    });
  }

  async readCoreRegistersSnapshot(): Promise<CoreRegisterSnapshotEntry[]> {
    if (!this.isTargetStopped() || !this.gdbProcess) {
      return [];
    }
    const vars = await this.fetchRegisterVariables();
    return vars.map((v) => {
      const raw = v.value.trim();
      const parsed = /^0x[0-9a-f]+$/i.test(raw)
        ? parseInt(raw, 16) >>> 0
        : /^-?\d+$/.test(raw)
          ? Number(raw) >>> 0
          : undefined;
      return {
        name: v.name,
        rawHex: parsed !== undefined ? formatHex32(parsed) : raw,
        ...(parsed !== undefined ? { numericValue: parsed } : {}),
        group: classifyCortexRegisterGroup(v.name),
      };
    });
  }

  async writeCoreRegister(regName: string, expr: string): Promise<void> {
    if (!this.isTargetStopped() || !this.gdbProcess) {
      throw new Error('仅在目标 CPU 停核暂停时允许修改核心寄存器。');
    }
    const cleanName = regName.trim();
    if (!/^[A-Za-z_][A-Za-z0-9_]*$/.test(cleanName)) {
      throw new Error(`非法寄存器名: ${regName}`);
    }
    await this.sendMiCommand(`-gdb-set $${cleanName} = ${expr.trim()}`);
  }

  private requireRspSession(): RspSessionHandle {
    if (!this.rspSession || this.disposed) {
      throw new Error('当前没有活跃的硬件 RSP 调试连接。');
    }
    return this.rspSession;
  }

  private enqueueMemoryOp<T>(fn: () => Promise<T>): Promise<T> {
    const next = this.memOpQueue.then(fn, fn);
    this.memOpQueue = next.catch(() => {
      // 防止单次失败毒化后续内存访问队列
    });
    return next;
  }

  // --------------------------------------------------------------------------
  // VS Code DebugAdapter 消息入口
  // --------------------------------------------------------------------------

  handleMessage(message: vscode.DebugProtocolMessage): void {
    const msg = message as Partial<DapRequest>;
    if (!msg || msg.type !== 'request' || typeof msg.command !== 'string') {
      return;
    }
    const req = msg as DapRequest;
    void this.dispatchRequest(req);
  }

  dispose(): void {
    void this.cleanup();
    this._onDidSendMessage.dispose();
  }

  private async dispatchRequest(req: DapRequest): Promise<void> {
    const args = req.arguments ?? {};
    try {
      switch (req.command) {
        case 'initialize':
          this.handleInitialize(req);
          return;
        case 'launch':
          await this.handleLaunchOrAttach(req, args as MamboGdbLaunchConfig, false);
          return;
        case 'attach':
          await this.handleLaunchOrAttach(req, args as MamboGdbLaunchConfig, true);
          return;
        case 'setBreakpoints':
          await this.handleSetBreakpoints(req, args);
          return;
        case 'setFunctionBreakpoints':
          await this.handleSetFunctionBreakpoints(req, args);
          return;
        case 'dataBreakpointInfo':
          await this.handleDataBreakpointInfo(req, args);
          return;
        case 'setDataBreakpoints':
          await this.handleSetDataBreakpoints(req, args);
          return;
        case 'setInstructionBreakpoints':
          await this.handleSetInstructionBreakpoints(req, args);
          return;
        case 'setExceptionBreakpoints':
          this.sendResponse(req, { breakpoints: [] });
          return;
        case 'configurationDone':
          await this.handleConfigurationDone(req);
          return;
        case 'threads':
          await this.handleThreads(req);
          return;
        case 'stackTrace':
          await this.handleStackTrace(req, args);
          return;
        case 'scopes':
          this.handleScopes(req, args);
          return;
        case 'variables':
          await this.handleVariables(req, args);
          return;
        case 'setVariable':
          await this.handleSetVariable(req, args);
          return;
        case 'evaluate':
          await this.handleEvaluate(req, args);
          return;
        case 'continue':
          await this.handleContinue(req);
          return;
        case 'next':
          await this.handleStepCommand(
            req,
            args.granularity === 'instruction' ? '-exec-next-instruction' : '-exec-next'
          );
          return;
        case 'stepIn':
          await this.handleStepCommand(
            req,
            args.granularity === 'instruction' ? '-exec-step-instruction' : '-exec-step'
          );
          return;
        case 'stepOut':
          await this.handleStepCommand(req, '-exec-finish');
          return;
        case 'disassemble':
          await this.handleDisassemble(req, args);
          return;
        case 'source':
          await this.handleSource(req, args);
          return;
        case 'pause':
          await this.handlePause(req);
          return;
        case 'restart':
          await this.handleRestart(req);
          return;
        case 'readMemory':
          await this.handleReadMemory(req, args);
          return;
        case 'writeMemory':
          await this.handleWriteMemory(req, args);
          return;
        case 'terminate':
          await this.handleTerminateOrDisconnect(req, true);
          return;
        case 'disconnect':
          await this.handleTerminateOrDisconnect(req, false);
          return;
        default:
          this.sendErrorResponse(req, `暂不支持的 DAP 请求: ${req.command}`);
          return;
      }
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err);
      this.sendErrorResponse(req, msg);
    }
  }

  // --------------------------------------------------------------------------
  // 1. initialize
  // --------------------------------------------------------------------------

  private handleInitialize(req: DapRequest): void {
    this.sendResponse(req, {
      supportsConfigurationDoneRequest: true,
      supportsFunctionBreakpoints: true,
      supportsDataBreakpoints: true,
      supportsConditionalBreakpoints: true,
      supportsHitConditionalBreakpoints: true,
      supportsEvaluateForHovers: true,
      supportsDisassembleRequest: true,
      supportsInstructionBreakpoints: true,
      supportsSteppingGranularity: true,
      supportsReadMemoryRequest: true,
      supportsWriteMemoryRequest: true,
      supportsSetVariable: true,
      supportsRestartRequest: true,
      supportsTerminateRequest: true,
      supportsSingleThreadExecutionRequests: true,
    });
    this.sendEvent('initialized');
  }

  // --------------------------------------------------------------------------
  // 2. launch / attach
  // --------------------------------------------------------------------------

  private async handleLaunchOrAttach(
    req: DapRequest,
    config: MamboGdbLaunchConfig,
    isAttach: boolean
  ): Promise<void> {
    this.isAttachMode = isAttach;
    if (typeof config.miTimeoutMs === 'number' && config.miTimeoutMs >= 1000) {
      this.miTimeoutMs = config.miTimeoutMs;
    }

    this.launchInFlight = true;
    this.launchReadyPromise = new Promise<void>((resolve, reject) => {
      this.launchReadyResolve = resolve;
      this.launchReadyReject = reject;
    });
    // 防止在无并发请求等待 launchReadyPromise 时触发未处理的 unhandledRejection
    void this.launchReadyPromise.catch(() => undefined);

    try {
      // (1) JSPI 浏览器能力门禁
      if (!this.deps.hasJspi()) {
        const msg =
          '当前浏览器不支持 WebAssembly JSPI (JavaScript Promise Integration)，无法运行 arm-none-eabi-gdb-wasm。请使用 Chrome 137+ 或 Edge 137+ 后重试。';
        this.emitOutput('stderr', `[Mambo GDB] ${msg}\n`);
        throw new Error(msg);
      }

      const defaults = this.deps.getDefaults();
      const board: SupportedBoardId = config.board ?? defaults.board;
      const app = config.app ? normalizeMamboPath(config.app) : defaults.app;
      const runner: FlashRunnerId = config.runner ?? defaults.runner;
      const swdSpeedKhz =
        typeof config.swdSpeedKhz === 'number' && Number.isFinite(config.swdSpeedKhz) && config.swdSpeedKhz > 0
          ? Math.round(config.swdSpeedKhz)
          : defaults.swdSpeedKhz && defaults.swdSpeedKhz > 0
            ? defaults.swdSpeedKhz
            : undefined;
      const initiator: 'user' | 'agent' = config.initiator ?? 'user';
      this.currentApp = app;
      this.currentBoard = board;

      // (2) Level 2 真车物理安全门禁
      const actionLabel = `${isAttach ? 'Web GDB Attach' : 'Web GDB Launch'} (${board} / ${runner})`;
      const gate = await this.deps.arbiter.enforceSafetyGate(
        2,
        actionLabel,
        initiator,
        Boolean(config.powerDisconnectedConfirmed)
      );
      if (!gate.allowed) {
        throw new Error(gate.reason ?? '未通过 Level 2 物理硬件安全确认门禁。');
      }

      // 用户发起且配置未显式声明 powerDisconnectedConfirmed: true 时，强制弹原生模态安全确认框
      if (!config.powerDisconnectedConfirmed && initiator === 'user') {
        const confirmBtn = '已断开动力电，继续启动调试';
        const choice = await vscode.window.showWarningMessage(
          '真车调试停核将暂停电机控制环，请确认已断开 24V 动力电或架空车轮，是否继续启动 Web GDB 调试？',
          { modal: true },
          confirmBtn
        );
        if (choice !== confirmBtn) {
          throw new Error('用户取消启动 Web GDB 调试（未确认断开 24V 动力电或架空车轮）。');
        }
      }

      // (3) 准备带 DWARF 调试信息的 zephyr.elf（先构建/烧录，避免与 flashAtomic 抢锁死锁）
      const requestedElfPath = normalizeMamboPath(
        config.program ?? config.elfPath ?? DEFAULT_ELF_WORKSPACE_PATH
      );
      const elfBytes = await this.loadOrBuildElf({
        board,
        app,
        runner,
        requestedElfPath,
        buildBeforeDebug: Boolean(config.buildBeforeDebug),
        flashBeforeDebug: Boolean(config.flashBeforeDebug),
      });
      // 若刚刚完成烧录并释放探针，等待 150ms 让 WinUSB 接口与刚复位的 MCU 时钟稳定再附着 GDB RSP
      if (config.flashBeforeDebug) {
        await new Promise((resolve) => setTimeout(resolve, 150));
      }

      // (4) 检查硬件互斥锁并暂停 ARES Plotter RTT 探针
      if (activeHardwareDebugOwner && activeHardwareDebugOwner !== this) {
        throw new Error('已存在正在运行的 Web GDB 调试会话，请先停止当前调试会话后再重试。');
      }
      if (this.deps.arbiter.isLocked()) {
        throw new Error('硬件探针当前正被其他烧录或控制任务占用，请等待完成后重试。');
      }

      activeHardwareDebugOwner = this;
      this.plotterApi = await this.deps.arbiter.ensurePlotterApi();
      this.plotterWasConnectedBeforeDebug = false;
      if (this.plotterApi?.getStatus) {
        try {
          const st = (await this.plotterApi.getStatus()) as
            | {
                connected?: boolean;
                hardwareConnected?: boolean;
                transport?: string;
                probeConnected?: boolean;
              }
            | undefined;
          const isHardwareTransport =
            typeof st?.transport === 'string'
              ? st.transport.toLowerCase() !== 'sim' && st.transport.toLowerCase() !== 'none'
              : true;
          this.plotterWasConnectedBeforeDebug = Boolean(
            (st?.hardwareConnected || st?.probeConnected || st?.connected) && isHardwareTransport
          );
        } catch {
          this.plotterWasConnectedBeforeDebug = false;
        }
      }
      if (this.plotterApi?.suspendHardwareProbe) {
        this.emitOutput('console', '[Mambo GDB] 正在暂停 ARES Plotter RTT 探针以独占硬件调试口...\n');
        await this.plotterApi.suspendHardwareProbe();
        this.probeSuspended = true;
      }

      // (5) 打开物理探针 RSP 会话并启动 arm-none-eabi-gdb-wasm
      const earlyReplies: Uint8Array[] = [];
      this.emitOutput('console', `[Mambo GDB] 正在连接 ${board} (${runner}) 物理调试探针...\n`);
      this.rspSession = await this.deps.openRspSession({
        board,
        runner,
        swdSpeedKhz,
        elfBytes,
        onReply: (bytes) => {
          if (this.gdbProcess) {
            this.gdbProcess.remote(bytes);
          } else {
            earlyReplies.push(bytes.slice());
          }
        },
        onLog: (msg) => {
          this.emitOutput('console', `[RSP] ${msg.endsWith('\n') ? msg : `${msg}\n`}`);
        },
      });

      this.emitOutput('console', '[Mambo GDB] 正在启动 arm-none-eabi-gdb-wasm (--interpreter=mi3)...\n');
      this.gdbProcess = await this.deps.startGdb({
        files: {
          [GDB_VIRTUAL_ELF_PATH]: elfBytes,
        },
        args: ['-nx', '--interpreter=mi3', GDB_VIRTUAL_ELF_PATH],
        onStdout: (text) => this.handleGdbStdout(text),
        onStderr: (text) => this.emitOutput('stderr', text),
        onRemote: (bytes) => {
          this.rspSession?.feedBytes(bytes);
        },
        onProgress: (msg) => {
          this.emitOutput('console', `[GDB] ${msg.endsWith('\n') ? msg : `${msg}\n`}`);
        },
      });

      for (const reply of earlyReplies) {
        this.gdbProcess.remote(reply);
      }

      this.sessionActive = true;
      this.targetRunning = false;
      this.deps.onSessionStateChange?.(true, this);

      // 监听 GDB 进程退出（防止意外崩溃后会话僵死）
      void this.gdbProcess.exited.then(
        () => {
          if (!this.disposed) {
            this.sendEvent('terminated');
            void this.cleanup();
          }
        },
        (err) => {
          if (!this.disposed) {
            this.emitOutput(
              'stderr',
              `[Mambo GDB] GDB 进程异常退出: ${err instanceof Error ? err.message : String(err)}\n`
            );
            this.sendEvent('terminated');
            void this.cleanup();
          }
        }
      );

      // (6) 标准 GDB/MI3 初始化序列
      await this.sendMiCommand('-gdb-set mi-async on');
      await this.sendMiCommand('-gdb-set pagination off');
      // GDB 17+ 推荐直接使用 mi-async（target-async 为已弃用别名）
      await this.sendMiCommand('-gdb-set mi-async on').catch(() => undefined);
      await this.sendMiCommand('-target-select remote /dev/remote');

      if (!isAttach) {
        await this.sendMiCommand('-interpreter-exec console "monitor reset halt"');
      }

      // 执行可选自定义 GDB 初始化命令
      if (Array.isArray(config.gdbInitCommands)) {
        for (const cmd of config.gdbInitCommands) {
          const trimmed = cmd.trim();
          if (!trimmed) continue;
          if (trimmed.startsWith('-')) {
            await this.sendMiCommand(trimmed);
          } else {
            await this.sendMiCommand(`-interpreter-exec console ${quoteMiString(trimmed)}`);
          }
        }
      }

      // (7) 入口断点策略：launch 默认设置临时硬件断点 -break-insert -t -h main 并在 configurationDone 运行至 main()
      this.stopAtEntry = Boolean(config.stopAtEntry);
      if (isAttach) {
        this.entryPoint = undefined;
      } else if (config.runToEntryPoint === false) {
        this.entryPoint = undefined;
      } else if (typeof config.runToEntryPoint === 'string' && config.runToEntryPoint.trim()) {
        this.entryPoint = config.runToEntryPoint.trim();
      } else {
        this.entryPoint = 'main';
      }

      this.shouldContinueOnConfigDone = false;
      if (!isAttach && this.entryPoint) {
        try {
          await this.sendMiCommand(`-break-insert -t -h ${formatMiArg(this.entryPoint)}`);
          this.shouldContinueOnConfigDone = true;
        } catch (err) {
          this.emitOutput(
            'console',
            `[Mambo GDB] 设置入口临时硬件断点 ${this.entryPoint} 失败（将直接停在复位点）: ${
              err instanceof Error ? err.message : String(err)
            }\n`
          );
          this.shouldContinueOnConfigDone = false;
        }
      } else if (!isAttach && !this.stopAtEntry) {
        // 显式禁用入口断点且未要求停在复位点时，启动后自由运行
        this.shouldContinueOnConfigDone = true;
      }

      // 补发在 launch 之前就已到达的待设置断点
      await this.flushPendingBreakpoints();

      this.launchInFlight = false;
      this.launchReadyResolve?.();
      this.launchReadyResolve = null;
      this.launchReadyReject = null;

      this.sendResponse(req);
    } catch (err) {
      const errorObj = err instanceof Error ? err : new Error(String(err));
      this.launchInFlight = false;
      this.launchReadyReject?.(errorObj);
      this.launchReadyResolve = null;
      this.launchReadyReject = null;
      await this.cleanup();
      throw errorObj;
    }
  }

  private async loadOrBuildElf(opts: {
    board: SupportedBoardId;
    app: string;
    runner: FlashRunnerId;
    requestedElfPath: string;
    buildBeforeDebug: boolean;
    flashBeforeDebug: boolean;
  }): Promise<Uint8Array> {
    const hasExisting = this.deps.fs.hasFile(opts.requestedElfPath);
    if (
      (opts.buildBeforeDebug || opts.flashBeforeDebug || !hasExisting) &&
      typeof this.deps.ensureBuiltElf === 'function'
    ) {
      this.emitOutput(
        'console',
        `[Mambo GDB] 正在准备调试固件 (${opts.board} / ${opts.app}${opts.flashBeforeDebug ? ' + 烧录' : ''})...\n`
      );
      const built = await this.deps.ensureBuiltElf({
        board: opts.board,
        app: opts.app,
        debug: true,
        flashBeforeDebug: opts.flashBeforeDebug,
        runner: opts.runner,
      });
      if (built.elfBytes && built.elfBytes.byteLength > 0) {
        return built.elfBytes;
      }
    }

    if (this.deps.fs.hasFile(opts.requestedElfPath)) {
      return this.deps.fs.readBinaryFile(opts.requestedElfPath);
    }

    throw new Error(
      `工作区中未找到调试镜像 "${opts.requestedElfPath}"。请先执行 west build 构建带 DWARF 调试符号的 zephyr.elf，或在调试配置中启用 buildBeforeDebug。`
    );
  }

  private async waitForGdbReady(): Promise<void> {
    if (this.launchInFlight && this.launchReadyPromise) {
      await this.launchReadyPromise;
    }
  }

  // --------------------------------------------------------------------------
  // 3. setBreakpoints / setFunctionBreakpoints（精确双向路径映射 + 强制硬件断点）
  // --------------------------------------------------------------------------

  private async handleSetBreakpoints(req: DapRequest, args: Record<string, unknown>): Promise<void> {
    const source = (args.source ?? {}) as { path?: string; name?: string };
    const rawPath = source.path ?? source.name ?? '';
    const requestedBps: DapSourceBreakpoint[] = Array.isArray(args.breakpoints)
      ? (args.breakpoints as DapSourceBreakpoint[])
      : Array.isArray(args.lines)
        ? (args.lines as number[]).map((line) => ({ line }))
        : [];

    if (!rawPath) {
      this.sendResponse(req, { breakpoints: [] });
      return;
    }

    const gdbPath = this.toGdbSourcePath(rawPath);
    if (rawPath.startsWith('mambo-fs:')) {
      this.sourceUriCache.set(gdbPath, rawPath);
    }

    await this.waitForGdbReady();

    // 若 launch 尚未启动，暂存断点并在启动完成后立即补发
    if (!this.gdbProcess) {
      this.pendingSourceBreakpoints.set(gdbPath, { rawPath, breakpoints: requestedBps });
      this.sendResponse(req, {
        breakpoints: requestedBps.map((bp) => ({
          verified: false,
          line: bp.line,
          message: '等待 GDB 会话启动后下发硬件断点...',
        })),
      });
      return;
    }

    const applied = await this.applySourceBreakpoints(gdbPath, rawPath, requestedBps);
    this.sendResponse(req, { breakpoints: applied });
  }

  private async applySourceBreakpoints(
    gdbPath: string,
    rawPath: string,
    requestedBps: DapSourceBreakpoint[]
  ): Promise<DapBreakpoint[]> {
    // 1. 删除该文件旧断点
    const existingIds = this.sourceBreakpointIds.get(gdbPath);
    if (existingIds && existingIds.length > 0) {
      await this.sendMiCommand(`-break-delete ${existingIds.join(' ')}`).catch(() => undefined);
      this.sourceBreakpointIds.delete(gdbPath);
    }

    const newIds: number[] = [];
    const results: DapBreakpoint[] = [];

    // 2. 逐条强制以 `-h` 插入硬件断点（适配 STM32 Flash 只读代码区）
    for (const bp of requestedBps) {
      const cmdParts = ['-break-insert', '-h'];
      if (bp.condition && bp.condition.trim()) {
        cmdParts.push('-c', quoteMiString(bp.condition.trim()));
      }
      cmdParts.push(formatMiArg(`${gdbPath}:${bp.line}`));

      try {
        const res = await this.sendMiCommand(cmdParts.join(' '));
        const bkpt = this.extractFirstBreakpointTuple(res.results);
        const id = miNumber(bkpt?.number);
        const actualLine = miNumber(bkpt?.line) ?? bp.line;
        const addr = miString(bkpt?.addr);
        const verified = Boolean(id !== undefined && addr !== '<PENDING>');

        if (id !== undefined) {
          newIds.push(id);
          // 支持 hitCondition（忽略次数）
          if (bp.hitCondition && /^\d+$/.test(bp.hitCondition.trim())) {
            const ignoreCount = Math.max(0, Number.parseInt(bp.hitCondition.trim(), 10) - 1);
            if (ignoreCount > 0) {
              await this.sendMiCommand(`-break-after ${id} ${ignoreCount}`).catch(() => undefined);
            }
          }
        }

        const mappedSource =
          this.toVscodeSource(miString(bkpt?.file), miString(bkpt?.fullname)) ??
          ({ name: basenamePosix(rawPath), path: rawPath } as DapSource);

        results.push({
          ...(id !== undefined ? { id } : {}),
          verified,
          line: actualLine,
          source: mappedSource,
          ...(addr && addr.startsWith('0x') ? { instructionReference: addr } : {}),
          ...(!verified ? { message: '硬件断点处于挂起状态（未匹配到可执行指令地址）' } : {}),
        });
      } catch (err) {
        results.push({
          verified: false,
          line: bp.line,
          message: err instanceof Error ? err.message : String(err),
        });
      }
    }

    if (newIds.length > 0) {
      this.sourceBreakpointIds.set(gdbPath, newIds);
    }
    return results;
  }

  private async handleSetFunctionBreakpoints(
    req: DapRequest,
    args: Record<string, unknown>
  ): Promise<void> {
    const requested = Array.isArray(args.breakpoints)
      ? (args.breakpoints as DapFunctionBreakpoint[])
      : [];

    await this.waitForGdbReady();

    if (!this.gdbProcess) {
      this.pendingFunctionBreakpoints = requested;
      this.sendResponse(req, {
        breakpoints: requested.map(() => ({
          verified: false,
          message: '等待 GDB 会话启动后下发函数硬件断点...',
        })),
      });
      return;
    }

    const applied = await this.applyFunctionBreakpoints(requested);
    this.sendResponse(req, { breakpoints: applied });
  }

  private async applyFunctionBreakpoints(
    requested: DapFunctionBreakpoint[]
  ): Promise<DapBreakpoint[]> {
    if (this.functionBreakpointIds.length > 0) {
      await this.sendMiCommand(`-break-delete ${this.functionBreakpointIds.join(' ')}`).catch(
        () => undefined
      );
      this.functionBreakpointIds = [];
    }

    const results: DapBreakpoint[] = [];
    for (const bp of requested) {
      const fnName = (bp.name ?? '').trim();
      if (!fnName) {
        results.push({ verified: false, message: '函数断点名称为空' });
        continue;
      }

      const cmdParts = ['-break-insert', '-h'];
      if (bp.condition && bp.condition.trim()) {
        cmdParts.push('-c', quoteMiString(bp.condition.trim()));
      }
      cmdParts.push(formatMiArg(fnName));

      try {
        const res = await this.sendMiCommand(cmdParts.join(' '));
        const bkpt = this.extractFirstBreakpointTuple(res.results);
        const id = miNumber(bkpt?.number);
        const actualLine = miNumber(bkpt?.line);
        const addr = miString(bkpt?.addr);
        const verified = Boolean(id !== undefined && addr !== '<PENDING>');
        if (id !== undefined) {
          this.functionBreakpointIds.push(id);
        }
        const mappedSource = this.toVscodeSource(miString(bkpt?.file), miString(bkpt?.fullname));
        results.push({
          ...(id !== undefined ? { id } : {}),
          verified,
          ...(actualLine !== undefined ? { line: actualLine } : {}),
          ...(mappedSource ? { source: mappedSource } : {}),
          ...(addr && addr.startsWith('0x') ? { instructionReference: addr } : {}),
        });
      } catch (err) {
        results.push({
          verified: false,
          message: err instanceof Error ? err.message : String(err),
        });
      }
    }

    return results;
  }

  private async flushPendingBreakpoints(): Promise<void> {
    if (this.pendingSourceBreakpoints.size > 0) {
      const entries = Array.from(this.pendingSourceBreakpoints.entries());
      this.pendingSourceBreakpoints.clear();
      for (const [gdbPath, item] of entries) {
        const applied = await this.applySourceBreakpoints(gdbPath, item.rawPath, item.breakpoints);
        for (const bp of applied) {
          this.sendEvent('breakpoint', { reason: 'changed', breakpoint: bp });
        }
      }
    }
    if (this.pendingFunctionBreakpoints) {
      const pending = this.pendingFunctionBreakpoints;
      this.pendingFunctionBreakpoints = null;
      const applied = await this.applyFunctionBreakpoints(pending);
      for (const bp of applied) {
        this.sendEvent('breakpoint', { reason: 'changed', breakpoint: bp });
      }
    }
  }

  private extractFirstBreakpointTuple(results: MiTuple): MiTuple | undefined {
    const raw = results.bkpt;
    const direct = miTuple(raw);
    if (direct) return direct;
    const arr = miArray(raw);
    if (arr.length > 0) return miTuple(arr[0]);
    return undefined;
  }

  // --------------------------------------------------------------------------
  // 4. configurationDone
  // --------------------------------------------------------------------------

  private async handleConfigurationDone(req: DapRequest): Promise<void> {
    await this.waitForGdbReady();
    this.sendResponse(req);

    if (!this.gdbProcess) return;

    if (this.shouldContinueOnConfigDone) {
      this.shouldContinueOnConfigDone = false;
      this.targetRunning = true;
      await this.sendMiCommand('-exec-continue').catch((err) => {
        this.targetRunning = false;
        this.emitOutput(
          'stderr',
          `[Mambo GDB] 启动执行 (-exec-continue) 失败: ${err instanceof Error ? err.message : String(err)}\n`
        );
      });
    } else {
      // 已在入口或 attach 点停核：主动发射 stopped 事件让 VS Code 高亮当前源码行
      const reason = this.isAttachMode ? 'attach' : this.stopAtEntry ? 'entry' : 'pause';
      this.targetRunning = false;
      this.resetStopState();
      this.sendEvent('stopped', {
        reason,
        threadId: this.currentThreadId,
        allThreadsStopped: true,
      });
      this.deps.onTargetStopped?.(reason);
    }
  }

  // --------------------------------------------------------------------------
  // 5. threads
  // --------------------------------------------------------------------------

  private async handleThreads(req: DapRequest): Promise<void> {
    await this.waitForGdbReady();
    const threads: Array<{ id: number; name: string }> = [];

    if (this.gdbProcess) {
      try {
        const res = await this.sendMiCommand('-thread-info');
        const list = miArray(res.results.threads);
        for (const item of list) {
          const tup = miTuple(item);
          if (!tup) continue;
          const id = miNumber(tup.id);
          if (id === undefined) continue;
          const rawName = miString(tup.name);
          const rawDetails = miString(tup.details);
          const rawTargetId = miString(tup['target-id']);
          let name: string;
          if (rawName && rawDetails) {
            name = rawDetails.includes(rawName) ? rawDetails : `${rawName} (${rawDetails})`;
          } else {
            name = rawDetails || rawName || rawTargetId || `Thread #${id}`;
          }
          threads.push({ id, name });
        }
        const cur = miNumber(res.results['current-thread-id']);
        if (cur !== undefined) {
          this.currentThreadId = cur;
        }
      } catch {
        // 裸机/单线程或未返回线程信息时回退默认主线程
      }
    }

    if (threads.length === 0) {
      threads.push({ id: 1, name: 'Cortex-M Main' });
    }
    this.sendResponse(req, { threads });
  }

  // --------------------------------------------------------------------------
  // 6. stackTrace（fullname/file -> mambo-fs:/... URI）
  // --------------------------------------------------------------------------

  private async handleStackTrace(req: DapRequest, args: Record<string, unknown>): Promise<void> {
    await this.waitForGdbReady();
    const threadId = typeof args.threadId === 'number' ? args.threadId : this.currentThreadId;
    const startFrame = typeof args.startFrame === 'number' && args.startFrame >= 0 ? args.startFrame : 0;
    const levels = typeof args.levels === 'number' && args.levels > 0 ? args.levels : 0;

    const rangeSuffix = levels > 0 ? ` ${startFrame} ${startFrame + levels - 1}` : '';
    let res: MiResultRecord;
    try {
      res = await this.sendMiCommand(`-stack-list-frames --thread ${threadId}${rangeSuffix}`);
    } catch {
      res = await this.sendMiCommand(`-stack-list-frames${rangeSuffix}`);
    }

    const rawFrames = miListItems(res.results.stack, 'frame');
    const stackFrames: DapStackFrame[] = [];

    for (const rawFrame of rawFrames) {
      const f = miTuple(rawFrame);
      if (!f) continue;
      const level = miNumber(f.level) ?? stackFrames.length;
      const addr = miString(f.addr);
      const func = miString(f.func) || addr || '<unknown>';
      const file = miString(f.file);
      const fullname = miString(f.fullname);
      const line = miNumber(f.line) ?? 0;

      const frameId = this.allocHandleId();
      this.frameHandles.set(frameId, { level, threadId });

      const source = this.toVscodeSource(file, fullname);
      stackFrames.push({
        id: frameId,
        name: func,
        ...(source ? { source } : {}),
        line,
        column: line > 0 ? 1 : 0,
        ...(addr ? { instructionPointerReference: addr } : {}),
      });
    }

    this.sendResponse(req, {
      stackFrames,
      totalFrames: startFrame + stackFrames.length,
    });
  }

  // --------------------------------------------------------------------------
  // 7. scopes（Locals + Registers）
  // --------------------------------------------------------------------------

  private handleScopes(req: DapRequest, args: Record<string, unknown>): void {
    const frameId = typeof args.frameId === 'number' ? args.frameId : 0;
    const frame = this.frameHandles.get(frameId) ?? { level: 0, threadId: this.currentThreadId };

    const localsRef = this.allocHandleId();
    this.variableHandles.set(localsRef, {
      kind: 'locals',
      frame,
      localVarNames: new Map<string, string>(),
    });

    const regsRef = this.allocHandleId();
    this.variableHandles.set(regsRef, {
      kind: 'registers',
      frame,
    });

    const scopes: DapScope[] = [
      {
        name: 'Locals',
        presentationHint: 'locals',
        variablesReference: localsRef,
        expensive: false,
      },
      {
        name: 'Registers',
        presentationHint: 'registers',
        variablesReference: regsRef,
        expensive: false,
      },
    ];

    this.sendResponse(req, { scopes });
  }

  // --------------------------------------------------------------------------
  // 8. variables（Locals 自动 varobj + 无限层递归结构体展开 + Cortex-M Registers）
  // --------------------------------------------------------------------------

  private async handleVariables(req: DapRequest, args: Record<string, unknown>): Promise<void> {
    const ref = typeof args.variablesReference === 'number' ? args.variablesReference : 0;
    const handle = this.variableHandles.get(ref);
    if (!handle) {
      this.sendResponse(req, { variables: [] });
      return;
    }

    if (handle.kind === 'locals') {
      const variables = await this.fetchLocalVariables(handle);
      this.sendResponse(req, { variables });
      return;
    }

    if (handle.kind === 'registers') {
      const variables = await this.fetchRegisterVariables();
      this.sendResponse(req, { variables });
      return;
    }

    const variables = await this.fetchVarObjChildren(handle);
    this.sendResponse(req, { variables });
  }

  private async fetchLocalVariables(
    handle: Extract<VariableHandle, { kind: 'locals' }>
  ): Promise<DapVariable[]> {
    await this.selectFrame(handle.frame);

    const res = await this.sendMiCommand('-stack-list-variables --all-values');
    const rawVars = miArray(res.results.variables);
    const out: DapVariable[] = [];

    for (const item of rawVars) {
      const v = miTuple(item);
      if (!v) continue;
      const name = miString(v.name);
      if (!name) continue;
      let value = miString(v.value) ?? '';
      let type = miString(v.type);
      let variablesReference = 0;

      if (shouldCreateVarObj(type, value)) {
        try {
          const vo = await this.createVarObj(name);
          handle.localVarNames.set(name, vo.varName);
          if (vo.type) type = vo.type;
          if (!value && vo.value) value = vo.value;
          if (vo.numchild > 0) {
            variablesReference = this.registerVarObjHandle(vo.varName, name, type);
          }
        } catch {
          // 某些寄存器优化掉的局部符号建 varobj 失败时，保持原始展示值不中断
        }
      }

      out.push({
        name,
        value: value || (type ? `<${type}>` : '<unavailable>'),
        ...(type ? { type } : {}),
        evaluateName: name,
        variablesReference,
      });
    }

    return out;
  }

  private async fetchVarObjChildren(
    handle: Extract<VariableHandle, { kind: 'varobj' }>
  ): Promise<DapVariable[]> {
    const res = await this.sendMiCommand(
      `-var-list-children --all-values ${formatMiArg(handle.varName)}`
    );
    const children = miListItems(res.results.children, 'child');
    const out: DapVariable[] = [];

    for (const rawChild of children) {
      const c = miTuple(rawChild);
      if (!c) continue;
      const childVarName = miString(c.name);
      const exp = miString(c.exp) ?? childVarName ?? '';
      if (!childVarName) continue;

      const value = miString(c.value) ?? '';
      const type = miString(c.type);
      const numchild = miNumber(c.numchild) ?? 0;
      const evaluateName = buildChildEvaluateName(handle.evaluateName, exp, handle.type);

      handle.childVarNames.set(exp, childVarName);

      let variablesReference = 0;
      if (numchild > 0) {
        variablesReference = this.registerVarObjHandle(childVarName, evaluateName, type);
      }

      out.push({
        name: exp,
        value: value || (type ? `{${type}}` : '{...}'),
        ...(type ? { type } : {}),
        evaluateName,
        variablesReference,
      });
    }

    return out;
  }

  private async fetchRegisterVariables(): Promise<DapVariable[]> {
    if (!this.registerNamesCache) {
      const namesRes = await this.sendMiCommand('-data-list-register-names');
      this.registerNamesCache = miArray(namesRes.results['register-names']).map(
        (v) => miString(v) ?? ''
      );
    }

    const valsRes = await this.sendMiCommand('-data-list-register-values x');
    const rawValues = miArray(valsRes.results['register-values']);
    const entries: Array<{ idx: number; priority: number; variable: DapVariable }> = [];

    for (const item of rawValues) {
      const tup = miTuple(item);
      if (!tup) continue;
      const num = miNumber(tup.number);
      const val = miString(tup.value);
      if (num === undefined || val === undefined) continue;
      const regName = this.registerNamesCache[num];
      if (!regName) continue;

      const prio = CORTEX_M_REGISTER_PRIORITY.get(regName.toLowerCase()) ?? 1000 + num;
      entries.push({
        idx: num,
        priority: prio,
        variable: {
          name: regName,
          value: val,
          type: 'register',
          evaluateName: `$${regName}`,
          variablesReference: 0,
        },
      });
    }

    entries.sort((a, b) => a.priority - b.priority || a.idx - b.idx);
    return entries.map((e) => e.variable);
  }

  private async createVarObj(expr: string): Promise<{
    varName: string;
    numchild: number;
    value?: string;
    type?: string;
  }> {
    const res = await this.sendMiCommand(`-var-create - * ${quoteMiString(expr)}`);
    const varName = miString(res.results.name);
    if (!varName) {
      throw new Error(`GDB 未返回有效 varobj 名称 (${expr})`);
    }
    this.createdVarObjs.add(varName);
    return {
      varName,
      numchild: miNumber(res.results.numchild) ?? 0,
      value: miString(res.results.value),
      type: miString(res.results.type),
    };
  }

  private registerVarObjHandle(varName: string, evaluateName: string, type?: string): number {
    const ref = this.allocHandleId();
    this.variableHandles.set(ref, {
      kind: 'varobj',
      varName,
      evaluateName,
      type,
      childVarNames: new Map<string, string>(),
    });
    return ref;
  }

  // --------------------------------------------------------------------------
  // 9. setVariable（-var-assign）
  // --------------------------------------------------------------------------

  private async handleSetVariable(req: DapRequest, args: Record<string, unknown>): Promise<void> {
    const ref = typeof args.variablesReference === 'number' ? args.variablesReference : 0;
    const name = typeof args.name === 'string' ? args.name : '';
    const value = typeof args.value === 'string' ? args.value : '';
    const handle = this.variableHandles.get(ref);

    if (!handle || !name) {
      throw new Error('无效的变量引用或变量名称');
    }

    let targetVarObj: string | undefined;

    if (handle.kind === 'varobj') {
      targetVarObj = handle.childVarNames.get(name);
      if (!targetVarObj) {
        const evalExpr = buildChildEvaluateName(handle.evaluateName, name, handle.type);
        const created = await this.createVarObj(evalExpr);
        targetVarObj = created.varName;
      }
    } else if (handle.kind === 'locals') {
      await this.selectFrame(handle.frame);
      targetVarObj = handle.localVarNames.get(name);
      if (!targetVarObj) {
        const created = await this.createVarObj(name);
        targetVarObj = created.varName;
        handle.localVarNames.set(name, targetVarObj);
      }
    } else if (handle.kind === 'registers') {
      const regExpr = name.startsWith('$') ? name : `$${name}`;
      const created = await this.createVarObj(regExpr);
      targetVarObj = created.varName;
    }

    if (!targetVarObj) {
      throw new Error(`无法为变量 "${name}" 创建 GDB varobj`);
    }

    const res = await this.sendMiCommand(
      `-var-assign ${formatMiArg(targetVarObj)} ${quoteMiString(value)}`
    );
    const updatedValue = miString(res.results.value) ?? value;

    this.sendResponse(req, {
      value: updatedValue,
    });
  }

  // --------------------------------------------------------------------------
  // 10. evaluate（Debug Console REPL / Watch / Hover 结构体展开）
  // --------------------------------------------------------------------------

  private async handleEvaluate(req: DapRequest, args: Record<string, unknown>): Promise<void> {
    const expression = typeof args.expression === 'string' ? args.expression.trim() : '';
    const context = typeof args.context === 'string' ? args.context : 'watch';
    const frameId = typeof args.frameId === 'number' ? args.frameId : undefined;

    if (!expression) {
      this.sendResponse(req, { result: '', variablesReference: 0 });
      return;
    }

    if (frameId !== undefined) {
      const frame = this.frameHandles.get(frameId);
      if (frame) {
        await this.selectFrame(frame).catch(() => undefined);
      }
    }

    // Debug Console REPL：支持直发 MI 命令（`-` 开头）与任意原生 GDB 控制台命令
    if (context === 'repl') {
      if (expression.startsWith('-')) {
        const miRes = await this.sendMiCommand(expression);
        const formatted =
          Object.keys(miRes.results).length > 0
            ? JSON.stringify(miRes.results, null, 2)
            : `^${miRes.resultClass}`;
        this.sendResponse(req, { result: formatted, variablesReference: 0 });
        return;
      }

      await this.sendMiCommand(`-interpreter-exec console ${quoteMiString(expression)}`);
      // 原生 GDB 命令输出已通过 `~"..."` stream 实时发送到 Debug Console，这里返回空串避免重复显示
      this.sendResponse(req, { result: '', variablesReference: 0 });
      return;
    }

    // Watch / Hover：优先用 -var-create 支持结构体/数组/指针就地递归展开
    try {
      const vo = await this.createVarObj(expression);
      let variablesReference = 0;
      if (vo.numchild > 0) {
        variablesReference = this.registerVarObjHandle(vo.varName, expression, vo.type);
      }
      let resultText = vo.value ?? '';
      // 对于结构体，补充 -data-evaluate-expression 获取更直观的摘要预览（如 `{gyro = ..., temp_c = 36.2}`）
      if (vo.numchild > 0 && (!resultText || resultText === '{...}')) {
        const evalPreview = await this.sendMiCommand(
          `-data-evaluate-expression ${quoteMiString(expression)}`
        ).catch(() => undefined);
        const previewVal = miString(evalPreview?.results.value);
        if (previewVal) {
          resultText = previewVal;
        }
      }
      this.sendResponse(req, {
        result: resultText || (vo.type ? `<${vo.type}>` : ''),
        ...(vo.type ? { type: vo.type } : {}),
        variablesReference,
      });
      return;
    } catch {
      // 回退纯表达式求值
      const res = await this.sendMiCommand(
        `-data-evaluate-expression ${quoteMiString(expression)}`
      );
      this.sendResponse(req, {
        result: miString(res.results.value) ?? '',
        variablesReference: 0,
      });
    }
  }

  // --------------------------------------------------------------------------
  // 11. 执行控制（continue / next / stepIn / stepOut / pause / restart）
  // --------------------------------------------------------------------------

  private async handleContinue(req: DapRequest): Promise<void> {
    await this.cleanupVarObjs();
    this.targetRunning = true;
    await this.sendMiCommand('-exec-continue');
    this.sendResponse(req, { allThreadsContinued: true });
  }

  private async handleStepCommand(req: DapRequest, miCmd: string): Promise<void> {
    await this.cleanupVarObjs();
    this.targetRunning = true;
    await this.sendMiCommand(miCmd);
    this.sendResponse(req);
  }

  private dataBreakpointIds: number[] = [];
  private instructionBreakpointIds: number[] = [];

  private async handleDataBreakpointInfo(
    req: DapRequest,
    args: Record<string, unknown>
  ): Promise<void> {
    const name = typeof args.name === 'string' ? args.name.trim() : '';
    const ref = typeof args.variablesReference === 'number' ? args.variablesReference : 0;
    let expr = name;
    if (ref > 0) {
      const handle = this.variableHandles.get(ref);
      if (handle?.kind === 'varobj' && handle.evaluateName && name) {
        expr = buildChildEvaluateName(handle.evaluateName, name, handle.type);
      }
    }
    if (!expr) {
      this.sendResponse(req, { dataId: null, description: '无法解析变量地址' });
      return;
    }
    this.sendResponse(req, {
      dataId: expr,
      description: `硬件观察点 (DWT): ${expr}`,
      accessTypes: ['write', 'read', 'readWrite'],
      canPersist: false,
    });
  }

  private async handleSetDataBreakpoints(
    req: DapRequest,
    args: Record<string, unknown>
  ): Promise<void> {
    await this.waitForGdbReady();
    if (this.dataBreakpointIds.length > 0 && this.gdbProcess) {
      await this.sendMiCommand(`-break-delete ${this.dataBreakpointIds.join(' ')}`).catch(
        () => undefined
      );
      this.dataBreakpointIds = [];
    }
    const requested = Array.isArray(args.breakpoints)
      ? (args.breakpoints as Array<{ dataId?: string; accessType?: string }>)
      : [];
    const results: Array<{ verified: boolean; id?: number; message?: string }> = [];
    for (const bp of requested) {
      const expr = (bp.dataId ?? '').trim();
      if (!expr || !this.gdbProcess) {
        results.push({ verified: false, message: '调试会话未就绪' });
        continue;
      }
      const modeFlag =
        bp.accessType === 'read' ? '-r ' : bp.accessType === 'readWrite' ? '-a ' : '';
      try {
        const res = await this.sendMiCommand(`-break-watch ${modeFlag}${quoteMiString(expr)}`);
        const wpt = miTuple(res.results.wpt ?? res.results['hw-awpt'] ?? res.results['hw-rwpt']);
        const num = miNumber(wpt?.number);
        if (num !== undefined) {
          this.dataBreakpointIds.push(num);
        }
        results.push({ verified: true, ...(num !== undefined ? { id: num } : {}) });
      } catch (err) {
        results.push({
          verified: false,
          message: err instanceof Error ? err.message : String(err),
        });
      }
    }
    this.sendResponse(req, { breakpoints: results });
  }

  private async handleSetInstructionBreakpoints(
    req: DapRequest,
    args: Record<string, unknown>
  ): Promise<void> {
    await this.waitForGdbReady();
    if (this.instructionBreakpointIds.length > 0 && this.gdbProcess) {
      await this.sendMiCommand(`-break-delete ${this.instructionBreakpointIds.join(' ')}`).catch(
        () => undefined
      );
      this.instructionBreakpointIds = [];
    }
    const requested = Array.isArray(args.breakpoints)
      ? (args.breakpoints as Array<{
          instructionReference?: string;
          offset?: number;
          condition?: string;
          hitCondition?: string;
        }>)
      : [];
    const results: Array<{
      verified: boolean;
      id?: number;
      instructionReference?: string;
      message?: string;
    }> = [];
    for (const bp of requested) {
      const ref = (bp.instructionReference ?? '').trim();
      if (!ref || !this.gdbProcess) {
        results.push({ verified: false, message: '调试会话未就绪或指令地址无效' });
        continue;
      }
      const off = typeof bp.offset === 'number' && Number.isFinite(bp.offset) ? bp.offset : 0;
      const addr = ((parseMemoryAddress(ref) + off) & ~1) >>> 0;
      const addrHex = formatHex32(addr);
      const flags: string[] = ['-h'];
      if (bp.condition && bp.condition.trim()) {
        flags.push('-c', quoteMiString(bp.condition.trim()));
      }
      if (bp.hitCondition && /^\d+$/.test(bp.hitCondition.trim())) {
        const ignore = Math.max(0, Number(bp.hitCondition.trim()) - 1);
        if (ignore > 0) flags.push('-i', String(ignore));
      }
      try {
        const res = await this.sendMiCommand(`-break-insert ${flags.join(' ')} *${addrHex}`);
        const bkpt = miTuple(res.results.bkpt);
        const id = miNumber(bkpt?.number);
        const actualAddr = miString(bkpt?.addr) ?? addrHex;
        if (id !== undefined) {
          this.instructionBreakpointIds.push(id);
        }
        results.push({
          verified: true,
          ...(id !== undefined ? { id } : {}),
          instructionReference: actualAddr,
        });
      } catch (err) {
        results.push({
          verified: false,
          instructionReference: addrHex,
          message: err instanceof Error ? err.message : String(err),
        });
      }
    }
    this.sendResponse(req, { breakpoints: results });
  }

  private async handleDisassemble(req: DapRequest, args: Record<string, unknown>): Promise<void> {
    await this.waitForGdbReady();
    const baseAddr = parseMemoryAddress(String(args.memoryReference ?? '0'));
    const byteOffset = typeof args.offset === 'number' ? args.offset : 0;
    const instructionOffset = typeof args.instructionOffset === 'number' ? args.instructionOffset : 0;
    const instructionCount = Math.max(
      1,
      Math.min(256, typeof args.instructionCount === 'number' ? args.instructionCount : 64)
    );
    const resolveSymbols = args.resolveSymbols !== false;
    // Cortex-M Thumb 指令为 2 字节对齐；清除 LSB 位防止奇数 PC 引发反汇编错位
    const alignedBase = (baseAddr & ~1) >>> 0;
    const startAddr = Math.max(0, ((alignedBase + byteOffset + instructionOffset * 2) & ~1) >>> 0);
    // Thumb-2 指令为 2 或 4 字节；按最大宽度请求后再裁剪为精确 instructionCount 条
    const endAddr = (startAddr + instructionCount * 4) >>> 0;

    // 优先使用 GDB MI mode 5（源码行 + 机器码字节 opcodes + 汇编），与代码视图实时双向同步；
    // 遇到无源码或旧版 GDB 时依次平滑降级至 mode 1 / 4 / 0。
    let miRes: MiResultRecord | null = null;
    for (const mode of [5, 1, 4, 0]) {
      try {
        miRes = await this.sendMiCommand(
          `-data-disassemble -s ${formatHex32(startAddr)} -e ${formatHex32(endAddr)} -- ${mode}`
        );
        break;
      } catch {
        if (mode === 0) throw new Error(`反汇编失败 (${formatHex32(startAddr)}..${formatHex32(endAddr)})`);
      }
    }

    const instructions = parseMiDisassembleResult(
      miRes?.results.asm_insns,
      (file, fullname) => this.toVscodeSource(file, fullname),
      instructionCount,
      resolveSymbols,
      formatHex32(startAddr)
    );
    this.sendResponse(req, { instructions });
  }

  private async handlePause(req: DapRequest): Promise<void> {
    if (this.gdbProcess) {
      let interruptedViaMi = false;
      try {
        await this.sendMiCommand('-exec-interrupt', 3000);
        interruptedViaMi = true;
      } catch {
        interruptedViaMi = false;
      }
      // 若 MI 异步中断未成功，直接向 RSP 通道送出 0x03 (Ctrl-C) 中断字节强制停核
      if (!interruptedViaMi && this.rspSession) {
        this.rspSession.feedBytes(new Uint8Array([0x03]));
      }
    }
    this.sendResponse(req);
  }

  private async handleRestart(req: DapRequest): Promise<void> {
    await this.waitForGdbReady();
    if (this.targetRunning) {
      await this.sendMiCommand('-exec-interrupt', 3000).catch(() => {
        this.rspSession?.feedBytes(new Uint8Array([0x03]));
      });
    }
    await this.cleanupVarObjs();
    await this.sendMiCommand('-interpreter-exec console "monitor reset halt"');
    this.targetRunning = false;
    this.resetStopState();
    this.sendResponse(req);

    if (!this.isAttachMode && this.entryPoint) {
      try {
        await this.sendMiCommand(`-break-insert -t -h ${formatMiArg(this.entryPoint)}`);
        this.targetRunning = true;
        await this.sendMiCommand('-exec-continue');
        return;
      } catch {
        // 若设入口断点失败则停在复位点
      }
    }

    this.sendEvent('stopped', {
      reason: 'restart',
      threadId: this.currentThreadId,
      allThreadsStopped: true,
    });
    this.deps.onTargetStopped?.('restart');
  }

  // --------------------------------------------------------------------------
  // 12. readMemory / writeMemory（标准 DAP Base64 内存读写）
  // --------------------------------------------------------------------------

  private async handleReadMemory(req: DapRequest, args: Record<string, unknown>): Promise<void> {
    const memRef = typeof args.memoryReference === 'string' ? args.memoryReference : '';
    const offset = typeof args.offset === 'number' ? args.offset : 0;
    const count = typeof args.count === 'number' ? Math.max(0, Math.floor(args.count)) : 0;

    const baseAddr = parseMemoryAddress(memRef);
    const addr = (baseAddr + offset) >>> 0;
    const bytes = count > 0 ? await this.readMemoryBlock(addr, count) : new Uint8Array(0);
    const unreadableBytes = Math.max(0, count - bytes.byteLength);

    this.sendResponse(req, {
      address: formatHex32(addr),
      unreadableBytes,
      data: encodeBase64(bytes),
    });
  }

  private async handleWriteMemory(req: DapRequest, args: Record<string, unknown>): Promise<void> {
    const memRef = typeof args.memoryReference === 'string' ? args.memoryReference : '';
    const offset = typeof args.offset === 'number' ? args.offset : 0;
    const dataB64 = typeof args.data === 'string' ? args.data : '';

    const baseAddr = parseMemoryAddress(memRef);
    const addr = (baseAddr + offset) >>> 0;
    const payload = decodeBase64(dataB64);

    if (payload.byteLength > 0) {
      await this.enqueueMemoryOp(async () => {
        const rsp = this.requireRspSession();
        // 统一按 4 字节对齐块执行写入（非对齐边缘自动 Read-Modify-Write）
        const alignedStart = (addr & ~3) >>> 0;
        const endAddr = (addr + payload.byteLength) >>> 0;
        const alignedEnd = ((endAddr + 3) & ~3) >>> 0;
        const alignedLen = (alignedEnd - alignedStart) >>> 0;

        let buf: Uint8Array;
        if (alignedStart === addr && alignedEnd === endAddr) {
          buf = payload;
        } else {
          const orig = await rsp.readTargetMemory(alignedStart, alignedLen);
          buf = new Uint8Array(alignedLen);
          buf.set(orig.subarray(0, alignedLen));
          buf.set(payload, (addr - alignedStart) >>> 0);
        }

        const dv = new DataView(buf.buffer, buf.byteOffset, buf.byteLength);
        for (let off = 0; off < alignedLen; off += 4) {
          const word = dv.getUint32(off, true);
          await rsp.writeTargetU32((alignedStart + off) >>> 0, word);
        }
      });
    }

    this.sendResponse(req, {
      offset: 0,
      bytesWritten: payload.byteLength,
    });
  }

  // --------------------------------------------------------------------------
  // 13. terminate / disconnect 优雅关闭
  // --------------------------------------------------------------------------

  private async handleTerminateOrDisconnect(req: DapRequest, emitTerminated: boolean): Promise<void> {
    await this.cleanup();
    if (emitTerminated) {
      this.sendEvent('terminated');
    }
    this.sendResponse(req);
  }

  private async cleanup(): Promise<void> {
    if (this.disposed) return;
    this.disposed = true;
    const wasActive = this.sessionActive;
    this.sessionActive = false;
    this.targetRunning = false;

    const gdb = this.gdbProcess;
    const rsp = this.rspSession;

    // 1. 尝试优雅分离目标并退出 GDB
    if (gdb) {
      await this.sendMiCommand('-target-detach', 1500).catch(() => undefined);
      await this.sendMiCommand('-gdb-exit', 1000).catch(() => undefined);
      try {
        gdb.terminate?.();
      } catch {
        // 忽略终止异常
      }
    }
    this.gdbProcess = null;

    // 2. 清理所有未完成的 MI 事务，防止 Promise 永久挂起
    for (const [, pending] of this.pendingCommands.entries()) {
      clearTimeout(pending.timer);
      pending.reject(new Error('GDB 调试会话已关闭。'));
    }
    this.pendingCommands.clear();

    // 3. 释放物理 RSP 会话（清除全部 FPB/DWT 断点、恢复 CPU、释放 USB 接口）
    this.rspSession = null;
    if (rsp) {
      try {
        await rsp.dispose();
      } catch {
        // 忽略底层 USB 已断开导致的清理异常
      }
    }

    // 4. 通知外部视图（如 SVD 外设面板与 USB 状态栏）会话结束
    if (wasActive || rsp) {
      try {
        this.deps.onSessionStateChange?.(false, null);
      } catch {
        // 忽略订阅者异常
      }
    }

    // 5. 恢复 ARES Plotter RTT 示波器探针
    let handedBackToPlotter = false;
    if (this.probeSuspended && this.plotterApi?.resumeHardwareProbe) {
      this.probeSuspended = false;
      try {
        await this.plotterApi.resumeHardwareProbe();
        handedBackToPlotter = this.plotterWasConnectedBeforeDebug;
      } catch {
        // 恢复探针失败不影响关闭流程
      }
    }
    this.plotterWasConnectedBeforeDebug = false;

    // 6. 释放全局硬件调试锁并输出明确的 USB 释放结果
    if (activeHardwareDebugOwner === this) {
      activeHardwareDebugOwner = null;
    }

    if (wasActive || rsp) {
      this.emitOutput(
        'console',
        handedBackToPlotter
          ? '[Mambo GDB] 调试已退出，USB 探针已交还给 ARES Plotter RTT（如需彻底释放给本地工具，请点击左下角 USB 状态栏）。\n'
          : '[Mambo GDB] 调试已退出，ST-Link / CMSIS-DAP USB 接口已彻底释放（本地工具或其他网页现可直接使用）。\n'
      );
    }

    this.frameHandles.clear();
    this.variableHandles.clear();
    this.createdVarObjs.clear();
    this.sourceBreakpointIds.clear();
    this.functionBreakpointIds = [];
  }

  // --------------------------------------------------------------------------
  // GDB/MI 通信引擎与异步事件分发
  // --------------------------------------------------------------------------

  private sendMiCommand(command: string, timeoutMs = this.miTimeoutMs): Promise<MiResultRecord> {
    if (!this.gdbProcess) {
      return Promise.reject(new Error(`GDB 进程尚未启动，无法执行 MI 命令: ${command}`));
    }
    const token = this.nextMiToken++;
    return new Promise<MiResultRecord>((resolve, reject) => {
      const timer = setTimeout(() => {
        this.pendingCommands.delete(token);
        reject(new Error(`GDB/MI 命令超时 (${timeoutMs}ms): ${command}`));
      }, timeoutMs);

      this.pendingCommands.set(token, { command, resolve, reject, timer });
      try {
        this.gdbProcess!.stdin(`${token}${command}\n`);
      } catch (err) {
        clearTimeout(timer);
        this.pendingCommands.delete(token);
        reject(err instanceof Error ? err : new Error(String(err)));
      }
    });
  }

  private handleGdbStdout(chunk: string): void {
    this.stdoutBuffer += chunk;
    let nlIdx = this.stdoutBuffer.indexOf('\n');
    while (nlIdx !== -1) {
      const line = this.stdoutBuffer.slice(0, nlIdx).replace(/\r$/, '');
      this.stdoutBuffer = this.stdoutBuffer.slice(nlIdx + 1);
      this.processMiLine(line);
      nlIdx = this.stdoutBuffer.indexOf('\n');
    }
  }

  private processMiLine(line: string): void {
    const rec = parseMiLine(line);
    if (!rec) {
      if (line.trim()) {
        this.emitOutput('stdout', `${line}\n`);
      }
      return;
    }

    switch (rec.kind) {
      case 'result':
        this.handleMiResult(rec);
        return;
      case 'exec':
        this.handleMiExecAsync(rec);
        return;
      case 'notify':
        this.handleMiNotifyAsync(rec);
        return;
      case 'stream':
        if (rec.streamType === 'target') {
          this.emitOutput('stdout', rec.text);
        } else {
          this.emitOutput('console', rec.text);
        }
        return;
      case 'status':
      case 'prompt':
        return;
    }
  }

  private handleMiResult(rec: MiResultRecord): void {
    if (rec.token === undefined) return;
    const pending = this.pendingCommands.get(rec.token);
    if (!pending) return;

    clearTimeout(pending.timer);
    this.pendingCommands.delete(rec.token);

    if (rec.resultClass === 'error') {
      const msg = miString(rec.results.msg) || `GDB MI 命令执行失败: ${pending.command}`;
      pending.reject(new Error(msg));
      return;
    }
    pending.resolve(rec);
  }

  private handleMiExecAsync(rec: MiExecAsyncRecord): void {
    if (rec.asyncClass === 'running') {
      this.targetRunning = true;
      const tid = miNumber(rec.results['thread-id']) ?? this.currentThreadId;
      this.sendEvent('continued', {
        threadId: tid,
        allThreadsContinued: miString(rec.results['thread-id']) === 'all' || true,
      });
      return;
    }

    if (rec.asyncClass === 'stopped') {
      const miReason = miString(rec.results.reason);
      if (
        miReason === 'exited-normally' ||
        miReason === 'exited' ||
        miReason === 'exited-signalled'
      ) {
        this.targetRunning = false;
        const exitCode = miNumber(rec.results['exit-code']) ?? 0;
        this.sendEvent('exited', { exitCode });
        this.sendEvent('terminated');
        return;
      }

      this.targetRunning = false;
      this.resetStopState();

      const tid = miNumber(rec.results['thread-id']) ?? this.currentThreadId;
      this.currentThreadId = tid;
      const signalName = miString(rec.results['signal-name']);
      const bkptNo = miNumber(rec.results.bkptno);
      const { dapReason, description } = mapMiStopReasonToDap(miReason, signalName);

      this.sendEvent('stopped', {
        reason: dapReason,
        threadId: tid,
        allThreadsStopped: true,
        ...(description ? { description } : {}),
        ...(bkptNo !== undefined ? { hitBreakpointIds: [bkptNo] } : {}),
      });

      this.deps.onTargetStopped?.(miReason ?? dapReason);
    }
  }

  private handleMiNotifyAsync(rec: MiNotifyAsyncRecord): void {
    if (rec.asyncClass === 'breakpoint-modified' || rec.asyncClass === 'breakpoint-created') {
      const bkpt = this.extractFirstBreakpointTuple(rec.results);
      if (!bkpt) return;
      const id = miNumber(bkpt.number);
      const line = miNumber(bkpt.line);
      const addr = miString(bkpt.addr);
      if (id === undefined) return;
      const source = this.toVscodeSource(miString(bkpt.file), miString(bkpt.fullname));
      this.sendEvent('breakpoint', {
        reason: 'changed',
        breakpoint: {
          id,
          verified: addr !== '<PENDING>',
          ...(line !== undefined ? { line } : {}),
          ...(source ? { source } : {}),
        },
      });
      return;
    }

    if (rec.asyncClass === 'thread-created') {
      const id = miNumber(rec.results.id);
      if (id !== undefined) {
        this.sendEvent('thread', { reason: 'started', threadId: id });
      }
      return;
    }

    if (rec.asyncClass === 'thread-exited') {
      const id = miNumber(rec.results.id);
      if (id !== undefined) {
        this.sendEvent('thread', { reason: 'exited', threadId: id });
      }
      return;
    }

    if (rec.asyncClass === 'thread-selected') {
      const id = miNumber(rec.results.id);
      if (id !== undefined) {
        this.currentThreadId = id;
      }
    }
  }

  // --------------------------------------------------------------------------
  // 双向源文件路径映射（mambo-fs:/... <-> Wasm Clang DWARF 相对路径）
  // --------------------------------------------------------------------------

  /**
   * 将 VS Code 路径（如 `mambo-fs:/samples/...`、`/workspace/samples/...`）映射为
   * Wasm Clang 编译写入 DWARF 的工作区相对路径（如 `samples/...`）。
   */
  toGdbSourcePath(rawPath: string): string {
    const cleaned = rawPath
      .replace(/\\/g, '/')
      .replace(/^mambo-fs:\/\/[^/]*/i, '')
      .replace(/^mambo-fs:/i, '')
      .replace(/^\/+workspace(?=\/|$)/i, '')
      .replace(/^workspace(?=\/|$)/i, '');
    return normalizeMamboPath(cleaned);
  }

  /**
   * 将 GDB 返回的 `file` / `fullname` 映射回 `mambo-fs:/...` URI，
   * 使 VS Code Web 可直接打开对应 `.c` 源文件并高亮当前执行行。
   */
  toVscodeSource(file?: string, fullname?: string): DapSource | undefined {
    const rawCandidate = fullname || file;
    if (!rawCandidate) return undefined;

    const candidates: string[] = [];
    const pushCandidate = (p: string | undefined) => {
      if (!p) return;
      const rel = this.toGdbSourcePath(p);
      if (rel && !candidates.includes(rel)) {
        candidates.push(rel);
      }
    };

    pushCandidate(fullname);
    pushCandidate(file);

    // 若 DWARF 仅含相对应用目录的路径（如 `src/main.c`），补全当前 app 前缀探测
    if (this.currentApp && this.currentApp !== '.') {
      for (const base of [...candidates]) {
        if (!base.startsWith(`${this.currentApp}/`)) {
          pushCandidate(`${this.currentApp}/${base}`);
        }
      }
    }

    // 优先命中 mambo-fs 工作区中真实存在的文件
    for (const rel of candidates) {
      if (this.deps.fs.hasFile(rel)) {
        const uriStr = this.sourceUriCache.get(rel) ?? this.deps.fs.toUri(rel).toString();
        return {
          name: basenamePosix(rel),
          path: uriStr,
        };
      }
    }

    // 其次匹配已挂载的 ZephyrTreeOverlay（剥离 CI / 容器绝对路径前缀后映射到统一的 mambo-fs:/zephyr/... 或 mambo-fs:/modules/...）
    const overlay = this.deps.fs.getZephyrOverlay?.();
    if (overlay) {
      const overlayCandidates = extractOverlaySourceCandidates([fullname, file, ...candidates]);
      for (const candidate of overlayCandidates) {
        const st = overlay.stat(candidate);
        if (st && st.type === 'file') {
          const canonical = st.path || candidate;
          const uriStr =
            this.sourceUriCache.get(canonical) ?? this.deps.fs.toUri(canonical).toString();
          return {
            name: basenamePosix(canonical),
            path: uriStr,
            presentationHint: 'normal',
          };
        }
      }
    }

    // 未在 mambo-fs 命中（例如 Zephyr 内核/驱动预编译静态库中的路径）：
    // 1. 分配 sourceReference > 0 并同时保留以 .c/.h 结尾的虚拟 path：按 DAP 规范 VS Code 会强制通过
    //    `source` 请求加载内容（绝不报 file not found），同时保留路径后缀以触发语法高亮；
    // 2. 不设置 deemphasize，确保停在内核/中断栈帧时自动打开并高亮定位当前执行行。
    const fallbackRel = candidates[0] || rawCandidate;
    const key = `${this.currentBoard}:${fallbackRel}`;
    let ref = this.sourceRefByKey.get(key);
    if (!ref) {
      ref = this.nextSourceRef++;
      this.sourceRefByKey.set(key, ref);
      this.sourceMetaByRef.set(ref, { rawPath: rawCandidate, relPath: fallbackRel });
    }
    return {
      name: basenamePosix(fallbackRel),
      path: fallbackRel,
      sourceReference: ref,
      origin: fallbackRel,
      presentationHint: 'normal',
    };
  }

  private async handleSource(req: DapRequest, args: Record<string, unknown>): Promise<void> {
    const srcObj = args.source as { sourceReference?: unknown; path?: unknown } | undefined;
    const refRaw =
      typeof args.sourceReference === 'number'
        ? args.sourceReference
        : typeof srcObj?.sourceReference === 'number'
          ? srcObj.sourceReference
          : 0;
    const meta = this.sourceMetaByRef.get(refRaw);
    if (!meta) {
      this.sendResponse(req, {
        content: '// 无法定位虚拟源码引用，请右键调用栈打开 Disassembly View 查看指令。\n',
        mimeType: 'text/x-csrc',
      });
      return;
    }

    if (typeof this.deps.resolveExternalSource === 'function') {
      try {
        const resolved = await this.deps.resolveExternalSource(this.currentBoard, meta.rawPath);
        if (resolved?.content) {
          this.sendResponse(req, {
            content: resolved.content,
            mimeType: resolved.mimeType ?? 'text/x-csrc',
          });
          return;
        }
      } catch {
        // 降级返回只读占位提示
      }
    }

    this.sendResponse(req, {
      content: [
        `/*`,
        ` * Mambo Web GDB 只读源码占位视图`,
        ` *`,
        ` * DWARF 原始路径 : ${meta.rawPath}`,
        ` * 归一化路径     : ${meta.relPath}`,
        ` * 说明           : 该文件属于预编译 Zephyr 内核或外部模块，当前离线/未在工作区缓存中命中。`,
        ` * 建议操作       : 可在当前编辑器右键选择 "Open Disassembly View" 直接查看 ARM Thumb 反汇编指令，`,
        ` *                  或按 Shift+F11 (Step Out) 跳回您的 Mambo 应用源码。`,
        ` */`,
        ``,
      ].join('\n'),
      mimeType: 'text/x-csrc',
    });
  }

  // --------------------------------------------------------------------------
  // 栈帧 / VarObj 生命周期管理与 DAP 消息发送
  // --------------------------------------------------------------------------

  private allocHandleId(): number {
    return this.nextHandleId++;
  }

  private resetStopState(): void {
    this.frameHandles.clear();
    this.variableHandles.clear();
  }

  private async selectFrame(frame: FrameHandle): Promise<void> {
    if (frame.threadId !== this.currentThreadId) {
      await this.sendMiCommand(`-thread-select ${frame.threadId}`).catch(() => undefined);
      this.currentThreadId = frame.threadId;
    }
    if (frame.level > 0) {
      await this.sendMiCommand(`-stack-select-frame ${frame.level}`).catch(() => undefined);
    } else {
      await this.sendMiCommand('-stack-select-frame 0').catch(() => undefined);
    }
  }

  private async cleanupVarObjs(): Promise<void> {
    if (this.createdVarObjs.size === 0 || !this.gdbProcess) {
      this.createdVarObjs.clear();
      return;
    }
    const names = Array.from(this.createdVarObjs);
    this.createdVarObjs.clear();
    for (const name of names) {
      await this.sendMiCommand(`-var-delete ${formatMiArg(name)}`, 2000).catch(() => undefined);
    }
  }

  private sendResponse(req: DapRequest, body?: Record<string, unknown>): void {
    const resp: DapResponse = {
      seq: this.dapSeq++,
      type: 'response',
      request_seq: req.seq,
      success: true,
      command: req.command,
      ...(body !== undefined ? { body } : {}),
    };
    this._onDidSendMessage.fire(resp);
  }

  private sendErrorResponse(req: DapRequest, message: string): void {
    const resp: DapResponse = {
      seq: this.dapSeq++,
      type: 'response',
      request_seq: req.seq,
      success: false,
      command: req.command,
      message,
    };
    this._onDidSendMessage.fire(resp);
  }

  private sendEvent(event: string, body?: Record<string, unknown>): void {
    const ev: DapEvent = {
      seq: this.dapSeq++,
      type: 'event',
      event,
      ...(body !== undefined ? { body } : {}),
    };
    this._onDidSendMessage.fire(ev);
  }

  private emitOutput(category: 'console' | 'stdout' | 'stderr', output: string): void {
    if (!output) return;
    this.sendEvent('output', { category, output });
  }
}

// ============================================================================
// VS Code DebugAdapterDescriptorFactory（内联适配器工厂）
// ============================================================================

export class MamboDebugAdapterFactory implements vscode.DebugAdapterDescriptorFactory {
  private readonly deps: MamboGdbDebugDeps;
  private activeAdapter: MamboGdbDebugAdapter | null = null;

  constructor(deps: MamboGdbDebugDeps) {
    this.deps = deps;
  }

  getActiveAdapter(): MamboGdbDebugAdapter | null {
    return this.activeAdapter;
  }

  createDebugAdapterDescriptor(
    _session: vscode.DebugSession
  ): vscode.ProviderResult<vscode.DebugAdapterDescriptor> {
    const adapter = new MamboGdbDebugAdapter({
      ...this.deps,
      onSessionStateChange: (active, current) => {
        this.activeAdapter = active ? current : null;
        this.deps.onSessionStateChange?.(active, current);
      },
    });
    this.activeAdapter = adapter;
    return new vscode.DebugAdapterInlineImplementation(adapter);
  }

  dispose(): void {
    this.activeAdapter?.dispose();
    this.activeAdapter = null;
  }
}
