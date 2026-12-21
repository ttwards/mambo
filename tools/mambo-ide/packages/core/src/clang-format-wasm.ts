// SPDX-License-Identifier: Apache-2.0
/**
 * C / Header 代码格式化引擎（官方 `@wasm-fmt/clang-format` WASI Preview 1 + 确定性兜底）
 *
 * 工作模式：
 * 1. Wasm 主路径：复用 `WasiLlvmApp`（纯 WASI Preview 1 内存运行时），挂载虚拟
 *    `/workspace/.clang-format` 与待格式化文件，执行
 *    `clang-format -style=file -assume-filename=<path> <path>` 并捕获 stdout；
 * 2. 确定性兜底路径：当 Wasm 模块未加载或离线不可用时，解析 `.clang-format` 关键规则
 *    （`UseTab`、`IndentWidth`、`TabWidth`、`BreakBeforeBraces`、`IndentCaseLabels`），
 *    执行保护字符串/注释、规范 LF、清除行尾空白与括号缩进的确定性 C 排版，并在结果中
 *    诚实声明 `engine: 'fallback'`。
 */

import { gunzipBytes, isGzipBytes } from './gzip-loader.ts';
import { normalizePosixPath, textDecoder, textEncoder } from './types.ts';
import {
  createWasiLlvmApplication,
  flatMapToFileTree,
  WasiExitError,
  type WasiApplication,
} from './wasi-llvm-app.ts';

export type ClangFormatEngineKind = 'clang-format-wasm' | 'fallback';

export type ClangFormatUseTab =
  | 'Never'
  | 'ForIndentation'
  | 'ForContinuationAndIndentation'
  | 'Always';

export type ClangFormatBraceStyle = 'Linux' | 'Attach' | 'Allman';

export interface ParsedClangFormatStyle {
  useTab: ClangFormatUseTab;
  indentWidth: number;
  tabWidth: number;
  breakBeforeBraces: ClangFormatBraceStyle;
  indentCaseLabels: boolean;
  columnLimit: number;
}

export interface ClangFormatEngineOptions {
  /** 已编译的 `clang-format-cli.wasm` 模块（纯 WASI Preview 1） */
  wasmModule?: WebAssembly.Module;
  /** 可选自定义 WASI 执行器（便于单元测试或自定义沙箱接入） */
  wasmApp?: WasiApplication;
  /** 项目默认的 `.clang-format` 配置文本 */
  defaultClangFormatConfig?: string;
}

export interface ClangFormatOptions {
  /** 逻辑文件名（用于 `-assume-filename`），默认 `main.c` */
  filename?: string;
  /** 覆盖 `.clang-format` 配置文本 */
  clangFormatConfig?: string;
  /** 未提供 `.clang-format` 时的内置 clang-format 风格，默认 `LLVM` */
  fallbackStyle?: string;
  /** 强制使用确定性兜底引擎（便于对比与测试） */
  forceFallback?: boolean;
}

export interface ClangFormatResult {
  formatted: string;
  changed: boolean;
  engine: ClangFormatEngineKind;
  warnings: string[];
}

const DEFAULT_STYLE: ParsedClangFormatStyle = {
  useTab: 'Never',
  indentWidth: 4,
  tabWidth: 4,
  breakBeforeBraces: 'Attach',
  indentCaseLabels: false,
  columnLimit: 100,
};

/**
 * 解析 `.clang-format`（YAML 子集）中的基础排版规则
 */
export function parseClangFormatStyle(configText?: string): ParsedClangFormatStyle {
  const style: ParsedClangFormatStyle = { ...DEFAULT_STYLE };
  if (!configText) return style;

  let explicitTabWidth = false;
  for (const rawLine of configText.replace(/\r\n/g, '\n').split('\n')) {
    const line = rawLine.replace(/#.*$/, '').trim();
    if (!line || line === '---' || line === '...') continue;

    const m = /^([A-Za-z][A-Za-z0-9_]*)\s*:\s*(.+)$/.exec(line);
    if (!m) continue;
    const key = m[1];
    const value = m[2].trim().replace(/^['"]|['"]$/g, '');

    if (key === 'UseTab') {
      if (
        value === 'Never' ||
        value === 'ForIndentation' ||
        value === 'ForContinuationAndIndentation' ||
        value === 'Always'
      ) {
        style.useTab = value;
      } else if (value === 'AlignWithSpaces') {
        style.useTab = 'ForIndentation';
      }
    } else if (key === 'IndentWidth') {
      const n = Number.parseInt(value, 10);
      if (Number.isFinite(n) && n > 0 && n <= 16) {
        style.indentWidth = n;
        if (!explicitTabWidth) style.tabWidth = n;
      }
    } else if (key === 'TabWidth') {
      const n = Number.parseInt(value, 10);
      if (Number.isFinite(n) && n > 0 && n <= 16) {
        style.tabWidth = n;
        explicitTabWidth = true;
      }
    } else if (key === 'BreakBeforeBraces') {
      if (value === 'Linux' || value === 'Mozilla' || value === 'WebKit') {
        style.breakBeforeBraces = 'Linux';
      } else if (value === 'Allman' || value === 'BSD' || value === 'GNU') {
        style.breakBeforeBraces = 'Allman';
      } else {
        style.breakBeforeBraces = 'Attach';
      }
    } else if (key === 'IndentCaseLabels') {
      style.indentCaseLabels = value.toLowerCase() === 'true';
    } else if (key === 'ColumnLimit') {
      const n = Number.parseInt(value, 10);
      if (Number.isFinite(n) && n >= 0) style.columnLimit = n;
    }
  }

  return style;
}

interface LineLexInfo {
  raw: string;
  /** 将字符串、字符字面量、注释清空后的同行等长代码视图（便于统计花括号） */
  codeOnly: string;
  /** 行开始时是否处于多行块注释内部 */
  startsInBlockComment: boolean;
  /** 行结束时是否仍处于多行块注释内部 */
  endsInBlockComment: boolean;
  /** 行开始时是否处于跨行字符串字面量内部（反斜杠续行） */
  startsInString: boolean;
  /** 本行是否存在未闭合的尾部单行注释 `//` */
  hasLineComment: boolean;
}

function lexLinesPreservingState(lines: readonly string[]): LineLexInfo[] {
  const infos: LineLexInfo[] = [];
  let inBlockComment = false;
  let inString: '"' | "'" | null = null;

  for (const raw of lines) {
    const startsInBlockComment = inBlockComment;
    const startsInString = inString !== null;
    let hasLineComment = false;
    const codeChars: string[] = [];

    let i = 0;
    const n = raw.length;
    while (i < n) {
      const ch = raw[i];
      const next = i + 1 < n ? raw[i + 1] : '';

      if (inBlockComment) {
        if (ch === '*' && next === '/') {
          inBlockComment = false;
          codeChars.push(' ', ' ');
          i += 2;
          continue;
        }
        codeChars.push(' ');
        i++;
        continue;
      }

      if (inString !== null) {
        if (ch === '\\' && i + 1 < n) {
          codeChars.push(' ', ' ');
          i += 2;
          continue;
        }
        if (ch === inString) {
          inString = null;
        }
        codeChars.push(' ');
        i++;
        continue;
      }

      if (ch === '/' && next === '/') {
        hasLineComment = true;
        while (i < n) {
          codeChars.push(' ');
          i++;
        }
        break;
      }

      if (ch === '/' && next === '*') {
        inBlockComment = true;
        codeChars.push(' ', ' ');
        i += 2;
        continue;
      }

      if (ch === '"' || ch === "'") {
        inString = ch;
        codeChars.push(' ');
        i++;
        continue;
      }

      codeChars.push(ch);
      i++;
    }

    // 非反斜杠续行的字符串不跨行
    if (inString !== null && !raw.trimEnd().endsWith('\\')) {
      inString = null;
    }

    infos.push({
      raw,
      codeOnly: codeChars.join(''),
      startsInBlockComment,
      endsInBlockComment: inBlockComment,
      startsInString,
      hasLineComment,
    });
  }

  return infos;
}

function countBraces(codeOnly: string): { open: number; close: number; leadingClose: number } {
  let open = 0;
  let close = 0;
  let leadingClose = 0;
  let seenNonSpaceNonClose = false;

  for (let i = 0; i < codeOnly.length; i++) {
    const ch = codeOnly[i];
    if (ch === '{') {
      open++;
      seenNonSpaceNonClose = true;
    } else if (ch === '}') {
      close++;
      if (!seenNonSpaceNonClose) leadingClose++;
    } else if (!/\s/.test(ch)) {
      seenNonSpaceNonClose = true;
    }
  }
  return { open, close, leadingClose };
}

function isLikelyFunctionHeaderWithBrace(trimmedCode: string): boolean {
  // 排除控制流语句、结构体/枚举定义、数组/结构体初始化 `= {` 与 `extern "C" {`
  if (!trimmedCode.endsWith('{')) return false;
  const beforeBrace = trimmedCode.slice(0, -1).trim();
  if (!beforeBrace.endsWith(')')) return false;
  if (/^(?:if|for|while|switch|else\s+if|catch)\s*\(/.test(beforeBrace)) return false;
  if (/^(?:struct|union|enum|typedef|extern\s+"C")\b/.test(beforeBrace)) return false;
  if (/=\s*$/.test(beforeBrace)) return false;
  return true;
}

function isControlStatementHeader(trimmedCode: string): boolean {
  return (
    /^(?:if|for|while|switch|else\s+if)\s*\(.*\)\s*$/.test(trimmedCode) ||
    /^(?:else|do)\s*$/.test(trimmedCode)
  );
}

/**
 * 确定性 C 代码格式化兜底引擎：
 * - 严格保护字符串字面量、字符字面量、单行注释与块注释内容不被篡改
 * - 遵循 `.clang-format` 中的 `UseTab`、`IndentWidth`、`TabWidth`、`BreakBeforeBraces`、`IndentCaseLabels`
 * - 统一 LF 换行、清除所有行尾空白、保证幂等输出
 */
export function formatCWithFallback(code: string, clangFormatConfig?: string): string {
  if (code.length === 0) return '';

  const style = parseClangFormatStyle(clangFormatConfig);
  const indentUnit = style.useTab === 'Never' ? ' '.repeat(style.indentWidth) : '\t';
  const lfLines = code.replace(/\r\n?/g, '\n').split('\n');

  // 第 1 步：应用 BreakBeforeBraces（Linux / Allman）换行整理（仅对非注释/非字符串行操作）
  const lexedStep1 = lexLinesPreservingState(lfLines);
  const adjustedLines: string[] = [];
  let depthStep1 = 0;

  for (let i = 0; i < lexedStep1.length; i++) {
    const info = lexedStep1[i];
    const trimmedRaw = info.raw.trimEnd();
    const trimmedCode = info.codeOnly.trim();

    if (info.startsInBlockComment || info.startsInString || trimmedCode.startsWith('#')) {
      adjustedLines.push(trimmedRaw);
      continue;
    }

    const { open, close, leadingClose } = countBraces(info.codeOnly);
    const effectiveDepth = Math.max(0, depthStep1 - leadingClose);

    // 规则 A（Linux 风格）：顶层函数定义的 `{` 另起一行顶格
    if (
      (style.breakBeforeBraces === 'Linux' || style.breakBeforeBraces === 'Allman') &&
      effectiveDepth === 0 &&
      !info.hasLineComment &&
      !info.endsInBlockComment &&
      trimmedRaw.trimEnd().endsWith('{') &&
      isLikelyFunctionHeaderWithBrace(trimmedCode)
    ) {
      const head = trimmedRaw.replace(/\s*\{\s*$/, '');
      adjustedLines.push(head);
      adjustedLines.push('{');
      depthStep1 = Math.max(0, depthStep1 + open - close);
      continue;
    }

    // 规则 B（Linux / Attach 风格）：控制语句 `if/for/while/switch/else` 后独立一行的 `{` 合并到同行
    if (
      (style.breakBeforeBraces === 'Linux' || style.breakBeforeBraces === 'Attach') &&
      !info.hasLineComment &&
      !info.endsInBlockComment &&
      isControlStatementHeader(trimmedCode) &&
      i + 1 < lexedStep1.length
    ) {
      const nextInfo = lexedStep1[i + 1];
      if (!nextInfo.startsInBlockComment && !nextInfo.startsInString && nextInfo.raw.trim() === '{') {
        adjustedLines.push(`${trimmedRaw} {`);
        const nextCounts = countBraces(nextInfo.codeOnly);
        depthStep1 = Math.max(0, depthStep1 + open - close + nextCounts.open - nextCounts.close);
        i++; // 已吸收下一行的 `{`
        continue;
      }
    }

    // 规则 C（Allman 风格）：控制语句同行 `{` 拆到下一行
    if (
      style.breakBeforeBraces === 'Allman' &&
      !info.hasLineComment &&
      !info.endsInBlockComment &&
      trimmedRaw.trimEnd().endsWith('{') &&
      isControlStatementHeader(trimmedCode.slice(0, -1).trim())
    ) {
      adjustedLines.push(trimmedRaw.replace(/\s*\{\s*$/, ''));
      adjustedLines.push('{');
      depthStep1 = Math.max(0, depthStep1 + open - close);
      continue;
    }

    adjustedLines.push(trimmedRaw);
    depthStep1 = Math.max(0, depthStep1 + open - close);
  }

  // 第 2 步：基于词法状态计算每行精确缩进并清除行尾空白
  const lexedStep2 = lexLinesPreservingState(adjustedLines);
  const formattedLines: string[] = [];
  let braceDepth = 0;
  let consecutiveBlank = 0;

  for (const info of lexedStep2) {
    const rawTrimmedEnd = info.raw.replace(/[ \t]+$/g, '');

    // 跨行字符串字面量续行必须原样保留前导空白
    if (info.startsInString) {
      formattedLines.push(info.raw);
      consecutiveBlank = 0;
      continue;
    }

    // 空行规范（最多保留 1 个连续空行）
    if (rawTrimmedEnd.trim().length === 0) {
      if (formattedLines.length > 0 && consecutiveBlank < 1) {
        formattedLines.push('');
        consecutiveBlank++;
      }
      continue;
    }
    consecutiveBlank = 0;

    const trimmed = rawTrimmedEnd.trim();

    // 多行块注释续行对齐：` * ...` 或 ` */`
    if (info.startsInBlockComment) {
      const baseIndent = indentUnit.repeat(braceDepth);
      if (trimmed.startsWith('*')) {
        formattedLines.push(`${baseIndent} ${trimmed}`);
      } else {
        formattedLines.push(`${baseIndent} ${trimmed}`);
      }
      continue;
    }

    // 预处理指令行顶格对齐
    if (trimmed.startsWith('#')) {
      formattedLines.push(trimmed);
      continue;
    }

    const { open, close, leadingClose } = countBraces(info.codeOnly);
    const lineDepth = Math.max(0, braceDepth - leadingClose);

    // switch case/default 与 goto label 缩进规则
    const isCaseLabel = /^(?:case\b.+:|default\s*:)/.test(info.codeOnly.trim());
    const isGotoLabel =
      !isCaseLabel &&
      /^[A-Za-z_]\w*\s*:$/.test(info.codeOnly.trim()) &&
      lineDepth > 0;

    let effectiveIndentLevel = lineDepth;
    if (isCaseLabel && !style.indentCaseLabels && effectiveIndentLevel > 0) {
      effectiveIndentLevel -= 1;
    } else if (isGotoLabel) {
      effectiveIndentLevel = 0;
    }

    const indentStr = indentUnit.repeat(effectiveIndentLevel);
    formattedLines.push(`${indentStr}${trimmed}`);

    braceDepth = Math.max(0, braceDepth + open - close);
  }

  while (formattedLines.length > 0 && formattedLines[formattedLines.length - 1] === '') {
    formattedLines.pop();
  }

  return formattedLines.length === 0 ? '' : `${formattedLines.join('\n')}\n`;
}

function concatChunks(chunks: readonly Uint8Array[]): Uint8Array {
  const total = chunks.reduce((sum, c) => sum + c.byteLength, 0);
  const out = new Uint8Array(total);
  let offset = 0;
  for (const chunk of chunks) {
    out.set(chunk, offset);
    offset += chunk.byteLength;
  }
  return out;
}

const WASM_FMT_FORMATTER_IFACE = 'wasm-fmt:bridge/formatter@0.2.0';
const WASM_FMT_HOST_IFACE = 'wasm-fmt:bridge/host@0.2.0';

interface WasmFmtBridgeExports {
  memory: WebAssembly.Memory;
  _initialize?: () => void;
  cabi_realloc: (oldPtr: number, oldSize: number, align: number, newSize: number) => number;
  [key: string]: unknown;
}

/**
 * 同步 Canonical ABI 轻量宿主：直接驱动 `@wasm-fmt/clang-format` 的 `clang-format.wasm`
 * （零 WASI、零外部 JS 依赖，支持直接传入 `.clang-format` YAML 文本作为 `style`）。
 */
class WasmFmtClangFormatBridge {
  private readonly memory: WebAssembly.Memory;
  private readonly realloc: (oldPtr: number, oldSize: number, align: number, newSize: number) => number;
  private readonly runFormat: (...args: number[]) => number;
  private readonly postFormat: (ptr: number) => void;

  constructor(wasmModule: WebAssembly.Module) {
    const ids = new Map<number, number>();
    let nextId = 1;
    let destroyConfig: ((rep: number) => void) | undefined;

    const imports: WebAssembly.Imports = {
      [`[export]${WASM_FMT_FORMATTER_IFACE}`]: {
        '[resource-new]config': (rep: number) => {
          const id = nextId++;
          ids.set(id, rep);
          return id;
        },
        '[resource-drop]config': (id: number) => {
          const rep = ids.get(id);
          if (rep !== undefined) {
            ids.delete(id);
            destroyConfig?.(rep);
          }
        },
        '[resource-rep]config': (id: number) => {
          const rep = ids.get(id);
          if (rep === undefined) throw new Error('unknown wasm-fmt config handle');
          return rep;
        },
      },
      [WASM_FMT_HOST_IFACE]: {
        'format-embedded': (
          _s: number,
          _n: number,
          _f: number,
          _m: number,
          _hasW: number,
          _w: number,
          out: number
        ) => {
          const v = new DataView(this.memory.buffer, out >>> 0, 16);
          v.setUint8(0, 0);
          v.setUint8(4, 0);
          v.setUint32(8, 0, true);
          v.setUint32(12, 0, true);
        },
      },
    };

    const instance = new WebAssembly.Instance(wasmModule, imports);
    const exp = instance.exports as unknown as WasmFmtBridgeExports;
    if (typeof exp._initialize === 'function') {
      exp._initialize();
    }

    const runFn = exp[`${WASM_FMT_FORMATTER_IFACE}#format`];
    const postFn = exp[`cabi_post_${WASM_FMT_FORMATTER_IFACE}#format`];
    const dtorFn = exp[`${WASM_FMT_FORMATTER_IFACE}#[dtor]config`];
    if (
      !(exp.memory instanceof WebAssembly.Memory) ||
      typeof exp.cabi_realloc !== 'function' ||
      typeof runFn !== 'function' ||
      typeof postFn !== 'function'
    ) {
      throw new Error('incompatible wasm-fmt clang-format.wasm canonical ABI');
    }

    this.memory = exp.memory;
    this.realloc = exp.cabi_realloc;
    this.runFormat = runFn as (...args: number[]) => number;
    this.postFormat = postFn as (ptr: number) => void;
    if (typeof dtorFn === 'function') {
      destroyConfig = dtorFn as (rep: number) => void;
    }
  }

  private allocBytes(data: Uint8Array): [number, number] {
    if (data.byteLength === 0) return [1, 0];
    const ptr = this.realloc(0, 0, 1, data.byteLength) >>> 0;
    new Uint8Array(this.memory.buffer, ptr, data.byteLength).set(data);
    return [ptr, data.byteLength];
  }

  private readUtf8(ptr: number, len: number): string {
    return textDecoder.decode(new Uint8Array(this.memory.buffer, ptr >>> 0, len >>> 0));
  }

  private applyEdits(sourceBytes: Uint8Array, listPtr: number, count: number): string {
    if (count === 0) return textDecoder.decode(sourceBytes);
    const v = new DataView(this.memory.buffer, listPtr >>> 0, count * 16);
    const chunks: string[] = [];
    let cursor = 0;
    for (let i = 0; i < count; i++) {
      const base = i * 16;
      const start = v.getUint32(base, true);
      const end = v.getUint32(base + 4, true);
      const repPtr = v.getUint32(base + 8, true);
      const repLen = v.getUint32(base + 12, true);
      chunks.push(textDecoder.decode(sourceBytes.subarray(cursor, start)));
      chunks.push(this.readUtf8(repPtr, repLen));
      cursor = end;
    }
    chunks.push(textDecoder.decode(sourceBytes.subarray(cursor)));
    return chunks.join('');
  }

  public format(source: string, filename: string, style: string, fallbackStyle: string): string {
    const sourceBytes = textEncoder.encode(source);
    const filenameBytes = textEncoder.encode(filename);
    const configBytes = textEncoder.encode(
      JSON.stringify({
        style,
        fallback: fallbackStyle,
      })
    );

    const [srcPtr, srcLen] = this.allocBytes(sourceBytes);
    const [filePtr, fileLen] = this.allocBytes(filenameBytes);
    const [cfgPtr, cfgLen] = this.allocBytes(configBytes);

    const retPtr =
      this.runFormat(
        srcPtr,
        srcLen,
        1,
        filePtr,
        fileLen,
        1,
        0,
        cfgPtr,
        cfgLen,
        0,
        0,
        0
      ) >>> 0;

    try {
      const v = new DataView(this.memory.buffer, retPtr, 16);
      const outerTag = v.getUint8(0);
      if (outerTag === 1) {
        const errMsg = this.readUtf8(v.getUint32(4, true), v.getUint32(8, true));
        throw new Error(errMsg || 'clang-format.wasm returned an error');
      }
      if (outerTag !== 0) {
        throw new Error(`unexpected canonical ABI outer tag: ${outerTag}`);
      }
      const updateTag = v.getUint8(4);
      if (updateTag === 0) return source;
      if (updateTag === 1) {
        return this.readUtf8(v.getUint32(8, true), v.getUint32(12, true));
      }
      if (updateTag === 2) {
        return this.applyEdits(sourceBytes, v.getUint32(8, true), v.getUint32(12, true));
      }
      throw new Error(`unexpected canonical ABI update tag: ${updateTag}`);
    } finally {
      this.postFormat(retPtr);
    }
  }
}

function isWasmFmtBridgeModule(wasmModule: WebAssembly.Module): boolean {
  try {
    return WebAssembly.Module.exports(wasmModule).some(
      (e) => e.name === `${WASM_FMT_FORMATTER_IFACE}#format` && e.kind === 'function'
    );
  } catch {
    return false;
  }
}

/**
 * `ClangFormatEngine`：优先调用官方 `@wasm-fmt/clang-format` 的 `clang-format.wasm`（Canonical ABI）
 * 或兼容 WASI Preview 1 引擎；未加载或执行失败时自动回退至确定性 C 排版兜底引擎。
 */
export class ClangFormatEngine {
  private wasmApp: WasiApplication | null = null;
  private bridgeRuntime: WasmFmtClangFormatBridge | null = null;
  private defaultClangFormatConfig: string | undefined;

  constructor(options?: ClangFormatEngineOptions) {
    this.defaultClangFormatConfig = options?.defaultClangFormatConfig;
    if (options?.wasmApp) {
      this.wasmApp = options.wasmApp;
    } else if (options?.wasmModule) {
      this.setWasmModule(options.wasmModule);
    }
  }

  public isWasmReady(): boolean {
    return this.bridgeRuntime !== null || this.wasmApp !== null;
  }

  public setWasmModule(wasmModule: WebAssembly.Module): void {
    if (isWasmFmtBridgeModule(wasmModule)) {
      this.bridgeRuntime = new WasmFmtClangFormatBridge(wasmModule);
      this.wasmApp = null;
    } else {
      this.bridgeRuntime = null;
      this.wasmApp = createWasiLlvmApplication({ wasmModule });
    }
  }

  public setWasmApp(app: WasiApplication | null): void {
    this.bridgeRuntime = null;
    this.wasmApp = app;
  }

  public setDefaultClangFormatConfig(configText: string | undefined): void {
    this.defaultClangFormatConfig = configText;
  }

  /**
   * 从 `.wasm` 或 `.wasm.gz` 字节流编译并装载 `clang-format.wasm` 模块
   */
  public async loadWasmBytes(rawBytes: Uint8Array): Promise<void> {
    const bytes = isGzipBytes(rawBytes) ? await gunzipBytes(rawBytes, 'clang-format.wasm') : rawBytes;
    const wasmBytes = new Uint8Array(bytes.byteLength);
    wasmBytes.set(bytes);
    const mod = await WebAssembly.compile(wasmBytes);
    this.setWasmModule(mod);
  }

  /**
   * 格式化 C / 头文件源码，诚实返回实际执行的引擎类型（`'clang-format-wasm'` 或 `'fallback'`）
   */
  public async format(code: string, options?: ClangFormatOptions): Promise<ClangFormatResult> {
    const relPath = normalizePosixPath(options?.filename || 'main.c') || 'main.c';
    const configText = options?.clangFormatConfig ?? this.defaultClangFormatConfig;
    const fallbackStyle = options?.fallbackStyle ?? 'LLVM';
    const warnings: string[] = [];

    if (this.bridgeRuntime && !options?.forceFallback) {
      try {
        const style =
          configText !== undefined && configText.trim().length > 0 ? configText : fallbackStyle;
        const formatted = this.bridgeRuntime.format(code, relPath, style, fallbackStyle);
        return {
          formatted,
          changed: formatted !== code,
          engine: 'clang-format-wasm',
          warnings,
        };
      } catch (err) {
        const reason = err instanceof Error ? err.message : String(err);
        warnings.push(`WASM clang-format failed (${reason}); falling back to deterministic formatter.`);
      }
    } else if (this.wasmApp && !options?.forceFallback) {
      const virtualPath = `/workspace/${relPath}`;
      const flatFiles: Record<string, string> = {
        [virtualPath]: code,
      };
      if (configText !== undefined && configText.trim().length > 0) {
        flatFiles['/workspace/.clang-format'] = configText;
      }

      const styleArg =
        configText !== undefined && configText.trim().length > 0
          ? '-style=file'
          : `-style=${fallbackStyle}`;

      const args = [
        'clang-format',
        styleArg,
        `-assume-filename=${virtualPath}`,
        virtualPath,
      ];

      const stdoutChunks: Uint8Array[] = [];
      const stderrChunks: Uint8Array[] = [];

      try {
        await this.wasmApp.run(args, flatMapToFileTree(flatFiles), {
          stdout: (chunk) => {
            if (chunk && chunk.byteLength > 0) stdoutChunks.push(chunk);
          },
          stderr: (chunk) => {
            if (chunk && chunk.byteLength > 0) stderrChunks.push(chunk);
          },
        });

        const stderrText = textDecoder.decode(concatChunks(stderrChunks)).trim();
        if (stderrText) {
          for (const line of stderrText.split(/\r?\n/)) {
            const t = line.trim();
            if (t) warnings.push(t);
          }
        }

        const formatted = textDecoder.decode(concatChunks(stdoutChunks));
        return {
          formatted,
          changed: formatted !== code,
          engine: 'clang-format-wasm',
          warnings,
        };
      } catch (err) {
        const stderrText = textDecoder.decode(concatChunks(stderrChunks)).trim();
        const reason =
          err instanceof WasiExitError
            ? `clang-format.wasm exited with code ${err.code}${stderrText ? `: ${stderrText}` : ''}`
            : err instanceof Error
              ? err.message
              : String(err);
        warnings.push(`WASM clang-format failed (${reason}); falling back to deterministic formatter.`);
      }
    } else if (!this.bridgeRuntime && !this.wasmApp && !options?.forceFallback) {
      warnings.push('clang-format.wasm is not loaded; using deterministic C fallback formatter.');
    }

    const formatted = formatCWithFallback(code, configText);
    return {
      formatted,
      changed: formatted !== code,
      engine: 'fallback',
      warnings,
    };
  }
}
