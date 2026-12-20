// SPDX-License-Identifier: Apache-2.0
/**
 * C / Zephyr / DeviceTree 轻量 AST 语言服务引擎（支持可选 `web-tree-sitter` 注入与零依赖回退）
 *
 * 覆盖 7 大 VS Code 标准语言服务：
 * 1. Go to Definition / Declaration / Implementation（`#include` 按真实 `-I`/`-isystem` 解析、
 *    `CONFIG_*` 直跳 `.config`/`autoconf.h`、`DT_NODELABEL`/`DT_ALIAS` 直跳 `zephyr.dts`、
 *    常规符号按当前板卡 `compiledSourceSet` 优先排序）
 * 2. Hover（多行完整签名 + Doxygen 清洗文本 + 来源层角标 + `CONFIG_*` 启用态与值）
 * 3. Completion（`#include` 路径、`CONFIG_`/`DT_` 宏、`.`/`->` 递归结构体字段补全、全局前缀符号）
 * 4. Signature Help（外层函数/宏调用识别、形参列表与 `activeParameter` 逗号计数）
 * 5. Document Symbols（嵌套结构体/枚举大纲及精确起止行）
 * 6. Workspace Symbols（跨 Mambo + Zephyr/HAL 全局快速模糊搜索）
 * 7. Find References（跳过字符串与注释的精确标识符跨文件引用）
 * + 条件编译感知 `evaluateActiveMacros(path)`。
 *
 * 坐标约定：与 VS Code / LSP 对齐，所有 `line`、`col`、`endLine`、`endCol` 均为 0-based。
 */

import { normalizePosixPath } from './types.ts';

// ==================== 公共类型定义 ====================

export type SymbolLayer = 'mambo' | 'zephyr' | 'hal' | 'sdk-generated';

export type CAssistSymbolKind =
  | 'function'
  | 'struct'
  | 'union'
  | 'enum'
  | 'enum_member'
  | 'typedef'
  | 'macro'
  | 'variable'
  | 'field'
  | 'kconfig'
  | 'dts_label'
  | 'dts_alias';

export interface TreeSitterPoint {
  row: number;
  column: number;
}

export interface TreeSitterNodeLike {
  type: string;
  text: string;
  startPosition: TreeSitterPoint;
  endPosition: TreeSitterPoint;
  namedChildren?: readonly TreeSitterNodeLike[];
  children?: readonly TreeSitterNodeLike[];
  childForFieldName?(name: string): TreeSitterNodeLike | null;
}

export interface TreeSitterTreeLike {
  rootNode: TreeSitterNodeLike;
  delete?(): void;
}

export interface TreeSitterParserLike {
  parse(input: string): TreeSitterTreeLike;
}

/**
 * 可选 `web-tree-sitter` 运行时适配接口。
 * 浏览器端加载同源 `/assets/toolchain/web-tree-sitter.js` + `tree-sitter.wasm` + `tree-sitter-c.wasm`
 * 后传入该接口，即可无缝启用真实 Tree-sitter C AST 解析。
 */
export interface TreeSitterRuntimeLike {
  parser?: TreeSitterParserLike;
  parseC?(source: string): TreeSitterTreeLike;
}

export interface CAstLspEngineOptions {
  treeSitter?: TreeSitterRuntimeLike;
}

export interface LspLocation {
  path: string;
  /** 0-based line */
  line: number;
  /** 0-based column */
  col: number;
  /** 0-based end line */
  endLine: number;
  /** 0-based end column */
  endCol: number;
  layer: SymbolLayer;
  kind?: CAssistSymbolKind;
  isDefinition?: boolean;
  isCompiled?: boolean;
}

export interface LspHoverResult {
  markdown: string;
  signature?: string;
  doc?: string;
  layer: SymbolLayer;
  layerLabel: string;
  range?: { line: number; col: number; endCol: number };
}

export interface LspCompletionItem {
  label: string;
  kind: CAssistSymbolKind | 'header' | 'keyword';
  detail?: string;
  documentation?: string;
  insertText?: string;
  layer?: SymbolLayer;
  sortScore: number;
}

export interface LspSignatureParam {
  label: string;
  documentation?: string;
}

export interface LspSignatureInfo {
  label: string;
  documentation?: string;
  parameters: LspSignatureParam[];
}

export interface LspSignatureHelp {
  signatures: LspSignatureInfo[];
  activeSignature: number;
  activeParameter: number;
}

export interface LspDocumentSymbol {
  name: string;
  kind: CAssistSymbolKind;
  detail?: string;
  /** 0-based start line */
  line: number;
  /** 0-based start column */
  col: number;
  /** 0-based end line */
  endLine: number;
  /** 0-based end column */
  endCol: number;
  selectionLine: number;
  selectionCol: number;
  children?: LspDocumentSymbol[];
}

export interface LspWorkspaceSymbol {
  name: string;
  kind: CAssistSymbolKind;
  path: string;
  line: number;
  col: number;
  layer: SymbolLayer;
  containerName?: string;
  detail?: string;
}

export interface LspReference {
  path: string;
  /** 0-based line */
  line: number;
  /** 0-based start column */
  col: number;
  /** 0-based end column */
  endCol: number;
  preview: string;
  layer: SymbolLayer;
}

export interface InactiveMacroRange {
  /** 0-based inclusive start line */
  startLine: number;
  /** 0-based inclusive end line */
  endLine: number;
  directive: string;
}

export interface ActiveMacrosSnapshot {
  path: string;
  macros: Record<string, string>;
  isDefined(name: string): boolean;
  evaluateCondition(expr: string): boolean;
  analyzeInactiveRanges(content: string): InactiveMacroRange[];
}

export interface GeneratedConfigPaths {
  autoconfPath?: string;
  dotConfigPath?: string;
  zephyrDtsPath?: string;
}

// ==================== 内部模型 ====================

interface ParamDecl {
  raw: string;
  type: string;
  name?: string;
}

interface StructFieldInfo {
  name: string;
  type: string;
  raw: string;
  line: number;
  col: number;
  doc?: string;
}

interface IndexedSymbolRecord {
  name: string;
  kind: CAssistSymbolKind;
  path: string;
  layer: SymbolLayer;
  line: number;
  col: number;
  endLine: number;
  endCol: number;
  signature: string;
  doc?: string;
  isDefinition: boolean;
  params?: ParamDecl[];
  returnType?: string;
  varType?: string;
  containerName?: string;
  fields?: StructFieldInfo[];
  enumMembers?: Array<{ name: string; value?: string; line: number; col: number; doc?: string }>;
}

interface ParsedFileData {
  path: string;
  layer: SymbolLayer;
  content: string;
  symbols: IndexedSymbolRecord[];
  structs: Map<string, StructFieldInfo[]>;
  typedefs: Map<string, string>;
  localMacroOps: Array<{ op: 'define' | 'undef'; name: string; value: string }>;
}

interface ParsedCompileFlags {
  includeDirs: string[];
  macroOps: Array<{ op: 'D' | 'U'; name: string; value: string }>;
}

interface KconfigEntry {
  name: string;
  enabled: boolean;
  value: string;
  dotConfigPath?: string;
  dotConfigLine?: number;
  autoconfPath?: string;
  autoconfLine?: number;
}

interface DtsLabelEntry {
  label: string;
  nodeName: string;
  path: string;
  line: number;
  col: number;
  compatible?: string;
  status?: string;
}

interface DtsAliasEntry {
  alias: string;
  normalizedAlias: string;
  target: string;
  targetLabel?: string;
  path: string;
  line: number;
  col: number;
}

const LAYER_LABELS: Record<SymbolLayer, string> = {
  mambo: '[Mambo]',
  zephyr: '[Zephyr 内核]',
  hal: '[STM32 HAL]',
  'sdk-generated': '[Board SDK 生成]',
};

const C_CONTROL_KEYWORDS = new Set([
  'if',
  'else',
  'for',
  'while',
  'do',
  'switch',
  'case',
  'default',
  'return',
  'sizeof',
  'typeof',
  '_Alignof',
  'alignof',
  'goto',
  'break',
  'continue',
  'typedef',
  'struct',
  'union',
  'enum',
]);

const ZEPHYR_NON_FUNC_MACROS = new Set([
  'K_THREAD_DEFINE',
  'K_WORK_DEFINE',
  'K_WORK_DELAYABLE_DEFINE',
  'K_SEM_DEFINE',
  'K_MUTEX_DEFINE',
  'K_MSGQ_DEFINE',
  'K_FIFO_DEFINE',
  'K_TIMER_DEFINE',
  'DEVICE_DT_DEFINE',
  'DEVICE_DT_INST_DEFINE',
  'DT_INST_FOREACH_STATUS_OKAY',
  'SYS_INIT',
  'LOG_MODULE_REGISTER',
  'LOG_MODULE_DECLARE',
  'SHELL_CMD_REGISTER',
  'SHELL_STATIC_SUBCMD_SET_CREATE',
  'BUILD_ASSERT',
  '_Static_assert',
  'static_assert',
]);

const DEFAULT_AUTOCONF_PATH = 'build/zephyr/include/generated/zephyr/autoconf.h';
const DEFAULT_DOT_CONFIG_PATH = 'build/zephyr/.config';
const DEFAULT_ZEPHYR_DTS_PATH = 'build/zephyr/zephyr.dts';

const COMMON_DT_MACROS: ReadonlyArray<{ label: string; detail: string }> = [
  { label: 'DT_NODELABEL', detail: 'DT_NODELABEL(label) — 按设备树节点标签获取节点 ID' },
  { label: 'DT_ALIAS', detail: 'DT_ALIAS(alias) — 按 aliases 别名获取设备树节点 ID' },
  { label: 'DT_PATH', detail: 'DT_PATH(...) — 按设备树完整路径获取节点 ID' },
  { label: 'DT_CHOSEN', detail: 'DT_CHOSEN(prop) — 获取 chosen 节点属性' },
  { label: 'DT_PROP', detail: 'DT_PROP(node_id, prop) — 读取设备树节点属性' },
  { label: 'DT_PROP_OR', detail: 'DT_PROP_OR(node_id, prop, default_value) — 带默认值读取属性' },
  { label: 'DT_NODE_HAS_STATUS', detail: 'DT_NODE_HAS_STATUS(node_id, status) — 检查节点状态' },
  { label: 'DT_INST', detail: 'DT_INST(inst, compat) — 按 compatible 实例号获取节点 ID' },
  { label: 'DT_GPIO_SPEC_GET', detail: 'DT_GPIO_SPEC_GET(node_id, prop) — 获取 GPIO 规格' },
  { label: 'DEVICE_DT_GET', detail: 'DEVICE_DT_GET(node_id) — 获取设备树节点对应的 struct device *' },
];

// ==================== 路径与词法辅助工具 ====================

function inferLayerFromPath(normPath: string): SymbolLayer {
  const lower = normPath.toLowerCase();
  if (
    lower.startsWith('build/zephyr/') ||
    lower.startsWith('sdk/generated/') ||
    lower.includes('/include/generated/') ||
    lower.endsWith('/.config') ||
    lower.endsWith('/zephyr.dts')
  ) {
    return 'sdk-generated';
  }
  if (
    lower.startsWith('modules/hal/') ||
    lower.includes('/stm32cube/') ||
    lower.includes('/hal_stm32/') ||
    lower.includes('stm32f4xx_hal') ||
    lower.includes('stm32h7xx_hal')
  ) {
    return 'hal';
  }
  if (
    lower.startsWith('zephyr/') ||
    lower.startsWith('modules/') ||
    lower.startsWith('sdk/zephyr/') ||
    lower.startsWith('sdk/modules/')
  ) {
    return 'zephyr';
  }
  return 'mambo';
}

function normalizeCanonicalFilePath(rawPath: string): string {
  const cleaned = rawPath.replace(/\\/g, '/').replace(/\/+/g, '/');
  const parts: string[] = [];
  for (const seg of cleaned.split('/')) {
    if (!seg || seg === '.') continue;
    if (seg === '..') {
      if (parts.length > 0) parts.pop();
    } else {
      parts.push(seg);
    }
  }
  return parts.join('/');
}

function pathVariants(rawPath: string): string[] {
  const norm = normalizeCanonicalFilePath(rawPath);
  const out = new Set<string>();
  if (norm) out.add(norm);
  for (const prefix of ['workspace/', 'sdk/', 'mambo/']) {
    if (norm.startsWith(prefix)) {
      out.add(norm.slice(prefix.length));
    }
  }
  // 映射 build/zephyr/include/generated/... <-> sdk/generated/...
  const genMatch = /^(?:sdk\/)?build\/zephyr\/include\/generated\/(.+)$/.exec(norm);
  if (genMatch) {
    out.add(`sdk/generated/${genMatch[1]}`);
    out.add(`build/zephyr/include/generated/${genMatch[1]}`);
  }
  if (norm.startsWith('sdk/generated/')) {
    const rest = norm.slice('sdk/generated/'.length);
    if (rest === '.config') out.add('build/zephyr/.config');
    else if (rest === 'zephyr.dts') out.add('build/zephyr/zephyr.dts');
    else out.add(`build/zephyr/include/generated/${rest}`);
  }
  return Array.from(out);
}

function joinPosixPaths(baseDir: string, rel: string): string {
  if (!baseDir) return normalizeCanonicalFilePath(rel);
  if (rel.startsWith('/')) return normalizeCanonicalFilePath(rel);
  return normalizeCanonicalFilePath(`${baseDir}/${rel}`);
}

function dirnamePosix(path: string): string {
  const idx = path.lastIndexOf('/');
  return idx <= 0 ? '' : path.slice(0, idx);
}

function splitCommandArgs(cmd: string): string[] {
  const tokens: string[] = [];
  let cur = '';
  let quote: '"' | "'" | null = null;
  let escape = false;
  for (let i = 0; i < cmd.length; i++) {
    const ch = cmd[i];
    if (escape) {
      cur += ch;
      escape = false;
      continue;
    }
    if (ch === '\\' && quote !== "'") {
      escape = true;
      continue;
    }
    if (quote) {
      if (ch === quote) quote = null;
      else cur += ch;
      continue;
    }
    if (ch === '"' || ch === "'") {
      quote = ch;
      continue;
    }
    if (/\s/.test(ch)) {
      if (cur.length > 0) {
        tokens.push(cur);
        cur = '';
      }
      continue;
    }
    cur += ch;
  }
  if (cur.length > 0) tokens.push(cur);
  return tokens;
}

function parseMacroFlag(rawDef: string): { name: string; value: string } | null {
  const cleaned = rawDef.startsWith('-D') ? rawDef.slice(2) : rawDef;
  if (!cleaned) return null;
  const eq = cleaned.indexOf('=');
  if (eq === -1) {
    return { name: cleaned.trim(), value: '1' };
  }
  const name = cleaned.slice(0, eq).trim();
  const value = cleaned.slice(eq + 1).trim();
  return name ? { name, value } : null;
}

/**
 * 将 C 源码中的注释（`//`、`/* * /`）与字面量（`"..."`、`'.'`）替换为空格，
 * 同时保持完全一致的字符偏移与换行符，便于安全扫描花括号与标识符。
 */
function maskCommentsAndStrings(src: string): string {
  const chars = new Array<string>(src.length);
  let i = 0;
  const n = src.length;
  while (i < n) {
    const ch = src[i];
    const next = i + 1 < n ? src[i + 1] : '';

    // 单行注释
    if (ch === '/' && next === '/') {
      chars[i++] = ' ';
      chars[i++] = ' ';
      while (i < n && src[i] !== '\n') {
        chars[i] = src[i] === '\r' ? '\r' : ' ';
        i++;
      }
      continue;
    }

    // 块注释
    if (ch === '/' && next === '*') {
      chars[i++] = ' ';
      chars[i++] = ' ';
      while (i < n) {
        if (src[i] === '*' && i + 1 < n && src[i + 1] === '/') {
          chars[i++] = ' ';
          chars[i++] = ' ';
          break;
        }
        chars[i] = src[i] === '\n' || src[i] === '\r' ? src[i] : ' ';
        i++;
      }
      continue;
    }

    // 字符串或字符字面量
    if (ch === '"' || ch === "'") {
      const quote = ch;
      chars[i++] = ' ';
      while (i < n) {
        const c = src[i];
        if (c === '\\' && i + 1 < n) {
          chars[i] = ' ';
          chars[i + 1] = src[i + 1] === '\n' || src[i + 1] === '\r' ? src[i + 1] : ' ';
          i += 2;
          continue;
        }
        chars[i] = c === '\n' || c === '\r' ? c : ' ';
        i++;
        if (c === quote) break;
      }
      continue;
    }

    chars[i] = ch;
    i++;
  }
  return chars.join('');
}

function buildLineStarts(text: string): number[] {
  const starts = [0];
  for (let i = 0; i < text.length; i++) {
    if (text[i] === '\n') starts.push(i + 1);
  }
  return starts;
}

function offsetToLineCol(lineStarts: readonly number[], offset: number): { line: number; col: number } {
  let lo = 0;
  let hi = lineStarts.length - 1;
  while (lo <= hi) {
    const mid = (lo + hi) >> 1;
    if (lineStarts[mid] <= offset) {
      lo = mid + 1;
    } else {
      hi = mid - 1;
    }
  }
  const line = Math.max(0, hi);
  return { line, col: Math.max(0, offset - lineStarts[line]) };
}

function lineColToOffset(lines: readonly string[], line: number, col: number): number {
  let offset = 0;
  const targetLine = Math.max(0, Math.min(line, lines.length - 1));
  for (let i = 0; i < targetLine; i++) {
    offset += lines[i].length + 1;
  }
  const lineLen = lines[targetLine]?.length ?? 0;
  return offset + Math.max(0, Math.min(col, lineLen));
}

function cleanDoxygenComment(rawComment: string): string {
  const lines = rawComment.replace(/\r\n/g, '\n').split('\n');
  const cleaned: string[] = [];
  for (let i = 0; i < lines.length; i++) {
    let line = lines[i].trim();
    if (i === 0) {
      line = line.replace(/^\/\*\*!?/, '').replace(/^\/\*!?/, '').replace(/^\/\/\/!?/, '');
    }
    if (i === lines.length - 1) {
      line = line.replace(/\*\/$/, '');
    }
    line = line.replace(/^\*\s?/, '').replace(/^\/\/\/!?\s?/, '').trimEnd();

    // 格式化常见 Doxygen 标签为整洁 Markdown
    line = line
      .replace(/^[@\\]brief\s+/, '')
      .replace(/^[@\\]param(?:\[[^\]]+\])?\s+([A-Za-z_]\w*)\s*(.*)$/, '- **@param** `$1` — $2')
      .replace(/^[@\\]retval\s+(\S+)\s*(.*)$/, '- **@retval** `$1` — $2')
      .replace(/^[@\\]return(?:s)?\s+(.*)$/, '- **@return** $1')
      .replace(/^[@\\]note\s+(.*)$/, '> **Note:** $1');

    cleaned.push(line);
  }
  while (cleaned.length > 0 && cleaned[0].trim() === '') cleaned.shift();
  while (cleaned.length > 0 && cleaned[cleaned.length - 1].trim() === '') cleaned.pop();
  return cleaned.join('\n').trim();
}

/**
 * 向上回溯位于 `targetLine`（0-based）上方的 Doxygen 注释块
 */
function extractPrecedingDoxygen(lines: readonly string[], targetLine: number): string | undefined {
  let idx = targetLine - 1;
  while (idx >= 0 && lines[idx].trim() === '') {
    idx--;
  }
  if (idx < 0) return undefined;

  const trimmed = lines[idx].trim();
  // `/// ...` 风格连续注释
  if (trimmed.startsWith('///')) {
    const buf: string[] = [];
    while (idx >= 0 && lines[idx].trim().startsWith('///')) {
      buf.unshift(lines[idx]);
      idx--;
    }
    const text = cleanDoxygenComment(buf.join('\n'));
    return text || undefined;
  }

  // `/** ... */` 或 `/*! ... */` 块注释
  if (trimmed.endsWith('*/')) {
    const endIdx = idx;
    while (idx >= 0) {
      const t = lines[idx].trim();
      if (t.includes('/*')) {
        if (t.startsWith('/**') || t.startsWith('/*!') || t.includes('/**') || t.includes('/*!')) {
          const block = lines.slice(idx, endIdx + 1).join('\n');
          const text = cleanDoxygenComment(block);
          return text || undefined;
        }
        return undefined;
      }
      idx--;
    }
  }

  return undefined;
}

function splitTopLevelCommas(text: string): string[] {
  const parts: string[] = [];
  let cur = '';
  let paren = 0;
  let bracket = 0;
  let brace = 0;
  for (let i = 0; i < text.length; i++) {
    const ch = text[i];
    if (ch === '(') paren++;
    else if (ch === ')') paren = Math.max(0, paren - 1);
    else if (ch === '[') bracket++;
    else if (ch === ']') bracket = Math.max(0, bracket - 1);
    else if (ch === '{') brace++;
    else if (ch === '}') brace = Math.max(0, brace - 1);

    if (ch === ',' && paren === 0 && bracket === 0 && brace === 0) {
      parts.push(cur.trim());
      cur = '';
    } else {
      cur += ch;
    }
  }
  if (cur.trim()) parts.push(cur.trim());
  return parts;
}

function parseParameterList(rawParamText: string): ParamDecl[] {
  const cleaned = rawParamText.replace(/\s+/g, ' ').trim();
  if (!cleaned || cleaned === 'void') return [];

  const parts = splitTopLevelCommas(cleaned);
  const params: ParamDecl[] = [];
  for (const part of parts) {
    if (!part) continue;
    if (part === '...') {
      params.push({ raw: '...', type: '...' });
      continue;
    }
    // 函数指针形参，如 `void (*cb)(int arg)`
    const fnPtr = /\(\s*\*\s*([A-Za-z_]\w*)\s*\)/.exec(part);
    if (fnPtr) {
      params.push({ raw: part, type: part, name: fnPtr[1] });
      continue;
    }
    // 普通形参，剥离数组后缀 `[...]`
    const withoutArr = part.replace(/\[[^\]]*\]\s*$/, '').trim();
    const m = /^(.*?)([A-Za-z_]\w*)$/.exec(withoutArr);
    if (m) {
      const maybeType = m[1].trim();
      const maybeName = m[2].trim();
      if (maybeType && !C_CONTROL_KEYWORDS.has(maybeName)) {
        params.push({ raw: part, type: maybeType, name: maybeName });
        continue;
      }
    }
    params.push({ raw: part, type: part });
  }
  return params;
}

function parseStructFieldsFromBody(
  bodyRaw: string,
  bodyStartLine: number,
  allLines: readonly string[]
): StructFieldInfo[] {
  const fields: StructFieldInfo[] = [];
  const maskedBody = maskCommentsAndStrings(bodyRaw);
  const bodyLines = bodyRaw.split('\n');
  const maskedLines = maskedBody.split('\n');

  let nestedDepth = 0;
  let stmtAcc = '';
  let stmtStartLine = bodyStartLine;

  const flushStatement = (rawStmt: string, lineNo: number) => {
    const compact = rawStmt.replace(/\s+/g, ' ').trim();
    if (!compact || compact.startsWith('#')) return;

    // 函数指针字段：`int (*set_duty)(const struct device *dev, float duty)`
    const fnPtr = /^(.*?)\(\s*\*\s*([A-Za-z_]\w*)\s*\)\s*\([^)]*\)$/.exec(compact);
    if (fnPtr) {
      const name = fnPtr[2];
      const col = Math.max(0, (allLines[lineNo] ?? '').indexOf(name));
      fields.push({
        name,
        type: compact,
        raw: `${compact};`,
        line: lineNo,
        col,
        doc: extractPrecedingDoxygen(allLines, lineNo),
      });
      return;
    }

    // 多字段共享同一类型：`float kp, ki, kd`
    const commaParts = splitTopLevelCommas(compact);
    if (commaParts.length === 0) return;

    let baseType = '';
    for (let idx = 0; idx < commaParts.length; idx++) {
      let piece = commaParts[idx].trim();
      // 去掉位域 `: 1` 与数组后缀 `[16]`
      piece = piece.replace(/\s*:\s*[^,]+$/, '').replace(/\[[^\]]*\]/g, '').trim();
      if (!piece) continue;

      if (idx === 0) {
        const m = /^(.*?)([A-Za-z_]\w*)$/.exec(piece);
        if (!m) continue;
        baseType = m[1].trim();
        const name = m[2].trim();
        if (!baseType || C_CONTROL_KEYWORDS.has(name)) continue;
        const col = Math.max(0, (allLines[lineNo] ?? '').indexOf(name));
        fields.push({
          name,
          type: baseType,
          raw: `${compact};`,
          line: lineNo,
          col,
          doc: extractPrecedingDoxygen(allLines, lineNo),
        });
      } else if (baseType) {
        const stars = /^(\*+)\s*/.exec(piece);
        const ptrPrefix = stars ? stars[1] : '';
        const name = piece.replace(/^\*+\s*/, '').trim();
        if (!/^[A-Za-z_]\w*$/.test(name)) continue;
        const col = Math.max(0, (allLines[lineNo] ?? '').indexOf(name));
        fields.push({
          name,
          type: ptrPrefix ? `${baseType} ${ptrPrefix}`.trim() : baseType,
          raw: `${compact};`,
          line: lineNo,
          col,
          doc: extractPrecedingDoxygen(allLines, lineNo),
        });
      }
    }
  };

  for (let i = 0; i < maskedLines.length; i++) {
    const mLine = maskedLines[i];
    const absLine = bodyStartLine + i;
    if (mLine.trim().startsWith('#')) continue;

    for (let c = 0; c < mLine.length; c++) {
      const ch = mLine[c];
      if (ch === '{') {
        nestedDepth++;
        continue;
      }
      if (ch === '}') {
        nestedDepth = Math.max(0, nestedDepth - 1);
        continue;
      }
      if (nestedDepth > 0) continue;

      if (ch === ';') {
        flushStatement(stmtAcc, stmtStartLine);
        stmtAcc = '';
      } else {
        if (stmtAcc.trim() === '' && !/\s/.test(ch)) {
          stmtStartLine = absLine;
        }
        stmtAcc += bodyLines[i]?.[c] ?? ch;
      }
    }
    if (nestedDepth === 0 && stmtAcc.length > 0) {
      stmtAcc += ' ';
    }
  }

  return fields;
}

function findMatchingDelimiter(masked: string, openIdx: number, openCh: string, closeCh: string): number {
  let depth = 0;
  for (let i = openIdx; i < masked.length; i++) {
    const ch = masked[i];
    if (ch === openCh) depth++;
    else if (ch === closeCh) {
      depth--;
      if (depth === 0) return i;
    }
  }
  return -1;
}

function extractBaseTypeName(rawType: string): string {
  let t = rawType
    .replace(/\b(const|volatile|restrict|static|extern|register|inline|__iomem|__packed)\b/g, ' ')
    .replace(/\*/g, ' ')
    .replace(/\[[^\]]*\]/g, ' ')
    .replace(/\s+/g, ' ')
    .trim();
  const structOrUnion = /^(?:struct|union)\s+([A-Za-z_]\w*)$/.exec(t);
  if (structOrUnion) return structOrUnion[1];
  t = t.replace(/^(?:struct|union)\s+/, '').trim();
  return t;
}

function getWordRangeAt(lineText: string, col: number): { word: string; start: number; end: number } | null {
  if (!lineText) return null;
  const clamped = Math.max(0, Math.min(col, lineText.length));
  const isIdent = (ch: string) => /[A-Za-z0-9_]/.test(ch);

  let pos = clamped;
  if (pos === lineText.length || !isIdent(lineText[pos])) {
    if (pos > 0 && isIdent(lineText[pos - 1])) {
      pos = pos - 1;
    } else {
      return null;
    }
  }

  let start = pos;
  while (start > 0 && isIdent(lineText[start - 1])) start--;
  let end = pos + 1;
  while (end < lineText.length && isIdent(lineText[end])) end++;

  const word = lineText.slice(start, end);
  if (!/^[A-Za-z_]\w*$/.test(word)) return null;
  return { word, start, end };
}

function fuzzyMatchScore(query: string, candidate: string): number {
  const q = query.trim();
  if (!q) return 100;
  const qLower = q.toLowerCase();
  const cLower = candidate.toLowerCase();

  if (candidate === q) return 1000;
  if (cLower === qLower) return 950;
  if (candidate.startsWith(q)) return 850 - Math.min(200, candidate.length - q.length);
  if (cLower.startsWith(qLower)) return 800 - Math.min(200, candidate.length - q.length);

  const subIdx = cLower.indexOf(qLower);
  if (subIdx >= 0) {
    const boundaryBonus =
      subIdx === 0 || candidate[subIdx - 1] === '_' || candidate[subIdx] === candidate[subIdx].toUpperCase()
        ? 80
        : 0;
    return 600 + boundaryBonus - Math.min(200, subIdx * 2);
  }

  // 子序列模糊匹配（支持 snake_case / camelCase 缩写，如 `kth` -> `k_thread_create`）
  let qi = 0;
  let score = 0;
  let consecutive = 0;
  for (let ci = 0; ci < cLower.length && qi < qLower.length; ci++) {
    if (cLower[ci] === qLower[qi]) {
      qi++;
      consecutive++;
      const atBoundary =
        ci === 0 || candidate[ci - 1] === '_' || (candidate[ci] >= 'A' && candidate[ci] <= 'Z');
      score += 15 + consecutive * 6 + (atBoundary ? 20 : 0);
    } else {
      consecutive = 0;
    }
  }
  return qi === qLower.length ? Math.min(550, score) : 0;
}

// ==================== 预处理器条件表达式求值器 ====================

function evaluatePreprocessorExpr(rawExpr: string, macros: Record<string, string>): boolean {
  const isDefined = (name: string): boolean => Object.prototype.hasOwnProperty.call(macros, name);

  // 先展开 IS_ENABLED(CONFIG_X) 与 defined(X) / defined X
  let expr = rawExpr
    .replace(/\bIS_ENABLED\s*\(\s*([A-Za-z_]\w*)\s*\)/g, (_m, name: string) => {
      const val = macros[name];
      return val !== undefined && val !== '0' && val !== '' ? '1' : '0';
    })
    .replace(/\bdefined\s*\(\s*([A-Za-z_]\w*)\s*\)/g, (_m, name: string) => (isDefined(name) ? '1' : '0'))
    .replace(/\bdefined\s+([A-Za-z_]\w*)/g, (_m, name: string) => (isDefined(name) ? '1' : '0'));

  // 词法切分
  const tokens: string[] = [];
  const tokenRe = /\s*(0x[0-9a-fA-F]+[uUlL]*|\d+[uUlL]*|[A-Za-z_]\w*|&&|\|\||==|!=|<=|>=|[!()<>+\-*/])/g;
  let match: RegExpExecArray | null;
  while ((match = tokenRe.exec(expr)) !== null) {
    tokens.push(match[1]);
  }
  if (tokens.length === 0) return false;

  let pos = 0;
  const peek = () => tokens[pos];
  const consume = () => tokens[pos++];

  const parseOr = (): number => {
    let left = parseAnd();
    while (peek() === '||') {
      consume();
      const right = parseAnd();
      left = left !== 0 || right !== 0 ? 1 : 0;
    }
    return left;
  };

  const parseAnd = (): number => {
    let left = parseEquality();
    while (peek() === '&&') {
      consume();
      const right = parseEquality();
      left = left !== 0 && right !== 0 ? 1 : 0;
    }
    return left;
  };

  const parseEquality = (): number => {
    let left = parseRelational();
    while (peek() === '==' || peek() === '!=') {
      const op = consume();
      const right = parseRelational();
      left = op === '==' ? (left === right ? 1 : 0) : left !== right ? 1 : 0;
    }
    return left;
  };

  const parseRelational = (): number => {
    let left = parseAdditive();
    while (peek() === '<' || peek() === '>' || peek() === '<=' || peek() === '>=') {
      const op = consume();
      const right = parseAdditive();
      if (op === '<') left = left < right ? 1 : 0;
      else if (op === '>') left = left > right ? 1 : 0;
      else if (op === '<=') left = left <= right ? 1 : 0;
      else left = left >= right ? 1 : 0;
    }
    return left;
  };

  const parseAdditive = (): number => {
    let left = parseUnary();
    while (peek() === '+' || peek() === '-') {
      const op = consume();
      const right = parseUnary();
      left = op === '+' ? left + right : left - right;
    }
    return left;
  };

  const parseUnary = (): number => {
    if (peek() === '!') {
      consume();
      return parseUnary() === 0 ? 1 : 0;
    }
    if (peek() === '-') {
      consume();
      return -parseUnary();
    }
    if (peek() === '+') {
      consume();
      return parseUnary();
    }
    return parsePrimary();
  };

  const parsePrimary = (): number => {
    const tok = peek();
    if (!tok) return 0;
    if (tok === '(') {
      consume();
      const val = parseOr();
      if (peek() === ')') consume();
      return val;
    }
    consume();
    if (/^0x[0-9a-fA-F]+[uUlL]*$/.test(tok)) {
      return Number.parseInt(tok.replace(/[uUlL]+$/, ''), 16) || 0;
    }
    if (/^\d+[uUlL]*$/.test(tok)) {
      return Number.parseInt(tok.replace(/[uUlL]+$/, ''), 10) || 0;
    }
    if (/^[A-Za-z_]\w*$/.test(tok)) {
      const val = macros[tok];
      if (val === undefined) return 0;
      const trimmed = val.trim().replace(/[uUlL]+$/, '');
      if (trimmed === '' || trimmed === 'y' || trimmed === 'true') return 1;
      if (/^0x[0-9a-fA-F]+$/.test(trimmed)) return Number.parseInt(trimmed, 16) || 0;
      const num = Number(trimmed);
      return Number.isFinite(num) ? num : 1;
    }
    return 0;
  };

  return parseOr() !== 0;
}

function analyzeConditionalBlocks(content: string, macros: Record<string, string>): InactiveMacroRange[] {
  const lines = content.replace(/\r\n/g, '\n').split('\n');
  const inactiveRanges: InactiveMacroRange[] = [];

  interface BranchFrame {
    parentActive: boolean;
    anyBranchTaken: boolean;
    currentActive: boolean;
    currentDirective: string;
    inactiveStartLine: number | null;
  }

  const stack: BranchFrame[] = [];
  const isCurrentlyActive = () => (stack.length === 0 ? true : stack[stack.length - 1].currentActive);

  for (let i = 0; i < lines.length; i++) {
    const trimmed = lines[i].trim();
    if (!trimmed.startsWith('#')) continue;

    const mIfdef = /^#\s*(ifdef|ifndef)\s+([A-Za-z_]\w*)/.exec(trimmed);
    if (mIfdef) {
      const parentActive = isCurrentlyActive();
      const defined = Object.prototype.hasOwnProperty.call(macros, mIfdef[2]);
      const cond = mIfdef[1] === 'ifdef' ? defined : !defined;
      const active = parentActive && cond;
      stack.push({
        parentActive,
        anyBranchTaken: active,
        currentActive: active,
        currentDirective: trimmed,
        inactiveStartLine: active ? null : i + 1,
      });
      continue;
    }

    const mIf = /^#\s*if\s+(.+)$/.exec(trimmed);
    if (mIf) {
      const parentActive = isCurrentlyActive();
      const cond = parentActive ? evaluatePreprocessorExpr(mIf[1], macros) : false;
      const active = parentActive && cond;
      stack.push({
        parentActive,
        anyBranchTaken: active,
        currentActive: active,
        currentDirective: trimmed,
        inactiveStartLine: active ? null : i + 1,
      });
      continue;
    }

    const mElif = /^#\s*elif\s+(.+)$/.exec(trimmed);
    if (mElif && stack.length > 0) {
      const top = stack[stack.length - 1];
      if (top.inactiveStartLine !== null && i - 1 >= top.inactiveStartLine) {
        inactiveRanges.push({
          startLine: top.inactiveStartLine,
          endLine: i - 1,
          directive: top.currentDirective,
        });
      }
      const cond =
        top.parentActive && !top.anyBranchTaken ? evaluatePreprocessorExpr(mElif[1], macros) : false;
      top.currentActive = cond;
      if (cond) top.anyBranchTaken = true;
      top.currentDirective = trimmed;
      top.inactiveStartLine = cond ? null : i + 1;
      continue;
    }

    if (/^#\s*else\b/.test(trimmed) && stack.length > 0) {
      const top = stack[stack.length - 1];
      if (top.inactiveStartLine !== null && i - 1 >= top.inactiveStartLine) {
        inactiveRanges.push({
          startLine: top.inactiveStartLine,
          endLine: i - 1,
          directive: top.currentDirective,
        });
      }
      const active = top.parentActive && !top.anyBranchTaken;
      top.currentActive = active;
      if (active) top.anyBranchTaken = true;
      top.currentDirective = trimmed;
      top.inactiveStartLine = active ? null : i + 1;
      continue;
    }

    if (/^#\s*endif\b/.test(trimmed) && stack.length > 0) {
      const top = stack.pop()!;
      if (top.inactiveStartLine !== null && i - 1 >= top.inactiveStartLine) {
        inactiveRanges.push({
          startLine: top.inactiveStartLine,
          endLine: i - 1,
          directive: top.currentDirective,
        });
      }
    }
  }

  // 未闭合分支兜底收尾
  while (stack.length > 0) {
    const top = stack.pop()!;
    if (top.inactiveStartLine !== null && lines.length - 1 >= top.inactiveStartLine) {
      inactiveRanges.push({
        startLine: top.inactiveStartLine,
        endLine: lines.length - 1,
        directive: top.currentDirective,
      });
    }
  }

  return inactiveRanges.sort((a, b) => a.startLine - b.startLine);
}

// ==================== 核心解析器（Tree-sitter + 零依赖内置回退） ====================

function parseCWithTreeSitter(
  runtime: TreeSitterRuntimeLike,
  path: string,
  layer: SymbolLayer,
  content: string
): IndexedSymbolRecord[] | null {
  let tree: TreeSitterTreeLike | null = null;
  try {
    if (runtime.parseC) {
      tree = runtime.parseC(content);
    } else if (runtime.parser) {
      tree = runtime.parser.parse(content);
    }
  } catch {
    return null;
  }
  if (!tree?.rootNode) return null;

  const lines = content.replace(/\r\n/g, '\n').split('\n');
  const results: IndexedSymbolRecord[] = [];

  const getChildren = (node: TreeSitterNodeLike): readonly TreeSitterNodeLike[] =>
    node.namedChildren ?? node.children ?? [];

  const findIdentifierDeep = (node: TreeSitterNodeLike): TreeSitterNodeLike | null => {
    if (
      node.type === 'identifier' ||
      node.type === 'type_identifier' ||
      node.type === 'field_identifier'
    ) {
      return node;
    }
    for (const child of getChildren(node)) {
      const found = findIdentifierDeep(child);
      if (found) return found;
    }
    return null;
  };

  const findNodeByType = (node: TreeSitterNodeLike, targetType: string): TreeSitterNodeLike | null => {
    if (node.type === targetType) return node;
    for (const child of getChildren(node)) {
      const found = findNodeByType(child, targetType);
      if (found) return found;
    }
    return null;
  };

  const walk = (node: TreeSitterNodeLike) => {
    for (const child of getChildren(node)) {
      if (child.type === 'function_definition') {
        const decl = child.childForFieldName?.('declarator') ?? findNodeByType(child, 'function_declarator');
        const idNode = decl ? findIdentifierDeep(decl) : null;
        if (idNode && !C_CONTROL_KEYWORDS.has(idNode.text)) {
          const bodyNode = child.childForFieldName?.('body') ?? findNodeByType(child, 'compound_statement');
          const sigText = bodyNode
            ? child.text.slice(0, Math.max(0, child.text.indexOf('{'))).trim()
            : child.text.split('{')[0].trim();
          const paramListNode = decl ? findNodeByType(decl, 'parameter_list') : null;
          const rawParams = paramListNode ? paramListNode.text.replace(/^\(/, '').replace(/\)$/, '') : '';
          const retNode = child.childForFieldName?.('type');
          results.push({
            name: idNode.text,
            kind: 'function',
            path,
            layer,
            line: idNode.startPosition.row,
            col: idNode.startPosition.column,
            endLine: child.endPosition.row,
            endCol: child.endPosition.column,
            signature: sigText,
            doc: extractPrecedingDoxygen(lines, child.startPosition.row),
            isDefinition: true,
            params: parseParameterList(rawParams),
            returnType: retNode?.text,
          });
        }
        continue;
      }

      if (child.type === 'preproc_def' || child.type === 'preproc_function_def') {
        const nameNode = child.childForFieldName?.('name') ?? findIdentifierDeep(child);
        if (nameNode) {
          const paramsNode = child.childForFieldName?.('parameters') ?? findNodeByType(child, 'preproc_params');
          const params = paramsNode
            ? splitTopLevelCommas(paramsNode.text.replace(/^\(/, '').replace(/\)$/, '')).map((p) => ({
                raw: p,
                type: 'macro-arg',
                name: p,
              }))
            : undefined;
          results.push({
            name: nameNode.text,
            kind: 'macro',
            path,
            layer,
            line: nameNode.startPosition.row,
            col: nameNode.startPosition.column,
            endLine: child.endPosition.row,
            endCol: child.endPosition.column,
            signature: child.text.trim(),
            doc: extractPrecedingDoxygen(lines, child.startPosition.row),
            isDefinition: true,
            params,
          });
        }
        continue;
      }

      if (child.type === 'preproc_ifdef' || child.type === 'preproc_if' || child.type === 'preproc_else') {
        walk(child);
      }
    }
  };

  walk(tree.rootNode);
  tree.delete?.();
  return results;
}

/**
 * 零依赖内置 C / Preprocessor / Doxygen 完整结构解析器
 */
function parseCSourceBuiltin(
  path: string,
  layer: SymbolLayer,
  content: string,
  treeSitterSymbols?: IndexedSymbolRecord[] | null
): ParsedFileData {
  const normalized = content.replace(/\r\n/g, '\n');
  const lines = normalized.split('\n');
  const masked = maskCommentsAndStrings(normalized);
  const lineStarts = buildLineStarts(normalized);

  const symbols: IndexedSymbolRecord[] = [];
  const structs = new Map<string, StructFieldInfo[]>();
  const typedefs = new Map<string, string>();
  const localMacroOps: Array<{ op: 'define' | 'undef'; name: string; value: string }> = [];

  const seenKey = new Set<string>();
  const addSymbol = (rec: IndexedSymbolRecord) => {
    const key = `${rec.kind}:${rec.name}:${rec.line}:${rec.isDefinition ? 1 : 0}`;
    if (seenKey.has(key)) return;
    seenKey.add(key);
    symbols.push(rec);
  };

  if (treeSitterSymbols) {
    for (const tsSym of treeSitterSymbols) {
      addSymbol(tsSym);
    }
  }

  // 1. 预处理指令扫描（#define / #undef，支持反斜杠跨行续接）
  for (let i = 0; i < lines.length; i++) {
    const rawLine = lines[i];
    const trimmed = rawLine.trim();
    if (!trimmed.startsWith('#')) continue;

    let endLine = i;
    let combined = rawLine;
    while (combined.trimEnd().endsWith('\\') && endLine + 1 < lines.length) {
      endLine++;
      combined = `${combined.trimEnd().slice(0, -1).trimEnd()} ${lines[endLine].trim()}`;
    }

    const mUndef = /^\s*#\s*undef\s+([A-Za-z_]\w*)/.exec(combined);
    if (mUndef) {
      localMacroOps.push({ op: 'undef', name: mUndef[1], value: '' });
      i = endLine;
      continue;
    }

    const mDef = /^\s*#\s*define\s+([A-Za-z_]\w*)(\([^)]*\))?(?:\s+(.*))?$/.exec(combined);
    if (mDef) {
      const name = mDef[1];
      const rawParams = mDef[2];
      const val = (mDef[3] ?? '').replace(/\/\*.*?\*\//g, '').replace(/\/\/.*$/, '').trim();
      const col = Math.max(0, rawLine.indexOf(name));
      const params = rawParams
        ? splitTopLevelCommas(rawParams.slice(1, -1)).map((p) => ({
            raw: p,
            type: 'macro-arg',
            name: p,
          }))
        : undefined;
      addSymbol({
        name,
        kind: 'macro',
        path,
        layer,
        line: i,
        col,
        endLine,
        endCol: lines[endLine].length,
        signature: `#define ${name}${rawParams ?? ''}${val ? ` ${val}` : ''}`,
        doc: extractPrecedingDoxygen(lines, i),
        isDefinition: true,
        params,
      });
      localMacroOps.push({ op: 'define', name, value: val || '1' });
      i = endLine;
    }
  }

  // 2. 顶层结构扫描（struct / union / enum / typedef / function / global variable）
  const n = masked.length;
  let pos = 0;

  const skipWsAndPreproc = () => {
    while (pos < n) {
      // 跳过空白
      while (pos < n && /\s/.test(masked[pos])) pos++;
      if (pos >= n) break;
      // 跳过整条预处理指令行（含反斜杠续行）
      if (masked[pos] === '#') {
        while (pos < n) {
          const nl = masked.indexOf('\n', pos);
          if (nl === -1) {
            pos = n;
            break;
          }
          const lineSlice = normalized.slice(pos, nl).trimEnd();
          pos = nl + 1;
          if (!lineSlice.endsWith('\\')) break;
        }
        continue;
      }
      // 跳过独立分号
      if (masked[pos] === ';') {
        pos++;
        continue;
      }
      break;
    }
  };

  while (pos < n) {
    skipWsAndPreproc();
    if (pos >= n) break;

    const declStart = pos;
    let braceIdx = -1;
    let semiIdx = -1;
    let parenDepth = 0;

    // 扫描到顶层 `{` 或 `;`
    for (let i = declStart; i < n; i++) {
      const ch = masked[i];
      if (ch === '#' && (i === 0 || masked[i - 1] === '\n')) {
        // 遇到内联预处理指令行，跳过它
        const nl = masked.indexOf('\n', i);
        if (nl === -1) break;
        i = nl;
        continue;
      }
      if (ch === '(') parenDepth++;
      else if (ch === ')') parenDepth = Math.max(0, parenDepth - 1);
      else if (parenDepth === 0) {
        if (ch === '{') {
          braceIdx = i;
          break;
        }
        if (ch === ';') {
          semiIdx = i;
          break;
        }
      }
    }

    if (braceIdx === -1 && semiIdx === -1) break;

    const endTokIdx = braceIdx !== -1 ? braceIdx : semiIdx;
    const headerMasked = masked.slice(declStart, endTokIdx).trim();
    const headerRaw = normalized.slice(declStart, endTokIdx).trim();
    const startLC = offsetToLineCol(lineStarts, declStart);

    // Case A: 带 `{ ... }` 的 struct / union / enum 定义（含 typedef struct ... { ... } Alias;）
    const typeBlockMatch =
      /^(?:(typedef)\s+)?(?:(struct|union|enum))\s*(?:__attribute__\s*\(\([^)]*\)\)\s*)*([A-Za-z_]\w*)?\s*$/.exec(
        headerMasked.replace(/\s+/g, ' ')
      );
    if (braceIdx !== -1 && typeBlockMatch) {
      const closeBrace = findMatchingDelimiter(masked, braceIdx, '{', '}');
      if (closeBrace === -1) {
        pos = braceIdx + 1;
        continue;
      }
      const afterSemi = masked.indexOf(';', closeBrace + 1);
      const declEnd = afterSemi !== -1 ? afterSemi : closeBrace;
      const tailText = masked
        .slice(closeBrace + 1, afterSemi !== -1 ? afterSemi : closeBrace + 1)
        .replace(/__attribute__\s*\(\([^)]*\)\)/g, '')
        .trim();

      const isTypedef = Boolean(typeBlockMatch[1]);
      const aggregateKind = typeBlockMatch[2] as 'struct' | 'union' | 'enum';
      const tagName = typeBlockMatch[3];
      const aliasMatch = /^([A-Za-z_]\w*)$/.exec(tailText);
      const aliasName = isTypedef && aliasMatch ? aliasMatch[1] : undefined;

      const bodyStartLC = offsetToLineCol(lineStarts, braceIdx + 1);
      const endLC = offsetToLineCol(lineStarts, declEnd);
      const doc = extractPrecedingDoxygen(lines, startLC.line);
      const bodyRaw = normalized.slice(braceIdx + 1, closeBrace);

      if (aggregateKind === 'struct' || aggregateKind === 'union') {
        const fields = parseStructFieldsFromBody(bodyRaw, bodyStartLC.line, lines);
        const primaryName = tagName ?? aliasName;
        if (tagName) {
          structs.set(tagName, fields);
          const col = Math.max(0, (lines[startLC.line] ?? '').indexOf(tagName));
          addSymbol({
            name: tagName,
            kind: aggregateKind,
            path,
            layer,
            line: startLC.line,
            col,
            endLine: endLC.line,
            endCol: endLC.col,
            signature: `${aggregateKind} ${tagName} { ... }`,
            doc,
            isDefinition: true,
            fields,
          });
        }
        if (aliasName) {
          structs.set(aliasName, fields);
          if (tagName) typedefs.set(aliasName, tagName);
          const aliasLC = offsetToLineCol(lineStarts, closeBrace + 1);
          const aliasCol = Math.max(0, (lines[aliasLC.line] ?? '').indexOf(aliasName));
          addSymbol({
            name: aliasName,
            kind: tagName ? 'typedef' : aggregateKind,
            path,
            layer,
            line: tagName ? aliasLC.line : startLC.line,
            col: aliasCol,
            endLine: endLC.line,
            endCol: endLC.col,
            signature: tagName
              ? `typedef ${aggregateKind} ${tagName} ${aliasName};`
              : `typedef ${aggregateKind} { ... } ${aliasName};`,
            doc,
            isDefinition: true,
            fields,
          });
        }
        // 为字段本身也注册容器信息（便于全局搜索或大纲展示）
        if (primaryName) {
          for (const f of fields) {
            addSymbol({
              name: f.name,
              kind: 'field',
              path,
              layer,
              line: f.line,
              col: f.col,
              endLine: f.line,
              endCol: f.col + f.name.length,
              signature: f.raw,
              doc: f.doc,
              isDefinition: true,
              varType: f.type,
              containerName: primaryName,
            });
          }
        }
      } else {
        // enum 成员提取
        const enumMembers: Array<{ name: string; value?: string; line: number; col: number; doc?: string }> = [];
        const maskedBody = maskCommentsAndStrings(bodyRaw);
        const rawParts = maskedBody.split(',');
        let searchCursor = braceIdx + 1;
        for (const piece of rawParts) {
          const t = piece.trim();
          if (!t) {
            searchCursor += piece.length + 1;
            continue;
          }
          const mItem = /^([A-Za-z_]\w*)(?:\s*=\s*(.+))?$/.exec(t);
          if (mItem) {
            const memberName = mItem[1];
            const foundOff = normalized.indexOf(memberName, searchCursor);
            const itemLC = offsetToLineCol(lineStarts, foundOff >= 0 ? foundOff : searchCursor);
            const itemDoc = extractPrecedingDoxygen(lines, itemLC.line);
            enumMembers.push({
              name: memberName,
              value: mItem[2]?.trim(),
              line: itemLC.line,
              col: itemLC.col,
              doc: itemDoc,
            });
            addSymbol({
              name: memberName,
              kind: 'enum_member',
              path,
              layer,
              line: itemLC.line,
              col: itemLC.col,
              endLine: itemLC.line,
              endCol: itemLC.col + memberName.length,
              signature: mItem[2] ? `${memberName} = ${mItem[2].trim()}` : memberName,
              doc: itemDoc,
              isDefinition: true,
              containerName: tagName ?? aliasName,
            });
          }
          searchCursor += piece.length + 1;
        }

        const enumName = tagName ?? aliasName;
        if (enumName) {
          const col = Math.max(0, (lines[startLC.line] ?? '').indexOf(enumName));
          addSymbol({
            name: enumName,
            kind: 'enum',
            path,
            layer,
            line: startLC.line,
            col,
            endLine: endLC.line,
            endCol: endLC.col,
            signature: `enum ${enumName} { ... }`,
            doc,
            isDefinition: true,
            enumMembers,
          });
        }
        if (aliasName && tagName && aliasName !== tagName) {
          typedefs.set(aliasName, tagName);
          const aliasLC = offsetToLineCol(lineStarts, closeBrace + 1);
          addSymbol({
            name: aliasName,
            kind: 'typedef',
            path,
            layer,
            line: aliasLC.line,
            col: Math.max(0, (lines[aliasLC.line] ?? '').indexOf(aliasName)),
            endLine: endLC.line,
            endCol: endLC.col,
            signature: `typedef enum ${tagName} ${aliasName};`,
            doc,
            isDefinition: true,
          });
        }
      }

      pos = declEnd + 1;
      continue;
    }

    // Case B: 带 `{ ... }` 的函数定义
    if (braceIdx !== -1) {
      const closeBrace = findMatchingDelimiter(masked, braceIdx, '{', '}');
      const endLC = offsetToLineCol(lineStarts, closeBrace !== -1 ? closeBrace : braceIdx);
      const fnInfo = tryParseFunctionHeader(headerMasked, headerRaw);
      if (fnInfo) {
        const nameOff = normalized.indexOf(fnInfo.name, declStart);
        const nameLC = offsetToLineCol(lineStarts, nameOff >= 0 && nameOff < braceIdx ? nameOff : declStart);
        addSymbol({
          name: fnInfo.name,
          kind: 'function',
          path,
          layer,
          line: nameLC.line,
          col: nameLC.col,
          endLine: endLC.line,
          endCol: endLC.col,
          signature: fnInfo.signature,
          doc: extractPrecedingDoxygen(lines, startLC.line),
          isDefinition: true,
          params: fnInfo.params,
          returnType: fnInfo.returnType,
        });
      }
      pos = closeBrace !== -1 ? closeBrace + 1 : braceIdx + 1;
      continue;
    }

    // Case C: `;` 结束的顶层声明（typedef 别名 / 函数原型 / 全局变量）
    const endLC = offsetToLineCol(lineStarts, semiIdx);
    const compactHeader = headerMasked.replace(/\s+/g, ' ').trim();

    // C.1 简单 typedef（非函数指针 & 函数指针）
    if (compactHeader.startsWith('typedef ')) {
      const withoutTypedef = compactHeader.slice('typedef '.length).trim();
      const fnPtrTypedef = /\(\s*\*\s*([A-Za-z_]\w*)\s*\)/.exec(withoutTypedef);
      if (fnPtrTypedef) {
        const alias = fnPtrTypedef[1];
        const col = Math.max(0, (lines[endLC.line] ?? '').indexOf(alias));
        addSymbol({
          name: alias,
          kind: 'typedef',
          path,
          layer,
          line: startLC.line,
          col,
          endLine: endLC.line,
          endCol: endLC.col,
          signature: `${headerRaw.replace(/\s+/g, ' ')};`,
          doc: extractPrecedingDoxygen(lines, startLC.line),
          isDefinition: true,
        });
      } else {
        const simpleTd = /^(.*?)\b([A-Za-z_]\w*)\s*(?:\[[^\]]*\])?$/.exec(withoutTypedef);
        if (simpleTd) {
          const targetBase = extractBaseTypeName(simpleTd[1]);
          const alias = simpleTd[2];
          if (targetBase && alias && !C_CONTROL_KEYWORDS.has(alias)) {
            typedefs.set(alias, targetBase);
            const col = Math.max(0, (lines[endLC.line] ?? '').indexOf(alias));
            addSymbol({
              name: alias,
              kind: 'typedef',
              path,
              layer,
              line: startLC.line,
              col,
              endLine: endLC.line,
              endCol: endLC.col,
              signature: `${headerRaw.replace(/\s+/g, ' ')};`,
              doc: extractPrecedingDoxygen(lines, startLC.line),
              isDefinition: true,
            });
          }
        }
      }
      pos = semiIdx + 1;
      continue;
    }

    // C.2 函数原型声明
    const protoInfo = tryParseFunctionHeader(headerMasked, headerRaw);
    if (protoInfo && !compactHeader.includes('=')) {
      const nameOff = normalized.indexOf(protoInfo.name, declStart);
      const nameLC = offsetToLineCol(lineStarts, nameOff >= 0 && nameOff < semiIdx ? nameOff : declStart);
      addSymbol({
        name: protoInfo.name,
        kind: 'function',
        path,
        layer,
        line: nameLC.line,
        col: nameLC.col,
        endLine: endLC.line,
        endCol: endLC.col,
        signature: `${protoInfo.signature};`,
        doc: extractPrecedingDoxygen(lines, startLC.line),
        isDefinition: false,
        params: protoInfo.params,
        returnType: protoInfo.returnType,
      });
      pos = semiIdx + 1;
      continue;
    }

    // C.3 顶层全局变量声明（排除宏调用如 SYS_INIT(...)）
    if (!/^[A-Z0-9_]+\s*\(/.test(compactHeader)) {
      const beforeAssign = compactHeader.split('=')[0].trim();
      const withoutArr = beforeAssign.replace(/\[[^\]]*\]/g, '').trim();
      const varMatch = /^(.*?)\b([A-Za-z_]\w*)$/.exec(withoutArr);
      if (varMatch) {
        const varType = varMatch[1].trim();
        const varName = varMatch[2].trim();
        if (
          varType &&
          !C_CONTROL_KEYWORDS.has(varName) &&
          !ZEPHYR_NON_FUNC_MACROS.has(varName) &&
          !/[()]/.test(varType)
        ) {
          const nameOff = normalized.indexOf(varName, declStart);
          const nameLC = offsetToLineCol(lineStarts, nameOff >= 0 && nameOff < semiIdx ? nameOff : declStart);
          const isExtern = /\bextern\b/.test(varType);
          addSymbol({
            name: varName,
            kind: 'variable',
            path,
            layer,
            line: nameLC.line,
            col: nameLC.col,
            endLine: endLC.line,
            endCol: endLC.col,
            signature: `${beforeAssign};`,
            doc: extractPrecedingDoxygen(lines, startLC.line),
            isDefinition: !isExtern,
            varType,
          });
        }
      }
    }

    pos = semiIdx + 1;
  }

  return {
    path,
    layer,
    content: normalized,
    symbols,
    structs,
    typedefs,
    localMacroOps,
  };
}

function tryParseFunctionHeader(
  headerMasked: string,
  headerRaw: string
): { name: string; returnType: string; params: ParamDecl[]; signature: string } | null {
  // 去掉尾部 __attribute__((...)) 修饰
  const cleanedMasked = headerMasked
    .replace(/__attribute__\s*\(\([^)]*\)\)/g, '')
    .replace(/__syscall\b|__deprecated\b/g, '')
    .trim();
  const closeParen = cleanedMasked.lastIndexOf(')');
  if (closeParen === -1) return null;

  // 找到与之配对的 `(`
  let depth = 0;
  let openParen = -1;
  for (let i = closeParen; i >= 0; i--) {
    const ch = cleanedMasked[i];
    if (ch === ')') depth++;
    else if (ch === '(') {
      depth--;
      if (depth === 0) {
        openParen = i;
        break;
      }
    }
  }
  if (openParen <= 0) return null;

  const beforeParen = cleanedMasked.slice(0, openParen).replace(/\s+/g, ' ').trim();
  const mName = /^(.*?)\b([A-Za-z_]\w*)$/.exec(beforeParen);
  if (!mName) return null;

  const returnType = mName[1].replace(/\s+/g, ' ').trim();
  const name = mName[2].trim();
  if (!returnType) return null;
  if (C_CONTROL_KEYWORDS.has(name) || ZEPHYR_NON_FUNC_MACROS.has(name)) return null;
  if (/[=;]/.test(returnType)) return null;

  // 从原始 headerRaw 提取对应参数段，以保留完整形参文本
  const rawClose = headerRaw.lastIndexOf(')');
  let rawOpen = -1;
  if (rawClose !== -1) {
    let rd = 0;
    for (let i = rawClose; i >= 0; i--) {
      if (headerRaw[i] === ')') rd++;
      else if (headerRaw[i] === '(') {
        rd--;
        if (rd === 0) {
          rawOpen = i;
          break;
        }
      }
    }
  }
  const paramBody =
    rawOpen !== -1 && rawClose > rawOpen
      ? headerRaw.slice(rawOpen + 1, rawClose)
      : cleanedMasked.slice(openParen + 1, closeParen);

  return {
    name,
    returnType,
    params: parseParameterList(paramBody),
    signature: headerRaw.trim(),
  };
}

// ==================== CAstLspEngine 主引擎 ====================

export class CAstLspEngine {
  private treeSitter: TreeSitterRuntimeLike | undefined;

  /** 规范化路径 -> 已解析文件数据 */
  private readonly files = new Map<string, ParsedFileData>();
  /** 符号名 -> 全量定义/声明列表 */
  private readonly symbolsByName = new Map<string, IndexedSymbolRecord[]>();

  /** 编译数据库解析结果：路径变体 -> 编译选项 */
  private readonly compileFlagsByFile = new Map<string, ParsedCompileFlags>();
  /** 全局回退 include 搜索顺序与宏定义 */
  private fallbackIncludeDirs: string[] = [];
  private fallbackMacroOps: Array<{ op: 'D' | 'U'; name: string; value: string }> = [];
  /** 当前板卡实际参编源文件集合（多形态路径） */
  private readonly compiledSourceSet = new Set<string>();

  /** Kconfig 与 DeviceTree 索引 */
  private readonly kconfigMap = new Map<string, KconfigEntry>();
  private readonly dtsLabels = new Map<string, DtsLabelEntry>();
  private readonly dtsAliases = new Map<string, DtsAliasEntry>();

  constructor(options?: CAstLspEngineOptions) {
    this.treeSitter = options?.treeSitter;
  }

  public attachTreeSitter(runtime: TreeSitterRuntimeLike | undefined): void {
    this.treeSitter = runtime;
  }

  public isUsingTreeSitter(): boolean {
    return Boolean(this.treeSitter && (this.treeSitter.parser || this.treeSitter.parseC));
  }

  public getCompiledSources(): ReadonlySet<string> {
    return this.compiledSourceSet;
  }

  // ==================== 编译上下文与生成配置导入 ====================

  /**
   * 深度消费 `compile_commands.json`：提取每个编译单元的 `-I`、`-isystem`、`-D`、`-U` 与参编集合 `compiledSourceSet`。
   */
  public loadCompileCommands(jsonText: string): { entriesCount: number; compiledFiles: number } {
    this.compileFlagsByFile.clear();
    this.compiledSourceSet.clear();

    let parsed: unknown;
    try {
      parsed = JSON.parse(jsonText);
    } catch {
      return { entriesCount: 0, compiledFiles: 0 };
    }
    if (!Array.isArray(parsed)) {
      return { entriesCount: 0, compiledFiles: 0 };
    }

    const globalIncludes: string[] = [];
    const seenGlobalInc = new Set<string>();
    const globalMacroOps: Array<{ op: 'D' | 'U'; name: string; value: string }> = [];
    let compiledFiles = 0;

    for (const rawEntry of parsed) {
      if (!rawEntry || typeof rawEntry !== 'object') continue;
      const entry = rawEntry as {
        directory?: string;
        file?: string;
        arguments?: string[];
        command?: string;
      };
      if (!entry.file || typeof entry.file !== 'string') continue;

      const dir = typeof entry.directory === 'string' ? normalizeCanonicalFilePath(entry.directory) : '';
      const fileFull = entry.file.startsWith('/')
        ? normalizeCanonicalFilePath(entry.file)
        : joinPosixPaths(dir, entry.file);

      const argv = Array.isArray(entry.arguments)
        ? entry.arguments
        : typeof entry.command === 'string'
          ? splitCommandArgs(entry.command)
          : [];

      const includeDirs: string[] = [];
      const macroOps: Array<{ op: 'D' | 'U'; name: string; value: string }> = [];

      const pushInc = (rawInc: string) => {
        if (!rawInc) return;
        const resolved = rawInc.startsWith('/')
          ? normalizeCanonicalFilePath(rawInc)
          : joinPosixPaths(dir, rawInc);
        const cleanVariants = pathVariants(resolved);
        for (const v of cleanVariants) {
          if (!includeDirs.includes(v)) includeDirs.push(v);
          if (!seenGlobalInc.has(v)) {
            seenGlobalInc.add(v);
            globalIncludes.push(v);
          }
        }
      };

      for (let i = 0; i < argv.length; i++) {
        const tok = argv[i];
        if (tok === '-I' || tok === '-isystem' || tok === '-iquote') {
          if (i + 1 < argv.length) pushInc(argv[++i]);
        } else if (tok.startsWith('-I') && tok.length > 2) {
          pushInc(tok.slice(2));
        } else if (tok.startsWith('-isystem') && tok.length > 8) {
          pushInc(tok.slice(8));
        } else if (tok.startsWith('-iquote') && tok.length > 7) {
          pushInc(tok.slice(7));
        } else if (tok === '-D') {
          if (i + 1 < argv.length) {
            const def = parseMacroFlag(argv[++i]);
            if (def) macroOps.push({ op: 'D', ...def });
          }
        } else if (tok.startsWith('-D') && tok.length > 2) {
          const def = parseMacroFlag(tok);
          if (def) macroOps.push({ op: 'D', ...def });
        } else if (tok === '-U') {
          if (i + 1 < argv.length) {
            const name = argv[++i].trim();
            if (name) macroOps.push({ op: 'U', name, value: '' });
          }
        } else if (tok.startsWith('-U') && tok.length > 2) {
          const name = tok.slice(2).trim();
          if (name) macroOps.push({ op: 'U', name, value: '' });
        }
      }

      const flags: ParsedCompileFlags = { includeDirs, macroOps };
      for (const variant of pathVariants(fileFull)) {
        this.compileFlagsByFile.set(variant, flags);
        this.compiledSourceSet.add(variant);
      }
      // 保留原始相对路径变体
      for (const variant of pathVariants(entry.file)) {
        this.compileFlagsByFile.set(variant, flags);
        this.compiledSourceSet.add(variant);
      }

      if (globalMacroOps.length === 0 && macroOps.length > 0) {
        globalMacroOps.push(...macroOps);
      }
      compiledFiles++;
    }

    if (globalIncludes.length > 0) {
      this.fallbackIncludeDirs = globalIncludes;
    }
    if (globalMacroOps.length > 0) {
      this.fallbackMacroOps = globalMacroOps;
    }

    return { entriesCount: parsed.length, compiledFiles };
  }

  /**
   * 无 `compile_commands.json` 时，从 SDK `manifest.json` 载入回退 include 目录、宏定义及参编文件列表。
   */
  public loadSdkFallbackFlags(
    includeDirs: readonly string[],
    defines: readonly string[],
    compiledFiles?: readonly string[]
  ): void {
    const dirs: string[] = [];
    for (const d of includeDirs) {
      for (const v of pathVariants(d)) {
        if (!dirs.includes(v)) dirs.push(v);
      }
    }
    this.fallbackIncludeDirs = dirs;

    const ops: Array<{ op: 'D' | 'U'; name: string; value: string }> = [];
    for (const def of defines) {
      if (def.startsWith('-U')) {
        const name = def.slice(2).trim();
        if (name) ops.push({ op: 'U', name, value: '' });
      } else {
        const parsed = parseMacroFlag(def);
        if (parsed) ops.push({ op: 'D', ...parsed });
      }
    }
    this.fallbackMacroOps = ops;

    if (compiledFiles) {
      for (const f of compiledFiles) {
        for (const v of pathVariants(f)) {
          this.compiledSourceSet.add(v);
        }
      }
    }
  }

  /**
   * 索引构建生成的 `autoconf.h`、`.config` 与 `zephyr.dts`：
   * - `CONFIG_*` 同时记录 `.config` 行号与 `autoconf.h` 行号、当前值与启用状态
   * - DTS 记录节点标签（`label: node@addr`）与 `aliases { ... }` 的精确 0-based 行号
   */
  public loadGeneratedConfig(
    autoconfH?: string,
    dotConfig?: string,
    zephyrDts?: string,
    paths?: GeneratedConfigPaths
  ): { kconfigCount: number; dtsLabelCount: number; dtsAliasCount: number } {
    const autoconfPath = normalizePosixPath(paths?.autoconfPath ?? DEFAULT_AUTOCONF_PATH);
    const dotConfigPath = normalizePosixPath(paths?.dotConfigPath ?? DEFAULT_DOT_CONFIG_PATH);
    const zephyrDtsPath = normalizePosixPath(paths?.zephyrDtsPath ?? DEFAULT_ZEPHYR_DTS_PATH);

    if (autoconfH !== undefined || dotConfig !== undefined) {
      this.kconfigMap.clear();
    }

    if (dotConfig !== undefined) {
      const lines = dotConfig.replace(/\r\n/g, '\n').split('\n');
      for (let i = 0; i < lines.length; i++) {
        const trimmed = lines[i].trim();
        if (!trimmed) continue;

        const disabled = /^#\s*(CONFIG_[A-Za-z0-9_]+)\s+is not set\b/.exec(trimmed);
        if (disabled) {
          const name = disabled[1];
          const cur = this.kconfigMap.get(name);
          this.kconfigMap.set(name, {
            name,
            enabled: false,
            value: 'n',
            dotConfigPath,
            dotConfigLine: i,
            autoconfPath: cur?.autoconfPath,
            autoconfLine: cur?.autoconfLine,
          });
          continue;
        }

        const active = /^(CONFIG_[A-Za-z0-9_]+)=(.*)$/.exec(trimmed);
        if (active) {
          const name = active[1];
          const val = active[2].trim();
          const cur = this.kconfigMap.get(name);
          this.kconfigMap.set(name, {
            name,
            enabled: val !== 'n',
            value: val,
            dotConfigPath,
            dotConfigLine: i,
            autoconfPath: cur?.autoconfPath,
            autoconfLine: cur?.autoconfLine,
          });
        }
      }
    }

    if (autoconfH !== undefined) {
      const lines = autoconfH.replace(/\r\n/g, '\n').split('\n');
      for (let i = 0; i < lines.length; i++) {
        const m = /^\s*#\s*define\s+(CONFIG_[A-Za-z0-9_]+)(?:\s+(.*))?$/.exec(lines[i]);
        if (!m) continue;
        const name = m[1];
        const val = (m[2] ?? '1').trim();
        const cur = this.kconfigMap.get(name);
        this.kconfigMap.set(name, {
          name,
          enabled: true,
          value: cur?.value && cur.value !== 'n' ? cur.value : val,
          dotConfigPath: cur?.dotConfigPath,
          dotConfigLine: cur?.dotConfigLine,
          autoconfPath,
          autoconfLine: i,
        });
      }
      this.indexFile(autoconfPath, autoconfH, 'sdk-generated');
    }

    if (zephyrDts !== undefined) {
      this.dtsLabels.clear();
      this.dtsAliases.clear();
      const lines = zephyrDts.replace(/\r\n/g, '\n').split('\n');

      let inAliases = false;
      let aliasesBraceDepth = 0;

      for (let i = 0; i < lines.length; i++) {
        const rawLine = lines[i];
        const trimmed = rawLine.trim();

        if (!inAliases && /^aliases\s*\{/.test(trimmed)) {
          inAliases = true;
          aliasesBraceDepth = 0;
        }

        if (inAliases) {
          for (const ch of trimmed) {
            if (ch === '{') aliasesBraceDepth++;
            else if (ch === '}') aliasesBraceDepth--;
          }
          const aliasMatch = /^([A-Za-z0-9_-]+)\s*=\s*(&([A-Za-z_]\w*)|"([^"]+)")\s*;/.exec(trimmed);
          if (aliasMatch) {
            const alias = aliasMatch[1];
            const normalizedAlias = alias.replace(/-/g, '_');
            const entry: DtsAliasEntry = {
              alias,
              normalizedAlias,
              target: aliasMatch[2],
              targetLabel: aliasMatch[3] || undefined,
              path: zephyrDtsPath,
              line: i,
              col: Math.max(0, rawLine.indexOf(alias)),
            };
            this.dtsAliases.set(alias, entry);
            this.dtsAliases.set(normalizedAlias, entry);
          }
          if (aliasesBraceDepth <= 0) {
            inAliases = false;
          }
        }

        // 节点标签定义：`can1: can@40006400 {` 或 `green_led: led_0 {`
        const labelMatch = /^([A-Za-z_]\w*)\s*:\s*([A-Za-z0-9_,.+-]+(?:@[0-9a-fA-F,]+)?)\s*\{/.exec(trimmed);
        if (labelMatch) {
          const label = labelMatch[1];
          const nodeName = labelMatch[2];
          let compatible: string | undefined;
          let status: string | undefined;
          // 扫描节点块前几行提取 compatible 与 status
          let depth = 1;
          for (let j = i + 1; j < Math.min(lines.length, i + 25) && depth > 0; j++) {
            const sub = lines[j].trim();
            if (sub.includes('{')) depth++;
            if (sub.includes('}')) depth--;
            if (depth === 1) {
              const mCompat = /^compatible\s*=\s*(.+);/.exec(sub);
              if (mCompat && !compatible) compatible = mCompat[1].trim();
              const mStatus = /^status\s*=\s*"([^"]+)"\s*;/.exec(sub);
              if (mStatus && !status) status = mStatus[1].trim();
            }
          }
          this.dtsLabels.set(label, {
            label,
            nodeName,
            path: zephyrDtsPath,
            line: i,
            col: Math.max(0, rawLine.indexOf(label)),
            compatible,
            status,
          });
        }
      }
    }

    return {
      kconfigCount: this.kconfigMap.size,
      dtsLabelCount: this.dtsLabels.size,
      dtsAliasCount: this.dtsAliases.size,
    };
  }

  // ==================== 索引管理 ====================

  public indexFile(rawPath: string, content: string, layer?: SymbolLayer): number {
    const path = normalizePosixPath(rawPath);
    if (!path) return 0;

    this.removeFile(path);

    const effectiveLayer = layer ?? inferLayerFromPath(path);
    const tsSymbols = this.treeSitter
      ? parseCWithTreeSitter(this.treeSitter, path, effectiveLayer, content)
      : null;

    const parsed = parseCSourceBuiltin(path, effectiveLayer, content, tsSymbols);
    this.files.set(path, parsed);

    for (const sym of parsed.symbols) {
      let list = this.symbolsByName.get(sym.name);
      if (!list) {
        list = [];
        this.symbolsByName.set(sym.name, list);
      }
      list.push(sym);
    }

    return parsed.symbols.length;
  }

  public removeFile(rawPath: string): boolean {
    const path = normalizePosixPath(rawPath);
    const existing = this.files.get(path);
    if (!existing) return false;

    for (const sym of existing.symbols) {
      const list = this.symbolsByName.get(sym.name);
      if (!list) continue;
      const filtered = list.filter((s) => s.path !== path);
      if (filtered.length === 0) this.symbolsByName.delete(sym.name);
      else this.symbolsByName.set(sym.name, filtered);
    }
    this.files.delete(path);
    return true;
  }

  public indexBatch(
    files:
      | Record<string, string>
      | ReadonlyArray<{ path: string; content: string; layer?: SymbolLayer }>,
    defaultLayer?: SymbolLayer
  ): number {
    let total = 0;
    if (Array.isArray(files)) {
      for (const item of files) {
        total += this.indexFile(item.path, item.content, item.layer ?? defaultLayer);
      }
    } else {
      for (const [p, c] of Object.entries(files)) {
        total += this.indexFile(p, c, defaultLayer);
      }
    }
    return total;
  }

  // ==================== 1. Definition / Declaration / Implementation ====================

  public getDefinitions(path: string, line: number, col: number, content: string): LspLocation[] {
    return this.resolveNavigation(path, line, col, content, 'definition');
  }

  public getDeclarations(path: string, line: number, col: number, content: string): LspLocation[] {
    return this.resolveNavigation(path, line, col, content, 'declaration');
  }

  public getImplementations(path: string, line: number, col: number, content: string): LspLocation[] {
    return this.resolveNavigation(path, line, col, content, 'implementation');
  }

  private resolveNavigation(
    rawPath: string,
    line: number,
    col: number,
    content: string,
    mode: 'definition' | 'declaration' | 'implementation'
  ): LspLocation[] {
    const normPath = normalizePosixPath(rawPath);
    const lines = content.replace(/\r\n/g, '\n').split('\n');
    const lineText = lines[line] ?? '';

    // 1. `#include <...>` / `"..."` 跳转
    const incMatch = /^\s*#\s*include\s*([<"])([^>"]+)[>"]/.exec(lineText);
    if (incMatch) {
      const isQuoted = incMatch[1] === '"';
      const headerTarget = incMatch[2].trim();
      const resolved = this.resolveIncludeHeader(normPath, headerTarget, isQuoted);
      if (resolved) {
        return [
          {
            path: resolved,
            line: 0,
            col: 0,
            endLine: 0,
            endCol: 0,
            layer: this.files.get(resolved)?.layer ?? inferLayerFromPath(resolved),
            isDefinition: true,
          },
        ];
      }
      return [];
    }

    // 2. `DT_NODELABEL(xxx)` / `DT_ALIAS(xxx)` 跳转至 `zephyr.dts`
    const dtCtx = this.detectDtMacroAt(lineText, col);
    if (dtCtx) {
      return this.resolveDtLocations(dtCtx.kind, dtCtx.arg);
    }

    const wordInfo = getWordRangeAt(lineText, col);
    if (!wordInfo) return [];
    const word = wordInfo.word;

    // 3. `CONFIG_XXX` 跳转至 `.config` 与 `autoconf.h`
    if (word.startsWith('CONFIG_')) {
      const kcfg = this.kconfigMap.get(word);
      if (kcfg) {
        const locs: LspLocation[] = [];
        if (kcfg.dotConfigPath !== undefined && kcfg.dotConfigLine !== undefined) {
          locs.push({
            path: kcfg.dotConfigPath,
            line: kcfg.dotConfigLine,
            col: 0,
            endLine: kcfg.dotConfigLine,
            endCol: word.length,
            layer: 'sdk-generated',
            kind: 'kconfig',
            isDefinition: true,
          });
        }
        if (kcfg.autoconfPath !== undefined && kcfg.autoconfLine !== undefined) {
          locs.push({
            path: kcfg.autoconfPath,
            line: kcfg.autoconfLine,
            col: 0,
            endLine: kcfg.autoconfLine,
            endCol: word.length,
            layer: 'sdk-generated',
            kind: 'kconfig',
            isDefinition: true,
          });
        }
        if (locs.length > 0) return locs;
      }
    }

    // 4. 常规符号（含实时解析当前未保存文件）
    const candidates = this.collectCandidatesForSymbol(word, normPath, content);
    if (candidates.length === 0) return [];

    const scored = candidates.map((sym) => {
      const isCompiled = this.isCompiledFile(sym.path);
      const isSourceC = /\.(c|cc|cpp|cxx)$/i.test(sym.path);
      const isHeader = /\.(h|hpp|inl)$/i.test(sym.path);
      const isSameFile = sym.path === normPath;

      let score = 0;
      if (mode === 'declaration') {
        if (!sym.isDefinition) score += 500;
        if (isHeader) score += 300;
        if (isCompiled) score += 100;
        if (isSameFile) score += 50;
      } else if (mode === 'implementation') {
        if (sym.isDefinition && isSourceC) score += 600;
        else if (sym.isDefinition) score += 300;
        if (isCompiled) score += 400;
        if (isSameFile) score += 40;
      } else {
        // definition 模式：当前板卡实际参编的 `.c` 实现排首位，其次其他 `.c` 实现，再其次头文件声明/宏/类型
        if (isCompiled && sym.isDefinition && isSourceC) score += 1000;
        else if (sym.isDefinition && isSourceC) score += 700;
        else if (sym.isDefinition && isSameFile) score += 650;
        else if (sym.isDefinition) score += 500;
        else if (isHeader) score += 300;
        if (isCompiled) score += 200;
        if (sym.layer === 'mambo') score += 40;
      }

      return { sym, isCompiled, score };
    });

    scored.sort((a, b) => {
      if (b.score !== a.score) return b.score - a.score;
      return a.sym.path.localeCompare(b.sym.path) || a.sym.line - b.sym.line;
    });

    const filtered =
      mode === 'implementation'
        ? scored.filter((x) => x.sym.isDefinition)
        : mode === 'declaration'
          ? scored.filter((x) => !x.sym.isDefinition || /\.(h|hpp)$/i.test(x.sym.path))
          : scored;

    const finalList = filtered.length > 0 ? filtered : scored;
    return finalList.map(({ sym, isCompiled }) => ({
      path: sym.path,
      line: sym.line,
      col: sym.col,
      endLine: sym.endLine,
      endCol: sym.endCol,
      layer: sym.layer,
      kind: sym.kind,
      isDefinition: sym.isDefinition,
      isCompiled,
    }));
  }

  // ==================== 2. Hover ====================

  public getHover(path: string, line: number, col: number, content: string): LspHoverResult | null {
    const normPath = normalizePosixPath(rawPathSafe(path));
    const lines = content.replace(/\r\n/g, '\n').split('\n');
    const lineText = lines[line] ?? '';

    // 1. DT_NODELABEL / DT_ALIAS 悬停
    const dtCtx = this.detectDtMacroAt(lineText, col);
    if (dtCtx) {
      return this.buildDtHover(dtCtx.kind, dtCtx.arg, line, dtCtx.startCol, dtCtx.endCol);
    }

    const wordInfo = getWordRangeAt(lineText, col);
    if (!wordInfo) return null;
    const word = wordInfo.word;

    // 2. CONFIG_* 悬停
    if (word.startsWith('CONFIG_')) {
      const kcfg = this.kconfigMap.get(word);
      if (kcfg) {
        const statusText = kcfg.enabled ? '已启用' : '未启用';
        const layerLabel = LAYER_LABELS['sdk-generated'];
        const mdLines: string[] = [
          '```c',
          kcfg.enabled ? `#define ${kcfg.name} ${kcfg.value}` : `/* ${kcfg.name} is not set */`,
          '```',
          `${layerLabel} Kconfig 选项 — 状态：**${statusText}**，当前值：\`${kcfg.value}\``,
        ];
        if (kcfg.dotConfigPath !== undefined && kcfg.dotConfigLine !== undefined) {
          mdLines.push(`- \`.config\`: \`${kcfg.dotConfigPath}:${kcfg.dotConfigLine + 1}\``);
        }
        if (kcfg.autoconfPath !== undefined && kcfg.autoconfLine !== undefined) {
          mdLines.push(`- \`autoconf.h\`: \`${kcfg.autoconfPath}:${kcfg.autoconfLine + 1}\``);
        }
        return {
          markdown: mdLines.join('\n\n'),
          signature: `${kcfg.name}=${kcfg.value}`,
          layer: 'sdk-generated',
          layerLabel,
          range: { line, col: wordInfo.start, endCol: wordInfo.end },
        };
      }
    }

    // 3. 常规符号悬停
    const candidates = this.collectCandidatesForSymbol(word, normPath, content);
    if (candidates.length === 0) return null;

    // 优先选择带完整签名的参编定义或头文件声明，并智能合并 Doxygen 注释
    const ranked = [...candidates].sort((a, b) => {
      const sa =
        (this.isCompiledFile(a.path) ? 300 : 0) +
        (a.doc ? 200 : 0) +
        (a.isDefinition ? 100 : 80) +
        (a.signature.length > 0 ? 20 : 0);
      const sb =
        (this.isCompiledFile(b.path) ? 300 : 0) +
        (b.doc ? 200 : 0) +
        (b.isDefinition ? 100 : 80) +
        (b.signature.length > 0 ? 20 : 0);
      return sb - sa;
    });

    const primary = ranked[0];
    const doc = primary.doc ?? ranked.find((c) => Boolean(c.doc))?.doc;
    const layerLabel = LAYER_LABELS[primary.layer];

    const parts: string[] = [
      '```c',
      primary.signature,
      '```',
      `${layerLabel} \`${primary.path}:${primary.line + 1}\``,
    ];
    if (doc) {
      parts.push(doc);
    }

    return {
      markdown: parts.join('\n\n'),
      signature: primary.signature,
      doc,
      layer: primary.layer,
      layerLabel,
      range: { line, col: wordInfo.start, endCol: wordInfo.end },
    };
  }

  // ==================== 3. Completion ====================

  public getCompletions(
    rawPath: string,
    line: number,
    col: number,
    content: string,
    limit = 80
  ): LspCompletionItem[] {
    const normPath = normalizePosixPath(rawPath);
    const lines = content.replace(/\r\n/g, '\n').split('\n');
    const lineText = lines[line] ?? '';
    const beforeCursor = lineText.slice(0, Math.max(0, Math.min(col, lineText.length)));

    // 场景 1：`#include <prefix` 或 `#include "prefix` 头文件补全
    const incPrefixMatch = /^\s*#\s*include\s*([<"])([^>"]*)$/.exec(beforeCursor);
    if (incPrefixMatch) {
      return this.completeIncludePaths(normPath, incPrefixMatch[2], incPrefixMatch[1] === '"', limit);
    }

    // 场景 2：DT_NODELABEL(prefix 或 DT_ALIAS(prefix 内部补全
    const dtLabelCall = /\bDT_NODELABEL\s*\(\s*([A-Za-z0-9_]*)$/.exec(beforeCursor);
    if (dtLabelCall) {
      const prefix = dtLabelCall[1].toLowerCase();
      const items: LspCompletionItem[] = [];
      for (const entry of this.dtsLabels.values()) {
        if (!prefix || entry.label.toLowerCase().startsWith(prefix)) {
          items.push({
            label: entry.label,
            kind: 'dts_label',
            detail: `${entry.nodeName}${entry.compatible ? ` (${entry.compatible})` : ''}`,
            documentation: `${LAYER_LABELS['sdk-generated']} \`${entry.path}:${entry.line + 1}\``,
            layer: 'sdk-generated',
            sortScore: entry.label.toLowerCase().startsWith(prefix) ? 900 : 500,
          });
        }
      }
      return items.sort((a, b) => b.sortScore - a.sortScore || a.label.localeCompare(b.label)).slice(0, limit);
    }

    const dtAliasCall = /\bDT_ALIAS\s*\(\s*([A-Za-z0-9_-]*)$/.exec(beforeCursor);
    if (dtAliasCall) {
      const prefix = dtAliasCall[1].toLowerCase();
      const seen = new Set<string>();
      const items: LspCompletionItem[] = [];
      for (const entry of this.dtsAliases.values()) {
        if (seen.has(entry.normalizedAlias)) continue;
        seen.add(entry.normalizedAlias);
        if (!prefix || entry.normalizedAlias.toLowerCase().startsWith(prefix)) {
          items.push({
            label: entry.normalizedAlias,
            kind: 'dts_alias',
            detail: `${entry.alias} = ${entry.target}`,
            documentation: `${LAYER_LABELS['sdk-generated']} \`${entry.path}:${entry.line + 1}\``,
            layer: 'sdk-generated',
            sortScore: 900,
          });
        }
      }
      return items.sort((a, b) => a.label.localeCompare(b.label)).slice(0, limit);
    }

    // 场景 3：`.` 或 `->` 结构体字段成员补全（递归解析局部/形参/全局变量类型）
    const memberMatch = /([A-Za-z_]\w*(?:\s*\[[^\]]*\]|\s*\([^)]*\))?(?:\s*(?:\.|->)\s*[A-Za-z_]\w*(?:\s*\[[^\]]*\])?)*)\s*(\.|->)\s*([A-Za-z_]\w*)?$/.exec(
      beforeCursor
    );
    if (memberMatch) {
      const exprChainRaw = memberMatch[1];
      const memberPrefix = memberMatch[3] ?? '';
      return this.completeStructMembers(normPath, line, content, exprChainRaw, memberPrefix, limit);
    }

    // 提取当前标识符前缀
    const prefixMatch = /([A-Za-z_]\w*)$/.exec(beforeCursor);
    const prefix = prefixMatch ? prefixMatch[1] : '';
    const prefixLower = prefix.toLowerCase();

    // 场景 4：`CONFIG_` 宏补全
    if (prefix.startsWith('CONFIG_')) {
      const items: LspCompletionItem[] = [];
      for (const kcfg of this.kconfigMap.values()) {
        const score = fuzzyMatchScore(prefix, kcfg.name);
        if (score <= 0) continue;
        items.push({
          label: kcfg.name,
          kind: 'kconfig',
          detail: `${kcfg.enabled ? kcfg.value : 'is not set'} ${LAYER_LABELS['sdk-generated']}`,
          documentation: kcfg.enabled
            ? `已启用，当前值：\`${kcfg.value}\``
            : '当前板卡配置中未启用',
          layer: 'sdk-generated',
          sortScore: score + (kcfg.enabled ? 50 : 0),
        });
      }
      return items
        .sort((a, b) => b.sortScore - a.sortScore || a.label.localeCompare(b.label))
        .slice(0, limit);
    }

    // 场景 5：全局符号 + DT_ 常用宏前缀补全
    const dedup = new Map<string, LspCompletionItem>();

    if (prefix.startsWith('DT_') || prefix === 'DT') {
      for (const dtMacro of COMMON_DT_MACROS) {
        const score = fuzzyMatchScore(prefix, dtMacro.label);
        if (score > 0) {
          dedup.set(dtMacro.label, {
            label: dtMacro.label,
            kind: 'macro',
            detail: dtMacro.detail,
            layer: 'zephyr',
            sortScore: score + 120,
          });
        }
      }
    }

    // 同时包含当前文件最新解析出的符号
    const currentParsed = parseCSourceBuiltin(normPath, inferLayerFromPath(normPath), content);
    const considerSymbol = (sym: IndexedSymbolRecord, localBoost: number) => {
      if (sym.kind === 'field') return;
      const score = prefix ? fuzzyMatchScore(prefix, sym.name) : 100;
      if (score <= 0) return;

      const layerBoost =
        sym.layer === 'mambo' ? 80 : sym.layer === 'zephyr' ? 50 : sym.layer === 'hal' ? 40 : 20;
      const compiledBoost = this.isCompiledFile(sym.path) ? 35 : 0;
      const totalScore = score + layerBoost + compiledBoost + localBoost;

      const existing = dedup.get(sym.name);
      if (!existing || totalScore > existing.sortScore) {
        dedup.set(sym.name, {
          label: sym.name,
          kind: sym.kind,
          detail: `${sym.signature.replace(/\s+/g, ' ')} ${LAYER_LABELS[sym.layer]}`,
          documentation: sym.doc,
          layer: sym.layer,
          sortScore: totalScore,
        });
      }
    };

    for (const sym of currentParsed.symbols) {
      considerSymbol(sym, 100);
    }

    for (const [name, list] of this.symbolsByName.entries()) {
      if (prefixLower && !name.toLowerCase().includes(prefixLower[0])) continue;
      for (const sym of list) {
        considerSymbol(sym, 0);
      }
    }

    return Array.from(dedup.values())
      .sort((a, b) => b.sortScore - a.sortScore || a.label.localeCompare(b.label))
      .slice(0, limit);
  }

  // ==================== 4. Signature Help ====================

  public getSignatureHelp(
    rawPath: string,
    line: number,
    col: number,
    content: string
  ): LspSignatureHelp | null {
    const normPath = normalizePosixPath(rawPath);
    const normalized = content.replace(/\r\n/g, '\n');
    const lines = normalized.split('\n');
    const masked = maskCommentsAndStrings(normalized);
    const cursorOffset = lineColToOffset(lines, line, col);

    // 向前扫描寻找最内层未闭合的 `(` 并统计该层级的逗号数量
    let parenDepth = 0;
    let bracketDepth = 0;
    let braceDepth = 0;
    let commaCount = 0;
    let openParenIdx = -1;

    for (let i = cursorOffset - 1; i >= 0; i--) {
      const ch = masked[i];
      if (ch === ')') parenDepth++;
      else if (ch === ']') bracketDepth++;
      else if (ch === '}') braceDepth++;
      else if (ch === '[') {
        if (bracketDepth > 0) bracketDepth--;
      } else if (ch === '{') {
        if (braceDepth > 0) braceDepth--;
        else break; // 退出了函数体语句块
      } else if (ch === ';') {
        if (parenDepth === 0 && bracketDepth === 0 && braceDepth === 0) break;
      } else if (ch === '(') {
        if (parenDepth > 0) {
          parenDepth--;
        } else {
          openParenIdx = i;
          break;
        }
      } else if (ch === ',' && parenDepth === 0 && bracketDepth === 0 && braceDepth === 0) {
        commaCount++;
      }
    }

    if (openParenIdx === -1) return null;

    // 提取 `(` 左侧紧邻的调用标识符
    let idEnd = openParenIdx;
    while (idEnd > 0 && /\s/.test(masked[idEnd - 1])) idEnd--;
    let idStart = idEnd;
    while (idStart > 0 && /[A-Za-z0-9_]/.test(masked[idStart - 1])) idStart--;

    const callee = normalized.slice(idStart, idEnd);
    if (!callee || C_CONTROL_KEYWORDS.has(callee)) return null;

    const candidates = this.collectCandidatesForSymbol(callee, normPath, content).filter(
      (s) => (s.kind === 'function' || s.kind === 'macro') && s.params !== undefined
    );
    if (candidates.length === 0) return null;

    // 合并有注释与形参最多的候选签名
    candidates.sort((a, b) => {
      const sa = (this.isCompiledFile(a.path) ? 100 : 0) + (a.doc ? 50 : 0) + (a.params?.length ?? 0);
      const sb = (this.isCompiledFile(b.path) ? 100 : 0) + (b.doc ? 50 : 0) + (b.params?.length ?? 0);
      return sb - sa;
    });

    const signatures: LspSignatureInfo[] = [];
    const seenSig = new Set<string>();
    for (const cand of candidates) {
      const label = cand.signature.replace(/\s+/g, ' ').replace(/;$/, '').trim();
      if (seenSig.has(label)) continue;
      seenSig.add(label);
      const doc = cand.doc ?? candidates.find((c) => Boolean(c.doc))?.doc;
      const parameters: LspSignatureParam[] = (cand.params ?? []).map((p) => ({
        label: p.raw,
      }));
      signatures.push({ label, documentation: doc, parameters });
    }

    const bestParamsLen = signatures[0]?.parameters.length ?? 0;
    const activeParameter = bestParamsLen > 0 ? Math.min(commaCount, bestParamsLen - 1) : 0;

    return {
      signatures,
      activeSignature: 0,
      activeParameter,
    };
  }

  // ==================== 5. Document Symbols ====================

  public getDocumentSymbols(rawPath: string, content: string): LspDocumentSymbol[] {
    const path = normalizePosixPath(rawPath);
    const layer = this.files.get(path)?.layer ?? inferLayerFromPath(path);
    const tsSymbols = this.treeSitter
      ? parseCWithTreeSitter(this.treeSitter, path, layer, content)
      : null;
    const parsed = parseCSourceBuiltin(path, layer, content, tsSymbols);

    const out: LspDocumentSymbol[] = [];
    for (const sym of parsed.symbols) {
      if (sym.kind === 'field' || sym.kind === 'enum_member') continue;

      const node: LspDocumentSymbol = {
        name: sym.name,
        kind: sym.kind,
        detail: sym.signature.replace(/\s+/g, ' '),
        line: sym.line,
        col: sym.col,
        endLine: sym.endLine,
        endCol: sym.endCol,
        selectionLine: sym.line,
        selectionCol: sym.col,
      };

      if (sym.fields && sym.fields.length > 0) {
        node.children = sym.fields.map((f) => ({
          name: f.name,
          kind: 'field',
          detail: f.type,
          line: f.line,
          col: f.col,
          endLine: f.line,
          endCol: f.col + f.name.length,
          selectionLine: f.line,
          selectionCol: f.col,
        }));
      } else if (sym.enumMembers && sym.enumMembers.length > 0) {
        node.children = sym.enumMembers.map((em) => ({
          name: em.name,
          kind: 'enum_member',
          detail: em.value ? `= ${em.value}` : undefined,
          line: em.line,
          col: em.col,
          endLine: em.line,
          endCol: em.col + em.name.length,
          selectionLine: em.line,
          selectionCol: em.col,
        }));
      }

      out.push(node);
    }

    out.sort((a, b) => a.line - b.line || a.col - b.col);
    return out;
  }

  // ==================== 6. Workspace Symbols ====================

  public searchWorkspaceSymbols(query: string, limit = 50): LspWorkspaceSymbol[] {
    const scored: Array<{ item: LspWorkspaceSymbol; score: number }> = [];

    for (const list of this.symbolsByName.values()) {
      for (const sym of list) {
        const matchScore = fuzzyMatchScore(query, sym.name);
        if (matchScore <= 0) continue;

        const layerBoost =
          sym.layer === 'mambo' ? 60 : sym.layer === 'zephyr' ? 35 : sym.layer === 'hal' ? 25 : 10;
        const defBoost = sym.isDefinition ? 20 : 0;
        scored.push({
          score: matchScore + layerBoost + defBoost,
          item: {
            name: sym.name,
            kind: sym.kind,
            path: sym.path,
            line: sym.line,
            col: sym.col,
            layer: sym.layer,
            containerName: sym.containerName,
            detail: sym.signature.replace(/\s+/g, ' '),
          },
        });
      }
    }

    // 也纳入 Kconfig 与 DTS 标签搜索
    for (const kcfg of this.kconfigMap.values()) {
      const score = fuzzyMatchScore(query, kcfg.name);
      if (score > 0) {
        const targetPath = kcfg.dotConfigPath ?? kcfg.autoconfPath ?? DEFAULT_DOT_CONFIG_PATH;
        const targetLine = kcfg.dotConfigLine ?? kcfg.autoconfLine ?? 0;
        scored.push({
          score: score + 5,
          item: {
            name: kcfg.name,
            kind: 'kconfig',
            path: targetPath,
            line: targetLine,
            col: 0,
            layer: 'sdk-generated',
            detail: kcfg.enabled ? `${kcfg.name}=${kcfg.value}` : `# ${kcfg.name} is not set`,
          },
        });
      }
    }

    for (const dts of this.dtsLabels.values()) {
      const score = fuzzyMatchScore(query, dts.label);
      if (score > 0) {
        scored.push({
          score: score + 10,
          item: {
            name: dts.label,
            kind: 'dts_label',
            path: dts.path,
            line: dts.line,
            col: dts.col,
            layer: 'sdk-generated',
            detail: `${dts.label}: ${dts.nodeName}`,
          },
        });
      }
    }

    scored.sort(
      (a, b) =>
        b.score - a.score ||
        a.item.name.localeCompare(b.item.name) ||
        a.item.path.localeCompare(b.item.path)
    );
    return scored.slice(0, Math.max(1, limit)).map((x) => x.item);
  }

  // ==================== 7. Find References ====================

  public findReferences(rawPath: string, line: number, col: number, content: string): LspReference[] {
    const normPath = normalizePosixPath(rawPath);
    const lines = content.replace(/\r\n/g, '\n').split('\n');
    const wordInfo = getWordRangeAt(lines[line] ?? '', col);
    if (!wordInfo) return [];

    const target = wordInfo.word;
    const refs: LspReference[] = [];
    const scannedPaths = new Set<string>();

    const scanSingleFile = (filePath: string, fileContent: string, layer: SymbolLayer) => {
      if (scannedPaths.has(filePath)) return;
      scannedPaths.add(filePath);

      const normText = fileContent.replace(/\r\n/g, '\n');
      const rawLines = normText.split('\n');
      const maskedLines = maskCommentsAndStrings(normText).split('\n');
      const wordRe = new RegExp(`\\b${escapeRegExp(target)}\\b`, 'g');

      for (let ln = 0; ln < maskedLines.length; ln++) {
        const mLine = maskedLines[ln];
        if (!mLine.includes(target)) continue;
        wordRe.lastIndex = 0;
        let match: RegExpExecArray | null;
        while ((match = wordRe.exec(mLine)) !== null) {
          refs.push({
            path: filePath,
            line: ln,
            col: match.index,
            endCol: match.index + target.length,
            preview: rawLines[ln].trim(),
            layer,
          });
        }
      }
    };

    // 当前文件优先采用传入的最新未保存内容
    scanSingleFile(normPath, content, this.files.get(normPath)?.layer ?? inferLayerFromPath(normPath));

    for (const file of this.files.values()) {
      scanSingleFile(file.path, file.content, file.layer);
    }

    refs.sort((a, b) => a.path.localeCompare(b.path) || a.line - b.line || a.col - b.col);
    return refs;
  }

  // ==================== 条件编译感知 ====================

  /**
   * 结合 `compile_commands.json`（或 SDK fallback）的 `-D`/`-U`、`autoconf.h` 与文件内 `#define`/`#undef`
   * 计算该编译单元当前有效的宏集合，并提供条件表达式求值与非激活分支扫描。
   */
  public evaluateActiveMacros(rawPath: string): ActiveMacrosSnapshot {
    const normPath = normalizePosixPath(rawPath);
    const macros: Record<string, string> = {};

    // 1. autoconf.h 中已启用的 CONFIG_* 宏
    for (const kcfg of this.kconfigMap.values()) {
      if (kcfg.enabled) {
        macros[kcfg.name] = kcfg.value === 'y' ? '1' : kcfg.value;
      }
    }

    // 2. 编译命令（按当前文件查找，未命中则回退全局）中的 -D / -U
    const flags = this.lookupCompileFlags(normPath);
    const macroOps = flags ? flags.macroOps : this.fallbackMacroOps;
    for (const op of macroOps) {
      if (op.op === 'D') {
        macros[op.name] = op.value;
      } else {
        delete macros[op.name];
      }
    }

    // 3. 文件内部顶层 #define / #undef
    const parsed = this.files.get(normPath);
    if (parsed) {
      for (const op of parsed.localMacroOps) {
        if (op.op === 'define') {
          macros[op.name] = op.value;
        } else {
          delete macros[op.name];
        }
      }
    }

    return {
      path: normPath,
      macros,
      isDefined(name: string): boolean {
        return Object.prototype.hasOwnProperty.call(macros, name);
      },
      evaluateCondition(expr: string): boolean {
        return evaluatePreprocessorExpr(expr, macros);
      },
      analyzeInactiveRanges(fileContent: string): InactiveMacroRange[] {
        return analyzeConditionalBlocks(fileContent, macros);
      },
    };
  }

  // ==================== 内部辅助查询 ====================

  private lookupCompileFlags(normPath: string): ParsedCompileFlags | undefined {
    for (const v of pathVariants(normPath)) {
      const hit = this.compileFlagsByFile.get(v);
      if (hit) return hit;
    }
    return undefined;
  }

  private getEffectiveIncludeDirs(normPath: string): string[] {
    const flags = this.lookupCompileFlags(normPath);
    if (flags && flags.includeDirs.length > 0) {
      return flags.includeDirs;
    }
    return this.fallbackIncludeDirs;
  }

  private isCompiledFile(normPath: string): boolean {
    if (this.compiledSourceSet.size === 0) return false;
    for (const v of pathVariants(normPath)) {
      if (this.compiledSourceSet.has(v)) return true;
    }
    return false;
  }

  private findIndexedPathByVariants(candidatePath: string): string | null {
    for (const v of pathVariants(candidatePath)) {
      if (this.files.has(v)) return v;
    }
    return null;
  }

  private resolveIncludeHeader(currentFile: string, headerRel: string, isQuoted: boolean): string | null {
    const searchDirs: string[] = [];
    if (isQuoted) {
      const curDir = dirnamePosix(currentFile);
      searchDirs.push(curDir);
    }
    searchDirs.push(...this.getEffectiveIncludeDirs(currentFile));

    // 按当前文件 `-I` / `-isystem` 真实先后顺序匹配，绝不跨架构跳错
    for (const dir of searchDirs) {
      const joined = joinPosixPaths(dir, headerRel);
      const found = this.findIndexedPathByVariants(joined);
      if (found) return found;
    }

    // 最后若 headerRel 本身就是完整相对路径，做直接匹配（不跨未知 include dir 乱猜）
    return this.findIndexedPathByVariants(headerRel);
  }

  private completeIncludePaths(
    currentFile: string,
    prefix: string,
    isQuoted: boolean,
    limit: number
  ): LspCompletionItem[] {
    const searchDirs: string[] = [];
    if (isQuoted) searchDirs.push(dirnamePosix(currentFile));
    searchDirs.push(...this.getEffectiveIncludeDirs(currentFile));

    const items = new Map<string, LspCompletionItem>();
    const prefixLower = prefix.toLowerCase();

    for (let dirIdx = 0; dirIdx < searchDirs.length; dirIdx++) {
      const dir = searchDirs[dirIdx];
      const dirPrefix = dir ? `${dir}/` : '';
      for (const file of this.files.values()) {
        if (!/\.(h|hpp|inl|inc)$/i.test(file.path)) continue;
        let rel: string | null = null;
        if (!dirPrefix) {
          rel = file.path;
        } else if (file.path.startsWith(dirPrefix)) {
          rel = file.path.slice(dirPrefix.length);
        } else {
          for (const variant of pathVariants(file.path)) {
            if (variant.startsWith(dirPrefix)) {
              rel = variant.slice(dirPrefix.length);
              break;
            }
          }
        }
        if (!rel) continue;
        if (prefixLower && !rel.toLowerCase().startsWith(prefixLower)) continue;
        if (!items.has(rel)) {
          items.set(rel, {
            label: rel,
            kind: 'header',
            detail: `${file.path} ${LAYER_LABELS[file.layer]}`,
            layer: file.layer,
            sortScore: 1000 - dirIdx * 10 - rel.length,
          });
        }
      }
    }

    return Array.from(items.values())
      .sort((a, b) => b.sortScore - a.sortScore || a.label.localeCompare(b.label))
      .slice(0, limit);
  }

  private detectDtMacroAt(
    lineText: string,
    col: number
  ): { kind: 'nodelabel' | 'alias'; arg: string; startCol: number; endCol: number } | null {
    const re = /\b(DT_NODELABEL|DT_ALIAS)\s*\(\s*([A-Za-z0-9_-]+)\s*\)/g;
    let m: RegExpExecArray | null;
    while ((m = re.exec(lineText)) !== null) {
      const start = m.index;
      const end = start + m[0].length;
      if (col >= start && col <= end) {
        return {
          kind: m[1] === 'DT_NODELABEL' ? 'nodelabel' : 'alias',
          arg: m[2],
          startCol: start,
          endCol: end,
        };
      }
    }
    return null;
  }

  private resolveDtLocations(kind: 'nodelabel' | 'alias', arg: string): LspLocation[] {
    if (kind === 'nodelabel') {
      const label = this.dtsLabels.get(arg);
      if (!label) return [];
      return [
        {
          path: label.path,
          line: label.line,
          col: label.col,
          endLine: label.line,
          endCol: label.col + label.label.length,
          layer: 'sdk-generated',
          kind: 'dts_label',
          isDefinition: true,
        },
      ];
    }

    // DT_ALIAS(alias)
    const alias = this.dtsAliases.get(arg) ?? this.dtsAliases.get(arg.replace(/-/g, '_'));
    if (!alias) return [];

    const locs: LspLocation[] = [];
    if (alias.targetLabel) {
      const targetNode = this.dtsLabels.get(alias.targetLabel);
      if (targetNode) {
        locs.push({
          path: targetNode.path,
          line: targetNode.line,
          col: targetNode.col,
          endLine: targetNode.line,
          endCol: targetNode.col + targetNode.label.length,
          layer: 'sdk-generated',
          kind: 'dts_label',
          isDefinition: true,
        });
      }
    }
    locs.push({
      path: alias.path,
      line: alias.line,
      col: alias.col,
      endLine: alias.line,
      endCol: alias.col + alias.alias.length,
      layer: 'sdk-generated',
      kind: 'dts_alias',
      isDefinition: true,
    });
    return locs;
  }

  private buildDtHover(
    kind: 'nodelabel' | 'alias',
    arg: string,
    line: number,
    startCol: number,
    endCol: number
  ): LspHoverResult | null {
    const layerLabel = LAYER_LABELS['sdk-generated'];
    if (kind === 'nodelabel') {
      const label = this.dtsLabels.get(arg);
      if (!label) return null;
      const lines = [
        '```dts',
        `${label.label}: ${label.nodeName} {`,
        ...(label.compatible ? [`    compatible = ${label.compatible};`] : []),
        ...(label.status ? [`    status = "${label.status}";`] : []),
        '};',
        '```',
        `${layerLabel} DeviceTree 节点标签 — \`${label.path}:${label.line + 1}\``,
      ];
      return {
        markdown: lines.join('\n\n'),
        signature: `${label.label}: ${label.nodeName}`,
        layer: 'sdk-generated',
        layerLabel,
        range: { line, col: startCol, endCol },
      };
    }

    const alias = this.dtsAliases.get(arg) ?? this.dtsAliases.get(arg.replace(/-/g, '_'));
    if (!alias) return null;
    const targetNode = alias.targetLabel ? this.dtsLabels.get(alias.targetLabel) : undefined;
    const lines = [
      '```dts',
      `${alias.alias} = ${alias.target};`,
      '```',
      `${layerLabel} DeviceTree 别名 — \`${alias.path}:${alias.line + 1}\`${
        targetNode ? ` → 指向节点 \`${targetNode.label}: ${targetNode.nodeName}\`（第 ${targetNode.line + 1} 行）` : ''
      }`,
    ];
    return {
      markdown: lines.join('\n\n'),
      signature: `${alias.alias} = ${alias.target}`,
      layer: 'sdk-generated',
      layerLabel,
      range: { line, col: startCol, endCol },
    };
  }

  private collectCandidatesForSymbol(
    name: string,
    currentPath: string,
    currentContent: string
  ): IndexedSymbolRecord[] {
    const out: IndexedSymbolRecord[] = [];
    const indexed = this.symbolsByName.get(name) ?? [];
    for (const s of indexed) {
      if (s.path !== currentPath) {
        out.push(s);
      }
    }

    // 对当前文档实时解析，避免编辑尚未重新 indexFile 时结果陈旧
    const layer = this.files.get(currentPath)?.layer ?? inferLayerFromPath(currentPath);
    const currentParsed = parseCSourceBuiltin(currentPath, layer, currentContent);
    for (const s of currentParsed.symbols) {
      if (s.name === name) out.push(s);
    }

    return out;
  }

  // ==================== 结构体字段递归成员补全 ====================

  private completeStructMembers(
    currentPath: string,
    cursorLine: number,
    content: string,
    exprChainRaw: string,
    memberPrefix: string,
    limit: number
  ): LspCompletionItem[] {
    // 拆分成员链，如 `chassis.motors[0]->pid` -> `['chassis', 'motors', 'pid']`
    const chainTokens = exprChainRaw
      .split(/\s*(?:\.|->)\s*/)
      .map((seg) => seg.trim())
      .filter(Boolean);
    if (chainTokens.length === 0) return [];

    const firstSeg = chainTokens[0];
    const isFuncCall = /\([^)]*\)\s*$/.test(firstSeg);
    const rootIdent = firstSeg.replace(/\[[^\]]*\]|\([^)]*\)/g, '').trim();
    if (!/^[A-Za-z_]\w*$/.test(rootIdent)) return [];

    // 1. 解析根标识符的类型（局部/形参 -> 文件全局 -> 跨文件全局 / 函数返回类型）
    const currentParsed = parseCSourceBuiltin(
      currentPath,
      this.files.get(currentPath)?.layer ?? inferLayerFromPath(currentPath),
      content
    );
    let currentType: string | null = isFuncCall
      ? this.resolveFunctionReturnType(rootIdent, currentParsed)
      : this.resolveIdentifierType(rootIdent, cursorLine, content, currentParsed);

    if (!currentType) return [];

    // 2. 沿成员访问链逐级向下递归解析结构体类型
    for (let i = 1; i < chainTokens.length; i++) {
      const segIdent = chainTokens[i].replace(/\[[^\]]*\]|\([^)]*\)/g, '').trim();
      const fields = this.resolveStructFieldsByType(currentType, currentParsed);
      if (!fields) return [];
      const matchedField = fields.find((f) => f.name === segIdent);
      if (!matchedField) return [];
      currentType = matchedField.type;
    }

    const finalFields = this.resolveStructFieldsByType(currentType, currentParsed);
    if (!finalFields || finalFields.length === 0) return [];

    const items: LspCompletionItem[] = [];
    for (const field of finalFields) {
      const score = memberPrefix ? fuzzyMatchScore(memberPrefix, field.name) : 100;
      if (score <= 0) continue;
      items.push({
        label: field.name,
        kind: 'field',
        detail: `${field.type} ${field.name}`,
        documentation: field.doc,
        sortScore: score + 500,
      });
    }

    return items
      .sort((a, b) => b.sortScore - a.sortScore || a.label.localeCompare(b.label))
      .slice(0, limit);
  }

  private resolveFunctionReturnType(fnName: string, currentParsed: ParsedFileData): string | null {
    for (const sym of currentParsed.symbols) {
      if (sym.kind === 'function' && sym.name === fnName && sym.returnType) {
        return sym.returnType;
      }
    }
    for (const sym of this.symbolsByName.get(fnName) ?? []) {
      if (sym.kind === 'function' && sym.returnType) {
        return sym.returnType;
      }
    }
    return null;
  }

  private resolveIdentifierType(
    ident: string,
    cursorLine: number,
    content: string,
    currentParsed: ParsedFileData
  ): string | null {
    const normalized = content.replace(/\r\n/g, '\n');
    const lines = normalized.split('\n');

    // A. 检查包含 cursorLine 的函数形参及函数体内（光标前）局部变量声明
    const enclosingFn = currentParsed.symbols.find(
      (s) => s.kind === 'function' && s.isDefinition && s.line <= cursorLine && s.endLine >= cursorLine
    );

    if (enclosingFn) {
      // A.1 先扫描光标前函数体局部变量声明（更近作用域优先）
      const bodyLines = lines.slice(enclosingFn.line, Math.min(lines.length, cursorLine + 1));
      const localVarType = findLocalVarTypeInLines(bodyLines, ident);
      if (localVarType) return localVarType;

      // A.2 再查函数形参列表
      if (enclosingFn.params) {
        const p = enclosingFn.params.find((param) => param.name === ident);
        if (p) return p.type;
      }
    } else {
      // 光标不在已闭合函数内（如用户正在输入未闭合函数体）时，向上扫最近 80 行局部声明与函数头形参
      const sliceStart = Math.max(0, cursorLine - 80);
      const localVarType = findLocalVarTypeInLines(lines.slice(sliceStart, cursorLine + 1), ident);
      if (localVarType) return localVarType;
    }

    // B. 当前文件顶层全局变量
    for (const sym of currentParsed.symbols) {
      if (sym.kind === 'variable' && sym.name === ident && sym.varType) {
        return sym.varType;
      }
    }

    // C. 跨文件已索引全局变量
    for (const sym of this.symbolsByName.get(ident) ?? []) {
      if (sym.kind === 'variable' && sym.varType) {
        return sym.varType;
      }
    }

    return null;
  }

  private resolveStructFieldsByType(
    rawType: string,
    currentParsed: ParsedFileData
  ): StructFieldInfo[] | null {
    let typeName = extractBaseTypeName(rawType);
    if (!typeName) return null;

    const visited = new Set<string>();
    for (let depth = 0; depth < 8; depth++) {
      if (visited.has(typeName)) break;
      visited.add(typeName);

      // 优先查当前文件结构体表
      const localStruct = currentParsed.structs.get(typeName);
      if (localStruct && localStruct.length > 0) return localStruct;

      // 查跨文件已索引结构体表（优先参编文件）
      let bestFields: StructFieldInfo[] | null = null;
      let bestPriority = -1;
      for (const file of this.files.values()) {
        const fields = file.structs.get(typeName);
        if (fields && fields.length > 0) {
          const prio = (this.isCompiledFile(file.path) ? 10 : 0) + (file.layer === 'mambo' ? 5 : 1);
          if (prio > bestPriority) {
            bestPriority = prio;
            bestFields = fields;
          }
        }
      }
      if (bestFields) return bestFields;

      // 沿 typedef 链展开
      let nextAlias: string | undefined = currentParsed.typedefs.get(typeName);
      if (!nextAlias) {
        for (const file of this.files.values()) {
          const hit = file.typedefs.get(typeName);
          if (hit) {
            nextAlias = hit;
            break;
          }
        }
      }
      if (!nextAlias) break;
      typeName = extractBaseTypeName(nextAlias);
    }

    return null;
  }
}

function rawPathSafe(p: string): string {
  return p || '';
}

function escapeRegExp(str: string): string {
  return str.replace(/[.*+?^${}()|[\]\\]/g, '\\$&');
}

const NON_TYPE_LEADING_KEYWORDS = new Set([
  'if',
  'else',
  'for',
  'while',
  'do',
  'switch',
  'case',
  'default',
  'return',
  'goto',
  'break',
  'continue',
  'sizeof',
  'typeof',
  'typedef',
]);

/**
 * 在函数体文本切片（光标行及之前）中逆序查找局部变量声明或函数形参中的目标变量类型
 */
function findLocalVarTypeInLines(lines: readonly string[], targetIdent: string): string | null {
  const joined = lines.join('\n');
  const masked = maskCommentsAndStrings(joined);
  const maskedLines = masked.split('\n');

  // 逆序匹配独立声明语句，如 `struct motor_state *m = ...;` 或 `const pid_ctrl_t pid;`
  const declRe = new RegExp(
    `^\\s*((?:(?:const|volatile|static|register|unsigned|signed|struct|union)\\s+)*[A-Za-z_]\\w*(?:\\s*\\*+)?\\s+)(?:\\*\\s*)*${escapeRegExp(targetIdent)}\\b\\s*(?:\\[[^\\]]*\\])?\\s*(?:=|;|,|\\))`
  );

  for (let i = maskedLines.length - 1; i >= 0; i--) {
    const line = maskedLines[i];
    if (!line.includes(targetIdent)) continue;

    // 检查单行声明（兼容 `for (struct node *n = ...;`）
    const normalizedLine = line.replace(/^\s*for\s*\(\s*/, '');
    const m = declRe.exec(normalizedLine);
    if (m) {
      const candidateType = m[1].trim();
      if (candidateType && !NON_TYPE_LEADING_KEYWORDS.has(candidateType.split(/\s+/)[0])) {
        return candidateType;
      }
    }

    // 检查同一行形参列表中形如 `..., struct motor_t *m, ...` 或 `(motor_t *m)`
    const paramRe = new RegExp(
      `[(,]\\s*((?:(?:const|volatile|struct|union|unsigned|signed)\\s+)*[A-Za-z_]\\w*(?:\\s*\\*+)*)\\s+${escapeRegExp(targetIdent)}\\b`
    );
    const mp = paramRe.exec(line);
    if (mp) {
      const candidateType = mp[1].trim();
      if (candidateType && !NON_TYPE_LEADING_KEYWORDS.has(candidateType.split(/\s+/)[0])) {
        return candidateType;
      }
    }
  }

  return null;
}
