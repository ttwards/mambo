// SPDX-License-Identifier: Apache-2.0

/**
 * 标准 GDB/MI3 (Machine Interface v3) 递归下降解析器。
 *
 * 支持完整 MI 输出语法：
 * - Result Record: `[token]^done|running|connected|error|exit[,result...]`
 * - Exec Async Record: `[token]*stopped|running[,result...]`
 * - Status Async Record: `[token]+download[,result...]`
 * - Notify Async Record: `[token]=thread-group-started|breakpoint-modified|...[,result...]`
 * - Stream Record: `~"console..."`、`@"target..."`、`&"log..."`
 * - `(gdb)` 提示符识别
 * - 递归值树：C-string（含标准转义与八进制 UTF-8 字节转义）、Tuple `{k=v,...}`、
 *   Value List `[v1,v2]` 与 Keyed List `[frame={...},frame={...}]`
 */

export type MiValue = string | MiTuple | MiValue[];

export interface MiTuple {
  [key: string]: MiValue;
}

export type MiResultClass = 'done' | 'running' | 'connected' | 'error' | 'exit' | (string & {});

export interface MiResultRecord {
  kind: 'result';
  token?: number;
  resultClass: MiResultClass;
  results: MiTuple;
  raw: string;
}

export interface MiExecAsyncRecord {
  kind: 'exec';
  token?: number;
  asyncClass: string;
  results: MiTuple;
  raw: string;
}

export interface MiStatusAsyncRecord {
  kind: 'status';
  token?: number;
  asyncClass: string;
  results: MiTuple;
  raw: string;
}

export interface MiNotifyAsyncRecord {
  kind: 'notify';
  token?: number;
  asyncClass: string;
  results: MiTuple;
  raw: string;
}

export interface MiStreamRecord {
  kind: 'stream';
  streamType: 'console' | 'target' | 'log';
  text: string;
  raw: string;
}

export interface MiPromptRecord {
  kind: 'prompt';
  raw: string;
}

export type MiRecord =
  | MiResultRecord
  | MiExecAsyncRecord
  | MiStatusAsyncRecord
  | MiNotifyAsyncRecord
  | MiStreamRecord
  | MiPromptRecord;

const utf8FatalDecoder = new TextDecoder('utf-8', { fatal: true });

function isDigit(ch: string): boolean {
  return ch >= '0' && ch <= '9';
}

function isOctalDigit(ch: string): boolean {
  return ch >= '0' && ch <= '7';
}

function isHexDigit(ch: string): boolean {
  return (ch >= '0' && ch <= '9') || (ch >= 'a' && ch <= 'f') || (ch >= 'A' && ch <= 'F');
}

function isIdentStart(ch: string): boolean {
  return (ch >= 'a' && ch <= 'z') || (ch >= 'A' && ch <= 'Z') || ch === '_';
}

function isIdentChar(ch: string): boolean {
  return isIdentStart(ch) || isDigit(ch) || ch === '-';
}

function decodeByteRun(bytes: number[]): string {
  if (bytes.length === 0) return '';
  const u8 = new Uint8Array(bytes);
  try {
    return utf8FatalDecoder.decode(u8);
  } catch {
    let out = '';
    for (let i = 0; i < bytes.length; i++) {
      out += String.fromCharCode(bytes[i] & 0xff);
    }
    return out;
  }
}

/**
 * 指针式 O(N) MI 扫描器，避免正则回溯并保证每次循环必定推进位置。
 */
class MiScanner {
  private readonly src: string;
  private readonly len: number;
  private pos: number;

  constructor(src: string) {
    this.src = src;
    this.len = src.length;
    this.pos = 0;
  }

  get index(): number {
    return this.pos;
  }

  eof(): boolean {
    return this.pos >= this.len;
  }

  peek(offset = 0): string {
    const idx = this.pos + offset;
    return idx < this.len ? this.src[idx] : '';
  }

  advance(count = 1): void {
    this.pos = Math.min(this.len, this.pos + count);
  }

  skipSpaces(): void {
    while (this.pos < this.len) {
      const ch = this.src[this.pos];
      if (ch === ' ' || ch === '\t') {
        this.pos++;
      } else {
        break;
      }
    }
  }

  parseToken(): number | undefined {
    const start = this.pos;
    while (this.pos < this.len && isDigit(this.src[this.pos])) {
      this.pos++;
    }
    if (this.pos === start) return undefined;
    return Number.parseInt(this.src.slice(start, this.pos), 10);
  }

  parseIdentifier(): string | null {
    if (this.eof() || !isIdentStart(this.src[this.pos])) {
      return null;
    }
    const start = this.pos;
    this.pos++;
    while (this.pos < this.len && isIdentChar(this.src[this.pos])) {
      this.pos++;
    }
    return this.src.slice(start, this.pos);
  }

  /**
   * 向前探测当前位置是否是 `identifier '='` 形式（用于区分 Keyed List 与普通 Value List）。
   */
  isKeyedEntryAhead(): boolean {
    let i = this.pos;
    if (i >= this.len || !isIdentStart(this.src[i])) {
      return false;
    }
    i++;
    while (i < this.len && isIdentChar(this.src[i])) {
      i++;
    }
    while (i < this.len && (this.src[i] === ' ' || this.src[i] === '\t')) {
      i++;
    }
    return i < this.len && this.src[i] === '=';
  }

  /**
   * 解析 MI C-string（以双引号包裹），支持标准 C 转义、八进制 `\NNN`（含 UTF-8 序列）与 `\xHH`。
   */
  parseCString(): string | null {
    if (this.peek() !== '"') {
      return null;
    }
    this.advance(); // 跳过开头 '"'

    let out = '';
    const pendingOctalBytes: number[] = [];

    const flushOctalBytes = () => {
      if (pendingOctalBytes.length > 0) {
        out += decodeByteRun(pendingOctalBytes);
        pendingOctalBytes.length = 0;
      }
    };

    while (this.pos < this.len) {
      const ch = this.src[this.pos];
      if (ch === '"') {
        flushOctalBytes();
        this.pos++;
        return out;
      }
      if (ch !== '\\') {
        flushOctalBytes();
        out += ch;
        this.pos++;
        continue;
      }

      // 处理反斜杠转义
      this.pos++;
      if (this.pos >= this.len) {
        flushOctalBytes();
        // 畸形未闭合字符串：容错返回已解析内容
        return out;
      }

      const esc = this.src[this.pos];
      if (isOctalDigit(esc)) {
        let oct = esc;
        this.pos++;
        for (let k = 0; k < 2 && this.pos < this.len && isOctalDigit(this.src[this.pos]); k++) {
          oct += this.src[this.pos];
          this.pos++;
        }
        pendingOctalBytes.push(Number.parseInt(oct, 8) & 0xff);
        continue;
      }

      if (esc === 'x') {
        this.pos++;
        let hex = '';
        for (let k = 0; k < 2 && this.pos < this.len && isHexDigit(this.src[this.pos]); k++) {
          hex += this.src[this.pos];
          this.pos++;
        }
        if (hex.length > 0) {
          pendingOctalBytes.push(Number.parseInt(hex, 16) & 0xff);
        } else {
          flushOctalBytes();
          out += 'x';
        }
        continue;
      }

      flushOctalBytes();
      this.pos++;
      switch (esc) {
        case 'n':
          out += '\n';
          break;
        case 'r':
          out += '\r';
          break;
        case 't':
          out += '\t';
          break;
        case '"':
          out += '"';
          break;
        case "'":
          out += "'";
          break;
        case '\\':
          out += '\\';
          break;
        case 'a':
          out += '\x07';
          break;
        case 'b':
          out += '\b';
          break;
        case 'f':
          out += '\f';
          break;
        case 'v':
          out += '\v';
          break;
        case 'e':
          out += '\x1b';
          break;
        default:
          out += esc;
          break;
      }
    }

    flushOctalBytes();
    // 容错：未找到闭合引号仍返回已解码文本，不抛异常
    return out;
  }

  parseValue(): MiValue | null {
    this.skipSpaces();
    const ch = this.peek();
    if (ch === '"') {
      return this.parseCString();
    }
    if (ch === '{') {
      return this.parseTuple();
    }
    if (ch === '[') {
      return this.parseList();
    }
    return null;
  }

  parseTuple(): MiTuple {
    const tuple: MiTuple = {};
    const duplicatedKeys = new Set<string>();
    if (this.peek() !== '{') {
      return tuple;
    }
    this.advance(); // 跳过 '{'

    while (!this.eof()) {
      this.skipSpaces();
      if (this.peek() === '}') {
        this.advance();
        return tuple;
      }
      if (this.peek() === ',') {
        this.advance();
        continue;
      }

      const beforePos = this.pos;
      const key = this.parseIdentifier();
      if (key === null) {
        // 畸形字符容错：推进 1 字符避免死循环
        this.advance();
        continue;
      }

      this.skipSpaces();
      if (this.peek() !== '=') {
        if (this.pos === beforePos) this.advance();
        continue;
      }
      this.advance(); // 跳过 '='

      const val = this.parseValue();
      if (val !== null) {
        insertTupleEntry(tuple, duplicatedKeys, key, val);
      }

      this.skipSpaces();
      if (this.peek() === ',') {
        this.advance();
      } else if (this.peek() === '}') {
        this.advance();
        return tuple;
      } else if (this.pos === beforePos) {
        this.advance();
      }
    }

    return tuple;
  }

  parseList(): MiValue[] {
    const items: MiValue[] = [];
    if (this.peek() !== '[') {
      return items;
    }
    this.advance(); // 跳过 '['

    while (!this.eof()) {
      this.skipSpaces();
      if (this.peek() === ']') {
        this.advance();
        return items;
      }
      if (this.peek() === ',') {
        this.advance();
        continue;
      }

      const beforePos = this.pos;
      if (this.isKeyedEntryAhead()) {
        const key = this.parseIdentifier();
        this.skipSpaces();
        if (key !== null && this.peek() === '=') {
          this.advance();
          const val = this.parseValue();
          if (val !== null) {
            items.push({ [key]: val });
          }
        }
      } else {
        const val = this.parseValue();
        if (val !== null) {
          items.push(val);
        }
      }

      this.skipSpaces();
      if (this.peek() === ',') {
        this.advance();
      } else if (this.peek() === ']') {
        this.advance();
        return items;
      } else if (this.pos === beforePos) {
        // 畸形字符容错：推进避免死循环
        this.advance();
      }
    }

    return items;
  }

  /**
   * 解析记录头部之后的零个或多个 `,key=value`（或极少数非标状态记录的 `,{...}`）。
   */
  parseResultFields(): MiTuple {
    const results: MiTuple = {};
    const duplicatedKeys = new Set<string>();

    while (!this.eof()) {
      this.skipSpaces();
      if (this.peek() !== ',') {
        break;
      }
      this.advance(); // 跳过 ','
      this.skipSpaces();
      if (this.eof()) break;

      const beforePos = this.pos;

      // 兼容 `+download,{section=".text",section-size="1234"}` 这种不带键名的顶层 tuple
      if (this.peek() === '{') {
        const extraTuple = this.parseTuple();
        for (const [k, v] of Object.entries(extraTuple)) {
          insertTupleEntry(results, duplicatedKeys, k, v);
        }
        continue;
      }

      const key = this.parseIdentifier();
      if (key === null) {
        if (this.pos === beforePos) this.advance();
        continue;
      }
      this.skipSpaces();
      if (this.peek() !== '=') {
        if (this.pos === beforePos) this.advance();
        continue;
      }
      this.advance(); // 跳过 '='

      const val = this.parseValue();
      if (val !== null) {
        insertTupleEntry(results, duplicatedKeys, key, val);
      }
    }

    return results;
  }
}

function insertTupleEntry(
  target: MiTuple,
  duplicatedKeys: Set<string>,
  key: string,
  value: MiValue
): void {
  if (!(key in target)) {
    target[key] = value;
    return;
  }
  if (duplicatedKeys.has(key)) {
    (target[key] as MiValue[]).push(value);
  } else {
    duplicatedKeys.add(key);
    target[key] = [target[key], value];
  }
}

/**
 * 解析单行 GDB/MI 输出记录。
 * 对空行或非 MI 语法的普通文本安全返回 `null`，绝不抛出异常。
 */
export function parseMiLine(rawLine: string): MiRecord | null {
  const line = rawLine.replace(/\r?\n$/, '');
  const trimmed = line.trim();
  if (!trimmed) {
    return null;
  }

  // (gdb) 提示符
  if (trimmed === '(gdb)') {
    return { kind: 'prompt', raw: line };
  }

  const scanner = new MiScanner(line);

  // Stream records: ~"..." / @"..." / &"..."（无 token）
  const first = scanner.peek();
  if (first === '~' || first === '@' || first === '&') {
    scanner.advance();
    const text = scanner.parseCString();
    if (text === null) {
      return null;
    }
    const streamType: MiStreamRecord['streamType'] =
      first === '~' ? 'console' : first === '@' ? 'target' : 'log';
    return {
      kind: 'stream',
      streamType,
      text,
      raw: line,
    };
  }

  // 可选数字 token
  const token = scanner.parseToken();
  const marker = scanner.peek();

  if (marker !== '^' && marker !== '*' && marker !== '+' && marker !== '=') {
    return null;
  }
  scanner.advance();

  const recordClass = scanner.parseIdentifier();
  if (!recordClass) {
    return null;
  }

  const results = scanner.parseResultFields();

  if (marker === '^') {
    return {
      kind: 'result',
      ...(token !== undefined ? { token } : {}),
      resultClass: recordClass,
      results,
      raw: line,
    };
  }

  if (marker === '*') {
    return {
      kind: 'exec',
      ...(token !== undefined ? { token } : {}),
      asyncClass: recordClass,
      results,
      raw: line,
    };
  }

  if (marker === '+') {
    return {
      kind: 'status',
      ...(token !== undefined ? { token } : {}),
      asyncClass: recordClass,
      results,
      raw: line,
    };
  }

  return {
    kind: 'notify',
    ...(token !== undefined ? { token } : {}),
    asyncClass: recordClass,
    results,
    raw: line,
  };
}

/**
 * 将字符串转义为 MI C-string 内容（不含外层双引号）。
 */
export function escapeMiString(input: string): string {
  let out = '';
  for (let i = 0; i < input.length; i++) {
    const ch = input[i];
    switch (ch) {
      case '\\':
        out += '\\\\';
        break;
      case '"':
        out += '\\"';
        break;
      case '\n':
        out += '\\n';
        break;
      case '\r':
        out += '\\r';
        break;
      case '\t':
        out += '\\t';
        break;
      default:
        out += ch;
        break;
    }
  }
  return out;
}

/**
 * 将字符串包装为带双引号的 MI C-string。
 */
export function quoteMiString(input: string): string {
  return `"${escapeMiString(input)}"`;
}

/**
 * 类型安全读取 MI 字符串值。
 */
export function miString(value: MiValue | undefined): string | undefined {
  return typeof value === 'string' ? value : undefined;
}

/**
 * 类型安全读取 MI 数值（支持十进制和 `0x...` 十六进制字符串）。
 */
export function miNumber(value: MiValue | undefined): number | undefined {
  if (typeof value !== 'string') return undefined;
  const trimmed = value.trim();
  if (!trimmed) return undefined;
  if (/^0x[0-9a-fA-F]+$/.test(trimmed)) {
    const n = Number.parseInt(trimmed.slice(2), 16);
    return Number.isFinite(n) ? n : undefined;
  }
  if (/^-?\d+$/.test(trimmed)) {
    const n = Number.parseInt(trimmed, 10);
    return Number.isFinite(n) ? n : undefined;
  }
  return undefined;
}

/**
 * 类型安全读取 MI Tuple。
 */
export function miTuple(value: MiValue | undefined): MiTuple | undefined {
  if (value !== null && typeof value === 'object' && !Array.isArray(value)) {
    return value;
  }
  return undefined;
}

/**
 * 类型安全读取 MI 数组；非数组返回空数组。
 */
export function miArray(value: MiValue | undefined): MiValue[] {
  return Array.isArray(value) ? value : [];
}

/**
 * 解包 MI List（自动兼容普通数组、Keyed List `[frame={...}]` 以及单值）。
 */
export function miListItems(value: MiValue | undefined, unwrapKey?: string): MiValue[] {
  if (value === undefined) return [];
  const rawList = Array.isArray(value) ? value : [value];
  if (!unwrapKey) {
    return rawList;
  }
  const out: MiValue[] = [];
  for (const item of rawList) {
    const tup = miTuple(item);
    if (tup && unwrapKey in tup) {
      out.push(tup[unwrapKey]);
    } else {
      out.push(item);
    }
  }
  return out;
}

/**
 * 按路径从 MI Tuple 中安全取值，例如 `miGet(rec.results, 'frame', 'func')`。
 */
export function miGet(root: MiTuple | undefined, ...keys: string[]): MiValue | undefined {
  let cur: MiValue | undefined = root;
  for (const key of keys) {
    const tup = miTuple(cur);
    if (!tup || !(key in tup)) {
      return undefined;
    }
    cur = tup[key];
  }
  return cur;
}

const C_NON_EVALUATABLE_KEYWORDS = new Set([
  'if',
  'else',
  'for',
  'while',
  'do',
  'switch',
  'case',
  'default',
  'break',
  'continue',
  'return',
  'goto',
  'sizeof',
  'typeof',
  'struct',
  'union',
  'enum',
  'typedef',
  'static',
  'extern',
  'const',
  'volatile',
  'inline',
  'register',
  'auto',
  'signed',
  'unsigned',
  'void',
  'char',
  'short',
  'int',
  'long',
  'float',
  'double',
  'bool',
  '_Bool',
  'uint8_t',
  'int8_t',
  'uint16_t',
  'int16_t',
  'uint32_t',
  'int32_t',
  'uint64_t',
  'int64_t',
  'size_t',
  'ssize_t',
  'NULL',
  'true',
  'false',
]);

/**
 * 从 C/C++ 单行源码与光标列号提取可供 GDB 悬停求值的完整左值表达式（如 `motors[i]->pid.out`）。
 * 跳过 C 关键字与数字字面量，支持成员访问 `.` / `->` 与平衡下标 `[...]`。
 */
export function extractCEvaluatableExpression(
  lineText: string,
  column: number
): { start: number; end: number; expression: string } | null {
  if (!lineText || column < 0 || column >= lineText.length) return null;
  const isIdent = (ch: string): boolean => /[A-Za-z0-9_]/.test(ch);
  const isIdentStart = (ch: string): boolean => /[A-Za-z_]/.test(ch);

  let pos = column;
  if (!isIdent(lineText[pos])) {
    if (pos > 0 && isIdent(lineText[pos - 1])) {
      pos--;
    } else {
      return null;
    }
  }

  let segStart = pos;
  while (segStart > 0 && isIdent(lineText[segStart - 1])) segStart--;
  let end = pos + 1;
  while (end < lineText.length && isIdent(lineText[end])) end++;

  const leaf = lineText.slice(segStart, end);
  if (!leaf || !isIdentStart(leaf[0]) || C_NON_EVALUATABLE_KEYWORDS.has(leaf)) {
    return null;
  }

  // 向左扩展成员访问链 (`a.b->c[i].leaf`)
  let start = segStart;
  while (start > 0) {
    let probe = start;
    while (probe > 0 && lineText[probe - 1] === ' ') probe--;
    let opLen = 0;
    if (probe >= 1 && lineText[probe - 1] === '.') {
      opLen = 1;
    } else if (probe >= 2 && lineText[probe - 2] === '-' && lineText[probe - 1] === '>') {
      opLen = 2;
    } else {
      break;
    }
    let lhsEnd = probe - opLen;
    while (lhsEnd > 0 && lineText[lhsEnd - 1] === ' ') lhsEnd--;

    // 跳过前置数组下标 `[...]`
    while (lhsEnd > 0 && lineText[lhsEnd - 1] === ']') {
      let depth = 1;
      let k = lhsEnd - 2;
      while (k >= 0 && depth > 0) {
        if (lineText[k] === ']') depth++;
        else if (lineText[k] === '[') depth--;
        k--;
      }
      if (depth !== 0) return { start, end, expression: lineText.slice(start, end).trim() };
      lhsEnd = k + 1;
      while (lhsEnd > 0 && lineText[lhsEnd - 1] === ' ') lhsEnd--;
    }

    let lhsStart = lhsEnd;
    while (lhsStart > 0 && isIdent(lineText[lhsStart - 1])) lhsStart--;
    const lhsIdent = lineText.slice(lhsStart, lhsEnd);
    if (!lhsIdent || !isIdentStart(lhsIdent[0]) || C_NON_EVALUATABLE_KEYWORDS.has(lhsIdent)) {
      break;
    }
    start = lhsStart;
  }

  // 若紧跟简单数组下标（如光标在 `buf` 而后面紧跟 `[0]` 或 `[idx]`），保留原标识符即可；
  // 只有光标本来就在数组下标外侧成员访问中才纳入前缀下标，避免浮在数组名上看不到完整数组
  const expression = lineText.slice(start, end).replace(/\s+/g, '');
  if (!expression || expression.length > 160) return null;
  return { start, end, expression };
}
