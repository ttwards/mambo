// SPDX-License-Identifier: Apache-2.0
/**
 * 一键「可复现现场」分享包 / URL 编解码器（PR #7.3）
 *
 * 特性：
 * - 版本化 Schema（schemaVersion: 1），封装板卡/应用/构建参数、Unified Diff、可选 Trace/Plotter/Crash 快照
 * - 规范化 JSON 载荷的标准 FIPS 180-4 SHA-256 完整性校验（Web Crypto 优先，纯 TS 兜底，零外部依赖）
 * - 解析 Unified Diff 涉及文件列表与增删行数摘要，杜绝损坏或被篡改的分享包静默覆盖代码
 * - 支持将轻量现场包压缩编码为 `?repro=...` 短链（Web 标准 CompressionStream gzip + base64url），
 *   超出 6 KB 时明确返回 `{ tooLargeForUrl: true }` 提示用户改用 `.mambo-repro.json` 文件分享
 */

import { textDecoder, textEncoder } from './types.ts';

export const REPRO_BUNDLE_SCHEMA_VERSION = 1 as const;
export const MAX_REPRO_URL_PARAM_BYTES = 6 * 1024; // 6 KB
const MAX_DECOMPRESSED_BUNDLE_BYTES = 8 * 1024 * 1024; // 8 MB 解压防炸弹保护

export interface ReproBuildOptions {
  pristine?: boolean;
  extraCmakeArgs?: string[];
  overlayFiles?: string[];
  extraKconfig?: Record<string, string | number | boolean>;
  swdSpeedKhz?: number;
}

export interface ReproCrashSnapshot {
  cfsr?: number;
  hfsr?: number;
  mmfar?: number;
  bfar?: number;
  pc?: number;
  lr?: number;
  sp?: number;
  summary?: string;
  decodedFlags?: string[];
  recentLogs?: string[];
}

export interface MamboReproBundle {
  schemaVersion: 1;
  createdAt: string;
  title: string;
  notes?: string;
  board: string;
  app: string;
  runner?: string;
  buildOptions?: ReproBuildOptions;
  unifiedDiff: string;
  traceBase64?: string;
  plotterCsvSample?: string;
  crashSnapshot?: ReproCrashSnapshot;
  checksumSha256: string;
}

export type CreateReproBundleInput = Omit<
  MamboReproBundle,
  'schemaVersion' | 'createdAt' | 'checksumSha256'
> & {
  createdAt?: string;
};

export interface CreateReproBundleResult {
  bundle: MamboReproBundle;
  json: string;
  filename: string;
}

export interface ReproDiffFileStat {
  path: string;
  status: 'modified' | 'added' | 'deleted' | 'renamed';
  additions: number;
  deletions: number;
}

export interface ReproBundleSummary {
  title: string;
  board: string;
  app: string;
  createdAt: string;
  fileCount: number;
  totalAdditions: number;
  totalDeletions: number;
  files: ReproDiffFileStat[];
  hasTrace: boolean;
  hasPlotterSample: boolean;
  hasCrashSnapshot: boolean;
  estimatedJsonBytes: number;
}

export type ReproVerifyErrorCode =
  | 'INVALID_JSON'
  | 'UNSUPPORTED_VERSION'
  | 'INVALID_SCHEMA'
  | 'CHECKSUM_MISMATCH'
  | 'INVALID_URL_PARAM';

export interface VerifyReproBundleResult {
  ok: boolean;
  bundle?: MamboReproBundle;
  summary?: ReproBundleSummary;
  error?: string;
  errorCode?: ReproVerifyErrorCode;
  expectedChecksum?: string;
  actualChecksum?: string;
}

export interface EncodeReproUrlResult {
  tooLargeForUrl: boolean;
  param?: string;
  queryString?: string;
  encodedBytes: number;
  maxBytes: number;
  compression: 'gzip' | 'raw';
  reason?: string;
}

// ==================== 标准 FIPS 180-4 SHA-256（Web Crypto 优先 + 纯 TS 兜底） ====================

const SHA256_K = new Uint32Array([
  0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5,
  0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174,
  0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
  0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967,
  0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
  0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
  0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
  0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2,
]);

function pureTsSha256Hex(data: Uint8Array): string {
  const rotr = (v: number, n: number) => (v >>> n) | (v << (32 - n));
  const paddedLen = Math.ceil((data.byteLength + 9) / 64) * 64;
  const padded = new Uint8Array(paddedLen);
  padded.set(data);
  padded[data.byteLength] = 0x80;
  const dv = new DataView(padded.buffer);
  const bitLen = data.byteLength * 8;
  dv.setUint32(paddedLen - 8, Math.floor(bitLen / 0x100000000), false);
  dv.setUint32(paddedLen - 4, bitLen >>> 0, false);

  let h0 = 0x6a09e667;
  let h1 = 0xbb67ae85;
  let h2 = 0x3c6ef372;
  let h3 = 0xa54ff53a;
  let h4 = 0x510e527f;
  let h5 = 0x9b05688c;
  let h6 = 0x1f83d9ab;
  let h7 = 0x5be0cd19;
  const w = new Uint32Array(64);

  for (let i = 0; i < paddedLen; i += 64) {
    for (let j = 0; j < 16; j++) w[j] = dv.getUint32(i + j * 4, false);
    for (let j = 16; j < 64; j++) {
      const s0 = rotr(w[j - 15], 7) ^ rotr(w[j - 15], 18) ^ (w[j - 15] >>> 3);
      const s1 = rotr(w[j - 2], 17) ^ rotr(w[j - 2], 19) ^ (w[j - 2] >>> 10);
      w[j] = (w[j - 16] + s0 + w[j - 7] + s1) >>> 0;
    }
    let a = h0;
    let b = h1;
    let c = h2;
    let d = h3;
    let e = h4;
    let f = h5;
    let g = h6;
    let h = h7;
    for (let j = 0; j < 64; j++) {
      const s1 = rotr(e, 6) ^ rotr(e, 11) ^ rotr(e, 25);
      const ch = (e & f) ^ (~e & g);
      const t1 = (h + s1 + ch + SHA256_K[j] + w[j]) >>> 0;
      const s0 = rotr(a, 2) ^ rotr(a, 13) ^ rotr(a, 22);
      const maj = (a & b) ^ (a & c) ^ (b & c);
      const t2 = (s0 + maj) >>> 0;
      h = g;
      g = f;
      f = e;
      e = (d + t1) >>> 0;
      d = c;
      c = b;
      b = a;
      a = (t1 + t2) >>> 0;
    }
    h0 = (h0 + a) >>> 0;
    h1 = (h1 + b) >>> 0;
    h2 = (h2 + c) >>> 0;
    h3 = (h3 + d) >>> 0;
    h4 = (h4 + e) >>> 0;
    h5 = (h5 + f) >>> 0;
    h6 = (h6 + g) >>> 0;
    h7 = (h7 + h) >>> 0;
  }

  return [h0, h1, h2, h3, h4, h5, h6, h7]
    .map((v) => v.toString(16).padStart(8, '0'))
    .join('');
}

async function computeSha256Hex(bytes: Uint8Array): Promise<string> {
  const subtle = globalThis.crypto?.subtle;
  if (subtle && typeof subtle.digest === 'function') {
    const copy = new Uint8Array(bytes.byteLength);
    copy.set(bytes);
    const digest = await subtle.digest('SHA-256', copy.buffer);
    return Array.from(new Uint8Array(digest), (b) => b.toString(16).padStart(2, '0')).join('');
  }
  return pureTsSha256Hex(bytes);
}

/** 递归按字典序规范化 JSON 键顺序，确保不同序列化工具产出的校验码完全一致 */
function canonicalizeJsonValue(value: unknown): unknown {
  if (value === null || typeof value !== 'object') {
    return value;
  }
  if (Array.isArray(value)) {
    return value.map((item) => canonicalizeJsonValue(item));
  }
  const obj = value as Record<string, unknown>;
  const sorted: Record<string, unknown> = {};
  for (const key of Object.keys(obj).sort()) {
    const v = obj[key];
    if (v !== undefined) {
      sorted[key] = canonicalizeJsonValue(v);
    }
  }
  return sorted;
}

async function computeBundleChecksum(
  payloadWithoutChecksum: Omit<MamboReproBundle, 'checksumSha256'>
): Promise<string> {
  const canonicalText = JSON.stringify(canonicalizeJsonValue(payloadWithoutChecksum));
  return computeSha256Hex(textEncoder.encode(canonicalText));
}

function slugifyFilenamePart(text: string): string {
  const ascii = text
    .toLowerCase()
    .replace(/[^a-z0-9]+/g, '-')
    .replace(/^-+|-+$/g, '')
    .slice(0, 40);
  return ascii || 'snapshot';
}

/**
 * 创建带规范化 SHA-256 校验码的 `.mambo-repro.json` 现场分享包
 */
export async function createReproBundle(
  input: CreateReproBundleInput
): Promise<CreateReproBundleResult> {
  if (!input.title || typeof input.title !== 'string' || !input.title.trim()) {
    throw new Error('可复现现场包必须提供非空 title');
  }
  if (!input.board || typeof input.board !== 'string' || !input.board.trim()) {
    throw new Error('可复现现场包必须提供非空 board');
  }
  if (!input.app || typeof input.app !== 'string' || !input.app.trim()) {
    throw new Error('可复现现场包必须提供非空 app');
  }
  if (typeof input.unifiedDiff !== 'string') {
    throw new Error('可复现现场包的 unifiedDiff 必须为字符串');
  }

  const payload: Omit<MamboReproBundle, 'checksumSha256'> = {
    schemaVersion: REPRO_BUNDLE_SCHEMA_VERSION,
    createdAt: input.createdAt?.trim() || new Date().toISOString(),
    title: input.title.trim(),
    board: input.board.trim(),
    app: input.app.trim(),
    unifiedDiff: input.unifiedDiff,
  };

  if (input.notes !== undefined) payload.notes = input.notes;
  if (input.runner !== undefined) payload.runner = input.runner;
  if (input.buildOptions !== undefined) payload.buildOptions = input.buildOptions;
  if (input.traceBase64 !== undefined) payload.traceBase64 = input.traceBase64;
  if (input.plotterCsvSample !== undefined) payload.plotterCsvSample = input.plotterCsvSample;
  if (input.crashSnapshot !== undefined) payload.crashSnapshot = input.crashSnapshot;

  const checksumSha256 = await computeBundleChecksum(payload);
  const bundle: MamboReproBundle = {
    ...payload,
    checksumSha256,
  };
  const json = JSON.stringify(bundle, null, 2);
  const filename = `mambo-repro-${slugifyFilenamePart(bundle.board)}-${slugifyFilenamePart(bundle.title)}.mambo-repro.json`;

  return { bundle, json, filename };
}

function stripDiffPathPrefix(rawPath: string): string {
  const cleaned = rawPath.trim().replace(/^"(.*)"$/, '$1');
  if (cleaned === '/dev/null') return '/dev/null';
  return cleaned.replace(/^[ab]\//, '');
}

/**
 * 解析 Unified Diff 中涉及的文件清单与增删行数，供导入前预览确认
 */
export function parseUnifiedDiffStats(unifiedDiff: string): ReproDiffFileStat[] {
  if (!unifiedDiff || !unifiedDiff.trim()) return [];

  const stats: ReproDiffFileStat[] = [];
  let current: ReproDiffFileStat | null = null;
  let inHunk = false;
  let pendingOldPath: string | null = null;

  const commitCurrent = () => {
    if (current && current.path && current.path !== '/dev/null') {
      stats.push(current);
    }
    current = null;
    inHunk = false;
  };

  for (const rawLine of unifiedDiff.split(/\r?\n/)) {
    const gitMatch = rawLine.match(/^diff --git\s+a\/(.+?)\s+b\/(.+)$/);
    if (gitMatch) {
      commitCurrent();
      pendingOldPath = gitMatch[1];
      current = {
        path: gitMatch[2],
        status: 'modified',
        additions: 0,
        deletions: 0,
      };
      continue;
    }

    if (rawLine.startsWith('new file mode ')) {
      if (current) current.status = 'added';
      continue;
    }
    if (rawLine.startsWith('deleted file mode ')) {
      if (current) current.status = 'deleted';
      continue;
    }
    if (rawLine.startsWith('rename to ')) {
      if (current) {
        current.status = 'renamed';
        current.path = rawLine.slice('rename to '.length).trim();
      }
      continue;
    }

    if (rawLine.startsWith('--- ')) {
      inHunk = false;
      const oldPath = stripDiffPathPrefix(rawLine.slice(4).split('\t')[0]);
      if (!current) {
        pendingOldPath = oldPath;
      } else if (oldPath === '/dev/null') {
        current.status = 'added';
      } else {
        pendingOldPath = oldPath;
      }
      continue;
    }

    if (rawLine.startsWith('+++ ')) {
      inHunk = false;
      const newPath = stripDiffPathPrefix(rawLine.slice(4).split('\t')[0]);
      if (!current) {
        const isDeleted = newPath === '/dev/null';
        const isAdded = pendingOldPath === '/dev/null';
        current = {
          path: isDeleted ? (pendingOldPath ?? '') : newPath,
          status: isAdded ? 'added' : isDeleted ? 'deleted' : 'modified',
          additions: 0,
          deletions: 0,
        };
      } else if (newPath === '/dev/null') {
        current.status = 'deleted';
        if (pendingOldPath && pendingOldPath !== '/dev/null') {
          current.path = pendingOldPath;
        }
      } else {
        current.path = newPath;
        if (pendingOldPath === '/dev/null') {
          current.status = 'added';
        }
      }
      continue;
    }

    if (rawLine.startsWith('@@ ')) {
      inHunk = true;
      continue;
    }

    if (inHunk && current) {
      if (rawLine.startsWith('+') && !rawLine.startsWith('+++')) {
        current.additions++;
      } else if (rawLine.startsWith('-') && !rawLine.startsWith('---')) {
        current.deletions++;
      }
    }
  }

  commitCurrent();
  return stats;
}

/**
 * 汇总可复现现场包元信息与 Unified Diff 影响范围
 */
export function summarizeReproBundle(bundle: MamboReproBundle): ReproBundleSummary {
  const files = parseUnifiedDiffStats(bundle.unifiedDiff);
  let totalAdditions = 0;
  let totalDeletions = 0;
  for (const f of files) {
    totalAdditions += f.additions;
    totalDeletions += f.deletions;
  }

  return {
    title: bundle.title,
    board: bundle.board,
    app: bundle.app,
    createdAt: bundle.createdAt,
    fileCount: files.length,
    totalAdditions,
    totalDeletions,
    files,
    hasTrace: Boolean(bundle.traceBase64 && bundle.traceBase64.length > 0),
    hasPlotterSample: Boolean(bundle.plotterCsvSample && bundle.plotterCsvSample.length > 0),
    hasCrashSnapshot: Boolean(bundle.crashSnapshot),
    estimatedJsonBytes: textEncoder.encode(JSON.stringify(bundle)).byteLength,
  };
}

/**
 * 解析并严格校验 `.mambo-repro.json`（版本号、字段合法性与 SHA-256 完整性），防篡改覆盖
 */
export async function parseAndVerifyReproBundle(
  jsonText: string
): Promise<VerifyReproBundleResult> {
  let raw: unknown;
  try {
    raw = JSON.parse(jsonText);
  } catch (err) {
    return {
      ok: false,
      errorCode: 'INVALID_JSON',
      error: `现场包 JSON 解析失败: ${err instanceof Error ? err.message : String(err)}`,
    };
  }

  if (!raw || typeof raw !== 'object' || Array.isArray(raw)) {
    return {
      ok: false,
      errorCode: 'INVALID_SCHEMA',
      error: '现场包根节点必须为 JSON 对象',
    };
  }

  const obj = raw as Record<string, unknown>;
  if (obj.schemaVersion !== REPRO_BUNDLE_SCHEMA_VERSION) {
    return {
      ok: false,
      errorCode: 'UNSUPPORTED_VERSION',
      error: `不支持的现场包 Schema 版本: ${String(obj.schemaVersion)}（仅支持 v${REPRO_BUNDLE_SCHEMA_VERSION}）`,
    };
  }

  const requiredStringFields = ['createdAt', 'title', 'board', 'app', 'unifiedDiff', 'checksumSha256'] as const;
  for (const field of requiredStringFields) {
    if (typeof obj[field] !== 'string') {
      return {
        ok: false,
        errorCode: 'INVALID_SCHEMA',
        error: `现场包缺少或字段类型无效: ${field}`,
      };
    }
  }

  const expectedChecksum = (obj.checksumSha256 as string).trim().toLowerCase();
  if (!/^[0-9a-f]{64}$/.test(expectedChecksum)) {
    return {
      ok: false,
      errorCode: 'CHECKSUM_MISMATCH',
      error: 'checksumSha256 格式非法（须为 64 位十六进制 SHA-256 摘要）',
      expectedChecksum,
    };
  }

  // 构建不含 checksumSha256 的原始载荷（保留全部其他已知或扩展字段以检测任何篡改）
  const payloadWithoutChecksum: Record<string, unknown> = {};
  for (const [k, v] of Object.entries(obj)) {
    if (k !== 'checksumSha256' && v !== undefined) {
      payloadWithoutChecksum[k] = v;
    }
  }

  const actualChecksum = await computeBundleChecksum(
    payloadWithoutChecksum as Omit<MamboReproBundle, 'checksumSha256'>
  );
  if (actualChecksum !== expectedChecksum) {
    return {
      ok: false,
      errorCode: 'CHECKSUM_MISMATCH',
      error: `现场包 SHA-256 校验失败（内容已损坏或被篡改），已拒绝加载`,
      expectedChecksum,
      actualChecksum,
    };
  }

  const bundle = obj as unknown as MamboReproBundle;
  return {
    ok: true,
    bundle,
    summary: summarizeReproBundle(bundle),
  };
}

// ==================== Base64URL 与 Web 标准 CompressionStream 编解码 ====================

function toBase64Url(bytes: Uint8Array): string {
  const chunkSize = 0x8000;
  let binary = '';
  for (let i = 0; i < bytes.byteLength; i += chunkSize) {
    const sub = bytes.subarray(i, Math.min(i + chunkSize, bytes.byteLength));
    let part = '';
    for (let j = 0; j < sub.length; j++) {
      part += String.fromCharCode(sub[j]);
    }
    binary += part;
  }
  return btoa(binary).replace(/\+/g, '-').replace(/\//g, '_').replace(/=+$/g, '');
}

function fromBase64Url(encoded: string): Uint8Array {
  const normalized = encoded.replace(/-/g, '+').replace(/_/g, '/');
  const pad = normalized.length % 4 === 0 ? '' : '='.repeat(4 - (normalized.length % 4));
  const binary = atob(normalized + pad);
  const out = new Uint8Array(binary.length);
  for (let i = 0; i < binary.length; i++) {
    out[i] = binary.charCodeAt(i);
  }
  return out;
}

async function gzipCompress(data: Uint8Array): Promise<Uint8Array | null> {
  const Ctor = (globalThis as { CompressionStream?: typeof CompressionStream }).CompressionStream;
  if (typeof Ctor !== 'function') return null;

  const stream = new Ctor('gzip');
  const writer = stream.writable.getWriter();
  const copy = new Uint8Array(data.byteLength);
  copy.set(data);
  const writePromise = writer.write(copy).then(() => writer.close());

  const reader = stream.readable.getReader();
  const chunks: Uint8Array[] = [];
  let total = 0;
  while (true) {
    const { done, value } = await reader.read();
    if (done) break;
    if (value) {
      chunks.push(value);
      total += value.byteLength;
    }
  }
  await writePromise;

  const out = new Uint8Array(total);
  let offset = 0;
  for (const c of chunks) {
    out.set(c, offset);
    offset += c.byteLength;
  }
  return out;
}

async function gzipDecompress(data: Uint8Array): Promise<Uint8Array> {
  const Ctor = (globalThis as { DecompressionStream?: typeof DecompressionStream }).DecompressionStream;
  if (typeof Ctor !== 'function') {
    throw new Error('当前运行时不支持 Web 标准 DecompressionStream，无法解压 gzip 分享短链');
  }

  const stream = new Ctor('gzip');
  const writer = stream.writable.getWriter();
  const copy = new Uint8Array(data.byteLength);
  copy.set(data);
  const writePromise = writer.write(copy).then(() => writer.close());

  const reader = stream.readable.getReader();
  const chunks: Uint8Array[] = [];
  let total = 0;
  while (true) {
    const { done, value } = await reader.read();
    if (done) break;
    if (value) {
      total += value.byteLength;
      if (total > MAX_DECOMPRESSED_BUNDLE_BYTES) {
        await reader.cancel().catch(() => {});
        throw new Error(`解压后现场包体积超过安全上限 (${MAX_DECOMPRESSED_BUNDLE_BYTES}B)`);
      }
      chunks.push(value);
    }
  }
  await writePromise;

  const out = new Uint8Array(total);
  let offset = 0;
  for (const c of chunks) {
    out.set(c, offset);
    offset += c.byteLength;
  }
  return out;
}

/**
 * 将轻量可复现现场包编码为 `?repro=...` 短链参数（gzip + base64url，超 6 KB 返回 tooLargeForUrl）
 */
export async function encodeReproToUrlParam(
  bundle: MamboReproBundle,
  options?: { maxParamBytes?: number }
): Promise<EncodeReproUrlResult> {
  const maxBytes = Math.max(256, Math.floor(options?.maxParamBytes ?? MAX_REPRO_URL_PARAM_BYTES));
  const rawJsonBytes = textEncoder.encode(JSON.stringify(bundle));

  let param: string;
  let compression: 'gzip' | 'raw';

  const compressed = await gzipCompress(rawJsonBytes);
  if (compressed && compressed.byteLength < rawJsonBytes.byteLength) {
    param = `gz1.${toBase64Url(compressed)}`;
    compression = 'gzip';
  } else {
    param = `raw1.${toBase64Url(rawJsonBytes)}`;
    compression = 'raw';
  }

  const encodedBytes = textEncoder.encode(param).byteLength;
  if (encodedBytes > maxBytes) {
    return {
      tooLargeForUrl: true,
      encodedBytes,
      maxBytes,
      compression,
      reason: `编码后的分享参数为 ${encodedBytes} 字节，超出 URL 短链上限 (${maxBytes} 字节)；请导出为 .mambo-repro.json 文件分享`,
    };
  }

  return {
    tooLargeForUrl: false,
    param,
    queryString: `?repro=${param}`,
    encodedBytes,
    maxBytes,
    compression,
  };
}

function extractReproToken(input: string): string {
  const trimmed = input.trim();
  if (!trimmed) return '';
  if (trimmed.startsWith('?') || trimmed.includes('repro=')) {
    const query = trimmed.includes('?') ? trimmed.slice(trimmed.indexOf('?') + 1) : trimmed;
    const params = new URLSearchParams(query);
    const val = params.get('repro');
    if (val !== null) return val.trim();
  }
  return trimmed;
}

/**
 * 从 `?repro=...` 短链参数解码并严格校验 SHA-256 完整性
 */
export async function decodeReproFromUrlParam(
  paramOrQuery: string
): Promise<VerifyReproBundleResult> {
  const token = extractReproToken(paramOrQuery);
  if (!token) {
    return {
      ok: false,
      errorCode: 'INVALID_URL_PARAM',
      error: 'repro URL 参数为空',
    };
  }

  try {
    let jsonText: string;
    if (token.startsWith('gz1.')) {
      const compressed = fromBase64Url(token.slice(4));
      const decompressed = await gzipDecompress(compressed);
      jsonText = textDecoder.decode(decompressed);
    } else if (token.startsWith('raw1.')) {
      const rawBytes = fromBase64Url(token.slice(5));
      jsonText = textDecoder.decode(rawBytes);
    } else {
      return {
        ok: false,
        errorCode: 'INVALID_URL_PARAM',
        error: '无法识别的 repro URL 编码前缀（期望 gz1. 或 raw1.）',
      };
    }
    return await parseAndVerifyReproBundle(jsonText);
  } catch (err) {
    return {
      ok: false,
      errorCode: 'INVALID_URL_PARAM',
      error: `repro URL 参数解码失败: ${err instanceof Error ? err.message : String(err)}`,
    };
  }
}
