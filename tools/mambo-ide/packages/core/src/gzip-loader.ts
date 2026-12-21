// SPDX-License-Identifier: Apache-2.0
/**
 * 原生 `DecompressionStream('gzip')` 流式解压与加载器 + 强制魔数硬校验
 *
 * 解决静态托管/CDN 返回 SPA HTML fallback (`<!doctype html>`) 或错误响应被误喂给
 * WebAssembly.compile / JSON.parse / ELF 解析器导致的晦涩报错。
 */

import { textDecoder } from './types.ts';

export type MagicExpectedKind = 'wasm' | 'elf' | 'json' | 'any';

const GZIP_MAGIC_0 = 0x1f;
const GZIP_MAGIC_1 = 0x8b;
const WASM_MAGIC = [0x00, 0x61, 0x73, 0x6d] as const; // \0asm
const ELF_MAGIC = [0x7f, 0x45, 0x4c, 0x46] as const; // \x7fELF
const HTML_DOCTYPE_PREFIX = [0x3c, 0x21, 0x64, 0x6f] as const; // <!do

export class AssetValidationError extends Error {
  public readonly resource: string;
  public readonly expected: MagicExpectedKind;
  public readonly actualHeadHex: string;

  constructor(resource: string, expected: MagicExpectedKind, actualHeadHex: string, message: string) {
    super(message);
    this.name = 'AssetValidationError';
    this.resource = resource;
    this.expected = expected;
    this.actualHeadHex = actualHeadHex;
  }
}

function formatHeadHex(bytes: Uint8Array, count = 8): string {
  return Array.from(bytes.subarray(0, Math.min(bytes.byteLength, count)), (b) =>
    b.toString(16).padStart(2, '0')
  ).join(' ');
}

function startsWithBytes(data: Uint8Array, prefix: readonly number[]): boolean {
  if (data.byteLength < prefix.length) return false;
  for (let i = 0; i < prefix.length; i++) {
    if (data[i] !== prefix[i]) return false;
  }
  return true;
}

function firstNonWhitespaceByte(data: Uint8Array): number | null {
  const limit = Math.min(data.byteLength, 256);
  for (let i = 0; i < limit; i++) {
    const b = data[i];
    if (b === 0x20 || b === 0x09 || b === 0x0a || b === 0x0d) continue;
    // 跳过 UTF-8 BOM (EF BB BF)
    if (i === 0 && b === 0xef && data[1] === 0xbb && data[2] === 0xbf) {
      i += 2;
      continue;
    }
    return b;
  }
  return null;
}

/** 检测字节流是否为 HTML / XML fallback 文档（例如 `<` 或 `<!do`） */
export function isHtmlFallbackPayload(data: Uint8Array): boolean {
  if (startsWithBytes(data, HTML_DOCTYPE_PREFIX)) return true;
  // 检测忽略大小写的 `<!DOCTYPE` 与 `<html`
  const first = firstNonWhitespaceByte(data);
  if (first === 0x3c /* '<' */) return true;
  return false;
}

/** 判断数据是否带有 Gzip 文件头魔数 (1F 8B) */
export function isGzipBytes(data: Uint8Array): boolean {
  return data.byteLength >= 2 && data[0] === GZIP_MAGIC_0 && data[1] === GZIP_MAGIC_1;
}

/**
 * 对解压后的资源字节执行强制魔数硬校验。
 * 若命中 HTML fallback 或魔数不匹配，立即抛出带中文诊断信息的 AssetValidationError。
 */
export function assertMagicBytes(
  data: Uint8Array,
  expected: MagicExpectedKind,
  resource = '<unknown>'
): void {
  const headHex = formatHeadHex(data);

  if (data.byteLength === 0) {
    throw new AssetValidationError(
      resource,
      expected,
      headHex,
      `资源校验失败 [${resource}]：返回内容为空 (0 字节)，期望类型 ${expected}`
    );
  }

  if (expected !== 'any' && isHtmlFallbackPayload(data)) {
    const preview = textDecoder.decode(data.subarray(0, 64)).replace(/\s+/g, ' ').trim();
    throw new AssetValidationError(
      resource,
      expected,
      headHex,
      `资源校验失败 [${resource}]：检测到 HTML 回退页面而非 ${expected.toUpperCase()} 二进制/JSON（文件头: ${headHex}，片段: "${preview}"）。请检查静态资源路径、部署路由规则或 CDN 缓存。`
    );
  }

  if (expected === 'wasm' && !startsWithBytes(data, WASM_MAGIC)) {
    throw new AssetValidationError(
      resource,
      expected,
      headHex,
      `Wasm 魔数校验失败 [${resource}]：期望 00 61 73 6d (\\0asm)，实际 ${headHex}`
    );
  }

  if (expected === 'elf' && !startsWithBytes(data, ELF_MAGIC)) {
    throw new AssetValidationError(
      resource,
      expected,
      headHex,
      `ELF 魔数校验失败 [${resource}]：期望 7f 45 4c 46 (\\x7fELF)，实际 ${headHex}`
    );
  }

  if (expected === 'json') {
    const first = firstNonWhitespaceByte(data);
    if (first !== 0x7b /* '{' */ && first !== 0x5b /* '[' */) {
      throw new AssetValidationError(
        resource,
        expected,
        headHex,
        `JSON 魔数校验失败 [${resource}]：去空白后首字节既非 '{' 也非 '['（实际文件头: ${headHex}）`
      );
    }
  }
}

/**
 * 使用原生 `DecompressionStream('gzip')` 流式解压 Uint8Array
 */
export async function gunzipBytes(compressed: Uint8Array, resource = '<gzip>'): Promise<Uint8Array> {
  if (typeof DecompressionStream === 'undefined') {
    throw new Error('当前运行环境缺少原生 DecompressionStream("gzip") 支持');
  }
  const copy = new Uint8Array(compressed.byteLength);
  copy.set(compressed);
  const stream = new Blob([copy]).stream().pipeThrough(new DecompressionStream('gzip'));
  const buffer = await new Response(stream).arrayBuffer();
  const out = new Uint8Array(buffer);
  if (out.byteLength === 0) {
    throw new AssetValidationError(
      resource,
      'any',
      formatHeadHex(compressed),
      `Gzip 解压失败 [${resource}]：解压结果为空`
    );
  }
  return out;
}

/**
 * 按需解压（自动识别 1F 8B）并对最终字节流执行魔数硬校验
 */
export async function decodeGzipAndValidate(
  raw: Uint8Array,
  expected: MagicExpectedKind,
  resource = '<bytes>'
): Promise<Uint8Array> {
  if (expected !== 'any' && isHtmlFallbackPayload(raw)) {
    assertMagicBytes(raw, expected, resource);
  }
  const decoded = isGzipBytes(raw) ? await gunzipBytes(raw, resource) : raw;
  assertMagicBytes(decoded, expected, resource);
  return decoded;
}

export type DownloadProgressCallback = (loadedBytes: number, totalBytes: number | null) => void;

export interface PersistentAssetCacheBackend {
  get(cacheKey: string): Promise<Uint8Array | null>;
  put(cacheKey: string, rawBytes: Uint8Array, baseUrl: string): Promise<void>;
}

export interface FetchGzipOptions {
  expected: MagicExpectedKind;
  fetchImpl?: typeof fetch;
  headers?: Record<string, string>;
  onProgress?: DownloadProgressCallback;
  /** 可选内容 SHA-256：传入后启用浏览器持久化本地缓存（Cache API / IndexedDB），同哈希零网络下载 */
  contentHash?: string;
  /** 命中本地持久化缓存时的回调（入参为缓存原始字节大小） */
  onCacheHit?: (cachedBytes: number) => void;
  /** 可选自定义持久化缓存后端（默认自动使用浏览器 Cache API -> IndexedDB） */
  persistentCache?: PersistentAssetCacheBackend;
}

const ASSET_CACHE_NAME = 'mambo-assets-v1';
const IDB_NAME = 'mambo-assets-cache-v1';
const IDB_STORE = 'blobs';

function buildVersionedCacheUrl(url: string, contentHash: string): string {
  try {
    const u = new URL(url, 'https://mambo.local/');
    u.searchParams.set('mambo_sha256', contentHash);
    return u.toString();
  } catch {
    return `${url}${url.includes('?') ? '&' : '?'}mambo_sha256=${encodeURIComponent(contentHash)}`;
  }
}

function stripCacheQuery(url: string): string {
  try {
    const u = new URL(url, 'https://mambo.local/');
    u.searchParams.delete('mambo_sha256');
    return u.toString();
  } catch {
    return url.split('?')[0] ?? url;
  }
}

function openAssetIdb(): Promise<IDBDatabase | null> {
  const idb = (globalThis as { indexedDB?: IDBFactory }).indexedDB;
  if (!idb) return Promise.resolve(null);
  return new Promise((resolve) => {
    try {
      const req = idb.open(IDB_NAME, 1);
      req.onupgradeneeded = () => {
        const db = req.result;
        if (!db.objectStoreNames.contains(IDB_STORE)) {
          db.createObjectStore(IDB_STORE);
        }
      };
      req.onsuccess = () => resolve(req.result);
      req.onerror = () => resolve(null);
    } catch {
      resolve(null);
    }
  });
}

async function idbGetBytes(key: string): Promise<Uint8Array | null> {
  const db = await openAssetIdb();
  if (!db) return null;
  return new Promise((resolve) => {
    try {
      const tx = db.transaction(IDB_STORE, 'readonly');
      const req = tx.objectStore(IDB_STORE).get(key);
      req.onsuccess = () => {
        const val = req.result;
        if (val instanceof Uint8Array) resolve(val);
        else if (val instanceof ArrayBuffer) resolve(new Uint8Array(val));
        else resolve(null);
      };
      req.onerror = () => resolve(null);
    } catch {
      resolve(null);
    } finally {
      db.close();
    }
  });
}

async function idbPutBytes(key: string, bytes: Uint8Array, baseUrl: string): Promise<void> {
  const db = await openAssetIdb();
  if (!db) return;
  await new Promise<void>((resolve) => {
    try {
      const tx = db.transaction(IDB_STORE, 'readwrite');
      const store = tx.objectStore(IDB_STORE);
      // 顺手清理同 URL 的旧哈希条目，防止反复升级后膨胀磁盘
      const keysReq = store.getAllKeys();
      keysReq.onsuccess = () => {
        const baseClean = stripCacheQuery(baseUrl);
        for (const k of keysReq.result) {
          if (typeof k === 'string' && k !== key && stripCacheQuery(k) === baseClean) {
            store.delete(k);
          }
        }
        store.put(new Uint8Array(bytes), key);
      };
      tx.oncomplete = () => resolve();
      tx.onerror = () => resolve();
      tx.onabort = () => resolve();
    } catch {
      resolve();
    } finally {
      db.close();
    }
  });
}

const defaultBrowserAssetCache: PersistentAssetCacheBackend = {
  async get(cacheKey: string): Promise<Uint8Array | null> {
    const cacheStorage = (globalThis as { caches?: CacheStorage }).caches;
    if (cacheStorage && typeof cacheStorage.open === 'function') {
      try {
        const cache = await cacheStorage.open(ASSET_CACHE_NAME);
        const matched = await cache.match(cacheKey);
        if (matched && matched.ok) {
          return new Uint8Array(await matched.arrayBuffer());
        }
      } catch {
        // Fallback to IndexedDB below
      }
    }
    return idbGetBytes(cacheKey);
  },
  async put(cacheKey: string, rawBytes: Uint8Array, baseUrl: string): Promise<void> {
    const cacheStorage = (globalThis as { caches?: CacheStorage }).caches;
    if (cacheStorage && typeof cacheStorage.open === 'function') {
      try {
        const cache = await cacheStorage.open(ASSET_CACHE_NAME);
        const baseClean = stripCacheQuery(baseUrl);
        const existingKeys = await cache.keys();
        for (const req of existingKeys) {
          if (req.url !== cacheKey && stripCacheQuery(req.url) === baseClean) {
            await cache.delete(req);
          }
        }
        const copy = new Uint8Array(rawBytes.byteLength);
        copy.set(rawBytes);
        await cache.put(
          cacheKey,
          new Response(copy, {
            headers: {
              'Content-Type': 'application/octet-stream',
              'X-Mambo-Cached': '1',
            },
          })
        );
        return;
      } catch {
        // Fallback to IndexedDB below
      }
    }
    await idbPutBytes(cacheKey, rawBytes, baseUrl);
  },
};

async function readResponseWithProgress(
  res: Response,
  onProgress?: DownloadProgressCallback
): Promise<Uint8Array> {
  if (!onProgress || !res.body || typeof res.body.getReader !== 'function') {
    const buf = new Uint8Array(await res.arrayBuffer());
    onProgress?.(buf.byteLength, buf.byteLength);
    return buf;
  }
  const lenHeader = res.headers.get('content-length');
  const parsedLen = lenHeader ? Number.parseInt(lenHeader, 10) : NaN;
  const totalBytes = Number.isFinite(parsedLen) && parsedLen > 0 ? parsedLen : null;

  const reader = res.body.getReader();
  const chunks: Uint8Array[] = [];
  let loaded = 0;
  let lastReported = 0;
  onProgress(0, totalBytes);

  while (true) {
    const { done, value } = await reader.read();
    if (done) break;
    if (value && value.byteLength > 0) {
      chunks.push(value);
      loaded += value.byteLength;
      if (loaded - lastReported >= 256 * 1024) {
        lastReported = loaded;
        onProgress(loaded, totalBytes);
      }
    }
  }
  onProgress(loaded, totalBytes ?? loaded);

  if (chunks.length === 1) return chunks[0];
  const merged = new Uint8Array(loaded);
  let off = 0;
  for (const chunk of chunks) {
    merged.set(chunk, off);
    off += chunk.byteLength;
  }
  return merged;
}

/**
 * 流式拉取资源（支持 `.gz` 或已被服务器自动解压的透明响应），并强制执行魔数硬校验。
 * 若提供 `contentHash`，优先命中浏览器持久化 Cache API / IndexedDB 本地缓存，同哈希零网络下载。
 */
export async function fetchGzipAndValidate(
  url: string,
  options: FetchGzipOptions
): Promise<Uint8Array> {
  const cacheBackend = options.persistentCache ?? defaultBrowserAssetCache;
  const cacheKey = options.contentHash ? buildVersionedCacheUrl(url, options.contentHash) : null;

  if (cacheKey) {
    try {
      const cachedRaw = await cacheBackend.get(cacheKey);
      if (cachedRaw && cachedRaw.byteLength > 0) {
        const decoded = await decodeGzipAndValidate(cachedRaw, options.expected, `${url} (cached)`);
        options.onCacheHit?.(cachedRaw.byteLength);
        options.onProgress?.(cachedRaw.byteLength, cachedRaw.byteLength);
        return decoded;
      }
    } catch {
      // 缓存损坏或不可用时自动降级回源拉取
    }
  }

  const fetchFn = options.fetchImpl ?? globalThis.fetch;
  if (typeof fetchFn !== 'function') {
    throw new Error(`当前环境不支持 fetch，无法加载资源: ${url}`);
  }
  const res = await fetchFn(url, { headers: options.headers });
  if (!res.ok) {
    throw new Error(`加载资源失败 [${url}]：HTTP ${res.status} ${res.statusText}`);
  }
  const contentType = (res.headers.get('content-type') ?? '').toLowerCase();
  if (options.expected !== 'any' && contentType.includes('text/html')) {
    const sample = new Uint8Array((await res.arrayBuffer()).slice(0, 128));
    assertMagicBytes(sample, options.expected, url);
  }
  const raw = await readResponseWithProgress(res, options.onProgress);
  const decoded = await decodeGzipAndValidate(raw, options.expected, url);

  if (cacheKey) {
    void cacheBackend.put(cacheKey, raw, url).catch(() => {});
  }
  return decoded;
}

/** 快捷加载并校验 JSON 资源 */
export async function fetchGzipJson<T = unknown>(
  url: string,
  fetchImpl?: typeof fetch,
  onProgress?: DownloadProgressCallback,
  cacheOpts?: { contentHash?: string; onCacheHit?: (cachedBytes: number) => void }
): Promise<T> {
  const bytes = await fetchGzipAndValidate(url, {
    expected: 'json',
    fetchImpl,
    onProgress,
    contentHash: cacheOpts?.contentHash,
    onCacheHit: cacheOpts?.onCacheHit,
  });
  const text = textDecoder.decode(bytes);
  return JSON.parse(text) as T;
}

/** 清理浏览器持久化工具链/SDK 资产缓存（Cache API + IndexedDB） */
export async function clearPersistentAssetCache(): Promise<{
  cacheDeleted: boolean;
  idbDeleted: boolean;
}> {
  let cacheDeleted = false;
  let idbDeleted = false;

  const cacheStorage = (globalThis as { caches?: CacheStorage }).caches;
  if (cacheStorage && typeof cacheStorage.delete === 'function') {
    try {
      cacheDeleted = await cacheStorage.delete(ASSET_CACHE_NAME);
    } catch {
      cacheDeleted = false;
    }
  }

  const idb = (globalThis as { indexedDB?: IDBFactory }).indexedDB;
  if (idb && typeof idb.deleteDatabase === 'function') {
    idbDeleted = await new Promise<boolean>((resolve) => {
      try {
        const req = idb.deleteDatabase(IDB_NAME);
        req.onsuccess = () => resolve(true);
        req.onerror = () => resolve(false);
        req.onblocked = () => resolve(false);
      } catch {
        resolve(false);
      }
    });
  }

  return { cacheDeleted, idbDeleted };
}

/** 快捷加载、校验并编译 WebAssembly.Module */
export async function fetchGzipWasmModule(
  url: string,
  fetchImpl?: typeof fetch,
  onProgress?: DownloadProgressCallback,
  cacheOpts?: { contentHash?: string; onCacheHit?: (cachedBytes: number) => void }
): Promise<WebAssembly.Module> {
  const bytes = await fetchGzipAndValidate(url, {
    expected: 'wasm',
    fetchImpl,
    onProgress,
    contentHash: cacheOpts?.contentHash,
    onCacheHit: cacheOpts?.onCacheHit,
  });
  const copy = new Uint8Array(bytes.byteLength);
  copy.set(bytes);
  return WebAssembly.compile(copy);
}
