// SPDX-License-Identifier: Apache-2.0
/**
 * IndexedDB（附内存回退）SHA-256 `.o` 对象文件缓存池
 *
 * 支持：
 * - 浏览器/WebWorker 优先使用 IndexedDB 持久化；Node.js 或无 IDB 环境自动回退内存 Map；
 * - 单文件 `get / set / has / delete / clear` 与 `hit / miss` 统计；
 * - `importPrewarmedBundle(bytes)` 批量导入预热 `.o` 缓存包（自动识别可选 gzip 与 `MOB1` 二进制容器格式）。
 */

import { gunzipBytes, isGzipBytes } from './gzip-loader.ts';
import { textDecoder, textEncoder } from './types.ts';

const BUNDLE_MAGIC = [0x4d, 0x4f, 0x42, 0x31] as const; // "MOB1" (Mambo Object Bundle v1)
const MSDK_MAGIC = [0x4d, 0x53, 0x44, 0x4b] as const; // "MSDK" (Mambo SDK Container v1)

export interface MsdkContainerEntry {
  name: string;
  bytes: Uint8Array;
  meta: Record<string, unknown>;
}

/**
 * 解析 `MSDK` 二进制容器格式（export_board_sdk.mjs 产出，支持可选 gzip 魔数自动解压）
 * 头部布局：4B "MSDK" + 4B uint32LE version + 4B uint32LE headerJsonLen + JSON + payload chunks
 */
export async function decodeMsdkContainer(rawBytes: Uint8Array): Promise<MsdkContainerEntry[]> {
  const bytes = isGzipBytes(rawBytes) ? await gunzipBytes(rawBytes, 'msdk-container') : rawBytes;
  if (
    bytes.byteLength < 12 ||
    bytes[0] !== MSDK_MAGIC[0] ||
    bytes[1] !== MSDK_MAGIC[1] ||
    bytes[2] !== MSDK_MAGIC[2] ||
    bytes[3] !== MSDK_MAGIC[3]
  ) {
    throw new Error('MSDK 容器格式无效：期望 MSDK 魔数头');
  }

  const dv = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  const headerLen = dv.getUint32(8, true);
  const payloadBase = 12 + headerLen;
  if (payloadBase > bytes.byteLength) {
    throw new Error('MSDK 容器头部长度越界');
  }

  const header = JSON.parse(textDecoder.decode(bytes.subarray(12, payloadBase))) as {
    schemaVersion?: number;
    entries?: Array<{
      name: string;
      offset: number;
      size: number;
      sha256?: string;
      [key: string]: unknown;
    }>;
  };
  if (!Array.isArray(header.entries)) {
    throw new Error('MSDK 容器缺少 entries 数组');
  }

  const out: MsdkContainerEntry[] = [];
  for (const item of header.entries) {
    const start = payloadBase + item.offset;
    const end = start + item.size;
    if (!item.name || item.offset < 0 || item.size < 0 || end > bytes.byteLength) {
      throw new Error(`MSDK 容器条目越界: ${item.name}`);
    }
    const copy = new Uint8Array(item.size);
    copy.set(bytes.subarray(start, end));
    const { name, offset: _off, size: _sz, ...rest } = item;
    out.push({ name, bytes: copy, meta: rest });
  }
  return out;
}

export interface ObjectCacheStats {
  hits: number;
  misses: number;
  entries: number;
  totalBytes: number;
  hitRate: number;
  backend: 'indexeddb' | 'memory';
}

export interface ObjectCacheOptions {
  /** IndexedDB 数据库名称 */
  dbName?: string;
  /** 对象仓库名称 */
  storeName?: string;
  /** 强制使用内存后端（如单元测试） */
  forceMemory?: boolean;
}

interface BundleManifestEntry {
  key: string;
  offset: number;
  length: number;
}

interface BundleManifest {
  entries: BundleManifestEntry[];
}

/**
 * 将一组 `[key, bytes]` 打包为 `MOB1` 预热二进制包（可供构建工具与单元测试使用）
 */
export function encodePrewarmedBundle(entries: ReadonlyArray<{ key: string; bytes: Uint8Array }>): Uint8Array {
  let payloadLen = 0;
  const manifestEntries: BundleManifestEntry[] = [];
  for (const item of entries) {
    manifestEntries.push({
      key: item.key,
      offset: payloadLen,
      length: item.bytes.byteLength,
    });
    payloadLen += item.bytes.byteLength;
  }

  const manifestBytes = textEncoder.encode(JSON.stringify({ entries: manifestEntries } satisfies BundleManifest));
  const totalLen = 4 + 4 + manifestBytes.byteLength + payloadLen;
  const out = new Uint8Array(totalLen);
  out.set(BUNDLE_MAGIC, 0);
  new DataView(out.buffer).setUint32(4, manifestBytes.byteLength, true);
  out.set(manifestBytes, 8);

  const payloadBase = 8 + manifestBytes.byteLength;
  for (let i = 0; i < entries.length; i++) {
    out.set(entries[i].bytes, payloadBase + manifestEntries[i].offset);
  }
  return out;
}

/**
 * 校验 ARM32 ELF 可重定位目标文件 (.o) 完整性：
 * 1. 至少 52 字节 ELF32 头、魔数 `\x7fELF`、小端序、`ET_REL (1)`、`EM_ARM (40)`；
 * 2. 校验节头表边界（`e_shnum > 0`、`e_shoff >= 52`、`e_shentsize >= 40` 且不越界）；
 * 3. 遍历全部非 `SHT_NOBITS (8)` 节区，校验 `sh_offset + sh_size <= byteLength`，拦截截断 `.o`。
 */
export function isValidArmElfObject(bytes: Uint8Array): boolean {
  if (bytes.byteLength < 52) return false;
  if (bytes[0] !== 0x7f || bytes[1] !== 0x45 || bytes[2] !== 0x4c || bytes[3] !== 0x46) return false;
  if (bytes[4] !== 1 || bytes[5] !== 1) return false; // ELFCLASS32, ELFDATA2LSB
  const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  if (view.getUint16(16, true) !== 1 || view.getUint16(18, true) !== 40) return false;
  const eShoff = view.getUint32(32, true);
  const eShentsize = view.getUint16(46, true);
  const eShnum = view.getUint16(48, true);
  if (eShnum === 0 || eShoff < 52 || eShentsize < 40) return false;
  if (eShoff + eShnum * eShentsize > bytes.byteLength) return false;
  for (let i = 0; i < eShnum; i++) {
    const sh = eShoff + i * eShentsize;
    const shType = view.getUint32(sh + 4, true);
    const shOffset = view.getUint32(sh + 16, true);
    const shSize = view.getUint32(sh + 20, true);
    if (shType !== 8 /* SHT_NOBITS */ && shSize > 0 && shOffset + shSize > bytes.byteLength) {
      return false;
    }
  }
  return true;
}

/**
 * 解析 `MOB1` 或 `MSDK` 预热二进制包（若输入含 gzip 魔数会自动调用 DecompressionStream 解压）
 */
export async function decodePrewarmedBundle(
  rawBytes: Uint8Array
): Promise<Array<{ key: string; bytes: Uint8Array }>> {
  const bytes = isGzipBytes(rawBytes) ? await gunzipBytes(rawBytes, 'prewarmed-object-bundle') : rawBytes;
  if (
    bytes.byteLength >= 12 &&
    bytes[0] === MSDK_MAGIC[0] &&
    bytes[1] === MSDK_MAGIC[1] &&
    bytes[2] === MSDK_MAGIC[2] &&
    bytes[3] === MSDK_MAGIC[3]
  ) {
    const entries = await decodeMsdkContainer(bytes);
    const out: Array<{ key: string; bytes: Uint8Array }> = [];
    for (const entry of entries) {
      if (!isValidArmElfObject(entry.bytes)) continue;
      const explicitKey = typeof entry.meta.key === 'string' && entry.meta.key ? entry.meta.key : undefined;
      const sourcePath =
        typeof entry.meta.source === 'string' && entry.meta.source
          ? entry.meta.source.replace(/\\/g, '/').replace(/^\/+/, '')
          : entry.name;
      out.push({
        key: explicitKey ?? `prewarm:${sourcePath}`,
        bytes: entry.bytes,
      });
    }
    return out;
  }
  if (
    bytes.byteLength < 8 ||
    bytes[0] !== BUNDLE_MAGIC[0] ||
    bytes[1] !== BUNDLE_MAGIC[1] ||
    bytes[2] !== BUNDLE_MAGIC[2] ||
    bytes[3] !== BUNDLE_MAGIC[3]
  ) {
    throw new Error('预热缓存包格式无效：期望 MOB1 或 MSDK 魔数头');
  }

  const manifestLen = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength).getUint32(4, true);
  const payloadBase = 8 + manifestLen;
  if (payloadBase > bytes.byteLength) {
    throw new Error('预热缓存包清单长度越界');
  }

  const manifest = JSON.parse(textDecoder.decode(bytes.subarray(8, payloadBase))) as BundleManifest;
  if (!Array.isArray(manifest.entries)) {
    throw new Error('预热缓存包清单缺少 entries 数组');
  }

  const result: Array<{ key: string; bytes: Uint8Array }> = [];
  for (const item of manifest.entries) {
    const start = payloadBase + item.offset;
    const end = start + item.length;
    if (!item.key || item.offset < 0 || item.length < 0 || end > bytes.byteLength) {
      throw new Error(`预热缓存包条目越界: ${item.key}`);
    }
    const copy = new Uint8Array(item.length);
    copy.set(bytes.subarray(start, end));
    result.push({ key: item.key, bytes: copy });
  }
  return result;
}

/**
 * SHA-256 `.o` 缓存池（IndexedDB + 内存双后端）
 */
export class ObjectCache {
  private readonly dbName: string;
  private readonly storeName: string;
  private readonly useMemory: boolean;
  private readonly memory = new Map<string, Uint8Array>();
  private dbPromise: Promise<IDBDatabase> | null = null;
  private samplePrewarmKey?: string;
  private hits = 0;
  private misses = 0;

  public getSamplePrewarmKey(): string | undefined {
    return this.samplePrewarmKey;
  }

  constructor(options: ObjectCacheOptions = {}) {
    this.dbName = options.dbName ?? 'mambo-ide-object-cache';
    this.storeName = options.storeName ?? 'objects';
    this.useMemory = options.forceMemory === true || typeof globalThis.indexedDB === 'undefined';
  }

  private openDb(): Promise<IDBDatabase> {
    if (this.dbPromise) return this.dbPromise;
    this.dbPromise = new Promise<IDBDatabase>((resolve, reject) => {
      const req = globalThis.indexedDB.open(this.dbName, 1);
      req.onupgradeneeded = () => {
        const db = req.result;
        if (!db.objectStoreNames.contains(this.storeName)) {
          db.createObjectStore(this.storeName);
        }
      };
      req.onsuccess = () => resolve(req.result);
      req.onerror = () => reject(req.error ?? new Error('打开 IndexedDB 失败'));
    });
    return this.dbPromise;
  }

  public async get(key: string): Promise<Uint8Array | null> {
    if (this.useMemory) {
      const hit = this.memory.get(key);
      if (hit) {
        this.hits++;
        return new Uint8Array(hit);
      }
      this.misses++;
      return null;
    }

    const db = await this.openDb();
    const val = await new Promise<Uint8Array | ArrayBuffer | undefined>((resolve, reject) => {
      const tx = db.transaction(this.storeName, 'readonly');
      const req = tx.objectStore(this.storeName).get(key);
      req.onsuccess = () => resolve(req.result as Uint8Array | ArrayBuffer | undefined);
      req.onerror = () => reject(req.error ?? new Error('读取缓存失败'));
    });

    if (!val) {
      this.misses++;
      return null;
    }
    this.hits++;
    return val instanceof Uint8Array ? new Uint8Array(val) : new Uint8Array(val);
  }

  public async set(key: string, bytes: Uint8Array): Promise<void> {
    const copy = new Uint8Array(bytes.byteLength);
    copy.set(bytes);
    if (this.useMemory) {
      this.memory.set(key, copy);
      return;
    }
    const db = await this.openDb();
    await new Promise<void>((resolve, reject) => {
      const tx = db.transaction(this.storeName, 'readwrite');
      tx.objectStore(this.storeName).put(copy, key);
      tx.oncomplete = () => resolve();
      tx.onerror = () => reject(tx.error ?? new Error('写入缓存失败'));
    });
  }

  public async has(key: string): Promise<boolean> {
    if (this.useMemory) return this.memory.has(key);
    const db = await this.openDb();
    return new Promise<boolean>((resolve, reject) => {
      const tx = db.transaction(this.storeName, 'readonly');
      const req = tx.objectStore(this.storeName).count(key);
      req.onsuccess = () => resolve(req.result > 0);
      req.onerror = () => reject(req.error ?? new Error('检查缓存失败'));
    });
  }

  public async delete(key: string): Promise<void> {
    if (this.useMemory) {
      this.memory.delete(key);
      return;
    }
    const db = await this.openDb();
    await new Promise<void>((resolve, reject) => {
      const tx = db.transaction(this.storeName, 'readwrite');
      tx.objectStore(this.storeName).delete(key);
      tx.oncomplete = () => resolve();
      tx.onerror = () => reject(tx.error ?? new Error('删除缓存失败'));
    });
  }

  public async clear(): Promise<void> {
    this.hits = 0;
    this.misses = 0;
    if (this.useMemory) {
      this.memory.clear();
      return;
    }
    const db = await this.openDb();
    await new Promise<void>((resolve, reject) => {
      const tx = db.transaction(this.storeName, 'readwrite');
      tx.objectStore(this.storeName).clear();
      tx.oncomplete = () => resolve();
      tx.onerror = () => reject(tx.error ?? new Error('清空缓存失败'));
    });
  }

  /**
   * 仅清空非 `prewarm:` 前缀的增量编译缓存，保留只读 SDK 预热基线对象（含汇编回退 `.o`）。
   */
  public async clearIncremental(): Promise<void> {
    this.hits = 0;
    this.misses = 0;
    if (this.useMemory) {
      for (const key of Array.from(this.memory.keys())) {
        if (!key.startsWith('prewarm:')) {
          this.memory.delete(key);
        }
      }
      return;
    }
    const db = await this.openDb();
    await new Promise<void>((resolve, reject) => {
      const tx = db.transaction(this.storeName, 'readwrite');
      const store = tx.objectStore(this.storeName);
      const req = store.getAllKeys();
      req.onsuccess = () => {
        for (const rawKey of req.result) {
          const key = String(rawKey);
          if (!key.startsWith('prewarm:')) {
            store.delete(rawKey);
          }
        }
      };
      req.onerror = () => reject(req.error ?? new Error('枚举缓存键失败'));
      tx.oncomplete = () => resolve();
      tx.onerror = () => reject(tx.error ?? new Error('清空增量缓存失败'));
    });
  }

  /** 批量导入预热包（`.mob` 或 `.mob.gz`），返回成功导入的对象数量 */
  public async importPrewarmedBundle(bytes: Uint8Array): Promise<number> {
    const entries = await decodePrewarmedBundle(bytes);
    const firstPrewarm = entries.find((e) => e.key.startsWith('prewarm:'));
    if (firstPrewarm) {
      this.samplePrewarmKey = firstPrewarm.key;
    }
    if (this.useMemory) {
      for (const item of entries) {
        this.memory.set(item.key, item.bytes);
      }
      return entries.length;
    }
    const db = await this.openDb();
    await new Promise<void>((resolve, reject) => {
      const tx = db.transaction(this.storeName, 'readwrite');
      const store = tx.objectStore(this.storeName);
      for (const item of entries) {
        store.put(item.bytes, item.key);
      }
      tx.oncomplete = () => resolve();
      tx.onerror = () => reject(tx.error ?? new Error('批量导入预热缓存失败'));
    });
    return entries.length;
  }

  public resetStats(): void {
    this.hits = 0;
    this.misses = 0;
  }

  public async getStats(): Promise<ObjectCacheStats> {
    let entries = 0;
    let totalBytes = 0;
    if (this.useMemory) {
      entries = this.memory.size;
      for (const v of this.memory.values()) totalBytes += v.byteLength;
    } else {
      const db = await this.openDb();
      const all = await new Promise<Array<Uint8Array | ArrayBuffer>>((resolve, reject) => {
        const tx = db.transaction(this.storeName, 'readonly');
        const req = tx.objectStore(this.storeName).getAll();
        req.onsuccess = () => resolve(req.result as Array<Uint8Array | ArrayBuffer>);
        req.onerror = () => reject(req.error ?? new Error('统计缓存失败'));
      });
      entries = all.length;
      for (const item of all) {
        totalBytes += item.byteLength;
      }
    }
    const total = this.hits + this.misses;
    return {
      hits: this.hits,
      misses: this.misses,
      entries,
      totalBytes,
      hitRate: total === 0 ? 0 : Number((this.hits / total).toFixed(4)),
      backend: this.useMemory ? 'memory' : 'indexeddb',
    };
  }
}
