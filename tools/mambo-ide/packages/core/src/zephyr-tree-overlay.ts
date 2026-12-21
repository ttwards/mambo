// SPDX-License-Identifier: Apache-2.0
/**
 * Zephyr / HAL / SDK 生成文件两级只读懒加载文件树覆盖层（Overlay）与 SDK Override 闭环
 *
 * 设计要点：
 * 1. 一级（离线秒开）：挂载 Tier-2 `sdk-sources`，统一归一化为 `zephyr/...`、`modules/...`、
 *    `sdk/generated/...`，标记 `tier: 'sdk'`（教学角标 `SDK`）。
 * 2. 二级（完整上游按需补全）：通过 GitHub Git Trees API 按 `zephyrCommit` 拉取完整 Zephyr
 *    目录树并持久化至 IndexedDB `mambo-zephyr-tree-v1`，标记 `tier: 'upstream'`（角标 `RO`）；
 *    无 IndexedDB 或离线时静默降级为纯一级树。
 * 3. SDK Override 闭环：默认只读；显式 `unlockOverride` 后允许写入，角标切换为 `OVR`；
 *    `getSdkOverridesMap()` 输出与 `compiler-pipeline.ts` 兼容的原始路径 + 带前缀路径双键；
 *    `exportOverridesPatch()` 生成标准 unified diff `.patch`，与 Mambo 主仓 PR 严格隔离。
 */

import { normalizePosixPath, toBytes, toText } from './types.ts';

export type OverlayTier = 'sdk' | 'upstream';
export type OverlayDecoration = 'SDK' | 'RO' | 'OVR';

export interface OverlayStat {
  type: 'file' | 'directory';
  path: string;
  size: number;
  readonly: boolean;
  tier?: OverlayTier;
  overridden?: boolean;
}

export interface OverlayDirEntry {
  name: string;
  path: string;
  type: 'file' | 'directory';
  tier?: OverlayTier;
  decoration?: OverlayDecoration;
}

export interface OverlayOverrideEntry {
  path: string;
  originalPaths: string[];
  tier: OverlayTier;
  byteLength: number;
  modified: boolean;
}

export interface UpstreamTreeBlobEntry {
  path: string;
  size?: number;
  sha?: string;
}

export interface ZephyrTreeIdbCacheLike {
  getTree(commit: string): Promise<UpstreamTreeBlobEntry[] | undefined>;
  putTree(commit: string, entries: UpstreamTreeBlobEntry[]): Promise<void>;
  getFile(commit: string, subPath: string): Promise<Uint8Array | undefined>;
  putFile(commit: string, subPath: string, bytes: Uint8Array): Promise<void>;
}

export interface UpstreamTreeLoadOptions {
  fetchImpl?: typeof fetch;
  idbCache?: ZephyrTreeIdbCacheLike;
  /** 默认 `zephyrproject-rtos/zephyr` */
  repo?: string;
  forceReload?: boolean;
}

export interface UpstreamTreeLoadResult {
  loaded: boolean;
  source: 'memory' | 'idb' | 'network' | 'offline-degraded';
  addedCount: number;
  totalUpstreamEntries: number;
  error?: string;
}

export interface ReadOverlayFileOptions {
  fetchImpl?: typeof fetch;
  idbCache?: ZephyrTreeIdbCacheLike;
  repo?: string;
}

const DEFAULT_ZEPHYR_REPO = 'zephyrproject-rtos/zephyr';
const IDB_NAME = 'mambo-zephyr-tree-v1';
const IDB_VERSION = 1;
const IDB_TREE_STORE = 'trees';
const IDB_FILE_STORE = 'files';

function cleanPosixSegments(rawPath: string): string[] {
  const cleaned = rawPath.replace(/\\/g, '/').replace(/^\/+/, '').replace(/\/+/g, '/');
  const stack: string[] = [];
  for (const part of cleaned.split('/')) {
    if (!part || part === '.') continue;
    if (part === '..') {
      if (stack.length > 0) stack.pop();
    } else {
      stack.push(part);
    }
  }
  return stack;
}

/**
 * 将 Tier-2 `sdk-sources` 原始路径统一归一化为顶层只读 Overlay 路径：
 * - `zephyr/...` / `/sdk/zephyr/...` / `/workspace/zephyr/...` -> `zephyr/...`
 * - `modules/...` / `/sdk/modules/...` / `/workspace/modules/...` -> `modules/...`
 * - `/sdk/build/zephyr/include/generated/...` / `build/zephyr/include/generated/...` -> `sdk/generated/...`
 * - `zephyr.dts` / `.../build/zephyr/zephyr.dts` -> `sdk/generated/zephyr.dts`
 * - `.config` / `.../build/zephyr/.config` -> `sdk/generated/.config`
 */
export function normalizeSdkOverlayPath(rawPath: string): string {
  const norm = cleanPosixSegments(rawPath).join('/');
  if (!norm) return '';

  // 0. 剥离构建导出常见的 `/workspace/` 或 `/sdk/workspace/` 容器前缀
  const stripped = norm.startsWith('sdk/workspace/')
    ? norm.slice('sdk/workspace/'.length)
    : norm.startsWith('workspace/')
      ? norm.slice('workspace/'.length)
      : norm;

  // 1. 生成头文件目录
  const genMatch = /^(?:sdk\/)?build\/zephyr\/include\/generated\/(.+)$/.exec(stripped);
  if (genMatch) {
    return `sdk/generated/${genMatch[1]}`;
  }
  if (stripped === 'build/zephyr/include/generated' || stripped === 'sdk/build/zephyr/include/generated') {
    return 'sdk/generated';
  }

  // 2. zephyr.dts 与 .config
  if (stripped === 'zephyr.dts' || stripped === 'build/zephyr/zephyr.dts' || stripped === 'sdk/build/zephyr/zephyr.dts') {
    return 'sdk/generated/zephyr.dts';
  }
  if (stripped === '.config' || stripped === 'build/zephyr/.config' || stripped === 'sdk/build/zephyr/.config') {
    return 'sdk/generated/.config';
  }

  // 3. 其他 build/zephyr/... 生成产物（如 linker.cmd 等）
  const buildZephyrMatch = /^(?:sdk\/)?build\/zephyr\/(.+)$/.exec(stripped);
  if (buildZephyrMatch) {
    return `sdk/generated/${buildZephyrMatch[1]}`;
  }

  // 4. 已经是 sdk/generated/...
  if (stripped === 'sdk/generated' || stripped.startsWith('sdk/generated/')) {
    return stripped;
  }

  // 5. sdk/zephyr/... 与 sdk/modules/... 去前缀归一化
  if (stripped === 'sdk/zephyr' || stripped.startsWith('sdk/zephyr/')) {
    return stripped.slice('sdk/'.length);
  }
  if (stripped === 'sdk/modules' || stripped.startsWith('sdk/modules/')) {
    return stripped.slice('sdk/'.length);
  }

  // 6. 顶层 zephyr/... 与 modules/...
  if (stripped === 'zephyr' || stripped.startsWith('zephyr/') || stripped === 'modules' || stripped.startsWith('modules/')) {
    return stripped;
  }

  return stripped;
}

function bytesEqual(a: Uint8Array, b: Uint8Array): boolean {
  if (a.byteLength !== b.byteLength) return false;
  for (let i = 0; i < a.byteLength; i++) {
    if (a[i] !== b[i]) return false;
  }
  return true;
}

function cloneBytes(bytes: Uint8Array): Uint8Array {
  const copy = new Uint8Array(bytes.byteLength);
  copy.set(bytes);
  return copy;
}

/**
 * 浏览器 IndexedDB 缓存实现（`mambo-zephyr-tree-v1`）。
 * 在 Node.js、隐身模式或 IndexedDB 不可用时静默降级为无操作，绝不抛出未捕获异常。
 */
class BrowserZephyrTreeIdbCache implements ZephyrTreeIdbCacheLike {
  private dbPromise: Promise<IDBDatabase | null> | null = null;

  private openDb(): Promise<IDBDatabase | null> {
    if (this.dbPromise) return this.dbPromise;
    const idbFactory = (globalThis as { indexedDB?: IDBFactory }).indexedDB;
    if (!idbFactory || typeof idbFactory.open !== 'function') {
      this.dbPromise = Promise.resolve(null);
      return this.dbPromise;
    }

    this.dbPromise = new Promise<IDBDatabase | null>((resolve) => {
      try {
        const req = idbFactory.open(IDB_NAME, IDB_VERSION);
        req.onupgradeneeded = () => {
          const db = req.result;
          if (!db.objectStoreNames.contains(IDB_TREE_STORE)) {
            db.createObjectStore(IDB_TREE_STORE);
          }
          if (!db.objectStoreNames.contains(IDB_FILE_STORE)) {
            db.createObjectStore(IDB_FILE_STORE);
          }
        };
        req.onsuccess = () => resolve(req.result);
        req.onerror = () => resolve(null);
      } catch {
        resolve(null);
      }
    });
    return this.dbPromise;
  }

  async getTree(commit: string): Promise<UpstreamTreeBlobEntry[] | undefined> {
    const db = await this.openDb();
    if (!db) return undefined;
    return new Promise((resolve) => {
      try {
        const tx = db.transaction(IDB_TREE_STORE, 'readonly');
        const req = tx.objectStore(IDB_TREE_STORE).get(commit);
        req.onsuccess = () => {
          const val = req.result;
          resolve(Array.isArray(val) ? (val as UpstreamTreeBlobEntry[]) : undefined);
        };
        req.onerror = () => resolve(undefined);
      } catch {
        resolve(undefined);
      }
    });
  }

  async putTree(commit: string, entries: UpstreamTreeBlobEntry[]): Promise<void> {
    const db = await this.openDb();
    if (!db) return;
    await new Promise<void>((resolve) => {
      try {
        const tx = db.transaction(IDB_TREE_STORE, 'readwrite');
        tx.objectStore(IDB_TREE_STORE).put(entries, commit);
        tx.oncomplete = () => resolve();
        tx.onerror = () => resolve();
        tx.onabort = () => resolve();
      } catch {
        resolve();
      }
    });
  }

  async getFile(commit: string, subPath: string): Promise<Uint8Array | undefined> {
    const db = await this.openDb();
    if (!db) return undefined;
    const key = `${commit}:${subPath}`;
    return new Promise((resolve) => {
      try {
        const tx = db.transaction(IDB_FILE_STORE, 'readonly');
        const req = tx.objectStore(IDB_FILE_STORE).get(key);
        req.onsuccess = () => {
          const val = req.result;
          if (val instanceof Uint8Array) {
            resolve(cloneBytes(val));
          } else if (val instanceof ArrayBuffer) {
            resolve(new Uint8Array(val));
          } else {
            resolve(undefined);
          }
        };
        req.onerror = () => resolve(undefined);
      } catch {
        resolve(undefined);
      }
    });
  }

  async putFile(commit: string, subPath: string, bytes: Uint8Array): Promise<void> {
    const db = await this.openDb();
    if (!db) return;
    const key = `${commit}:${subPath}`;
    await new Promise<void>((resolve) => {
      try {
        const tx = db.transaction(IDB_FILE_STORE, 'readwrite');
        tx.objectStore(IDB_FILE_STORE).put(cloneBytes(bytes), key);
        tx.oncomplete = () => resolve();
        tx.onerror = () => resolve();
        tx.onabort = () => resolve();
      } catch {
        resolve();
      }
    });
  }
}

interface SdkFileRecord {
  path: string;
  content: Uint8Array;
  originalPaths: Set<string>;
}

interface UpstreamNodeRecord {
  path: string;
  subPath: string;
  size: number;
}

interface OverrideRecord {
  path: string;
  tier: OverlayTier;
  baseContent: Uint8Array;
  content: Uint8Array;
  originalPaths: Set<string>;
}

interface DiffOp {
  type: 'equal' | 'delete' | 'insert';
  line: string;
}

/**
 * 轻量行级 Diff（LCS 优先，超长文件自动回退公共前后缀比对以控制复杂度）
 */
function diffLines(oldLines: readonly string[], newLines: readonly string[]): DiffOp[] {
  let prefix = 0;
  const minLen = Math.min(oldLines.length, newLines.length);
  while (prefix < minLen && oldLines[prefix] === newLines[prefix]) {
    prefix++;
  }

  let suffix = 0;
  while (
    suffix < minLen - prefix &&
    oldLines[oldLines.length - 1 - suffix] === newLines[newLines.length - 1 - suffix]
  ) {
    suffix++;
  }

  const ops: DiffOp[] = [];
  for (let i = 0; i < prefix; i++) {
    ops.push({ type: 'equal', line: oldLines[i] });
  }

  const a = oldLines.slice(prefix, oldLines.length - suffix);
  const b = newLines.slice(prefix, newLines.length - suffix);

  if (a.length === 0) {
    for (const line of b) ops.push({ type: 'insert', line });
  } else if (b.length === 0) {
    for (const line of a) ops.push({ type: 'delete', line });
  } else if (a.length * b.length <= 250_000) {
    const m = a.length;
    const n = b.length;
    const stride = n + 1;
    const dp = new Int32Array((m + 1) * stride);
    for (let i = m - 1; i >= 0; i--) {
      for (let j = n - 1; j >= 0; j--) {
        if (a[i] === b[j]) {
          dp[i * stride + j] = dp[(i + 1) * stride + (j + 1)] + 1;
        } else {
          const down = dp[(i + 1) * stride + j];
          const right = dp[i * stride + (j + 1)];
          dp[i * stride + j] = down >= right ? down : right;
        }
      }
    }
    let i = 0;
    let j = 0;
    while (i < m && j < n) {
      if (a[i] === b[j]) {
        ops.push({ type: 'equal', line: a[i] });
        i++;
        j++;
      } else if (dp[(i + 1) * stride + j] >= dp[i * stride + (j + 1)]) {
        ops.push({ type: 'delete', line: a[i++] });
      } else {
        ops.push({ type: 'insert', line: b[j++] });
      }
    }
    while (i < m) ops.push({ type: 'delete', line: a[i++] });
    while (j < n) ops.push({ type: 'insert', line: b[j++] });
  } else {
    for (const line of a) ops.push({ type: 'delete', line });
    for (const line of b) ops.push({ type: 'insert', line });
  }

  for (let i = oldLines.length - suffix; i < oldLines.length; i++) {
    ops.push({ type: 'equal', line: oldLines[i] });
  }

  return ops;
}

function splitTextLines(text: string): { lines: string[]; hasTrailingNewline: boolean } {
  if (text.length === 0) {
    return { lines: [], hasTrailingNewline: true };
  }
  const normalized = text.replace(/\r\n/g, '\n');
  const hasTrailingNewline = normalized.endsWith('\n');
  const raw = hasTrailingNewline ? normalized.slice(0, -1) : normalized;
  return { lines: raw.length === 0 ? [''] : raw.split('\n'), hasTrailingNewline };
}

/**
 * 为单个文件生成标准 unified diff 片段（兼容 `git apply` / `patch -p1`）
 */
export function buildUnifiedDiffForFile(path: string, oldText: string, newText: string, contextLines = 3): string {
  if (oldText === newText) return '';

  const oldSplit = splitTextLines(oldText);
  const newSplit = splitTextLines(newText);
  const ops = diffLines(oldSplit.lines, newSplit.lines);

  // 为每条 op 标记旧/新 1-based 行号位置
  interface IndexedOp extends DiffOp {
    oldLine: number;
    newLine: number;
  }
  const indexed: IndexedOp[] = [];
  let oLine = 1;
  let nLine = 1;
  for (const op of ops) {
    indexed.push({ ...op, oldLine: oLine, newLine: nLine });
    if (op.type === 'equal') {
      oLine++;
      nLine++;
    } else if (op.type === 'delete') {
      oLine++;
    } else {
      nLine++;
    }
  }

  // 收集变动区间并合并相邻 hunk
  const changeRanges: Array<{ start: number; end: number }> = [];
  for (let i = 0; i < indexed.length; i++) {
    if (indexed[i].type === 'equal') continue;
    const start = Math.max(0, i - contextLines);
    const end = Math.min(indexed.length, i + contextLines + 1);
    const prev = changeRanges[changeRanges.length - 1];
    if (prev && start <= prev.end) {
      prev.end = Math.max(prev.end, end);
    } else {
      changeRanges.push({ start, end });
    }
  }

  if (changeRanges.length === 0) return '';

  const out: string[] = [
    `diff --git a/${path} b/${path}`,
    `--- a/${path}`,
    `+++ b/${path}`,
  ];

  for (const range of changeRanges) {
    const slice = indexed.slice(range.start, range.end);
    let oldCount = 0;
    let newCount = 0;
    for (const op of slice) {
      if (op.type === 'equal') {
        oldCount++;
        newCount++;
      } else if (op.type === 'delete') {
        oldCount++;
      } else {
        newCount++;
      }
    }
    const first = slice[0];
    const oldStart = oldCount === 0 ? Math.max(0, first.oldLine - 1) : first.oldLine;
    const newStart = newCount === 0 ? Math.max(0, first.newLine - 1) : first.newLine;
    out.push(`@@ -${oldStart},${oldCount} +${newStart},${newCount} @@`);
    for (let k = 0; k < slice.length; k++) {
      const op = slice[k];
      const prefix = op.type === 'equal' ? ' ' : op.type === 'delete' ? '-' : '+';
      out.push(`${prefix}${op.line}`);
      const isLastInAll = range.start + k === indexed.length - 1;
      if (isLastInAll) {
        if (op.type === 'delete' && !oldSplit.hasTrailingNewline) {
          out.push('\\ No newline at end of file');
        } else if (op.type === 'insert' && !newSplit.hasTrailingNewline) {
          out.push('\\ No newline at end of file');
        }
      }
    }
  }

  return `${out.join('\n')}\n`;
}

/**
 * Zephyr / HAL / SDK 生成文件两级只读懒加载文件树与 SDK Override 管理器
 */
export class ZephyrTreeOverlay {
  private board = '';
  private zephyrCommit: string | undefined;
  private upstreamLoadedCommit: string | undefined;

  /** 一级：当前板卡 Tier-2 SDK 实际参编文件（key 为归一化路径） */
  private readonly sdkFiles = new Map<string, SdkFileRecord>();
  /** 二级：上游完整 Zephyr 仓库按需目录索引（仅包含不在一级中的路径） */
  private readonly upstreamNodes = new Map<string, UpstreamNodeRecord>();
  /** 二级文件内容内存缓存 */
  private readonly upstreamFileCache = new Map<string, Uint8Array>();
  /** 上游树列表内存缓存（按 commit） */
  private readonly upstreamTreeMemCache = new Map<string, UpstreamTreeBlobEntry[]>();
  /** 已解锁的 SDK Override 记录（key 为归一化路径） */
  private readonly overrides = new Map<string, OverrideRecord>();
  /** 原始路径别名 -> 归一化路径 */
  private readonly aliasToCanonical = new Map<string, string>();
  /** 目录树快速索引：parentDir ('' 为根) -> Map<childName, 'file' | 'directory'> */
  private readonly dirChildren = new Map<string, Map<string, 'file' | 'directory'>>();

  private readonly defaultIdbCache: ZephyrTreeIdbCacheLike;

  constructor(idbCache?: ZephyrTreeIdbCacheLike) {
    this.defaultIdbCache = idbCache ?? new BrowserZephyrTreeIdbCache();
  }

  public getBoard(): string {
    return this.board;
  }

  public getZephyrCommit(): string | undefined {
    return this.zephyrCommit;
  }

  /**
   * 挂载一级离线 Tier-2 `sdk-sources` 文件表，秒开构建只读目录树。
   */
  public mountSdkSources(
    board: string,
    sdkFiles: Record<string, string | Uint8Array>,
    zephyrCommit?: string
  ): void {
    this.board = board;
    this.zephyrCommit = zephyrCommit?.trim() || undefined;
    this.upstreamLoadedCommit = undefined;

    this.sdkFiles.clear();
    this.upstreamNodes.clear();
    this.aliasToCanonical.clear();
    this.dirChildren.clear();

    for (const [rawPath, rawContent] of Object.entries(sdkFiles)) {
      const canon = normalizeSdkOverlayPath(rawPath);
      // 仅挂载归属 zephyr/、modules/、sdk/generated/ 三棵只读树的条目，避免 workspace/mambo/ 或 sdk/python/ 污染顶层目录
      if (!canon || !this.isOverlayPath(canon)) continue;

      const bytes = cloneBytes(toBytes(rawContent));
      const existing = this.sdkFiles.get(canon);
      if (existing) {
        existing.content = bytes;
        existing.originalPaths.add(rawPath);
        existing.originalPaths.add(normalizePosixPath(rawPath));
      } else {
        this.sdkFiles.set(canon, {
          path: canon,
          content: bytes,
          originalPaths: new Set([rawPath, normalizePosixPath(rawPath)]),
        });
      }

      this.aliasToCanonical.set(rawPath, canon);
      this.aliasToCanonical.set(normalizePosixPath(rawPath), canon);
      this.registerPathInDirIndex(canon);
    }

    // 保留仍存在于新板卡或之前解锁的 override 在目录树中可见
    for (const ovr of this.overrides.values()) {
      this.registerPathInDirIndex(ovr.path);
    }
  }

  /**
   * 按需加载二级完整上游 Zephyr 文件树（按 `zephyrCommit` 缓存至 IndexedDB `mambo-zephyr-tree-v1`）。
   * 离线、无 `zephyrCommit` 或无 IndexedDB 时静默降级为纯一级树。
   */
  public async ensureUpstreamTreeLoaded(
    opts?: UpstreamTreeLoadOptions
  ): Promise<UpstreamTreeLoadResult> {
    const commit = this.zephyrCommit;
    if (!commit) {
      return {
        loaded: false,
        source: 'offline-degraded',
        addedCount: 0,
        totalUpstreamEntries: this.upstreamNodes.size,
      };
    }

    if (this.upstreamLoadedCommit === commit && !opts?.forceReload) {
      return {
        loaded: true,
        source: 'memory',
        addedCount: 0,
        totalUpstreamEntries: this.upstreamNodes.size,
      };
    }

    const cache = opts?.idbCache ?? this.defaultIdbCache;

    // 1. 优先命中内存缓存
    if (!opts?.forceReload) {
      const memTree = this.upstreamTreeMemCache.get(commit);
      if (memTree) {
        const addedCount = this.applyUpstreamTreeEntries(memTree);
        this.upstreamLoadedCommit = commit;
        return {
          loaded: true,
          source: 'memory',
          addedCount,
          totalUpstreamEntries: this.upstreamNodes.size,
        };
      }

      // 2. 查询 IndexedDB `mambo-zephyr-tree-v1`
      try {
        const idbTree = await cache.getTree(commit);
        if (idbTree && idbTree.length > 0) {
          this.upstreamTreeMemCache.set(commit, idbTree);
          const addedCount = this.applyUpstreamTreeEntries(idbTree);
          this.upstreamLoadedCommit = commit;
          return {
            loaded: true,
            source: 'idb',
            addedCount,
            totalUpstreamEntries: this.upstreamNodes.size,
          };
        }
      } catch {
        // 静默忽略 IDB 读取故障
      }
    }

    // 3. 拉取 GitHub Git Trees API
    const fetchFn = opts?.fetchImpl ?? (typeof globalThis.fetch === 'function' ? globalThis.fetch : undefined);
    if (!fetchFn) {
      return {
        loaded: false,
        source: 'offline-degraded',
        addedCount: 0,
        totalUpstreamEntries: this.upstreamNodes.size,
        error: 'fetch unavailable',
      };
    }

    const repo = opts?.repo ?? DEFAULT_ZEPHYR_REPO;
    const apiUrl = `https://api.github.com/repos/${repo}/git/trees/${encodeURIComponent(commit)}?recursive=1`;

    try {
      const resp = await fetchFn(apiUrl, {
        headers: { Accept: 'application/vnd.github+json' },
      });
      if (!resp.ok) {
        return {
          loaded: false,
          source: 'offline-degraded',
          addedCount: 0,
          totalUpstreamEntries: this.upstreamNodes.size,
          error: `HTTP ${resp.status}`,
        };
      }

      const payload = (await resp.json()) as {
        tree?: Array<{ path?: string; type?: string; size?: number; sha?: string }>;
      };
      if (!payload || !Array.isArray(payload.tree)) {
        return {
          loaded: false,
          source: 'offline-degraded',
          addedCount: 0,
          totalUpstreamEntries: this.upstreamNodes.size,
          error: 'invalid tree payload',
        };
      }

      const blobs: UpstreamTreeBlobEntry[] = [];
      for (const item of payload.tree) {
        if (item && item.type === 'blob' && typeof item.path === 'string' && item.path.length > 0) {
          blobs.push({
            path: normalizePosixPath(item.path),
            size: typeof item.size === 'number' ? item.size : 0,
            sha: typeof item.sha === 'string' ? item.sha : undefined,
          });
        }
      }

      this.upstreamTreeMemCache.set(commit, blobs);
      try {
        await cache.putTree(commit, blobs);
      } catch {
        // 静默降级，不阻断内存索引
      }

      const addedCount = this.applyUpstreamTreeEntries(blobs);
      this.upstreamLoadedCommit = commit;
      return {
        loaded: true,
        source: 'network',
        addedCount,
        totalUpstreamEntries: this.upstreamNodes.size,
      };
    } catch (err) {
      return {
        loaded: false,
        source: 'offline-degraded',
        addedCount: 0,
        totalUpstreamEntries: this.upstreamNodes.size,
        error: err instanceof Error ? err.message : String(err),
      };
    }
  }

  /**
   * 按优先级读取文件内容：
   * SDK Override -> 一级内存 `sdkFiles` -> 二级内存/IndexedDB 缓存 -> 懒拉取 GitHub raw 并缓存。
   */
  public async readFile(
    rawPath: string,
    opts?: ReadOverlayFileOptions
  ): Promise<Uint8Array | null> {
    const canon = this.resolveCanonicalPath(rawPath);
    if (!canon) return null;

    // 1. SDK Override 优先
    const ovr = this.overrides.get(canon);
    if (ovr) {
      return cloneBytes(ovr.content);
    }

    // 2. 一级内存 sdkFiles
    const sdk = this.sdkFiles.get(canon);
    if (sdk) {
      return cloneBytes(sdk.content);
    }

    // 3. 二级内存缓存
    const cached = this.upstreamFileCache.get(canon);
    if (cached) {
      return cloneBytes(cached);
    }

    // 4. 二级 IndexedDB 缓存与按需 raw 拉取
    const upstream = this.upstreamNodes.get(canon);
    const commit = this.zephyrCommit;
    if (!upstream || !commit) {
      return null;
    }

    const cache = opts?.idbCache ?? this.defaultIdbCache;
    try {
      const idbBytes = await cache.getFile(commit, upstream.subPath);
      if (idbBytes) {
        this.upstreamFileCache.set(canon, cloneBytes(idbBytes));
        return cloneBytes(idbBytes);
      }
    } catch {
      // 忽略 IDB 故障，继续尝试网络拉取
    }

    const fetchFn = opts?.fetchImpl ?? (typeof globalThis.fetch === 'function' ? globalThis.fetch : undefined);
    if (!fetchFn) {
      return null;
    }

    const repo = opts?.repo ?? DEFAULT_ZEPHYR_REPO;
    const rawUrl = `https://raw.githubusercontent.com/${repo}/${encodeURIComponent(commit)}/${upstream.subPath}`;
    try {
      const resp = await fetchFn(rawUrl);
      if (!resp.ok) return null;
      let bytes: Uint8Array;
      if (typeof resp.arrayBuffer === 'function') {
        bytes = new Uint8Array(await resp.arrayBuffer());
      } else {
        bytes = toBytes(await resp.text());
      }
      this.upstreamFileCache.set(canon, cloneBytes(bytes));
      try {
        await cache.putFile(commit, upstream.subPath, bytes);
      } catch {
        // 静默忽略缓存写入失败
      }
      return bytes;
    } catch {
      return null;
    }
  }

  /** 读取文本内容的便捷封装 */
  public async readText(rawPath: string, opts?: ReadOverlayFileOptions): Promise<string | null> {
    const bytes = await this.readFile(rawPath, opts);
    return bytes ? toText(bytes) : null;
  }

  /** 判断路径是否属于 Zephyr / Modules / SDK Generated 覆盖层命名空间 */
  public isOverlayPath(rawPath: string): boolean {
    if (!rawPath) return false;
    if (this.aliasToCanonical.has(rawPath) || this.aliasToCanonical.has(normalizePosixPath(rawPath))) {
      return true;
    }
    const canon = normalizeSdkOverlayPath(rawPath);
    if (!canon) return false;
    return (
      canon === 'zephyr' ||
      canon.startsWith('zephyr/') ||
      canon === 'modules' ||
      canon.startsWith('modules/') ||
      canon === 'sdk' ||
      canon === 'sdk/generated' ||
      canon.startsWith('sdk/generated/')
    );
  }

  /** 查询文件或目录元信息 */
  public stat(rawPath: string): OverlayStat | null {
    const canon = this.resolveCanonicalPath(rawPath);

    if (canon === '') {
      if (this.dirChildren.size === 0) return null;
      return {
        type: 'directory',
        path: '',
        size: 0,
        readonly: true,
      };
    }

    const ovr = this.overrides.get(canon);
    if (ovr) {
      return {
        type: 'file',
        path: canon,
        size: ovr.content.byteLength,
        readonly: false,
        tier: ovr.tier,
        overridden: true,
      };
    }

    const sdk = this.sdkFiles.get(canon);
    if (sdk) {
      return {
        type: 'file',
        path: canon,
        size: sdk.content.byteLength,
        readonly: true,
        tier: 'sdk',
        overridden: false,
      };
    }

    const upstream = this.upstreamNodes.get(canon);
    if (upstream) {
      const memBytes = this.upstreamFileCache.get(canon);
      return {
        type: 'file',
        path: canon,
        size: memBytes ? memBytes.byteLength : upstream.size,
        readonly: true,
        tier: 'upstream',
        overridden: false,
      };
    }

    if (this.dirChildren.has(canon)) {
      return {
        type: 'directory',
        path: canon,
        size: 0,
        readonly: true,
      };
    }

    return null;
  }

  /** 列出指定目录的直接子项（目录优先、字典序） */
  public readDirectory(dirPath: string): OverlayDirEntry[] {
    const canon = this.resolveCanonicalPath(dirPath);
    const children = this.dirChildren.get(canon);
    if (!children) return [];

    const out: OverlayDirEntry[] = [];
    for (const [name, type] of children.entries()) {
      const childPath = canon ? `${canon}/${name}` : name;
      if (type === 'directory') {
        out.push({ name, path: childPath, type: 'directory' });
      } else {
        const tier = this.getFileTier(childPath);
        out.push({
          name,
          path: childPath,
          type: 'file',
          tier,
          decoration: this.getDecoration(childPath),
        });
      }
    }

    out.sort((a, b) => {
      if (a.type !== b.type) return a.type === 'directory' ? -1 : 1;
      return a.name.localeCompare(b.name);
    });
    return out;
  }

  /** 获取文件教学角标：`OVR`（已解锁覆写）> `SDK`（当前板卡参编）> `RO`（上游只读） */
  public getDecoration(rawPath: string): OverlayDecoration | undefined {
    const canon = this.resolveCanonicalPath(rawPath);
    if (!canon) return undefined;
    if (this.overrides.has(canon)) return 'OVR';
    if (this.sdkFiles.has(canon)) return 'SDK';
    if (this.upstreamNodes.has(canon)) return 'RO';
    return undefined;
  }

  /** 列出当前已装载的全部文件路径（一级 + 二级 + 新增 override），按字典序排列 */
  public listAllLoadedPaths(): string[] {
    const set = new Set<string>();
    for (const p of this.sdkFiles.keys()) set.add(p);
    for (const p of this.upstreamNodes.keys()) set.add(p);
    for (const p of this.overrides.keys()) set.add(p);
    return Array.from(set).sort((a, b) => a.localeCompare(b));
  }

  // ==================== SDK Override 闭环 ====================

  public isOverrideUnlocked(rawPath: string): boolean {
    const canon = this.resolveCanonicalPath(rawPath);
    return Boolean(canon && this.overrides.has(canon));
  }

  /**
   * 显式解锁只读 SDK/上游文件以允许覆写修改，记录原始基线内容用于生成 `.patch`。
   */
  public unlockOverride(rawPath: string, initialContent?: string | Uint8Array): void {
    const canon = this.resolveCanonicalPath(rawPath);
    if (!canon) {
      throw new Error(`Invalid overlay path: "${rawPath}"`);
    }

    const existing = this.overrides.get(canon);
    if (existing) {
      if (initialContent !== undefined) {
        existing.content = cloneBytes(toBytes(initialContent));
      }
      return;
    }

    const sdk = this.sdkFiles.get(canon);
    const cachedUpstream = this.upstreamFileCache.get(canon);
    const tier: OverlayTier = sdk ? 'sdk' : this.upstreamNodes.has(canon) ? 'upstream' : 'sdk';

    const originalPaths = new Set<string>();
    if (sdk) {
      for (const orig of sdk.originalPaths) originalPaths.add(orig);
    }
    originalPaths.add(rawPath);
    originalPaths.add(normalizePosixPath(rawPath));

    const baseContent = sdk
      ? cloneBytes(sdk.content)
      : cachedUpstream
        ? cloneBytes(cachedUpstream)
        : initialContent !== undefined
          ? cloneBytes(toBytes(initialContent))
          : new Uint8Array(0);

    const content =
      initialContent !== undefined ? cloneBytes(toBytes(initialContent)) : cloneBytes(baseContent);

    this.overrides.set(canon, {
      path: canon,
      tier,
      baseContent,
      content,
      originalPaths,
    });
    this.registerPathInDirIndex(canon);
  }

  /**
   * 向已解锁的 SDK 文件写入覆写内容；未解锁时拒绝写入以保障只读隔离门禁。
   */
  public writeOverride(rawPath: string, content: string | Uint8Array): void {
    const canon = this.resolveCanonicalPath(rawPath);
    const rec = canon ? this.overrides.get(canon) : undefined;
    if (!rec) {
      throw new Error(`Overlay file "${rawPath}" is read-only; call unlockOverride() before writing.`);
    }
    rec.content = cloneBytes(toBytes(content));
  }

  /**
   * 还原指定文件的 SDK Override，恢复只读状态。
   */
  public revertOverride(rawPath: string): boolean {
    const canon = this.resolveCanonicalPath(rawPath);
    if (!canon) return false;
    const existed = this.overrides.delete(canon);
    if (existed && !this.sdkFiles.has(canon) && !this.upstreamNodes.has(canon)) {
      this.rebuildDirIndex();
    }
    return existed;
  }

  /** 列出当前所有 SDK Override 条目 */
  public listOverrides(): OverlayOverrideEntry[] {
    const out: OverlayOverrideEntry[] = [];
    for (const rec of this.overrides.values()) {
      out.push({
        path: rec.path,
        originalPaths: Array.from(rec.originalPaths).sort(),
        tier: rec.tier,
        byteLength: rec.content.byteLength,
        modified: !bytesEqual(rec.baseContent, rec.content),
      });
    }
    out.sort((a, b) => a.path.localeCompare(b.path));
    return out;
  }

  /**
   * 输出与 `compiler-pipeline.ts` 兼容的 `sdkOverrides` 映射表：
   * 同时包含原始路径键、归一化路径键以及带 `sdk/` 或 `build/zephyr/...` 前缀的双键，
   * 保证无论板卡 manifest 采用何种路径风格都能 100% 透明覆写命中。
   */
  public getSdkOverridesMap(): Record<string, string | Uint8Array> {
    const map: Record<string, string | Uint8Array> = {};
    for (const rec of this.overrides.values()) {
      const keys = new Set<string>();
      keys.add(rec.path);

      for (const orig of rec.originalPaths) {
        if (orig) keys.add(orig);
        const normOrig = normalizePosixPath(orig);
        if (normOrig) keys.add(normOrig);
      }

      // 自动补齐带前缀/去前缀双键
      if (rec.path.startsWith('zephyr/') || rec.path.startsWith('modules/')) {
        keys.add(`sdk/${rec.path}`);
      } else if (rec.path === 'sdk/generated/.config') {
        keys.add('build/zephyr/.config');
        keys.add('sdk/build/zephyr/.config');
      } else if (rec.path === 'sdk/generated/zephyr.dts') {
        keys.add('build/zephyr/zephyr.dts');
        keys.add('sdk/build/zephyr/zephyr.dts');
      } else if (rec.path.startsWith('sdk/generated/')) {
        const sub = rec.path.slice('sdk/generated/'.length);
        keys.add(`build/zephyr/include/generated/${sub}`);
        keys.add(`sdk/build/zephyr/include/generated/${sub}`);
      }

      for (const key of keys) {
        map[key] = cloneBytes(rec.content);
      }
    }
    return map;
  }

  /**
   * 导出所有已修改 SDK Override 的标准 unified diff `.patch`，与 Mambo 主仓 PR 严格隔离。
   */
  public exportOverridesPatch(): string {
    const entries = Array.from(this.overrides.values()).sort((a, b) => a.path.localeCompare(b.path));
    const patches: string[] = [];
    for (const rec of entries) {
      if (bytesEqual(rec.baseContent, rec.content)) continue;
      const oldText = toText(rec.baseContent);
      const newText = toText(rec.content);
      const diff = buildUnifiedDiffForFile(rec.path, oldText, newText);
      if (diff) patches.push(diff);
    }
    return patches.join('');
  }

  // ==================== 内部辅助 ====================

  private resolveCanonicalPath(rawPath: string): string {
    if (!rawPath || rawPath === '/' || rawPath === '.') return '';
    const direct = this.aliasToCanonical.get(rawPath);
    if (direct !== undefined) return direct;
    const normRaw = normalizePosixPath(rawPath);
    const aliased = this.aliasToCanonical.get(normRaw);
    if (aliased !== undefined) return aliased;
    return normalizeSdkOverlayPath(rawPath);
  }

  private getFileTier(canonPath: string): OverlayTier | undefined {
    if (this.sdkFiles.has(canonPath)) return 'sdk';
    if (this.upstreamNodes.has(canonPath)) return 'upstream';
    const ovr = this.overrides.get(canonPath);
    return ovr?.tier;
  }

  private applyUpstreamTreeEntries(blobs: readonly UpstreamTreeBlobEntry[]): number {
    let added = 0;
    for (const blob of blobs) {
      const subPath = normalizePosixPath(blob.path);
      if (!subPath) continue;
      const overlayPath = `zephyr/${subPath}`;
      if (this.sdkFiles.has(overlayPath)) {
        // 一级 Tier-2 SDK 优先，不覆盖其 'sdk' 标签
        continue;
      }
      if (!this.upstreamNodes.has(overlayPath)) {
        this.upstreamNodes.set(overlayPath, {
          path: overlayPath,
          subPath,
          size: blob.size ?? 0,
        });
        this.registerPathInDirIndex(overlayPath);
        added++;
      }
    }
    return added;
  }

  private registerPathInDirIndex(filePath: string): void {
    const parts = filePath.split('/').filter(Boolean);
    if (parts.length === 0) return;

    let parent = '';
    for (let i = 0; i < parts.length; i++) {
      const seg = parts[i];
      const isLast = i === parts.length - 1;
      let map = this.dirChildren.get(parent);
      if (!map) {
        map = new Map<string, 'file' | 'directory'>();
        this.dirChildren.set(parent, map);
      }
      const existingKind = map.get(seg);
      if (!isLast) {
        map.set(seg, 'directory');
        const nextParent = parent ? `${parent}/${seg}` : seg;
        if (!this.dirChildren.has(nextParent)) {
          this.dirChildren.set(nextParent, new Map());
        }
        parent = nextParent;
      } else if (existingKind !== 'directory') {
        map.set(seg, 'file');
      }
    }
  }

  private rebuildDirIndex(): void {
    this.dirChildren.clear();
    for (const p of this.sdkFiles.keys()) this.registerPathInDirIndex(p);
    for (const p of this.upstreamNodes.keys()) this.registerPathInDirIndex(p);
    for (const p of this.overrides.keys()) this.registerPathInDirIndex(p);
  }
}
