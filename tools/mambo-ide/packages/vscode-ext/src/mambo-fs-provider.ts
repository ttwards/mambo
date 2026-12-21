// SPDX-License-Identifier: Apache-2.0

import * as vscode from 'vscode';
import type { DeepLinkParams, SupportedBoardId } from './types';

export const MAMBO_FS_SCHEME = 'mambo-fs';

const IDB_NAME = 'mambo-fs-v4';
const IDB_STORE = 'files';

interface StoredFileRecord {
  path: string;
  content: Uint8Array;
  baseContent?: Uint8Array;
  baseSha: string;
  isDirty: boolean;
  mtime: number;
  ctime: number;
  deleted?: boolean;
}

export interface SearchMatch {
  path: string;
  line: number;
  column: number;
  preview: string;
}

export interface SeedSyncReport {
  updated: string[];
  added: string[];
  skippedDirty: string[];
  conflicts: Array<{ path: string; baseSha: string; seedSha: string }>;
}

export interface WorkspaceTreeNode {
  path: string;
  name: string;
  type: 'file' | 'directory';
  size?: number;
  dirty?: boolean;
  children?: WorkspaceTreeNode[];
}

export interface PatchApplyResult {
  appliedFiles: string[];
  rejectedHunks: Array<{ file: string; reason: string }>;
}

interface SeedPayload {
  version?: string;
  files: Record<string, string | { content: string; sha?: string; encoding?: 'utf8' | 'base64' }>;
}

// 浏览器 File System Access API 最小声明，避免依赖非标准 lib
interface FileSystemHandleLike {
  kind: 'file' | 'directory';
  name: string;
}

interface FileSystemFileHandleLike extends FileSystemHandleLike {
  kind: 'file';
  getFile(): Promise<File>;
  createWritable(): Promise<{ write(data: Uint8Array | string): Promise<void>; close(): Promise<void> }>;
}

interface FileSystemDirectoryHandleLike extends FileSystemHandleLike {
  kind: 'directory';
  entries(): AsyncIterableIterator<[string, FileSystemHandleLike]>;
  getFileHandle(name: string, options?: { create?: boolean }): Promise<FileSystemFileHandleLike>;
  getDirectoryHandle(name: string, options?: { create?: boolean }): Promise<FileSystemDirectoryHandleLike>;
  removeEntry(name: string, options?: { recursive?: boolean }): Promise<void>;
}

const textEncoder = new TextEncoder();
const textDecoder = new TextDecoder();

export function normalizeMamboPath(rawPath: string): string {
  const cleaned = rawPath
    .replace(/\\/g, '/')
    .replace(/^mambo-fs:\/\/[^/]*/i, '')
    .replace(/^mambo-fs:/i, '')
    .replace(/^\/+/, '')
    .replace(/\/+/g, '/');
  const parts: string[] = [];
  for (const part of cleaned.split('/')) {
    if (!part || part === '.') continue;
    if (part === '..') {
      parts.pop();
    } else {
      parts.push(part);
    }
  }
  // Map workspace root URI `mambo-fs:/mambo` (and `/mambo/...`) seamlessly to the seeded repo root `""`.
  if (parts.length > 0 && parts[0] === 'mambo') {
    parts.shift();
  }
  return parts.join('/');
}

/**
 * 解析 URL 深链接参数：?app=...&board=...&repo=...&ref=...
 */
export function parseDeepLinkParams(search?: string): DeepLinkParams {
  const raw =
    search !== undefined
      ? search
      : typeof globalThis.location !== 'undefined'
        ? globalThis.location.search
        : '';
  if (!raw) return {};
  const params = new URLSearchParams(raw.startsWith('?') ? raw.slice(1) : raw);
  const result: DeepLinkParams = {};

  const app = params.get('app')?.trim();
  if (app) result.app = normalizeMamboPath(app);

  const board = params.get('board')?.trim();
  if (board === 'robomaster_board_c' || board === 'dm_mc02' || board === 'robomaster_board_a') {
    result.board = board as SupportedBoardId;
  }

  const repo = params.get('repo')?.trim();
  if (repo) result.repo = repo;

  const ref = params.get('ref')?.trim();
  if (ref) result.ref = ref;

  return result;
}

async function computeSha256Hex(bytes: Uint8Array): Promise<string> {
  const subtle = globalThis.crypto?.subtle;
  if (subtle) {
    const digest = await subtle.digest('SHA-256', bytes as BufferSource);
    return Array.from(new Uint8Array(digest), (b) => b.toString(16).padStart(2, '0')).join('');
  }
  // 轻量确定性回退（仅当运行环境无 WebCrypto 时使用）
  let h1 = 0xdeadbeef ^ bytes.byteLength;
  let h2 = 0x41c6ce57 ^ bytes.byteLength;
  for (let i = 0; i < bytes.byteLength; i++) {
    const ch = bytes[i];
    h1 = Math.imul(h1 ^ ch, 2654435761);
    h2 = Math.imul(h2 ^ ch, 1597334677);
  }
  h1 = (Math.imul(h1 ^ (h1 >>> 16), 2246822507) ^ Math.imul(h2 ^ (h2 >>> 13), 3266489909)) >>> 0;
  h2 = (Math.imul(h2 ^ (h2 >>> 16), 2246822507) ^ Math.imul(h1 ^ (h1 >>> 13), 3266489909)) >>> 0;
  return `${h1.toString(16).padStart(8, '0')}${h2.toString(16).padStart(8, '0')}`;
}

function bytesEqual(a: Uint8Array, b: Uint8Array): boolean {
  if (a.byteLength !== b.byteLength) return false;
  for (let i = 0; i < a.byteLength; i++) {
    if (a[i] !== b[i]) return false;
  }
  return true;
}

/**
 * 构建输出、临时目录与二进制编译产物不计入 Git 脏文件，避免污染 git status / PR diff。
 */
function isTransientWorkspacePath(rawPath: string): boolean {
  const p = normalizeMamboPath(rawPath);
  if (
    p === 'build' ||
    p.startsWith('build/') ||
    p === 'tmp' ||
    p.startsWith('tmp/') ||
    p === 'sdk' ||
    p.startsWith('sdk/') ||
    p.includes('/__pycache__/') ||
    p.startsWith('__pycache__/')
  ) {
    return true;
  }
  return /\.(?:elf|bin|hex|o|a|map|d|pyc)$/i.test(p);
}

function decodeBase64(b64: string): Uint8Array {
  const bin = globalThis.atob(b64);
  const out = new Uint8Array(bin.length);
  for (let i = 0; i < bin.length; i++) out[i] = bin.charCodeAt(i);
  return out;
}

async function gunzipToString(buffer: ArrayBuffer): Promise<string> {
  if (typeof DecompressionStream !== 'undefined') {
    const stream = new Blob([buffer]).stream().pipeThrough(new DecompressionStream('gzip'));
    return new Response(stream).text();
  }
  // 无 DecompressionStream 环境尝试直接按 UTF-8 JSON 解析
  return textDecoder.decode(new Uint8Array(buffer));
}

function computeLineDiff(filePath: string, oldText: string, newText: string): string {
  const oldLines = oldText.length === 0 ? [] : oldText.split('\n');
  const newLines = newText.length === 0 ? [] : newText.split('\n');

  let prefix = 0;
  while (
    prefix < oldLines.length &&
    prefix < newLines.length &&
    oldLines[prefix] === newLines[prefix]
  ) {
    prefix++;
  }

  let suffix = 0;
  while (
    suffix < oldLines.length - prefix &&
    suffix < newLines.length - prefix &&
    oldLines[oldLines.length - 1 - suffix] === newLines[newLines.length - 1 - suffix]
  ) {
    suffix++;
  }

  if (prefix === oldLines.length && prefix === newLines.length) {
    return '';
  }

  const ctx = 3;
  const hunkOldStart = Math.max(0, prefix - ctx);
  const hunkNewStart = Math.max(0, prefix - ctx);
  const oldEnd = Math.min(oldLines.length, oldLines.length - suffix + ctx);
  const newEnd = Math.min(newLines.length, newLines.length - suffix + ctx);

  const body: string[] = [];
  for (let i = hunkOldStart; i < prefix; i++) body.push(` ${oldLines[i]}`);
  for (let i = prefix; i < oldLines.length - suffix; i++) body.push(`-${oldLines[i]}`);
  for (let i = prefix; i < newLines.length - suffix; i++) body.push(`+${newLines[i]}`);
  for (let i = oldLines.length - suffix; i < oldEnd; i++) body.push(` ${oldLines[i]}`);

  const oldCount = oldEnd - hunkOldStart;
  const newCount = newEnd - hunkNewStart;
  const oldHeaderStart = oldCount === 0 ? 0 : hunkOldStart + 1;
  const newHeaderStart = newCount === 0 ? 0 : hunkNewStart + 1;

  return [
    `--- a/${filePath}`,
    `+++ b/${filePath}`,
    `@@ -${oldHeaderStart},${oldCount} +${newHeaderStart},${newCount} @@`,
    ...body,
  ].join('\n');
}

interface ParsedHunk {
  oldStart: number;
  oldCount: number;
  newStart: number;
  newCount: number;
  lines: string[];
}

interface ParsedFilePatch {
  oldPath: string;
  newPath: string;
  hunks: ParsedHunk[];
}

function parseUnifiedDiff(patchText: string): ParsedFilePatch[] {
  const lines = patchText.replace(/\r\n/g, '\n').split('\n');
  const patches: ParsedFilePatch[] = [];
  let current: ParsedFilePatch | null = null;
  let currentHunk: ParsedHunk | null = null;

  for (let i = 0; i < lines.length; i++) {
    const line = lines[i];
    if (line.startsWith('--- ')) {
      current = {
        oldPath: line.slice(4).trim().replace(/^a\//, ''),
        newPath: '',
        hunks: [],
      };
      currentHunk = null;
      continue;
    }
    if (line.startsWith('+++ ') && current) {
      current.newPath = line.slice(4).trim().replace(/^b\//, '');
      patches.push(current);
      currentHunk = null;
      continue;
    }
    const hunkMatch = line.match(/^@@ -(\d+)(?:,(\d+))? \+(\d+)(?:,(\d+))? @@/);
    if (hunkMatch && current) {
      currentHunk = {
        oldStart: Number(hunkMatch[1]),
        oldCount: hunkMatch[2] !== undefined ? Number(hunkMatch[2]) : 1,
        newStart: Number(hunkMatch[3]),
        newCount: hunkMatch[4] !== undefined ? Number(hunkMatch[4]) : 1,
        lines: [],
      };
      current.hunks.push(currentHunk);
      continue;
    }
    if (
      currentHunk &&
      (line.startsWith(' ') || line.startsWith('+') || line.startsWith('-') || line.startsWith('\\'))
    ) {
      if (!line.startsWith('\\')) {
        currentHunk.lines.push(line);
      }
    }
  }
  return patches;
}

/**
 * Mambo 虚拟文件系统提供者（`mambo-fs:`）。
 * - IndexedDB 持久化（无 IndexedDB 时自动回退内存 Map）
 * - 首开挂载同源 `workspace-seed.json.gz`
 * - 上游更新脏文件保护（baseSha + isDirty）
 * - Chrome/Edge `showDirectoryPicker()` 直接挂载本地真实文件夹
 * - 双向 unified diff 与内存级正则 grep
 */
export class MamboFsProvider implements vscode.FileSystemProvider {
  private readonly _onDidChangeFile = new vscode.EventEmitter<vscode.FileChangeEvent[]>();
  readonly onDidChangeFile = this._onDidChangeFile.event;

  private readonly files = new Map<string, StoredFileRecord>();
  private readonly dirs = new Set<string>(['']);
  private db: IDBDatabase | null = null;
  private mode: 'memory' | 'indexeddb' | 'local-folder' = 'memory';
  private localRootHandle: FileSystemDirectoryHandleLike | null = null;
  private initialized = false;

  getWorkspaceMode(): 'memory' | 'indexeddb' | 'local-folder' {
    return this.mode;
  }

  async initialize(seedUrl = './workspace-seed.json.gz'): Promise<void> {
    if (this.initialized) return;
    this.initialized = true;

    await this.openIndexedDb();
    if (this.db) {
      this.mode = 'indexeddb';
      await this.loadFromIndexedDb();
    }

    // 首开自动挂载同源 workspace-seed.json.gz；已有缓存则走脏文件保护增量同步
    if (typeof globalThis.fetch === 'function') {
      try {
        await this.syncUpstreamSeed(seedUrl);
      } catch {
        // 离线或无 seed 文件时保持空/缓存工作区不崩溃
      }
    }
  }

  private async openIndexedDb(): Promise<void> {
    if (typeof indexedDB === 'undefined') return;
    try {
      this.db = await new Promise<IDBDatabase>((resolve, reject) => {
        const req = indexedDB.open(IDB_NAME, 1);
        req.onupgradeneeded = () => {
          const db = req.result;
          if (!db.objectStoreNames.contains(IDB_STORE)) {
            db.createObjectStore(IDB_STORE, { keyPath: 'path' });
          }
        };
        req.onsuccess = () => resolve(req.result);
        req.onerror = () => reject(req.error ?? new Error('Failed to open IndexedDB'));
      });
    } catch {
      this.db = null;
    }
  }

  private async loadFromIndexedDb(): Promise<void> {
    if (!this.db) return;
    const records = await new Promise<StoredFileRecord[]>((resolve, reject) => {
      const tx = this.db!.transaction(IDB_STORE, 'readonly');
      const store = tx.objectStore(IDB_STORE);
      const req = store.getAll();
      req.onsuccess = () => resolve((req.result as StoredFileRecord[]) ?? []);
      req.onerror = () => reject(req.error ?? new Error('IndexedDB read error'));
    });

    for (const rec of records) {
      const normalized = normalizeMamboPath(rec.path);
      if (!normalized) continue;
      this.files.set(normalized, {
        ...rec,
        path: normalized,
        content: rec.content instanceof Uint8Array ? rec.content : new Uint8Array(rec.content),
        baseContent: rec.baseContent
          ? rec.baseContent instanceof Uint8Array
            ? rec.baseContent
            : new Uint8Array(rec.baseContent)
          : undefined,
      });
      if (!rec.deleted) {
        this.registerParentDirs(normalized);
      }
    }
  }

  private async persistRecord(record: StoredFileRecord): Promise<void> {
    if (!this.db) return;
    await new Promise<void>((resolve, reject) => {
      const tx = this.db!.transaction(IDB_STORE, 'readwrite');
      tx.objectStore(IDB_STORE).put(record);
      tx.oncomplete = () => resolve();
      tx.onerror = () => reject(tx.error ?? new Error('IndexedDB write error'));
    });
  }

  private async deletePersistedRecord(path: string): Promise<void> {
    if (!this.db) return;
    await new Promise<void>((resolve, reject) => {
      const tx = this.db!.transaction(IDB_STORE, 'readwrite');
      tx.objectStore(IDB_STORE).delete(path);
      tx.oncomplete = () => resolve();
      tx.onerror = () => reject(tx.error ?? new Error('IndexedDB delete error'));
    });
  }

  /**
   * 同步上游 workspace-seed.json.gz，严格执行脏文件保护（baseSha + isDirty）
   */
  async syncUpstreamSeed(seedUrl: string): Promise<SeedSyncReport> {
    const resp = await fetch(seedUrl);
    if (!resp.ok) {
      throw new Error(`Seed fetch failed: HTTP ${resp.status}`);
    }
    const buf = await resp.arrayBuffer();
    const jsonText = seedUrl.endsWith('.gz') ? await gunzipToString(buf) : textDecoder.decode(buf);
    const payload = JSON.parse(jsonText) as SeedPayload;
    return this.applySeedEntries(payload.files ?? {});
  }

  async applySeedEntries(
    entries: Record<string, string | { content: string; sha?: string; encoding?: 'utf8' | 'base64' }>
  ): Promise<SeedSyncReport> {
    const report: SeedSyncReport = { updated: [], added: [], skippedDirty: [], conflicts: [] };
    const events: vscode.FileChangeEvent[] = [];
    const now = Date.now();

    for (const [rawPath, rawEntry] of Object.entries(entries)) {
      const path = normalizeMamboPath(rawPath);
      if (!path) continue;

      const contentBytes =
        typeof rawEntry === 'string'
          ? textEncoder.encode(rawEntry)
          : rawEntry.encoding === 'base64'
            ? decodeBase64(rawEntry.content)
            : textEncoder.encode(rawEntry.content);
      const seedSha =
        typeof rawEntry === 'object' && rawEntry.sha
          ? rawEntry.sha
          : await computeSha256Hex(contentBytes);

      const existing = this.files.get(path);
      if (!existing) {
        const rec: StoredFileRecord = {
          path,
          content: contentBytes,
          baseContent: contentBytes.slice(),
          baseSha: seedSha,
          isDirty: false,
          mtime: now,
          ctime: now,
        };
        this.files.set(path, rec);
        this.registerParentDirs(path);
        await this.persistRecord(rec);
        report.added.push(path);
        events.push({ type: vscode.FileChangeType.Created, uri: this.toUri(path) });
        continue;
      }

      if (existing.isDirty) {
        report.skippedDirty.push(path);
        if (existing.baseSha !== seedSha) {
          report.conflicts.push({ path, baseSha: existing.baseSha, seedSha });
        }
        continue;
      }

      if (existing.baseSha !== seedSha) {
        const rec: StoredFileRecord = {
          path,
          content: contentBytes,
          baseContent: contentBytes.slice(),
          baseSha: seedSha,
          isDirty: false,
          mtime: now,
          ctime: existing.ctime,
        };
        this.files.set(path, rec);
        this.registerParentDirs(path);
        await this.persistRecord(rec);
        report.updated.push(path);
        events.push({ type: vscode.FileChangeType.Changed, uri: this.toUri(path) });
      }
    }

    if (events.length > 0) {
      this._onDidChangeFile.fire(events);
    }
    return report;
  }

  /**
   * Chrome/Edge File System Access API：直接挂载本地真实磁盘文件夹。
   * - 若根目录为完整 Mambo/West 仓（含 `drivers/` 与 `boards/`），挂载到根 `/`；
   * - 若根目录为独立兵种仓（含 `CMakeLists.txt` 但无 `drivers/`），默认无损挂载到 `apps/<dirName>`，保留底层 SDK 参考树。
   */
  async mountLocalDirectory(options?: {
    mountInto?: string;
  }): Promise<{ mounted: boolean; name?: string; fileCount: number; mountPrefix: string; detectedApp?: string }> {
    const picker = (globalThis as unknown as {
      showDirectoryPicker?: (opts?: { mode?: 'read' | 'readwrite' }) => Promise<FileSystemDirectoryHandleLike>;
    }).showDirectoryPicker;
    let rootHandle: FileSystemDirectoryHandleLike;
    if (typeof picker === 'function') {
      rootHandle = await picker({ mode: 'readwrite' });
    } else if (typeof BroadcastChannel === 'function') {
      const id = `dir-${Date.now()}-${Math.random().toString(36).slice(2, 8)}`;
      rootHandle = await new Promise<FileSystemDirectoryHandleLike>((resolve, reject) => {
        const ch = new BroadcastChannel('mambo-hw-bridge');
        const timer = setTimeout(() => {
          ch.close();
          reject(new Error('等待选择本地目录超时，请在页面顶部提示条点击“选择本地文件夹”后重试。'));
        }, 60000);
        ch.onmessage = (ev: MessageEvent<Record<string, unknown>>) => {
          const msg = ev.data;
          if (!msg || msg.id !== id || msg.type !== 'fs.pickedDirectory') return;
          clearTimeout(timer);
          ch.close();
          if (msg.ok && msg.handle) {
            resolve(msg.handle as FileSystemDirectoryHandleLike);
          } else {
            reject(new Error(String(msg.error || '已取消选择本地文件夹')));
          }
        };
        ch.postMessage({ type: 'fs.pickDirectory', id });
      });
    } else {
      throw new Error('当前宿主环境不支持 showDirectoryPicker()，请使用桌面版 Chrome/Edge 浏览器或直接在 VS Code 桌面端打开目录。');
    }
    this.localRootHandle = rootHandle;

    // 探测根目录形态
    let hasRootCMake = false;
    let hasRootDrivers = false;
    let hasRootBoards = false;
    for await (const [name, handle] of rootHandle.entries()) {
      if (handle.kind === 'file' && name === 'CMakeLists.txt') hasRootCMake = true;
      if (handle.kind === 'directory' && name === 'drivers') hasRootDrivers = true;
      if (handle.kind === 'directory' && name === 'boards') hasRootBoards = true;
    }

    const isStandaloneApp = hasRootCMake && !hasRootDrivers && !hasRootBoards;
    const mountPrefix =
      options?.mountInto !== undefined
        ? normalizeMamboPath(options.mountInto)
        : isStandaloneApp
          ? `apps/${rootHandle.name.replace(/[^A-Za-z0-9._-]/g, '_')}`
          : '';

    this.mode = 'local-folder';
    if (!mountPrefix) {
      this.files.clear();
      this.dirs.clear();
      this.dirs.add('');
    } else {
      const prefixWithSlash = `${mountPrefix}/`;
      for (const p of Array.from(this.files.keys())) {
        if (p.startsWith(prefixWithSlash)) this.files.delete(p);
      }
      this.registerParentDirs(`${mountPrefix}/placeholder`);
      this.dirs.add(mountPrefix);
    }

    let fileCount = 0;
    const events: vscode.FileChangeEvent[] = [];
    const walk = async (dirHandle: FileSystemDirectoryHandleLike, prefix: string): Promise<void> => {
      for await (const [name, handle] of dirHandle.entries()) {
        if (name === '.git' || name === 'node_modules' || name === 'build') continue;
        const rel = prefix ? `${prefix}/${name}` : name;
        if (handle.kind === 'directory') {
          this.dirs.add(rel);
          await walk(handle as FileSystemDirectoryHandleLike, rel);
        } else {
          const file = await (handle as FileSystemFileHandleLike).getFile();
          const bytes = new Uint8Array(await file.arrayBuffer());
          const sha = await computeSha256Hex(bytes);
          this.files.set(rel, {
            path: rel,
            content: bytes,
            baseContent: bytes.slice(),
            baseSha: sha,
            isDirty: false,
            mtime: file.lastModified || Date.now(),
            ctime: file.lastModified || Date.now(),
          });
          fileCount++;
          events.push({ type: vscode.FileChangeType.Created, uri: this.toUri(rel) });
        }
      }
    };

    await walk(rootHandle, mountPrefix);
    if (events.length > 0) this._onDidChangeFile.fire(events);
    const detectedApp = isStandaloneApp ? mountPrefix || '.' : undefined;
    return { mounted: true, name: rootHandle.name, fileCount, mountPrefix, detectedApp };
  }

  /**
   * 写入只读参考文件（如 `/sdk/python/...`），不标记 `isDirty`，避免污染 git status / PR diff。
   */
  async writeReadonlyReferenceFiles(entries: Record<string, string | Uint8Array>): Promise<number> {
    const events: vscode.FileChangeEvent[] = [];
    const now = Date.now();
    let count = 0;
    for (const [rawPath, data] of Object.entries(entries)) {
      const path = normalizeMamboPath(rawPath);
      if (!path) continue;
      const existing = this.files.get(path);
      if (existing && existing.isDirty) continue;
      const bytes = typeof data === 'string' ? textEncoder.encode(data) : data.slice();
      const sha = await computeSha256Hex(bytes);
      if (existing && existing.baseSha === sha && !existing.deleted) continue;
      const rec: StoredFileRecord = {
        path,
        content: bytes,
        baseContent: bytes.slice(),
        baseSha: sha,
        isDirty: false,
        mtime: now,
        ctime: existing?.ctime ?? now,
        deleted: false,
      };
      this.files.set(path, rec);
      this.registerParentDirs(path);
      events.push({
        type: existing ? vscode.FileChangeType.Changed : vscode.FileChangeType.Created,
        uri: this.toUri(path),
      });
      count++;
    }
    if (events.length > 0) {
      this._onDidChangeFile.fire(events);
    }
    return count;
  }

  private async writeThroughLocalDisk(path: string, bytes: Uint8Array): Promise<void> {
    if (!this.localRootHandle) return;
    const parts = normalizeMamboPath(path).split('/').filter(Boolean);
    if (parts.length === 0) return;
    const fileName = parts.pop()!;
    let dir = this.localRootHandle;
    for (const seg of parts) {
      dir = await dir.getDirectoryHandle(seg, { create: true });
    }
    const fh = await dir.getFileHandle(fileName, { create: true });
    const writable = await fh.createWritable();
    await writable.write(bytes);
    await writable.close();
  }

  private async deleteThroughLocalDisk(path: string): Promise<void> {
    if (!this.localRootHandle) return;
    const parts = normalizeMamboPath(path).split('/').filter(Boolean);
    if (parts.length === 0) return;
    const name = parts.pop()!;
    let dir = this.localRootHandle;
    for (const seg of parts) {
      dir = await dir.getDirectoryHandle(seg);
    }
    await dir.removeEntry(name, { recursive: true });
  }

  toUri(path: string): vscode.Uri {
    const normalized = normalizeMamboPath(path);
    return vscode.Uri.parse(`${MAMBO_FS_SCHEME}:/${normalized}`);
  }

  private registerParentDirs(filePath: string): void {
    const parts = filePath.split('/');
    parts.pop();
    let acc = '';
    for (const part of parts) {
      acc = acc ? `${acc}/${part}` : part;
      this.dirs.add(acc);
    }
  }

  watch(): vscode.Disposable {
    return new vscode.Disposable(() => {
      // 内存/IDB 变更已通过 _onDidChangeFile 广播
    });
  }

  stat(uri: vscode.Uri): vscode.FileStat {
    const path = normalizeMamboPath(uri.path);
    const rec = this.files.get(path);
    if (rec && !rec.deleted) {
      return {
        type: vscode.FileType.File,
        ctime: rec.ctime,
        mtime: rec.mtime,
        size: rec.content.byteLength,
      };
    }
    if (this.dirs.has(path)) {
      return {
        type: vscode.FileType.Directory,
        ctime: 0,
        mtime: Date.now(),
        size: 0,
      };
    }
    throw vscode.FileSystemError.FileNotFound(uri);
  }

  readDirectory(uri: vscode.Uri): [string, vscode.FileType][] {
    const dir = normalizeMamboPath(uri.path);
    if (!this.dirs.has(dir)) {
      throw vscode.FileSystemError.FileNotFound(uri);
    }
    const prefix = dir ? `${dir}/` : '';
    const entries = new Map<string, vscode.FileType>();

    for (const d of this.dirs) {
      if (!d || !d.startsWith(prefix) || d === dir) continue;
      const rest = d.slice(prefix.length);
      const child = rest.split('/')[0];
      if (child) entries.set(child, vscode.FileType.Directory);
    }
    for (const [p, rec] of this.files.entries()) {
      if (rec.deleted || !p.startsWith(prefix)) continue;
      const rest = p.slice(prefix.length);
      if (!rest.includes('/')) {
        entries.set(rest, vscode.FileType.File);
      }
    }
    return Array.from(entries.entries()).sort((a, b) => {
      if (a[1] !== b[1]) return a[1] === vscode.FileType.Directory ? -1 : 1;
      return a[0].localeCompare(b[0]);
    });
  }

  createDirectory(uri: vscode.Uri): void {
    const dir = normalizeMamboPath(uri.path);
    if (!dir) return;
    const parts = dir.split('/');
    let acc = '';
    for (const p of parts) {
      acc = acc ? `${acc}/${p}` : p;
      this.dirs.add(acc);
    }
    this._onDidChangeFile.fire([{ type: vscode.FileChangeType.Created, uri }]);
  }

  readFile(uri: vscode.Uri): Uint8Array {
    const path = normalizeMamboPath(uri.path);
    const rec = this.files.get(path);
    if (!rec || rec.deleted) {
      throw vscode.FileSystemError.FileNotFound(uri);
    }
    return rec.content.slice();
  }

  async writeFile(
    uri: vscode.Uri,
    content: Uint8Array,
    options: { create: boolean; overwrite: boolean }
  ): Promise<void> {
    const path = normalizeMamboPath(uri.path);
    const existing = this.files.get(path);
    const existsActive = Boolean(existing && !existing.deleted);
    if (!existsActive && !options.create) {
      throw vscode.FileSystemError.FileNotFound(uri);
    }
    if (existsActive && !options.overwrite) {
      throw vscode.FileSystemError.FileExists(uri);
    }

    const now = Date.now();
    const bytes = content.slice();
    const isDirty = isTransientWorkspacePath(path)
      ? false
      : existing?.baseContent
        ? !bytesEqual(existing.baseContent, bytes)
        : true;
    const record: StoredFileRecord = {
      path,
      content: bytes,
      baseContent: existing?.baseContent,
      baseSha: existing?.baseSha ?? '',
      isDirty,
      mtime: now,
      ctime: existing?.ctime ?? now,
      deleted: false,
    };

    this.files.set(path, record);
    this.registerParentDirs(path);
    await this.writeThroughLocalDisk(path, bytes);
    await this.persistRecord(record);

    this._onDidChangeFile.fire([
      {
        type: existsActive ? vscode.FileChangeType.Changed : vscode.FileChangeType.Created,
        uri,
      },
    ]);
  }

  async delete(uri: vscode.Uri, options: { recursive: boolean }): Promise<void> {
    const path = normalizeMamboPath(uri.path);
    const rec = this.files.get(path);
    if (rec && !rec.deleted) {
      if (rec.baseContent) {
        rec.deleted = true;
        rec.isDirty = true;
        rec.mtime = Date.now();
        await this.persistRecord(rec);
      } else {
        this.files.delete(path);
        await this.deletePersistedRecord(path);
      }
      await this.deleteThroughLocalDisk(path);
      this._onDidChangeFile.fire([{ type: vscode.FileChangeType.Deleted, uri }]);
      return;
    }

    if (this.dirs.has(path) && path !== '') {
      if (!options.recursive) {
        throw vscode.FileSystemError.NoPermissions(`Directory not empty: ${path}`);
      }
      const prefix = `${path}/`;
      for (const [fp, frec] of Array.from(this.files.entries())) {
        if (fp.startsWith(prefix)) {
          if (frec.baseContent) {
            frec.deleted = true;
            frec.isDirty = true;
            await this.persistRecord(frec);
          } else {
            this.files.delete(fp);
            await this.deletePersistedRecord(fp);
          }
        }
      }
      for (const d of Array.from(this.dirs)) {
        if (d === path || d.startsWith(prefix)) this.dirs.delete(d);
      }
      await this.deleteThroughLocalDisk(path);
      this._onDidChangeFile.fire([{ type: vscode.FileChangeType.Deleted, uri }]);
      return;
    }

    throw vscode.FileSystemError.FileNotFound(uri);
  }

  async rename(
    oldUri: vscode.Uri,
    newUri: vscode.Uri,
    options: { overwrite: boolean }
  ): Promise<void> {
    const oldPath = normalizeMamboPath(oldUri.path);
    const newPath = normalizeMamboPath(newUri.path);
    const data = this.readFile(oldUri);
    await this.writeFile(newUri, data, { create: true, overwrite: options.overwrite });
    await this.delete(oldUri, { recursive: false });
    this._onDidChangeFile.fire([
      { type: vscode.FileChangeType.Deleted, uri: this.toUri(oldPath) },
      { type: vscode.FileChangeType.Created, uri: this.toUri(newPath) },
    ]);
  }

  // ---- 高级便利 API（供终端 / 侧边栏 / 符号索引 / MCP Router 使用） ----

  readTextFile(rawPath: string): string {
    const path = normalizeMamboPath(rawPath);
    const rec = this.files.get(path);
    if (!rec || rec.deleted) {
      throw new Error(`File not found: ${path}`);
    }
    return textDecoder.decode(rec.content);
  }

  readBinaryFile(rawPath: string): Uint8Array {
    const path = normalizeMamboPath(rawPath);
    const rec = this.files.get(path);
    if (!rec || rec.deleted) {
      throw new Error(`File not found: ${path}`);
    }
    return rec.content.slice();
  }

  async writeTextFile(rawPath: string, content: string): Promise<void> {
    const path = normalizeMamboPath(rawPath);
    await this.writeFile(this.toUri(path), textEncoder.encode(content), {
      create: true,
      overwrite: true,
    });
  }

  async editTextFile(
    rawPath: string,
    oldText: string,
    newText: string,
    replaceAll = false
  ): Promise<{ path: string; replacements: number }> {
    const path = normalizeMamboPath(rawPath);
    const source = this.readTextFile(path);
    if (!oldText) {
      throw new Error('oldText must not be empty');
    }
    if (!source.includes(oldText)) {
      throw new Error(`Target snippet not found in ${path}`);
    }
    let updated: string;
    let replacements = 0;
    if (replaceAll) {
      const parts = source.split(oldText);
      replacements = parts.length - 1;
      updated = parts.join(newText);
    } else {
      replacements = 1;
      updated = source.replace(oldText, newText);
    }
    await this.writeTextFile(path, updated);
    return { path, replacements };
  }

  hasFile(rawPath: string): boolean {
    const rec = this.files.get(normalizeMamboPath(rawPath));
    return Boolean(rec && !rec.deleted);
  }

  hasDirectory(rawPath: string): boolean {
    return this.dirs.has(normalizeMamboPath(rawPath));
  }

  listAllPaths(): string[] {
    const out: string[] = [];
    for (const [p, rec] of this.files.entries()) {
      if (!rec.deleted) out.push(p);
    }
    return out;
  }

  getAllTextFiles(): Map<string, string> {
    const out = new Map<string, string>();
    for (const [p, rec] of this.files.entries()) {
      if (!rec.deleted) {
        out.set(p, textDecoder.decode(rec.content));
      }
    }
    return out;
  }

  getDirtyFiles(): Array<{ path: string; status: 'added' | 'modified' | 'deleted' }> {
    const out: Array<{ path: string; status: 'added' | 'modified' | 'deleted' }> = [];
    for (const [p, rec] of this.files.entries()) {
      if (!rec.isDirty || isTransientWorkspacePath(p)) continue;
      if (rec.deleted) {
        out.push({ path: p, status: 'deleted' });
      } else if (!rec.baseContent) {
        out.push({ path: p, status: 'added' });
      } else {
        out.push({ path: p, status: 'modified' });
      }
    }
    return out.sort((a, b) => a.path.localeCompare(b.path));
  }

  async markAllCommitted(): Promise<string[]> {
    const committed: string[] = [];
    for (const [p, rec] of Array.from(this.files.entries())) {
      if (!rec.isDirty) continue;
      committed.push(p);
      if (rec.deleted) {
        this.files.delete(p);
        await this.deletePersistedRecord(p);
      } else {
        rec.baseContent = rec.content.slice();
        rec.baseSha = await computeSha256Hex(rec.content);
        rec.isDirty = false;
        await this.persistRecord(rec);
      }
    }
    return committed;
  }

  /**
   * 开放式应用扫描：发现工作区任意目录下（含根目录 `.` 与 `apps/*`、外部兵种仓等）
   * 含 `find_package(Zephyr` / `project(` / `target_sources(app` 的 `CMakeLists.txt`。
   */
  listApps(): string[] {
    const apps = new Set<string>();
    const skipTop = new Set(['build', 'sdk', 'node_modules', 'tools', 'tests', 'boards', 'drivers', 'lib', 'Documents', 'skills', 'VSC_sample_configs']);
    for (const [p, rec] of this.files.entries()) {
      if (rec.deleted) continue;
      if (p !== 'CMakeLists.txt' && !p.endsWith('/CMakeLists.txt')) continue;
      const dir = p === 'CMakeLists.txt' ? '.' : p.slice(0, -'/CMakeLists.txt'.length);
      if (dir !== '.') {
        const top = dir.split('/')[0];
        if (skipTop.has(top)) continue;
      }
      const text = textDecoder.decode(rec.content);
      const looksLikeApp =
        /find_package\s*\(\s*Zephyr/i.test(text) ||
        /\bproject\s*\(/i.test(text) ||
        /target_sources\s*\(\s*app\b/i.test(text);
      if (looksLikeApp) {
        apps.add(dir);
      }
    }
    if (apps.size === 0) {
      return [
        'template',
        'samples/chassis/mecanum',
        'samples/motor/dji',
        'samples/IMU',
        'samples/communication/aresplot',
      ];
    }
    return Array.from(apps).sort();
  }

  listTree(rootPath = '', maxDepth = 4): WorkspaceTreeNode[] {
    const root = normalizeMamboPath(rootPath);
    const build = (dir: string, depth: number): WorkspaceTreeNode[] => {
      if (depth > maxDepth) return [];
      let items: [string, vscode.FileType][] = [];
      try {
        items = this.readDirectory(this.toUri(dir));
      } catch {
        return [];
      }
      return items.map(([name, type]) => {
        const childPath = dir ? `${dir}/${name}` : name;
        if (type === vscode.FileType.Directory) {
          return {
            path: childPath,
            name,
            type: 'directory' as const,
            children: build(childPath, depth + 1),
          };
        }
        const rec = this.files.get(childPath);
        return {
          path: childPath,
          name,
          type: 'file' as const,
          size: rec?.content.byteLength ?? 0,
          dirty: rec?.isDirty ?? false,
        };
      });
    };
    return build(root, 1);
  }

  /**
   * 导出工作区相对 baseSha 的标准 unified diff 补丁
   */
  exportUnifiedDiff(paths?: string[]): string {
    const filterSet = paths && paths.length > 0 ? new Set(paths.map(normalizeMamboPath)) : null;
    const chunks: string[] = [];

    for (const [p, rec] of Array.from(this.files.entries()).sort((a, b) => a[0].localeCompare(b[0]))) {
      if (filterSet && !filterSet.has(p)) continue;
      if (!rec.isDirty || isTransientWorkspacePath(p)) continue;

      const oldText = rec.baseContent ? textDecoder.decode(rec.baseContent) : '';
      const newText = rec.deleted ? '' : textDecoder.decode(rec.content);
      const diff = computeLineDiff(p, oldText, newText);
      if (diff) chunks.push(diff);
    }

    return chunks.join('\n');
  }

  /**
   * 应用标准 unified diff 补丁到虚拟文件系统（含上下文行校验）
   */
  async applyUnifiedDiff(patchText: string): Promise<PatchApplyResult> {
    const parsed = parseUnifiedDiff(patchText);
    const appliedFiles: string[] = [];
    const rejectedHunks: Array<{ file: string; reason: string }> = [];

    for (const filePatch of parsed) {
      const targetPath = normalizeMamboPath(filePatch.newPath || filePatch.oldPath);
      if (!targetPath || filePatch.newPath === '/dev/null') {
        const delPath = normalizeMamboPath(filePatch.oldPath);
        if (delPath && this.hasFile(delPath)) {
          await this.delete(this.toUri(delPath), { recursive: false });
          appliedFiles.push(delPath);
        }
        continue;
      }

      const exists = this.hasFile(targetPath);
      const currentLines = exists ? this.readTextFile(targetPath).replace(/\r\n/g, '\n').split('\n') : [];
      const nextLines = currentLines.slice();
      let offset = 0;
      let failed = false;

      for (const hunk of filePatch.hunks) {
        const startIdx = Math.max(0, hunk.oldStart - 1 + offset);
        const expectedOld: string[] = [];
        const replacementNew: string[] = [];
        for (const l of hunk.lines) {
          if (l.startsWith(' ')) {
            expectedOld.push(l.slice(1));
            replacementNew.push(l.slice(1));
          } else if (l.startsWith('-')) {
            expectedOld.push(l.slice(1));
          } else if (l.startsWith('+')) {
            replacementNew.push(l.slice(1));
          }
        }

        const slice = nextLines.slice(startIdx, startIdx + expectedOld.length);
        const matches =
          slice.length === expectedOld.length &&
          slice.every((line, idx) => line === expectedOld[idx]);
        if (!matches && expectedOld.length > 0) {
          rejectedHunks.push({
            file: targetPath,
            reason: `Hunk at line ${hunk.oldStart} context mismatch`,
          });
          failed = true;
          break;
        }

        nextLines.splice(startIdx, expectedOld.length, ...replacementNew);
        offset += replacementNew.length - expectedOld.length;
      }

      if (!failed) {
        await this.writeTextFile(targetPath, nextLines.join('\n'));
        appliedFiles.push(targetPath);
      }
    }

    return { appliedFiles, rejectedHunks };
  }

  /**
   * 内存级正则 grep
   */
  searchFiles(
    pattern: string,
    options?: { isRegex?: boolean; caseSensitive?: boolean; pathPrefix?: string; maxResults?: number }
  ): SearchMatch[] {
    const flags = options?.caseSensitive ? '' : 'i';
    const re = options?.isRegex
      ? new RegExp(pattern, flags)
      : new RegExp(pattern.replace(/[.*+?^${}()|[\]\\]/g, '\\$&'), flags);
    const prefix = options?.pathPrefix ? normalizeMamboPath(options.pathPrefix) : '';
    const maxResults = options?.maxResults ?? 200;
    const matches: SearchMatch[] = [];

    for (const [p, rec] of this.files.entries()) {
      if (rec.deleted) continue;
      if (prefix && !p.startsWith(prefix)) continue;
      const lines = textDecoder.decode(rec.content).split('\n');
      for (let i = 0; i < lines.length; i++) {
        const m = re.exec(lines[i]);
        if (m) {
          matches.push({
            path: p,
            line: i + 1,
            column: m.index + 1,
            preview: lines[i].slice(0, 240),
          });
          if (matches.length >= maxResults) return matches;
        }
      }
    }
    return matches;
  }
}
