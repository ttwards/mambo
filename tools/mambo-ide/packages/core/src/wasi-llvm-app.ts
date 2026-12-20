// SPDX-License-Identifier: Apache-2.0
/**
 * 纯 TypeScript 跨平台 WASI Preview 1 (`wasi_snapshot_preview1`) 内存运行时
 *
 * 关键工程设计：
 * 1. 零 Node / DOM 专有依赖，同一套代码兼容 Browser WebWorker、VS Code Web Extension 与 Node.js 22+。
 * 2. 拦截 `clang -cc1 ... -emit-obj ... -o <file>` 与 `llvm-objcopy ... <out>`，
 *    将输出透明重定向至 `stdout ('-')` 内存缓冲流，在退出码为 0 后写回虚拟文件系统目标路径，
 *    彻底规避 32-bit WASI `lseek >64KB EINVAL` 与 `wasi-libc fchmod() ENOSYS`。
 * 3. 预打开 `/` (fd=3) 与 `.` (fd=4)，只读 `baseFilesystem` 与工作区文件写时复制隔离。
 */

import { textDecoder, textEncoder, type VirtualFileTree } from './types.ts';

// WASI Preview 1 标准错误码
const ESUCCESS = 0;
const EBADF = 8;
const EEXIST = 20;
const EINVAL = 28;
const EISDIR = 31;
const ENOENT = 44;
const ENOSYS = 52;
const ENOTDIR = 54;
const ENOTEMPTY = 55;
const ESPIPE = 70;

// WASI 文件类型
const FILETYPE_CHARACTER_DEVICE = 2;
const FILETYPE_DIRECTORY = 3;
const FILETYPE_REGULAR_FILE = 4;

// WASI path_open oflags
const OFLAG_CREAT = 1 << 0;
const OFLAG_DIRECTORY = 1 << 1;
const OFLAG_EXCL = 1 << 2;
const OFLAG_TRUNC = 1 << 3;

// WASI fdflags
const FDFLAG_APPEND = 1 << 0;

interface VFileNode {
  kind: 'file';
  ino: number;
  data: Uint8Array;
  len: number;
}

interface VDirNode {
  kind: 'dir';
  ino: number;
  entries: Map<string, VNode>;
}

type VNode = VFileNode | VDirNode;

interface OpenHandle {
  node: VNode;
  pos: number;
  append: boolean;
  preopenPath?: string;
}

export class WasiExitError extends Error {
  public readonly code: number;
  public files?: VirtualFileTree;

  constructor(code: number) {
    super(`WASI process exited with code ${code}`);
    this.name = 'WasiExitError';
    this.code = code;
  }
}

export interface WasiRunOptions {
  stdout?: (bytes: Uint8Array | null) => void;
  stderr?: (bytes: Uint8Array | null) => void;
}

export interface WasiApplication {
  run(args: string[] | null, files?: VirtualFileTree, options?: WasiRunOptions): Promise<VirtualFileTree>;
}

export interface WasiLlvmAppOptions {
  /** 已编译的 multicall LLVM Wasm 模块（可跨 Worker 共享） */
  wasmModule: WebAssembly.Module;
  /** 只读基础文件树（如 clang-res/include），每次 run() 不会篡改原缓冲 */
  baseFilesystem?: VirtualFileTree;
  /** 传递给 WASI 的环境变量 */
  env?: Record<string, string>;
}

export interface StdoutRedirectPlan {
  effectiveArgs: string[];
  capturePath: string | null;
}

/**
 * 识别 `clang -cc1 -emit-obj -o <file>` 或 `llvm-objcopy ... <out>`，
 * 返回重定向到 `stdout ('-')` 后的参数列表与待回填目标路径。
 */
export function rewriteArgsForStdoutCapture(args: readonly string[]): StdoutRedirectPlan {
  if (args.length >= 4 && args[0] === 'clang' && args[1] === '-cc1' && args.includes('-emit-obj')) {
    const oIdx = args.indexOf('-o');
    if (oIdx >= 0 && oIdx + 1 < args.length && args[oIdx + 1] !== '-') {
      const effectiveArgs = [...args];
      const capturePath = effectiveArgs[oIdx + 1];
      effectiveArgs[oIdx + 1] = '-';
      return { effectiveArgs, capturePath };
    }
  }

  // Also capture `clang ... -c ... -o <file>` via stdout to bypass LLVM 22 WASI backend EINVAL on file streams
  if (
    args.length >= 4 &&
    args[0] === 'clang' &&
    args.includes('-c') &&
    !args.includes('-E') &&
    !args.includes('-S') &&
    !args.includes('-fsyntax-only')
  ) {
    const oIdx = args.indexOf('-o');
    if (oIdx >= 0 && oIdx + 1 < args.length && args[oIdx + 1] !== '-') {
      const effectiveArgs = [...args];
      const capturePath = effectiveArgs[oIdx + 1];
      effectiveArgs[oIdx + 1] = '-';
      return { effectiveArgs, capturePath };
    }
  }

  if (
    args.length >= 3 &&
    (args[0] === 'llvm-objcopy' || args[0] === 'objcopy') &&
    !args[args.length - 1].startsWith('-') &&
    !args[args.length - 2].startsWith('-')
  ) {
    const effectiveArgs = [...args];
    const capturePath = effectiveArgs[effectiveArgs.length - 1];
    effectiveArgs[effectiveArgs.length - 1] = '-';
    return { effectiveArgs, capturePath };
  }

  return { effectiveArgs: [...args], capturePath: null };
}

/**
 * 将扁平路径映射转换为树形 VirtualFileTree
 */
export function flatMapToFileTree(flat: Record<string, Uint8Array | string>): VirtualFileTree {
  const root: VirtualFileTree = {};
  for (const [rawPath, data] of Object.entries(flat)) {
    const parts = rawPath.replace(/\\/g, '/').split('/').filter(Boolean);
    if (parts.length === 0) continue;
    let cur = root;
    for (let i = 0; i < parts.length - 1; i++) {
      const seg = parts[i];
      const existing = cur[seg];
      if (!existing || existing instanceof Uint8Array || typeof existing === 'string') {
        const sub: VirtualFileTree = {};
        cur[seg] = sub;
        cur = sub;
      } else {
        cur = existing;
      }
    }
    cur[parts[parts.length - 1]] = data;
  }
  return root;
}

/**
 * 将树形 VirtualFileTree 扁平化为 `Record<string, Uint8Array>`
 */
export function fileTreeToFlatMap(tree: VirtualFileTree, prefix = ''): Record<string, Uint8Array> {
  const out: Record<string, Uint8Array> = {};
  for (const [name, value] of Object.entries(tree)) {
    const key = prefix ? `${prefix}/${name}` : name;
    if (value instanceof Uint8Array) {
      out[key] = value;
    } else if (typeof value === 'string') {
      out[key] = textEncoder.encode(value);
    } else if (value && typeof value === 'object') {
      Object.assign(out, fileTreeToFlatMap(value, key));
    }
  }
  return out;
}

/**
 * 创建面向 multicall LLVM Wasm（clang / ld.lld / llvm-objcopy / llvm-size / llvm-nm）的内存运行时
 */
export function createWasiLlvmApplication(options: WasiLlvmAppOptions): WasiApplication {
  const { wasmModule, baseFilesystem = {}, env = {} } = options;

  return {
    async run(
      args: string[] | null,
      files: VirtualFileTree = {},
      runOptions: WasiRunOptions = {}
    ): Promise<VirtualFileTree> {
      if (args === null) {
        return {};
      }

      let nextIno = 1;
      const makeDir = (): VDirNode => ({ kind: 'dir', ino: nextIno++, entries: new Map() });
      const makeFile = (bytes: Uint8Array, copyOnInit: boolean): VFileNode => {
        const buf = copyOnInit ? new Uint8Array(bytes) : bytes;
        return { kind: 'file', ino: nextIno++, data: buf, len: buf.byteLength };
      };

      const populateDir = (dir: VDirNode, tree: VirtualFileTree, cloneBytes: boolean): void => {
        for (const [name, val] of Object.entries(tree)) {
          if (!name) continue;
          if (val instanceof Uint8Array) {
            dir.entries.set(name, makeFile(val, cloneBytes));
          } else if (typeof val === 'string') {
            dir.entries.set(name, makeFile(textEncoder.encode(val), false));
          } else if (val && typeof val === 'object') {
            let sub = dir.entries.get(name);
            if (!sub || sub.kind !== 'dir') {
              sub = makeDir();
              dir.entries.set(name, sub);
            }
            populateDir(sub, val, cloneBytes);
          }
        }
      };

      const exportDir = (dir: VDirNode, skipNames?: Set<string>): VirtualFileTree => {
        const out: VirtualFileTree = {};
        for (const [name, node] of dir.entries.entries()) {
          if (skipNames?.has(name)) continue;
          if (node.kind === 'file') {
            out[name] = node.len === node.data.byteLength ? node.data : node.data.subarray(0, node.len);
          } else {
            out[name] = exportDir(node);
          }
        }
        return out;
      };

      const rootDir = makeDir();
      const baseTopKeys = new Set(Object.keys(baseFilesystem));
      populateDir(rootDir, baseFilesystem, false);
      populateDir(rootDir, files, true);
      if (!rootDir.entries.has('tmp')) {
        rootDir.entries.set('tmp', makeDir());
      }

      const ensureCapacity = (file: VFileNode, needed: number): void => {
        if (needed <= file.data.byteLength) return;
        let cap = Math.max(256, file.data.byteLength * 2);
        while (cap < needed) cap *= 2;
        const grown = new Uint8Array(cap);
        grown.set(file.data.subarray(0, file.len));
        file.data = grown;
      };

      const fds = new Map<number, OpenHandle>();
      fds.set(3, { node: rootDir, pos: 0, append: false, preopenPath: '/' });
      fds.set(4, { node: rootDir, pos: 0, append: false, preopenPath: '.' });
      let nextFd = 5;

      const splitCleanSegments = (rawPath: string): string[] => {
        const parts = rawPath.replace(/\\/g, '/').split('/');
        const stack: string[] = [];
        for (const part of parts) {
          if (!part || part === '.') continue;
          if (part === '..') {
            if (stack.length > 0) stack.pop();
          } else {
            stack.push(part);
          }
        }
        return stack;
      };

      const resolveParentAndLeaf = (
        baseDir: VDirNode,
        rawPath: string,
        createMissingDirs = false
      ): { parent: VDirNode; leaf: string | null } | number => {
        const segs = splitCleanSegments(rawPath);
        if (segs.length === 0) {
          return { parent: baseDir, leaf: null };
        }
        let cur: VDirNode = rawPath.startsWith('/') ? rootDir : baseDir;
        for (let i = 0; i < segs.length - 1; i++) {
          let next = cur.entries.get(segs[i]);
          if (!next) {
            if (!createMissingDirs) return ENOENT;
            next = makeDir();
            cur.entries.set(segs[i], next);
          }
          if (next.kind !== 'dir') return ENOTDIR;
          cur = next;
        }
        return { parent: cur, leaf: segs[segs.length - 1] };
      };

      const resolveNode = (baseDir: VDirNode, rawPath: string): VNode | number => {
        const res = resolveParentAndLeaf(baseDir, rawPath);
        if (typeof res === 'number') return res;
        if (res.leaf === null) return res.parent;
        return res.parent.entries.get(res.leaf) ?? ENOENT;
      };

      const { effectiveArgs, capturePath } = rewriteArgsForStdoutCapture(args);
      const stdoutBinaryChunks: Uint8Array[] = [];
      const argvBytes = effectiveArgs.map((a) => textEncoder.encode(a));
      const envBytes = Object.entries(env).map(([k, v]) => textEncoder.encode(`${k}=${v}`));

      let memoryRef: WebAssembly.Memory | null = null;
      const memU8 = (): Uint8Array => new Uint8Array(memoryRef!.buffer);
      const memView = (): DataView => new DataView(memoryRef!.buffer);
      const readPath = (ptr: number, len: number): string =>
        textDecoder.decode(memU8().subarray(ptr, ptr + len));

      const writeFilestat = (ptr: number, node: VNode): void => {
        const dv = memView();
        dv.setBigUint64(ptr + 0, 1n, true);
        dv.setBigUint64(ptr + 8, BigInt(node.ino), true);
        dv.setUint8(ptr + 16, node.kind === 'dir' ? FILETYPE_DIRECTORY : FILETYPE_REGULAR_FILE);
        for (let i = 17; i < 24; i++) dv.setUint8(ptr + i, 0);
        dv.setBigUint64(ptr + 24, 1n, true);
        dv.setBigUint64(ptr + 32, BigInt(node.kind === 'file' ? node.len : 0), true);
        dv.setBigUint64(ptr + 40, 0n, true);
        dv.setBigUint64(ptr + 48, 0n, true);
        dv.setBigUint64(ptr + 56, 0n, true);
      };

      const wasiImports: Record<string, WebAssembly.ImportValue> = {
        args_sizes_get(argcPtr: number, argvBufSizePtr: number): number {
          const dv = memView();
          dv.setUint32(argcPtr, argvBytes.length, true);
          const total = argvBytes.reduce((s, b) => s + b.byteLength + 1, 0);
          dv.setUint32(argvBufSizePtr, total, true);
          return ESUCCESS;
        },

        args_get(argvPtr: number, argvBufPtr: number): number {
          const dv = memView();
          const u8 = memU8();
          let bufOff = argvBufPtr;
          for (let i = 0; i < argvBytes.length; i++) {
            dv.setUint32(argvPtr + i * 4, bufOff, true);
            u8.set(argvBytes[i], bufOff);
            bufOff += argvBytes[i].byteLength;
            u8[bufOff++] = 0;
          }
          return ESUCCESS;
        },

        environ_sizes_get(countPtr: number, bufSizePtr: number): number {
          const dv = memView();
          dv.setUint32(countPtr, envBytes.length, true);
          const total = envBytes.reduce((s, b) => s + b.byteLength + 1, 0);
          dv.setUint32(bufSizePtr, total, true);
          return ESUCCESS;
        },

        environ_get(environPtr: number, environBufPtr: number): number {
          const dv = memView();
          const u8 = memU8();
          let bufOff = environBufPtr;
          for (let i = 0; i < envBytes.length; i++) {
            dv.setUint32(environPtr + i * 4, bufOff, true);
            u8.set(envBytes[i], bufOff);
            bufOff += envBytes[i].byteLength;
            u8[bufOff++] = 0;
          }
          return ESUCCESS;
        },

        clock_time_get(clockId: number, _precision: bigint, timePtr: number): number {
          const ns =
            clockId === 0
              ? BigInt(Date.now()) * 1_000_000n
              : BigInt(Math.floor(performance.now() * 1_000_000));
          memView().setBigUint64(timePtr, ns, true);
          return ESUCCESS;
        },

        random_get(bufPtr: number, bufLen: number): number {
          const target = memU8().subarray(bufPtr, bufPtr + bufLen);
          if (globalThis.crypto?.getRandomValues) {
            for (let off = 0; off < bufLen; off += 65536) {
              globalThis.crypto.getRandomValues(target.subarray(off, Math.min(bufLen, off + 65536)));
            }
          } else {
            for (let i = 0; i < bufLen; i++) target[i] = (Math.random() * 256) | 0;
          }
          return ESUCCESS;
        },

        poll_oneoff(_inPtr: number, _outPtr: number, _nsub: number, neventsPtr: number): number {
          memView().setUint32(neventsPtr, 0, true);
          return ESUCCESS;
        },

        proc_exit(code: number): void {
          throw new WasiExitError(code >>> 0);
        },

        fd_prestat_get(fd: number, prestatPtr: number): number {
          const h = fds.get(fd);
          if (!h || h.preopenPath === undefined) return EBADF;
          const dv = memView();
          const nameBytes = textEncoder.encode(h.preopenPath);
          dv.setUint8(prestatPtr, 0);
          dv.setUint32(prestatPtr + 4, nameBytes.byteLength, true);
          return ESUCCESS;
        },

        fd_prestat_dir_name(fd: number, pathPtr: number, pathLen: number): number {
          const h = fds.get(fd);
          if (!h || h.preopenPath === undefined) return EBADF;
          memU8().set(textEncoder.encode(h.preopenPath).subarray(0, pathLen), pathPtr);
          return ESUCCESS;
        },

        fd_close(fd: number): number {
          if (fd < 3) return ESUCCESS;
          if (!fds.has(fd)) return EBADF;
          fds.delete(fd);
          return ESUCCESS;
        },

        fd_fdstat_get(fd: number, fdstatPtr: number): number {
          const dv = memView();
          for (let i = 0; i < 24; i++) dv.setUint8(fdstatPtr + i, 0);
          let filetype = FILETYPE_CHARACTER_DEVICE;
          let flags = 0;
          if (fd >= 3) {
            const h = fds.get(fd);
            if (!h) return EBADF;
            filetype = h.node.kind === 'dir' ? FILETYPE_DIRECTORY : FILETYPE_REGULAR_FILE;
            if (h.append) flags |= FDFLAG_APPEND;
          }
          dv.setUint8(fdstatPtr, filetype);
          dv.setUint16(fdstatPtr + 2, flags, true);
          dv.setBigUint64(fdstatPtr + 8, 0xffffffff_ffffffffn, true);
          dv.setBigUint64(fdstatPtr + 16, 0xffffffff_ffffffffn, true);
          return ESUCCESS;
        },

        fd_fdstat_set_flags(fd: number, flags: number): number {
          if (fd < 3) return ESUCCESS;
          const h = fds.get(fd);
          if (!h) return EBADF;
          h.append = Boolean(flags & FDFLAG_APPEND);
          return ESUCCESS;
        },

        fd_filestat_get(fd: number, bufPtr: number): number {
          if (fd < 3) {
            const dv = memView();
            for (let i = 0; i < 64; i++) dv.setUint8(bufPtr + i, 0);
            dv.setUint8(bufPtr + 16, FILETYPE_CHARACTER_DEVICE);
            return ESUCCESS;
          }
          const h = fds.get(fd);
          if (!h) return EBADF;
          writeFilestat(bufPtr, h.node);
          return ESUCCESS;
        },

        fd_filestat_set_size(fd: number, newSizeBig: bigint): number {
          const h = fds.get(fd);
          if (!h) return EBADF;
          if (h.node.kind !== 'file') return EISDIR;
          const newSize = Number(newSizeBig);
          if (newSize > h.node.len) {
            ensureCapacity(h.node, newSize);
            h.node.data.fill(0, h.node.len, newSize);
          }
          h.node.len = newSize;
          return ESUCCESS;
        },

        fd_filestat_set_times(fd: number): number {
          if (fd >= 3 && !fds.has(fd)) return EBADF;
          return ESUCCESS;
        },

        fd_read(fd: number, iovsPtr: number, iovsLen: number, nreadPtr: number): number {
          const dv = memView();
          if (fd === 0) {
            dv.setUint32(nreadPtr, 0, true);
            return ESUCCESS;
          }
          const h = fds.get(fd);
          if (!h) return EBADF;
          if (h.node.kind !== 'file') return EISDIR;
          const u8 = memU8();
          let totalRead = 0;
          for (let i = 0; i < iovsLen; i++) {
            const bufPtr = dv.getUint32(iovsPtr + i * 8, true);
            const bufLen = dv.getUint32(iovsPtr + i * 8 + 4, true);
            const take = Math.min(bufLen, Math.max(0, h.node.len - h.pos));
            if (take > 0) {
              u8.set(h.node.data.subarray(h.pos, h.pos + take), bufPtr);
              h.pos += take;
              totalRead += take;
            }
            if (take < bufLen) break;
          }
          dv.setUint32(nreadPtr, totalRead, true);
          return ESUCCESS;
        },

        fd_pread(fd: number, iovsPtr: number, iovsLen: number, offsetBig: bigint, nreadPtr: number): number {
          const h = fds.get(fd);
          if (!h) return EBADF;
          if (h.node.kind !== 'file') return EISDIR;
          const dv = memView();
          const u8 = memU8();
          let curPos = Number(offsetBig);
          let totalRead = 0;
          for (let i = 0; i < iovsLen; i++) {
            const bufPtr = dv.getUint32(iovsPtr + i * 8, true);
            const bufLen = dv.getUint32(iovsPtr + i * 8 + 4, true);
            const take = Math.min(bufLen, Math.max(0, h.node.len - curPos));
            if (take > 0) {
              u8.set(h.node.data.subarray(curPos, curPos + take), bufPtr);
              curPos += take;
              totalRead += take;
            }
            if (take < bufLen) break;
          }
          dv.setUint32(nreadPtr, totalRead, true);
          return ESUCCESS;
        },

        fd_write(fd: number, iovsPtr: number, iovsLen: number, nwrittenPtr: number): number {
          const dv = memView();
          const u8 = memU8();
          if (fd === 1 || fd === 2) {
            const sink =
              fd === 1 && capturePath !== null
                ? (chunk: Uint8Array) => stdoutBinaryChunks.push(chunk)
                : fd === 1
                  ? runOptions.stdout
                  : runOptions.stderr;
            let total = 0;
            for (let i = 0; i < iovsLen; i++) {
              const bufPtr = dv.getUint32(iovsPtr + i * 8, true);
              const bufLen = dv.getUint32(iovsPtr + i * 8 + 4, true);
              if (bufLen > 0 && sink) {
                sink(new Uint8Array(u8.subarray(bufPtr, bufPtr + bufLen)));
              }
              total += bufLen;
            }
            dv.setUint32(nwrittenPtr, total, true);
            return ESUCCESS;
          }

          const h = fds.get(fd);
          if (!h) return EBADF;
          if (h.node.kind !== 'file') return EISDIR;
          let totalWritten = 0;
          for (let i = 0; i < iovsLen; i++) {
            const bufPtr = dv.getUint32(iovsPtr + i * 8, true);
            const bufLen = dv.getUint32(iovsPtr + i * 8 + 4, true);
            if (bufLen === 0) continue;
            if (h.append) h.pos = h.node.len;
            const endPos = h.pos + bufLen;
            ensureCapacity(h.node, endPos);
            if (h.pos > h.node.len) h.node.data.fill(0, h.node.len, h.pos);
            h.node.data.set(u8.subarray(bufPtr, bufPtr + bufLen), h.pos);
            h.pos = endPos;
            if (endPos > h.node.len) h.node.len = endPos;
            totalWritten += bufLen;
          }
          dv.setUint32(nwrittenPtr, totalWritten, true);
          return ESUCCESS;
        },

        fd_seek(fd: number, offsetBig: bigint, whence: number, newOffsetPtr: number): number {
          if (fd < 3) return ESPIPE;
          const h = fds.get(fd);
          if (!h) return EBADF;
          if (h.node.kind !== 'file') return EISDIR;
          const delta = Number(offsetBig);
          const w = whence & 0xff;
          const nextPos = w === 0 ? delta : w === 1 ? h.pos + delta : w === 2 ? h.node.len + delta : -1;
          if (nextPos < 0) return EINVAL;
          h.pos = nextPos;
          memView().setBigUint64(newOffsetPtr, BigInt(nextPos), true);
          return ESUCCESS;
        },

        fd_readdir(fd: number, bufPtr: number, bufLen: number, cookieBig: bigint, bufusedPtr: number): number {
          const h = fds.get(fd);
          if (!h) return EBADF;
          if (h.node.kind !== 'dir') return ENOTDIR;
          const dv = memView();
          const u8 = memU8();
          const list: Array<{ name: string; ino: number; type: number }> = [
            { name: '.', ino: h.node.ino, type: FILETYPE_DIRECTORY },
            { name: '..', ino: h.node.ino, type: FILETYPE_DIRECTORY },
          ];
          for (const [name, child] of h.node.entries.entries()) {
            list.push({
              name,
              ino: child.ino,
              type: child.kind === 'dir' ? FILETYPE_DIRECTORY : FILETYPE_REGULAR_FILE,
            });
          }

          let used = 0;
          const scratch = new Uint8Array(24);
          const scratchDv = new DataView(scratch.buffer);
          for (let i = Number(cookieBig); i < list.length; i++) {
            const item = list[i];
            const nameBytes = textEncoder.encode(item.name);
            scratch.fill(0);
            scratchDv.setBigUint64(0, BigInt(i + 1), true);
            scratchDv.setBigUint64(8, BigInt(item.ino), true);
            scratchDv.setUint32(16, nameBytes.byteLength, true);
            scratchDv.setUint8(20, item.type);

            const takeHdr = Math.min(24, bufLen - used);
            if (takeHdr <= 0) break;
            u8.set(scratch.subarray(0, takeHdr), bufPtr + used);
            used += takeHdr;
            if (takeHdr < 24) break;

            const takeName = Math.min(nameBytes.byteLength, bufLen - used);
            if (takeName <= 0) break;
            u8.set(nameBytes.subarray(0, takeName), bufPtr + used);
            used += takeName;
            if (takeName < nameBytes.byteLength) break;
          }
          dv.setUint32(bufusedPtr, used, true);
          return ESUCCESS;
        },

        path_create_directory(dirfd: number, pathPtr: number, pathLen: number): number {
          const h = fds.get(dirfd);
          if (!h || h.node.kind !== 'dir') return EBADF;
          const res = resolveParentAndLeaf(h.node, readPath(pathPtr, pathLen), false);
          if (typeof res === 'number') return res;
          if (!res.leaf || res.parent.entries.has(res.leaf)) return EEXIST;
          res.parent.entries.set(res.leaf, makeDir());
          return ESUCCESS;
        },

        path_filestat_get(dirfd: number, _flags: number, pathPtr: number, pathLen: number, bufPtr: number): number {
          const h = fds.get(dirfd);
          if (!h || h.node.kind !== 'dir') return EBADF;
          const node = resolveNode(h.node, readPath(pathPtr, pathLen));
          if (typeof node === 'number') return node;
          writeFilestat(bufPtr, node);
          return ESUCCESS;
        },

        path_open(
          dirfd: number,
          _dirflags: number,
          pathPtr: number,
          pathLen: number,
          oflags: number,
          _rightsBase: bigint,
          _rightsInheriting: bigint,
          fdflags: number,
          openedFdPtr: number
        ): number {
          const h = fds.get(dirfd);
          if (!h || h.node.kind !== 'dir') return EBADF;
          const res = resolveParentAndLeaf(h.node, readPath(pathPtr, pathLen), Boolean(oflags & OFLAG_CREAT));
          if (typeof res === 'number') return res;
          let target: VNode | undefined = res.leaf === null ? res.parent : res.parent.entries.get(res.leaf);
          if (target) {
            if ((oflags & OFLAG_CREAT) && (oflags & OFLAG_EXCL)) return EEXIST;
            if ((oflags & OFLAG_DIRECTORY) && target.kind !== 'dir') return ENOTDIR;
            if ((oflags & OFLAG_TRUNC) && target.kind === 'file') {
              target.data = new Uint8Array(Math.max(256, target.data.byteLength));
              target.len = 0;
            }
          } else {
            if (!(oflags & OFLAG_CREAT) || !res.leaf || (oflags & OFLAG_DIRECTORY)) return ENOENT;
            target = makeFile(new Uint8Array(0), false);
            res.parent.entries.set(res.leaf, target);
          }
          const newFd = nextFd++;
          fds.set(newFd, { node: target, pos: 0, append: Boolean(fdflags & FDFLAG_APPEND) });
          memView().setUint32(openedFdPtr, newFd, true);
          return ESUCCESS;
        },

        path_unlink_file(dirfd: number, pathPtr: number, pathLen: number): number {
          const h = fds.get(dirfd);
          if (!h || h.node.kind !== 'dir') return EBADF;
          const res = resolveParentAndLeaf(h.node, readPath(pathPtr, pathLen), false);
          if (typeof res === 'number') return res;
          if (!res.leaf) return EISDIR;
          const existing = res.parent.entries.get(res.leaf);
          if (!existing) return ENOENT;
          if (existing.kind === 'dir') return EISDIR;
          res.parent.entries.delete(res.leaf);
          return ESUCCESS;
        },

        path_remove_directory(dirfd: number, pathPtr: number, pathLen: number): number {
          const h = fds.get(dirfd);
          if (!h || h.node.kind !== 'dir') return EBADF;
          const res = resolveParentAndLeaf(h.node, readPath(pathPtr, pathLen), false);
          if (typeof res === 'number') return res;
          if (!res.leaf) return EINVAL;
          const existing = res.parent.entries.get(res.leaf);
          if (!existing) return ENOENT;
          if (existing.kind !== 'dir') return ENOTDIR;
          if (existing.entries.size > 0) return ENOTEMPTY;
          res.parent.entries.delete(res.leaf);
          return ESUCCESS;
        },

        path_rename(
          oldDirFd: number,
          oldPathPtr: number,
          oldPathLen: number,
          newDirFd: number,
          newPathPtr: number,
          newPathLen: number
        ): number {
          const oldH = fds.get(oldDirFd);
          const newH = fds.get(newDirFd);
          if (!oldH || oldH.node.kind !== 'dir' || !newH || newH.node.kind !== 'dir') return EBADF;
          const oldRes = resolveParentAndLeaf(oldH.node, readPath(oldPathPtr, oldPathLen));
          const newRes = resolveParentAndLeaf(newH.node, readPath(newPathPtr, newPathLen));
          if (typeof oldRes === 'number') return oldRes;
          if (typeof newRes === 'number') return newRes;
          if (!oldRes.leaf || !newRes.leaf) return EINVAL;
          const moving = oldRes.parent.entries.get(oldRes.leaf);
          if (!moving) return ENOENT;
          oldRes.parent.entries.delete(oldRes.leaf);
          newRes.parent.entries.set(newRes.leaf, moving);
          return ESUCCESS;
        },

        path_link(
          oldDirFd: number,
          _oldFlags: number,
          oldPathPtr: number,
          oldPathLen: number,
          newDirFd: number,
          newPathPtr: number,
          newPathLen: number
        ): number {
          const oldH = fds.get(oldDirFd);
          const newH = fds.get(newDirFd);
          if (!oldH || oldH.node.kind !== 'dir' || !newH || newH.node.kind !== 'dir') return EBADF;
          const oldRes = resolveParentAndLeaf(oldH.node, readPath(oldPathPtr, oldPathLen), false);
          const newRes = resolveParentAndLeaf(newH.node, readPath(newPathPtr, newPathLen), true);
          if (typeof oldRes === 'number') return oldRes;
          if (typeof newRes === 'number') return newRes;
          if (!oldRes.leaf || !newRes.leaf) return EINVAL;
          const target = oldRes.parent.entries.get(oldRes.leaf);
          if (!target) return ENOENT;
          if (target.kind === 'dir') return EISDIR;
          if (newRes.parent.entries.has(newRes.leaf)) return EEXIST;
          newRes.parent.entries.set(newRes.leaf, target);
          return ESUCCESS;
        },

        path_symlink(): number {
          return ENOSYS;
        },

        path_readlink(): number {
          return EINVAL;
        },
      };

      const instance = await WebAssembly.instantiate(wasmModule, {
        wasi_snapshot_preview1: wasiImports,
      });
      const exportsObj = instance.exports as { memory: WebAssembly.Memory; _start: () => void };
      memoryRef = exportsObj.memory;

      let exitCode = 0;
      try {
        exportsObj._start();
      } catch (err) {
        if (err instanceof WasiExitError) {
          exitCode = err.code;
        } else {
          throw err;
        }
      } finally {
        runOptions.stdout?.(null);
        runOptions.stderr?.(null);
      }

      if (exitCode === 0 && capturePath !== null && stdoutBinaryChunks.length > 0) {
        const totalLen = stdoutBinaryChunks.reduce((s, c) => s + c.byteLength, 0);
        const merged = new Uint8Array(totalLen);
        let off = 0;
        for (const chunk of stdoutBinaryChunks) {
          merged.set(chunk, off);
          off += chunk.byteLength;
        }
        const dst = resolveParentAndLeaf(rootDir, capturePath, true);
        if (typeof dst !== 'number' && dst.leaf) {
          dst.parent.entries.set(dst.leaf, makeFile(merged, false));
        }
      }

      rootDir.entries.delete('tmp');
      const exported = exportDir(rootDir, baseTopKeys);
      if (exitCode !== 0) {
        const exitErr = new WasiExitError(exitCode);
        exitErr.files = exported;
        throw exitErr;
      }
      return exported;
    },
  };
}
