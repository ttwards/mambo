// SPDX-License-Identifier: Apache-2.0
/**
 * `arm-none-eabi-gdb-wasm` 跨环境宿主封装（Browser / Web Worker / Node.js 24+）
 *
 * 职责：
 * 1. 检测运行时 WebAssembly JSPI (`WebAssembly.Suspending` & `WebAssembly.promising`) 能力。
 * 2. 通过 `gzip-loader` 流式拉取解压并校验 `gdb.wasm.gz` (`\0asm` 魔数) 与 `gdb.js` (`createGdb` 工厂)。
 * 3. 构建 Emscripten 虚拟字符设备 `/dev/remote`、`/dev/input`、`/dev/output`、`/dev/errors`，
 *    挂载目标 ELF 文件并启动 `arm-none-eabi-gdb` MI3 调试会话（与 arm-none-eabi-gdb-wasm MIT 逻辑兼容）。
 */

import {
  assertMagicBytes,
  fetchGzipAndValidate,
  isHtmlFallbackPayload,
} from './gzip-loader.ts';
import { textDecoder, textEncoder } from './types.ts';

const POLLIN = 1;
const POLLOUT = 4;
const EAGAIN = 6;

// ==================== 类型定义 ====================

interface EmscriptenErrnoErrorCtor {
  new (errno: number): Error;
}

interface EmscriptenStream {
  tty?: { ops: Record<string, unknown> };
}

interface EmscriptenFsNode {
  notifyListeners(mask: number): void;
}

interface EmscriptenFs {
  ErrnoError: EmscriptenErrnoErrorCtor;
  mkdirTree(path: string): void;
  writeFile(path: string, data: Uint8Array | string): void;
  makedev(major: number, minor: number): number;
  registerDevice(
    dev: number,
    ops: {
      open(stream: EmscriptenStream): void;
      close(): void;
      read(stream: EmscriptenStream, buffer: Uint8Array, offset: number, length: number): number;
      write(stream: EmscriptenStream, buffer: Uint8Array, offset: number, length: number): number;
      poll(): number;
    }
  ): void;
  mkdev(path: string, mode: number, dev: number): void;
  lookupPath(path: string): { node: EmscriptenFsNode };
  getStream(fd: number): EmscriptenStream;
  close(stream: EmscriptenStream): void;
  open(path: string, flags: number): EmscriptenStream;
}

export interface GdbEmscriptenModule {
  FS: EmscriptenFs;
  callMain(args?: string[]): number | Promise<number>;
}

/** `dist/gdb.js` 导出的 Emscripten 工厂函数签名 */
export type CreateGdbFactory = (options?: Record<string, unknown>) => Promise<GdbEmscriptenModule>;

export type GdbWasmBinary = Uint8Array | ArrayBuffer | ArrayBufferView | WebAssembly.Module;

export interface GdbWasmLoadProgress {
  phase: 'wasm' | 'js' | 'ready';
  loadedBytes: number;
  totalBytes: number | null;
}

export interface LoadGdbWasmAssetsOptions {
  /** `gdb.wasm.gz` 或 `gdb.wasm` 地址（若已直接提供 `wasmBytes` 则可选） */
  wasmGzUrl?: string;
  /** `gdb.js` 或 `gdb.js.gz` 地址（若已直接提供 `createGdb` 则可选） */
  gdbJsUrl?: string;
  /** 可选：测试或离线场景直接注入 `createGdb` 工厂函数 */
  createGdb?: CreateGdbFactory;
  /** 可选：测试或离线场景直接注入 `gdb.wasm` 字节流或预编译模块 */
  wasmBytes?: GdbWasmBinary;
  /** 可选：自定义 fetch 实现 */
  fetchImpl?: typeof fetch;
  /** 可选：gdb.wasm.gz 的内容 SHA-256（启用浏览器持久化本地缓存） */
  wasmContentHash?: string;
  /** 可选：命中本地持久化缓存时的回调 */
  onCacheHit?: (cachedBytes: number) => void;
  /** 可选：资源下载/加载进度回调 */
  onProgress?: (progress: GdbWasmLoadProgress) => void;
}

export interface GdbWasmAssets {
  createGdb: CreateGdbFactory;
  wasm: GdbWasmBinary;
}

export interface StartArmGdbOptions {
  createGdb: CreateGdbFactory;
  wasm: GdbWasmBinary;
  /** 启动前挂载到 Emscripten 内存文件系统的文件，例如 `{ '/zephyr.elf': elfBytes }` */
  files?: Record<string, Uint8Array | string>;
  /** GDB 命令行参数（不含程序名），默认 `['-nx', '--interpreter=mi3']` */
  args?: readonly string[];
  onStdout?: (text: string) => void;
  onStderr?: (text: string) => void;
  onRemote?: (bytes: Uint8Array) => void;
}

export interface ArmGdbSession {
  /** 向 GDB stdin (`/dev/input`) 写入命令文本（如 MI 指令加换行符） */
  stdin(text: string): void;
  /** 将 GDB RSP 服务端响应字节送入 `/dev/remote` */
  remote(bytes: Uint8Array): void;
  /** GDB 退出码 Promise */
  readonly exited: Promise<number>;
  /** 优雅终止当前 GDB 会话 */
  terminate(): void;
}

// ==================== 运行时能力检测 ====================

/** 检测当前运行时是否支持 WebAssembly JSPI (`WebAssembly.Suspending` 与 `WebAssembly.promising`) */
export function hasWasmJspi(): boolean {
  const wasmApi = globalThis.WebAssembly as
    | (typeof WebAssembly & { Suspending?: unknown; promising?: unknown })
    | undefined;
  return typeof wasmApi?.Suspending === 'function' && typeof wasmApi?.promising === 'function';
}

// ==================== 资产拉取与工厂加载 ====================

function extractCreateGdbFromSource(scriptSource: string, url: string): CreateGdbFactory {
  // 剥离 `#!/usr/bin/env node` shebang 以兼容 Function / 浏览器执行
  const cleaned = scriptSource.replace(/^#![^\r\n]*\r?\n/, '');
  const fakeModule: { exports: Record<string, unknown> | CreateGdbFactory } = { exports: {} };
  const fakeExports = fakeModule.exports;
  const globalReq = (globalThis as { require?: (id: string) => unknown }).require;
  const safeRequire =
    typeof globalReq === 'function'
      ? globalReq
      : () => ({
          readFileSync() {
            throw new Error('Wasm 已由宿主 instantiateWasm 注入，无需读取本地文件');
          },
        });

  const runner = new Function(
    'module',
    'exports',
    'require',
    `${cleaned}\nreturn typeof createGdb === "function" ? createGdb : (module.exports && typeof module.exports.default === "function" ? module.exports.default : module.exports);`
  ) as (
    mod: typeof fakeModule,
    exp: typeof fakeExports,
    req: (id: string) => unknown
  ) => unknown;

  const factory = runner(fakeModule, fakeExports, safeRequire);
  if (typeof factory !== 'function') {
    throw new Error(`加载 gdb.js [${url}] 成功，但未导出 createGdb 工厂函数`);
  }
  return factory as CreateGdbFactory;
}

async function loadCreateGdbViaBlobScript(scriptSource: string, url: string): Promise<CreateGdbFactory> {
  const doc = (globalThis as {
    document?: {
      createElement(tag: string): {
        src: string;
        onload: (() => void) | null;
        onerror: (() => void) | null;
        remove(): void;
      };
      head?: { appendChild(el: unknown): void };
      documentElement?: { appendChild(el: unknown): void };
    };
  }).document;
  if (!doc || typeof URL === 'undefined' || typeof URL.createObjectURL !== 'function') {
    throw new Error(`无法通过 Blob <script> 加载 gdb.js [${url}]`);
  }
  const cleaned = scriptSource.replace(/^#![^\r\n]*\r?\n/, '');
  const blobUrl = URL.createObjectURL(new Blob([cleaned], { type: 'application/javascript' }));
  try {
    await new Promise<void>((resolve, reject) => {
      const script = doc.createElement('script');
      script.src = blobUrl;
      script.onload = () => {
        script.remove();
        resolve();
      };
      script.onerror = () => {
        script.remove();
        reject(new Error(`浏览器 <script> 加载 gdb.js 失败 [${url}]`));
      };
      (doc.head ?? doc.documentElement)?.appendChild(script);
    });
    const factory = (globalThis as { createGdb?: unknown }).createGdb;
    if (typeof factory !== 'function') {
      throw new Error(`浏览器加载 gdb.js [${url}] 后未在全局找到 createGdb`);
    }
    return factory as CreateGdbFactory;
  } finally {
    URL.revokeObjectURL(blobUrl);
  }
}

function invokeImportScriptsWithoutAmd(importScriptsFn: (...urls: string[]) => void, url: string): CreateGdbFactory | null {
  const g = globalThis as Record<string, unknown>;
  const hadDefine = Object.prototype.hasOwnProperty.call(g, 'define');
  const prevDefine = g.define;
  try {
    // 防止 VS Code Web Extension Host Worker 中的 AMD loader 与 Emscripten UMD 尾部产生匿名 define 冲突
    if (typeof prevDefine === 'function') {
      g.define = undefined;
    }
    importScriptsFn(url);
    const factory = g.createGdb;
    return typeof factory === 'function' ? (factory as CreateGdbFactory) : null;
  } finally {
    if (typeof prevDefine === 'function') {
      if (hadDefine) {
        g.define = prevDefine;
      } else {
        delete g.define;
      }
    }
  }
}

async function loadCreateGdbScript(
  gdbJsUrl: string,
  fetchImpl?: typeof fetch,
  onProgress?: (progress: GdbWasmLoadProgress) => void
): Promise<CreateGdbFactory> {
  // 1. Classic Web Worker 无自定义 fetchImpl 时优先尝试原生 importScripts（已隔离 AMD define）
  const importScriptsFn = (globalThis as { importScripts?: (...urls: string[]) => void }).importScripts;
  if (!fetchImpl && typeof importScriptsFn === 'function') {
    try {
      const factory = invokeImportScriptsWithoutAmd(importScriptsFn, gdbJsUrl);
      if (factory) {
        onProgress?.({ phase: 'js', loadedBytes: 1, totalBytes: 1 });
        return factory;
      }
    } catch {
      // 回退到 fetch + Blob/Function（例如 Module Worker 或跨域/压缩资源）
    }
  }

  // 2. 通过 gzip-loader 流式拉取（同时兼容 .js 与 .js.gz），防 HTML fallback
  const jsBytes = await fetchGzipAndValidate(gdbJsUrl, {
    expected: 'any',
    fetchImpl,
    onProgress: (loadedBytes, totalBytes) => {
      onProgress?.({ phase: 'js', loadedBytes, totalBytes });
    },
  });
  if (isHtmlFallbackPayload(jsBytes)) {
    throw new Error(`加载 gdb.js [${gdbJsUrl}] 失败：检测到 HTML 回退页面而非 JavaScript 胶水代码`);
  }
  const source = textDecoder.decode(jsBytes);

  // 2b. Classic Web Worker 场景下优先走 Blob + importScripts，无需 'unsafe-eval'
  if (typeof importScriptsFn === 'function' && typeof URL !== 'undefined' && typeof URL.createObjectURL === 'function') {
    const cleaned = source.replace(/^#![^\r\n]*\r?\n/, '');
    const blobUrl = URL.createObjectURL(new Blob([cleaned], { type: 'application/javascript' }));
    try {
      const factory = invokeImportScriptsWithoutAmd(importScriptsFn, blobUrl);
      if (factory) {
        return factory;
      }
    } catch {
      // 回退到 Function
    } finally {
      URL.revokeObjectURL(blobUrl);
    }
  }

  try {
    return extractCreateGdbFromSource(source, gdbJsUrl);
  } catch (evalErr) {
    // 3. 若宿主 CSP 禁止 new Function，则在浏览器主线程回退 Blob <script>
    if (typeof (globalThis as { document?: unknown }).document !== 'undefined') {
      return loadCreateGdbViaBlobScript(source, gdbJsUrl);
    }
    throw evalErr;
  }
}

function validateInjectedWasm(wasm: GdbWasmBinary, label: string): GdbWasmBinary {
  if (wasm instanceof Uint8Array) {
    assertMagicBytes(wasm, 'wasm', label);
    return wasm;
  }
  if (wasm instanceof ArrayBuffer) {
    assertMagicBytes(new Uint8Array(wasm), 'wasm', label);
    return wasm;
  }
  if (ArrayBuffer.isView(wasm)) {
    assertMagicBytes(new Uint8Array(wasm.buffer, wasm.byteOffset, wasm.byteLength), 'wasm', label);
    return wasm;
  }
  return wasm;
}

/**
 * 流式拉取并校验 `arm-none-eabi-gdb-wasm` 资产（`gdb.wasm.gz` + `gdb.js`）。
 * 支持 Worker `importScripts`、浏览器 `Blob`/`Function` 以及测试直接注入 `createGdb` + `wasmBytes`。
 */
export async function loadGdbWasmAssets(options: LoadGdbWasmAssetsOptions): Promise<GdbWasmAssets> {
  let wasm: GdbWasmBinary;
  if (options.wasmBytes !== undefined) {
    wasm = validateInjectedWasm(options.wasmBytes, options.wasmGzUrl ?? '<injected-gdb.wasm>');
  } else {
    if (!options.wasmGzUrl) {
      throw new TypeError('loadGdbWasmAssets 需要提供 wasmGzUrl 或 wasmBytes');
    }
    wasm = await fetchGzipAndValidate(options.wasmGzUrl, {
      expected: 'wasm',
      fetchImpl: options.fetchImpl,
      contentHash: options.wasmContentHash,
      onCacheHit: options.onCacheHit,
      onProgress: (loadedBytes, totalBytes) => {
        options.onProgress?.({ phase: 'wasm', loadedBytes, totalBytes });
      },
    });
  }

  let createGdb: CreateGdbFactory;
  if (options.createGdb !== undefined) {
    createGdb = options.createGdb;
  } else {
    if (!options.gdbJsUrl) {
      throw new TypeError('loadGdbWasmAssets 需要提供 gdbJsUrl 或 createGdb');
    }
    createGdb = await loadCreateGdbScript(options.gdbJsUrl, options.fetchImpl, options.onProgress);
  }

  options.onProgress?.({ phase: 'ready', loadedBytes: 0, totalBytes: 0 });
  return { createGdb, wasm };
}

// ==================== 字符设备与会话启动 ====================

function createStreamDecoder(callback: (text: string) => void): (bytes: Uint8Array) => void {
  const decoder = new TextDecoder();
  return (bytes: Uint8Array) => {
    const text = decoder.decode(bytes, { stream: true });
    if (text.length > 0) callback(text);
  };
}

function registerCharDevice(
  FS: EmscriptenFs,
  path: string,
  major: number,
  onWrite: (bytes: Uint8Array) => void,
  options?: { terminal?: boolean }
): { push(bytes: Uint8Array): void } {
  const queue: number[] = [];
  const devId = FS.makedev(major, 0);
  const terminal = Boolean(options?.terminal);

  FS.registerDevice(devId, {
    open(stream: EmscriptenStream) {
      if (terminal) stream.tty = { ops: {} };
    },
    close() {},
    read(_stream: EmscriptenStream, buffer: Uint8Array, offset: number, length: number): number {
      if (queue.length === 0) {
        throw new FS.ErrnoError(EAGAIN);
      }
      const bytes = queue.splice(0, length);
      buffer.set(bytes, offset);
      return bytes.length;
    },
    write(_stream: EmscriptenStream, buffer: Uint8Array, offset: number, length: number): number {
      // Emscripten 传入有符号 HEAP8 视图，拷贝为无符号 Uint8Array
      const chunk = new Uint8Array(buffer.buffer, buffer.byteOffset + offset, length).slice();
      onWrite(chunk);
      return length;
    },
    poll(): number {
      return (queue.length > 0 ? POLLIN : 0) | POLLOUT;
    },
  });

  FS.mkdev(path, 0o666, devId);
  const node = FS.lookupPath(path).node;
  return {
    push(bytes: Uint8Array): void {
      for (let i = 0; i < bytes.byteLength; i++) {
        queue.push(bytes[i]);
      }
      node.notifyListeners(POLLIN);
    },
  };
}

function instantiateGdbWasm(
  wasm: GdbWasmBinary,
  imports: WebAssembly.Imports
): Promise<WebAssembly.Instance> {
  if (wasm instanceof WebAssembly.Module) {
    return WebAssembly.instantiate(wasm, imports);
  }
  let source: BufferSource;
  if (wasm instanceof ArrayBuffer) {
    source = wasm;
  } else {
    const copy = new Uint8Array(wasm.byteLength);
    copy.set(new Uint8Array(wasm.buffer, wasm.byteOffset, wasm.byteLength));
    source = copy;
  }
  return WebAssembly.instantiate(source, imports).then((res) =>
    'instance' in res ? res.instance : res
  );
}

/**
 * 启动 `arm-none-eabi-gdb-wasm` 调试会话：
 * - 挂载 `files`（如 `{ '/zephyr.elf': elfBytes }`）
 * - 创建 `/dev/remote`、`/dev/input`、`/dev/output`、`/dev/errors` 虚拟字符设备并重定向 fd 0/1/2
 * - 以默认 `['-nx', '--interpreter=mi3']` 调用 `Module.callMain([...args])`
 */
export async function startArmGdbSession(options: StartArmGdbOptions): Promise<ArmGdbSession> {
  if (!hasWasmJspi()) {
    throw new Error(
      'arm-none-eabi-gdb-wasm 需要 WebAssembly JSPI (WebAssembly.Suspending / promising)。' +
        '请使用 Chromium 137+ 浏览器，或在 Node 24 中启用 --experimental-wasm-jspi --experimental-wasm-exnref。'
    );
  }
  if (typeof options.createGdb !== 'function' || !options.wasm) {
    throw new TypeError('startArmGdbSession 需要有效的 createGdb 工厂函数与 wasm 模块/字节流');
  }

  const onStdout = options.onStdout ?? ((text: string) => console.log(text));
  const onStderr = options.onStderr ?? ((text: string) => console.error(text));
  const onRemote = options.onRemote ?? (() => {});
  const files = options.files ?? {};
  const args = options.args ?? ['-nx', '--interpreter=mi3'];

  const nodeProcess = (globalThis as { process?: { exitCode?: number } }).process;
  let hostExitCode = nodeProcess?.exitCode;

  let wasmRef: GdbWasmBinary | undefined = options.wasm;
  let rejectInstantiation!: (err: unknown) => void;
  const instantiationFailure = new Promise<never>((_resolve, reject) => {
    rejectInstantiation = reject;
  });

  const Module = await Promise.race([
    instantiationFailure,
    options.createGdb({
      print: (line: string) => onStdout(`${line}\n`),
      printErr: (line: string) => onStderr(`${line}\n`),
      onExit: () => {
        hostExitCode = nodeProcess?.exitCode;
      },
      instantiateWasm(
        imports: WebAssembly.Imports,
        receiveInstance: (instance: WebAssembly.Instance) => void
      ) {
        const target = wasmRef;
        // 释放对 6MB Wasm 字节的闭包引用
        wasmRef = undefined;
        if (!target) {
          rejectInstantiation(new Error('重复调用 instantiateWasm'));
          return {};
        }
        instantiateGdbWasm(target, imports).then(receiveInstance).catch(rejectInstantiation);
        return {};
      },
    }),
  ]);

  const { FS } = Module;
  for (const [rawPath, data] of Object.entries(files)) {
    const fullPath = rawPath.startsWith('/') ? rawPath : `/${rawPath}`;
    const lastSlash = fullPath.lastIndexOf('/');
    const dir = lastSlash > 0 ? fullPath.slice(0, lastSlash) : '/';
    if (dir !== '/') {
      FS.mkdirTree(dir);
    }
    FS.writeFile(fullPath, data);
  }

  let terminated = false;
  let exitedDone = false;

  const remoteDev = registerCharDevice(
    FS,
    '/dev/remote',
    64,
    (bytes) => {
      if (!terminated) onRemote(bytes);
    },
    { terminal: true }
  );
  const inputDev = registerCharDevice(FS, '/dev/input', 65, () => {});
  registerCharDevice(
    FS,
    '/dev/output',
    66,
    createStreamDecoder((text) => {
      if (!terminated) onStdout(text);
    })
  );
  registerCharDevice(
    FS,
    '/dev/errors',
    67,
    createStreamDecoder((text) => {
      if (!terminated) onStderr(text);
    })
  );

  // 替换 Emscripten 默认行缓冲 TTY，使 GDB MI/提示符实时输出且不按 24 行分页
  FS.close(FS.getStream(0));
  FS.open('/dev/input', 0);
  FS.close(FS.getStream(1));
  FS.open('/dev/output', 1);
  FS.close(FS.getStream(2));
  FS.open('/dev/errors', 1);

  const exited = Promise.resolve(Module.callMain([...args]))
    .then((code) => (typeof code === 'number' ? code : 0))
    .finally(() => {
      exitedDone = true;
      if (nodeProcess) {
        nodeProcess.exitCode = hostExitCode;
      }
    });

  const isMiMode = args.some((a) => a.includes('--interpreter=mi'));

  return {
    stdin(text: string): void {
      if (terminated || exitedDone) return;
      inputDev.push(textEncoder.encode(text));
    },
    remote(bytes: Uint8Array): void {
      if (terminated || exitedDone) return;
      remoteDev.push(bytes);
    },
    exited,
    terminate(): void {
      if (terminated || exitedDone) return;
      terminated = true;
      try {
        inputDev.push(textEncoder.encode(isMiMode ? '-gdb-exit\n' : 'set confirm off\nquit\n'));
      } catch {
        // 忽略关闭期间异常
      }
    },
  };
}
