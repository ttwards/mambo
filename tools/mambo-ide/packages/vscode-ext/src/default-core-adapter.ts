// SPDX-License-Identifier: Apache-2.0
/**
 * Default @mambo/core adapter wired automatically by mambo-vscode on activation.
 * Resolves all toolchain/SDK assets relative to the same-origin site root so both
 * localhost testing and GitHub Pages subpath deployments work cleanly.
 */

import * as vscode from 'vscode';
import {
  BOARD_SPECS,
  CortexMRspServer,
  HW_BRIDGE_CHANNEL,
  MamboCompilerPipeline,
  ObjectCache,
  PyodideConfigScheduler,
  STLINK_PIDS,
  ST_VENDOR_ID,
  WebUsbStLinkDriver,
  WebHidCmsisDapDriver,
  clearPersistentAssetCache,
  createBrowserConfigCodegenRunner,
  createCmsisDapDebugTransport,
  createStLinkDebugTransport,
  createWasiLlvmApplication,
  decodeMsdkContainer,
  fetchGzipAndValidate,
  fetchGzipJson,
  fetchGzipWasmModule,
  fileTreeToFlatMap,
  flatMapToFileTree,
  hasWasmJspi,
  inspectCortexMCrash,
  loadGdbWasmAssets,
  parseCMakeLists,
  parseCompilerDiagnostics,
  parseDotConfig,
  requestCmsisDapHidDevice,
  requestStLinkUsbDevice,
  sha256Hex,
  startArmGdbSession,
  stlinkKhzToSwdDivisor,
  textDecoder,
  textEncoder,
  toBytes,
  validateFirmwareImage,
  type BrowserConfigCodegenResult,
  type ConfigCodegenArtifacts,
  type CrashInspectionReport,
  type DownloadProgressCallback,
  type GdbWasmAssets,
  type PipelineBoardManifest,
  type PipelineToolchainRunner,
  type SwdTraceTransport,
  type ToolchainExecResult,
  type VirtualFileTree,
} from '../../core/src/index.ts';

function formatBytesMb(bytes: number): string {
  return `${(bytes / (1024 * 1024)).toFixed(1)} MB`;
}

function makeProgressReporter(
  label: string,
  onLog?: (line: string) => void
): DownloadProgressCallback {
  let lastPct = -10;
  let lastMb = -2;
  return (loaded, total) => {
    const mb = loaded / (1024 * 1024);
    if (total && total > 0) {
      const pct = Math.min(100, Math.round((loaded / total) * 100));
      if (pct - lastPct >= 20 || pct === 100) {
        lastPct = pct;
        onLog?.(`[download] ${label}: ${pct}% (${formatBytesMb(loaded)} / ${formatBytesMb(total)})`);
      }
    } else if (mb - lastMb >= 2) {
      lastMb = mb;
      onLog?.(`[download] ${label}: ${formatBytesMb(loaded)}`);
    }
  };
}

async function runWithNotificationProgress<T>(
  title: string,
  task: (report: (message: string, increment?: number) => void) => Promise<T>
): Promise<T> {
  const win = vscode.window as unknown as {
    withProgress?: <R>(
      options: { location: number; title: string; cancellable?: boolean },
      cb: (progress: { report(v: { message?: string; increment?: number }): void }) => Promise<R>
    ) => PromiseLike<R>;
  };
  const loc = (vscode as { ProgressLocation?: { Notification?: number } }).ProgressLocation?.Notification ?? 15;
  if (typeof win?.withProgress === 'function') {
    return win.withProgress({ location: loc, title, cancellable: false }, (progress) =>
      task((message, increment) => progress.report({ message, increment }))
    );
  }
  return task(() => {});
}
import type {
  BuildArtifactResult,
  BuildOptions,
  ElfSymbolEntry,
  FlashResult,
  FlashRunnerId,
  MamboCoreAdapter,
  SdkMetadataSnapshot,
  SupportedBoardId,
  TargetFaultSnapshot,
} from './types';
import type { MamboFsProvider } from './mambo-fs-provider';

interface SdkTextBundle {
  board?: string;
  files: Record<string, string>;
}

interface RawManifest {
  board?: string;
  fullName?: string;
  mcu?: string;
  mamboCommit?: string | null;
  zephyrCommit?: string | null;
  pythonFileCount?: number;
  tier1Archives?: string[];
  staticArchives?: string[];
  tiers?: {
    isaRuntime?: { archives?: string[] };
    sdkSources?: { fileCount?: number; pythonFileCount?: number };
    prewarmedObjs?: { objectCount?: number };
  };
  commonFlags?: string[];
  commonDefines?: string[];
  commonIncludes?: string[];
  includeDirs?: string[];
  includes?: string[];
  linkerScriptPath?: string;
  linkerScript?: string;
  linkerFlags?: string[];
  baselineConfig?: {
    dotConfig: string;
    zephyrDts: string;
    autoconfH: string;
    devicetreeGeneratedH: string;
  };
  sourceRules?: Array<{
    source: string;
    flags?: string[];
    defines?: string[];
    includes?: string[];
  }>;
  sources?: Array<{
    path: string;
    tier?: 'tier2-sdk' | 'user' | 'override';
    extraFlags?: string[];
    extraIncludes?: string[];
    extraDefines?: string[];
  }>;
}

interface ClangResBundle {
  resourceDir?: string;
  resourceVersion?: string;
  files?: Record<string, string>;
}

type SdkVariant = 'standard' | 'tracing';
type SdkCacheKey = `${SupportedBoardId}:${SdkVariant}`;

interface LoadedBoardSdkBundle {
  variant: SdkVariant;
  manifest: PipelineBoardManifest;
  rawManifest: RawManifest;
  meta: SdkMetadataSnapshot;
  sdkFiles: Record<string, string | Uint8Array>;
  prewarmRawBytes?: Uint8Array;
}

interface AssetsManifestSnapshot {
  fileHashes?: Record<string, { size: number; sha256: string }>;
  formatter?: {
    clangFormatWasmGz?: string;
  };
  lsp?: {
    webTreeSitterJs?: string;
    treeSitterWasmGz?: string;
    treeSitterCWasmGz?: string;
  };
}

interface ConnectedProbeEntry {
  kind: 'stlink' | 'cmsis-dap';
  vendorId: number;
  productId: number;
  serialNumber?: string;
  productName?: string;
  index?: number;
}

const CORTEX_M_DHCSR_ADDR = 0xe000edf0;
const CORTEX_M_DCRSR_ADDR = 0xe000edf4;
const CORTEX_M_DCRDR_ADDR = 0xe000edf8;
const DHCSR_S_HALT = 1 << 17;
const DHCSR_S_REGRDY = 1 << 16;

function normalizeAssetRelPath(raw: string): string {
  return raw.trim().replace(/^\/+/, '').replace(/^assets\//, '');
}

async function queryHwBridge<T>(
  requestType: string,
  responseType: string,
  extraPayload: Record<string, unknown> = {},
  timeoutMs = 2000
): Promise<T | null> {
  if (typeof BroadcastChannel !== 'function') return null;
  const id = `hwq-${Date.now()}-${Math.random().toString(36).slice(2, 8)}`;
  return new Promise<T | null>((resolve) => {
    let settled = false;
    const ch = new BroadcastChannel(HW_BRIDGE_CHANNEL);
    const finish = (val: T | null) => {
      if (settled) return;
      settled = true;
      clearTimeout(timer);
      try {
        ch.close();
      } catch {
        // ignore
      }
      resolve(val);
    };
    const timer = setTimeout(() => finish(null), timeoutMs);
    ch.onmessage = (ev: MessageEvent<Record<string, unknown>>) => {
      const msg = ev.data;
      if (!msg || msg.id !== id || msg.type !== responseType) return;
      finish(msg as unknown as T);
    };
    try {
      ch.postMessage({ type: requestType, id, ...extraPayload });
    } catch {
      finish(null);
    }
  });
}

const DEFAULT_BOARD_CPU_FREQ_HZ: Record<SupportedBoardId, number> = {
  robomaster_board_c: 168_000_000,
  robomaster_board_a: 180_000_000,
  dm_mc02: 480_000_000,
};

function parseSdkIndexHasTracing(indexData: unknown, board: SupportedBoardId): boolean | null {
  if (!indexData || typeof indexData !== 'object') return null;
  const tracingSlug = `${board}-tracing`;

  if (Array.isArray(indexData)) {
    const names = indexData
      .map((item) => {
        if (typeof item === 'string') return item;
        if (item && typeof item === 'object') {
          const obj = item as Record<string, unknown>;
          return String(obj.id ?? obj.dir ?? obj.slug ?? obj.name ?? '');
        }
        return '';
      })
      .filter(Boolean);
    if (names.includes(tracingSlug)) return true;
    return names.length > 0 ? false : null;
  }

  const root = indexData as Record<string, unknown>;
  if (Object.prototype.hasOwnProperty.call(root, tracingSlug)) {
    return Boolean(root[tracingSlug]);
  }

  const variantsObj = root.variants;
  if (variantsObj && typeof variantsObj === 'object' && !Array.isArray(variantsObj)) {
    const boardVariants = (variantsObj as Record<string, unknown>)[board];
    if (Array.isArray(boardVariants)) {
      return boardVariants.includes('tracing') || boardVariants.includes(tracingSlug);
    }
    if (boardVariants && typeof boardVariants === 'object') {
      const bv = boardVariants as Record<string, unknown>;
      if ('tracing' in bv) return Boolean(bv.tracing);
    }
  }

  for (const field of ['directories', 'sdks', 'boards', 'entries'] as const) {
    const col = root[field];
    if (!col) continue;
    if (Array.isArray(col)) {
      let hasMatchedTracing = false;
      for (const item of col) {
        if (typeof item === 'string' && item === tracingSlug) {
          hasMatchedTracing = true;
          break;
        }
        if (item && typeof item === 'object') {
          const obj = item as Record<string, unknown>;
          const id = String(obj.id ?? obj.dir ?? obj.slug ?? obj.name ?? '');
          if (
            id === tracingSlug ||
            (obj.board === board && (obj.variant === 'tracing' || obj.tracing === true))
          ) {
            hasMatchedTracing = true;
            break;
          }
        }
      }
      if (hasMatchedTracing) return true;
      if (col.length > 0) return false;
    } else if (typeof col === 'object') {
      const map = col as Record<string, unknown>;
      if (Object.prototype.hasOwnProperty.call(map, tracingSlug)) {
        return Boolean(map[tracingSlug]);
      }
      const boardEntry = map[board];
      if (boardEntry && typeof boardEntry === 'object') {
        const be = boardEntry as Record<string, unknown>;
        if ('tracing' in be) return Boolean(be.tracing);
        if (Array.isArray(be.variants)) {
          return be.variants.includes('tracing') || be.variants.includes(tracingSlug);
        }
      }
      if (Object.keys(map).length > 0) return false;
    }
  }

  const directBoard = root[board];
  if (directBoard && typeof directBoard === 'object') {
    const db = directBoard as Record<string, unknown>;
    if ('tracing' in db) return Boolean(db.tracing);
    if (Array.isArray(db.variants)) {
      return db.variants.includes('tracing') || db.variants.includes(tracingSlug);
    }
    return false;
  }

  return null;
}

function parseCpuFreqHzFromDotConfig(
  dotConfig: string | undefined,
  board: SupportedBoardId
): number {
  if (dotConfig) {
    const m = dotConfig.match(/^CONFIG_SYS_CLOCK_HW_CYCLES_PER_SEC=(\d+|0x[0-9a-fA-F]+)/m);
    if (m?.[1]) {
      const parsed = m[1].startsWith('0x') || m[1].startsWith('0X')
        ? Number.parseInt(m[1], 16)
        : Number.parseInt(m[1], 10);
      if (Number.isFinite(parsed) && parsed > 0) {
        return parsed;
      }
    }
  }
  return DEFAULT_BOARD_CPU_FREQ_HZ[board];
}

async function readAlignedSwdMemory(
  rawRead32: (alignedAddr: number, alignedLen: number) => Promise<Uint8Array>,
  addr: number,
  length: number
): Promise<Uint8Array> {
  if (length <= 0) return new Uint8Array(0);
  const uAddr = addr >>> 0;
  const alignedStart = (uAddr & ~3) >>> 0;
  const lead = uAddr - alignedStart;
  const alignedLen = ((lead + length + 3) & ~3) >>> 0;
  const block = await rawRead32(alignedStart, alignedLen);
  if (lead === 0 && alignedLen === length) {
    return block;
  }
  return block.slice(lead, lead + length);
}

export interface DefaultCoreAdapterOptions {
  /** Base URL ending with `/` pointing to the same-origin `assets/` directory. */
  assetsBaseUrl: string;
  fs: MamboFsProvider;
}

const BINUTIL_ALIAS_MAP: Record<string, string> = {
  objdump: 'llvm-objdump',
  'llvm-objdump': 'llvm-objdump',
  readelf: 'llvm-readelf',
  'llvm-readelf': 'llvm-readelf',
  readobj: 'llvm-readobj',
  'llvm-readobj': 'llvm-readobj',
  addr2line: 'llvm-addr2line',
  'llvm-addr2line': 'llvm-addr2line',
  symbolizer: 'llvm-symbolizer',
  'llvm-symbolizer': 'llvm-symbolizer',
  nm: 'llvm-nm',
  'llvm-nm': 'llvm-nm',
  size: 'llvm-size',
  'llvm-size': 'llvm-size',
  objcopy: 'llvm-objcopy',
  'llvm-objcopy': 'llvm-objcopy',
  strip: 'llvm-strip',
  'llvm-strip': 'llvm-strip',
  ar: 'llvm-ar',
  'llvm-ar': 'llvm-ar',
  ranlib: 'llvm-ranlib',
  'llvm-ranlib': 'llvm-ranlib',
  'c++filt': 'llvm-cxxfilt',
  cxxfilt: 'llvm-cxxfilt',
  'llvm-cxxfilt': 'llvm-cxxfilt',
};

export function resolveLlvmBinutilName(tool: string): string {
  const base = tool.trim().replace(/^.*\//, '').replace(/^.*\\/, '').toLowerCase();
  const stripped = base.replace(/^arm-(?:zephyr|none)-eabi-/, '');
  return BINUTIL_ALIAS_MAP[stripped] ?? BINUTIL_ALIAS_MAP[base] ?? stripped;
}

function normalizeVirtualPath(rawPath: string): string {
  const segs = rawPath.replace(/\\/g, '/').split('/');
  const out: string[] = [];
  for (const s of segs) {
    if (!s || s === '.') continue;
    if (s === '..') {
      out.pop();
    } else {
      out.push(s);
    }
  }
  return out.join('/');
}

function decodeChunks(chunks: Uint8Array[]): string {
  if (chunks.length === 0) return '';
  if (chunks.length === 1) return textDecoder.decode(chunks[0]);
  const total = chunks.reduce((s, c) => s + c.byteLength, 0);
  const merged = new Uint8Array(total);
  let off = 0;
  for (const c of chunks) {
    merged.set(c, off);
    off += c.byteLength;
  }
  return textDecoder.decode(merged);
}

function joinUrl(base: string, rel: string): string {
  const normalizedBase = base.endsWith('/') ? base : `${base}/`;
  return `${normalizedBase}${rel.replace(/^\/+/, '')}`;
}

function parseElfSymtab(elfBytes: Uint8Array, filter?: string): ElfSymbolEntry[] {
  if (elfBytes.byteLength < 52) return [];
  const view = new DataView(elfBytes.buffer, elfBytes.byteOffset, elfBytes.byteLength);
  if (view.getUint32(0, true) !== 0x464c457f) return [];

  const eShoff = view.getUint32(32, true);
  const eShentsize = view.getUint16(46, true);
  const eShnum = view.getUint16(48, true);
  if (eShoff === 0 || eShentsize < 40 || eShnum === 0) return [];

  const readCStr = (tableOff: number, tableSize: number, strOff: number): string => {
    const start = tableOff + strOff;
    if (start >= tableOff + tableSize || start >= elfBytes.byteLength) return '';
    let end = start;
    while (end < elfBytes.byteLength && end < tableOff + tableSize && elfBytes[end] !== 0) {
      end++;
    }
    return textDecoder.decode(elfBytes.subarray(start, end));
  };

  let symOff = 0;
  let symSize = 0;
  let symEntSize = 16;
  let strOff = 0;
  let strSize = 0;

  for (let i = 0; i < eShnum; i++) {
    const sh = eShoff + i * eShentsize;
    if (sh + 40 > elfBytes.byteLength) break;
    const shType = view.getUint32(sh + 4, true);
    if (shType === 2 /* SHT_SYMTAB */) {
      symOff = view.getUint32(sh + 16, true);
      symSize = view.getUint32(sh + 20, true);
      const linkIdx = view.getUint32(sh + 24, true);
      symEntSize = Math.max(16, view.getUint32(sh + 36, true));
      const strSh = eShoff + linkIdx * eShentsize;
      if (strSh + 40 <= elfBytes.byteLength) {
        strOff = view.getUint32(strSh + 16, true);
        strSize = view.getUint32(strSh + 20, true);
      }
      break;
    }
  }

  if (symOff === 0 || symSize === 0 || strOff === 0) return [];

  const q = filter?.trim().toLowerCase() ?? '';
  const entries: ElfSymbolEntry[] = [];
  const count = Math.floor(symSize / symEntSize);

  for (let i = 0; i < count; i++) {
    const off = symOff + i * symEntSize;
    if (off + 16 > elfBytes.byteLength) break;
    const stName = view.getUint32(off, true);
    const stValue = view.getUint32(off + 4, true);
    const stSize = view.getUint32(off + 8, true);
    const stInfo = elfBytes[off + 12];
    const stType = stInfo & 0x0f;
    if (stName === 0 || stValue === 0) continue;

    const name = readCStr(strOff, strSize, stName);
    if (!name || name.startsWith('$')) continue;
    if (q && !name.toLowerCase().includes(q)) continue;

    const section =
      stValue >= 0x20000000 && stValue < 0x30000000
        ? '.ram'
        : stValue >= 0x10000000 && stValue < 0x10020000
          ? '.ccm'
          : stValue >= 0x08000000 && stValue < 0x08200000
            ? '.flash'
            : '.other';

    entries.push({
      name,
      address: stValue,
      addressHex: `0x${stValue.toString(16).toUpperCase().padStart(8, '0')}`,
      size: stSize,
      section,
      type: stType === 2 ? 'function' : stType === 1 ? 'object' : 'other',
    });
  }

  return entries;
}

function normalizeManifest(raw: RawManifest, board: SupportedBoardId): PipelineBoardManifest {
  const tier1 =
    raw.tier1Archives && raw.tier1Archives.length > 0
      ? raw.tier1Archives
      : raw.tiers?.isaRuntime?.archives && raw.tiers.isaRuntime.archives.length > 0
        ? raw.tiers.isaRuntime.archives
        : (raw.staticArchives ?? []).filter((a) => /lib(c|m|gcc)\.a$/i.test(a));

  const sourcesFromRules = (raw.sourceRules ?? []).map((r) => ({
    path: r.source.replace(/^\/+/, ''),
    tier: 'tier2-sdk' as const,
    extraFlags: r.flags,
    extraIncludes: r.includes?.map((p) => p.replace(/^\/+/, '')),
    extraDefines: r.defines,
  }));

  const normalizedSources =
    raw.sources && raw.sources.length > 0
      ? raw.sources.map((s) => ({
          path: s.path.replace(/^\/+/, ''),
          tier: s.tier ?? 'tier2-sdk',
          extraFlags: s.extraFlags,
          extraIncludes: s.extraIncludes?.map((p) => p.replace(/^\/+/, '')),
          extraDefines: s.extraDefines,
        }))
      : sourcesFromRules;

  const rawIncludes = raw.includeDirs ?? raw.commonIncludes ?? raw.includes ?? [];

  return {
    board,
    tier1Archives: tier1.map((a) => a.replace(/^\/+/, '')),
    commonFlags: raw.commonFlags ?? ['-Os', '-ffunction-sections', '-fdata-sections'],
    commonDefines: raw.commonDefines ?? [],
    includeDirs: rawIncludes.map((p) => p.replace(/^\/+/, '')),
    linkerScriptPath: (raw.linkerScriptPath ?? raw.linkerScript ?? 'reference/linker.cmd').replace(/^\/+/, ''),
    linkerFlags: raw.linkerFlags ?? ['--gc-sections', '-Map=build/zephyr/zephyr.map'],
    sources: normalizedSources,
  };
}

export class DefaultMamboCoreAdapter implements MamboCoreAdapter {
  private readonly assetsBaseUrl: string;
  private readonly fs: MamboFsProvider;
  private readonly objectCaches = new Map<SdkCacheKey, ObjectCache>();
  private readonly codegenByVariant = new Map<SdkVariant, PyodideConfigScheduler>();
  private wasmModulePromise?: Promise<WebAssembly.Module>;
  private clangResPromise?: Promise<{ resourceDir: string; files: Record<string, string> }>;
  private readonly sdkCache = new Map<SdkCacheKey, Promise<LoadedBoardSdkBundle>>();
  private readonly tracingSdkAvailability = new Map<SupportedBoardId, boolean>();
  private sdkIndexPromise?: Promise<unknown>;
  private assetsManifestPromise?: Promise<AssetsManifestSnapshot | null>;
  private clangFormatWasmPromise?: Promise<Uint8Array | null>;
  private treeSitterAssetsPromise?: Promise<{
    jsUrl: string;
    coreWasmBytes: Uint8Array;
    cWasmBytes: Uint8Array;
  } | null>;
  private stm32PackageIndexPromise?: Promise<unknown | null>;
  private readonly activeProbeClosers = new Set<() => Promise<void>>();
  private readonly preferredSerialByKind: Partial<Record<'stlink' | 'cmsis-dap', string>> = {};
  private readonly pythonSyncedBoards = new Set<SupportedBoardId>();

  constructor(options: DefaultCoreAdapterOptions) {
    this.assetsBaseUrl = options.assetsBaseUrl.endsWith('/')
      ? options.assetsBaseUrl
      : `${options.assetsBaseUrl}/`;
    this.fs = options.fs;
  }

  // SDK prewarm keys contain only source paths. Never share those objects
  // across boards, including concurrent SDK downloads in separate tabs.
  private getObjectCache(board: SupportedBoardId, variant: SdkVariant): ObjectCache {
    const key: SdkCacheKey = `${board}:${variant}`;
    let cache = this.objectCaches.get(key);
    if (!cache) {
      cache = new ObjectCache({ dbName: 'mambo-ide-object-cache-' + key });
      this.objectCaches.set(key, cache);
    }
    return cache;
  }

  private getCodegen(variant: SdkVariant): PyodideConfigScheduler {
    let cg = this.codegenByVariant.get(variant);
    if (!cg) {
      cg = new PyodideConfigScheduler();
      this.codegenByVariant.set(variant, cg);
    }
    return cg;
  }

  private getLoadedSdkPromise(board: SupportedBoardId): Promise<LoadedBoardSdkBundle> | undefined {
    return this.sdkCache.get(`${board}:tracing`) ?? this.sdkCache.get(`${board}:standard`);
  }

  private async fetchSdkIndex(): Promise<unknown> {
    if (!this.sdkIndexPromise) {
      this.sdkIndexPromise = (async () => {
        try {
          const url = joinUrl(this.assetsBaseUrl, 'sdk/index.json');
          const resp = await fetch(url);
          if (!resp.ok) return null;
          const ct = resp.headers?.get?.('content-type')?.toLowerCase() ?? '';
          if (ct.includes('text/html')) return null;
          const text = await resp.text();
          if (!text.trim() || /^\s*<!doctype html/i.test(text)) return null;
          return JSON.parse(text) as unknown;
        } catch {
          return null;
        }
      })();
    }
    return this.sdkIndexPromise;
  }

  async hasTracingSdk(board: SupportedBoardId): Promise<boolean> {
    const cached = this.tracingSdkAvailability.get(board);
    if (cached !== undefined) return cached;

    const indexData = await this.fetchSdkIndex();
    const fromIndex = parseSdkIndexHasTracing(indexData, board);
    if (fromIndex !== null) {
      this.tracingSdkAvailability.set(board, fromIndex);
      return fromIndex;
    }

    const manifestUrl = joinUrl(this.assetsBaseUrl, `sdk/${board}-tracing/manifest.json`);
    let available = false;
    try {
      const headResp = await fetch(manifestUrl, { method: 'HEAD' });
      if (headResp.ok) {
        const ct = headResp.headers?.get?.('content-type')?.toLowerCase() ?? '';
        available = !ct.includes('text/html');
      } else if (headResp.status === 405) {
        const getResp = await fetch(manifestUrl);
        if (getResp.ok) {
          const ct = getResp.headers?.get?.('content-type')?.toLowerCase() ?? '';
          if (!ct.includes('text/html')) {
            const text = await getResp.text();
            if (text.trim() && !/^\s*<!doctype html/i.test(text)) {
              const parsed = JSON.parse(text) as Record<string, unknown>;
              available = Boolean(parsed && typeof parsed === 'object');
            }
          }
        }
      }
    } catch {
      available = false;
    }

    this.tracingSdkAvailability.set(board, available);
    return available;
  }

  private async getAssetsManifest(): Promise<AssetsManifestSnapshot | null> {
    if (!this.assetsManifestPromise) {
      const manifestUrl = joinUrl(this.assetsBaseUrl, 'assets-manifest.json');
      this.assetsManifestPromise = fetch(manifestUrl, { cache: 'no-store' })
        .then(async (resp) => {
          if (!resp.ok) return null;
          const ct = resp.headers?.get?.('content-type')?.toLowerCase() ?? '';
          if (ct.includes('text/html')) return null;
          const parsed = (await resp.json()) as AssetsManifestSnapshot;
          return parsed && typeof parsed === 'object' ? parsed : null;
        })
        .catch(() => null);
    }
    return this.assetsManifestPromise;
  }

  private async getAssetContentHash(relPath: string): Promise<string | undefined> {
    const manifest = await this.getAssetsManifest();
    const map = manifest?.fileHashes;
    if (!map || typeof map !== 'object') return undefined;
    const clean = relPath.replace(/^\/+/, '');
    return map[clean]?.sha256 ?? map[normalizeAssetRelPath(clean)]?.sha256;
  }

  private trackProbeCloser(closer: () => Promise<void>): () => Promise<void> {
    let closed = false;
    const wrapped = async (): Promise<void> => {
      if (closed) return;
      closed = true;
      this.activeProbeClosers.delete(wrapped);
      await closer().catch(() => {});
    };
    this.activeProbeClosers.add(wrapped);
    return wrapped;
  }

  async releaseAllProbes(): Promise<{
    closedDrivers: number;
    hostClosedHidSessions: number;
    hostClosedUsb: number;
    hostClosedHid: number;
    hostRemainingOpened: number;
  }> {
    const closers = Array.from(this.activeProbeClosers);
    this.activeProbeClosers.clear();
    let closedDrivers = 0;
    await Promise.allSettled(
      closers.map(async (fn) => {
        await fn().catch(() => {});
        closedDrivers += 1;
      })
    );

    const bridgeResp = await queryHwBridge<{
      ok?: boolean;
      closedHidSessions?: number;
      closedUsb?: number;
      closedHid?: number;
      remainingOpened?: number;
    }>('hw.releaseAll', 'hw.releasedAll', {}, 2500);

    return {
      closedDrivers,
      hostClosedHidSessions: Number(bridgeResp?.closedHidSessions ?? 0),
      hostClosedUsb: Number(bridgeResp?.closedUsb ?? 0),
      hostClosedHid: Number(bridgeResp?.closedHid ?? 0),
      hostRemainingOpened: Number(bridgeResp?.remainingOpened ?? 0),
    };
  }

  async loadStm32PackageIndex(): Promise<unknown | null> {
    if (!this.stm32PackageIndexPromise) {
      this.stm32PackageIndexPromise = (async () => {
        const manifest = await this.getAssetsManifest();
        const rel =
          (manifest as { pinout?: { stm32PackagesGz?: string } } | null)?.pinout?.stm32PackagesGz ??
          'toolchain/stm32-packages.json.gz';
        const url = joinUrl(this.assetsBaseUrl, normalizeAssetRelPath(rel));
        try {
          const contentHash = await this.getAssetContentHash(rel);
          const bytes = await fetchGzipAndValidate(url, {
            expected: 'any',
            contentHash,
          });
          return JSON.parse(textDecoder.decode(bytes)) as unknown;
        } catch {
          return null;
        }
      })();
    }
    return this.stm32PackageIndexPromise;
  }

  setPreferredProbeSerial(kind: 'stlink' | 'cmsis-dap', serial?: string): void {
    const trimmed = serial?.trim();
    if (trimmed) {
      this.preferredSerialByKind[kind] = trimmed;
    } else {
      delete this.preferredSerialByKind[kind];
    }
  }

  getPreferredProbeSerial(kind: 'stlink' | 'cmsis-dap'): string | undefined {
    return this.preferredSerialByKind[kind];
  }

  private requestPreferredStLink() {
    const preferredSerial = this.preferredSerialByKind.stlink;
    return preferredSerial ? requestStLinkUsbDevice({ preferredSerial }) : requestStLinkUsbDevice();
  }

  private async requestPreferredCmsisDap() {
    const preferredSerial = this.preferredSerialByKind['cmsis-dap'];
    if (preferredSerial) {
      const nav = (globalThis as {
        navigator?: {
          hid?: {
            getDevices?(): Promise<
              Array<Awaited<ReturnType<typeof requestCmsisDapHidDevice>> & { serialNumber?: string }>
            >;
          };
        };
      }).navigator;
      if (typeof nav?.hid?.getDevices === 'function') {
        try {
          const existing = await nav.hid.getDevices();
          const matched = existing.find((d, idx) => {
            const sn = (d.serialNumber ?? '').trim();
            if (sn && sn === preferredSerial) return true;
            if ((d.productName ?? '').trim() === preferredSerial) return true;
            if (`hid-${idx}` === preferredSerial || String(idx) === preferredSerial) return true;
            return false;
          });
          if (matched) return matched;
        } catch {
          // 忽略枚举异常，回退标准请求流程
        }
      }
    }
    const requestDap = requestCmsisDapHidDevice as (options?: {
      preferredSerial?: string;
    }) => ReturnType<typeof requestCmsisDapHidDevice>;
    return preferredSerial ? requestDap({ preferredSerial }) : requestDap();
  }

  async listConnectedProbes(): Promise<ConnectedProbeEntry[]> {
    const probes: ConnectedProbeEntry[] = [];
    const nav = (globalThis as {
      navigator?: {
        usb?: {
          getDevices?(): Promise<
            Array<{
              vendorId: number;
              productId: number;
              serialNumber?: string;
              productName?: string;
            }>
          >;
        };
        hid?: {
          getDevices?(): Promise<
            Array<{
              vendorId: number;
              productId: number;
              serialNumber?: string;
              productName?: string;
            }>
          >;
        };
      };
    }).navigator;

    // 1. 枚举已授权 WebUSB ST-Link 探针（主线程直读优先，Worker 环境走 BroadcastChannel 桥接）
    try {
      if (typeof nav?.usb?.getDevices === 'function') {
        const usbDevices = await nav.usb.getDevices();
        for (const d of usbDevices) {
          if (d.vendorId === ST_VENDOR_ID && (STLINK_PIDS as readonly number[]).includes(d.productId)) {
            probes.push({
              kind: 'stlink',
              vendorId: d.vendorId,
              productId: d.productId,
              serialNumber: d.serialNumber?.trim() || undefined,
              productName: d.productName?.trim() || undefined,
            });
          }
        }
      } else {
        const filters = STLINK_PIDS.map((productId) => ({ vendorId: ST_VENDOR_ID, productId }));
        const bridged = await queryHwBridge<{
          ok?: boolean;
          devices?: Array<{
            vendorId: number;
            productId: number;
            serialNumber?: string;
            productName?: string;
          }>;
        }>('usb.list', 'usb.listed', { filters });
        if (bridged?.ok && Array.isArray(bridged.devices)) {
          for (const d of bridged.devices) {
            probes.push({
              kind: 'stlink',
              vendorId: Number(d.vendorId) || 0,
              productId: Number(d.productId) || 0,
              serialNumber: d.serialNumber?.trim() || undefined,
              productName: d.productName?.trim() || undefined,
            });
          }
        }
      }
    } catch {
      // 安全聚合，ST-Link 枚举失败不抛错
    }

    // 2. 枚举已授权 WebHID CMSIS-DAP 探针
    try {
      if (typeof nav?.hid?.getDevices === 'function') {
        const hidDevices = await nav.hid.getDevices();
        for (let index = 0; index < hidDevices.length; index++) {
          const d = hidDevices[index];
          probes.push({
            kind: 'cmsis-dap',
            vendorId: d.vendorId,
            productId: d.productId,
            serialNumber: d.serialNumber?.trim() || undefined,
            productName: d.productName?.trim() || undefined,
            index,
          });
        }
      } else {
        const bridged = await queryHwBridge<{
          ok?: boolean;
          devices?: Array<{
            index?: number;
            vendorId: number;
            productId: number;
            serialNumber?: string;
            productName?: string;
          }>;
        }>('hid.list', 'hid.listed');
        if (bridged?.ok && Array.isArray(bridged.devices)) {
          for (let i = 0; i < bridged.devices.length; i++) {
            const d = bridged.devices[i];
            probes.push({
              kind: 'cmsis-dap',
              vendorId: Number(d.vendorId) || 0,
              productId: Number(d.productId) || 0,
              serialNumber: d.serialNumber?.trim() || undefined,
              productName: d.productName?.trim() || undefined,
              index: typeof d.index === 'number' ? d.index : i,
            });
          }
        }
      }
    } catch {
      // 安全聚合，CMSIS-DAP 枚举失败不抛错
    }

    return probes;
  }

  async loadClangFormatWasmBytes(): Promise<Uint8Array | null> {
    if (!this.clangFormatWasmPromise) {
      this.clangFormatWasmPromise = (async () => {
        try {
          const manifest = await this.getAssetsManifest();
          const relPath = normalizeAssetRelPath(
            manifest?.formatter?.clangFormatWasmGz ?? 'toolchain/clang-format.wasm.gz'
          );
          const url = joinUrl(this.assetsBaseUrl, relPath);
          const contentHash = await this.getAssetContentHash(relPath);
          return await fetchGzipAndValidate(url, {
            expected: 'wasm',
            contentHash,
          });
        } catch {
          this.clangFormatWasmPromise = undefined;
          return null;
        }
      })();
    }
    return this.clangFormatWasmPromise;
  }

  async loadTreeSitterAssets(): Promise<{
    jsUrl: string;
    coreWasmBytes: Uint8Array;
    cWasmBytes: Uint8Array;
  } | null> {
    if (!this.treeSitterAssetsPromise) {
      this.treeSitterAssetsPromise = (async () => {
        try {
          const manifest = await this.getAssetsManifest();
          const jsRel = normalizeAssetRelPath(
            manifest?.lsp?.webTreeSitterJs ?? 'toolchain/web-tree-sitter.js'
          );
          const coreRel = normalizeAssetRelPath(
            manifest?.lsp?.treeSitterWasmGz ?? 'toolchain/tree-sitter.wasm.gz'
          );
          const cRel = normalizeAssetRelPath(
            manifest?.lsp?.treeSitterCWasmGz ?? 'toolchain/tree-sitter-c.wasm.gz'
          );
          const jsUrl = joinUrl(this.assetsBaseUrl, jsRel);

          // 若清单未显式登记 web-tree-sitter.js，先轻量探测其同源可用性避免返回 404/HTML URL
          const jsListedInManifest = Boolean(
            manifest?.lsp?.webTreeSitterJs || manifest?.fileHashes?.[jsRel]
          );
          if (!jsListedInManifest) {
            const headResp = await fetch(jsUrl, { method: 'HEAD' });
            if (headResp.ok) {
              const ct = headResp.headers?.get?.('content-type')?.toLowerCase() ?? '';
              if (ct.includes('text/html')) return null;
            } else if (headResp.status === 405) {
              const getResp = await fetch(jsUrl);
              if (!getResp.ok) return null;
              const ct = getResp.headers?.get?.('content-type')?.toLowerCase() ?? '';
              if (ct.includes('text/html')) return null;
            } else {
              return null;
            }
          }

          const [coreHash, cHash] = await Promise.all([
            this.getAssetContentHash(coreRel),
            this.getAssetContentHash(cRel),
          ]);
          const [coreWasmBytes, cWasmBytes] = await Promise.all([
            fetchGzipAndValidate(joinUrl(this.assetsBaseUrl, coreRel), {
              expected: 'wasm',
              contentHash: coreHash,
            }),
            fetchGzipAndValidate(joinUrl(this.assetsBaseUrl, cRel), {
              expected: 'wasm',
              contentHash: cHash,
            }),
          ]);

          return { jsUrl, coreWasmBytes, cWasmBytes };
        } catch {
          this.treeSitterAssetsPromise = undefined;
          return null;
        }
      })();
    }
    const result = await this.treeSitterAssetsPromise;
    if (!result) {
      this.treeSitterAssetsPromise = undefined;
    }
    return result;
  }

  private async ensureWasmModule(onLog?: (line: string) => void): Promise<WebAssembly.Module> {
    if (!this.wasmModulePromise) {
      const relPath = 'toolchain/llvm-arm.wasm.gz';
      const url = joinUrl(this.assetsBaseUrl, relPath);
      const contentHash = await this.getAssetContentHash(relPath);
      onLog?.('[toolchain] 加载 Wasm ARM 编译器 (llvm-arm.wasm.gz, 优先命中本地缓存)...');
      this.wasmModulePromise = runWithNotificationProgress(
        'Mambo Web IDE: 加载 Wasm ARM 编译器',
        async (report) => {
          let lastPct = 0;
          let cacheHit = false;
          const logProg = makeProgressReporter('llvm-arm.wasm.gz', onLog);
          const mod = await fetchGzipWasmModule(
            url,
            undefined,
            (loaded, total) => {
              if (cacheHit) return;
              logProg(loaded, total);
              if (total && total > 0) {
                const pct = Math.min(100, Math.round((loaded / total) * 100));
                const inc = Math.max(0, pct - lastPct);
                lastPct = pct;
                report(`${pct}% (${formatBytesMb(loaded)} / ${formatBytesMb(total)})`, inc);
              } else {
                report(`已下载 ${formatBytesMb(loaded)}`);
              }
            },
            {
              contentHash,
              onCacheHit: (bytes) => {
                cacheHit = true;
                onLog?.(`[cache] 本地持久化缓存命中 llvm-arm.wasm.gz (${formatBytesMb(bytes)}，0 网络下载)`);
                report(`本地缓存命中 (${formatBytesMb(bytes)})，正在 JIT 编译...`);
              },
            }
          );
          onLog?.('[toolchain] Wasm 编译器加载与 JIT 编译完成。');
          return mod;
        }
      ).catch((err) => {
        this.wasmModulePromise = undefined;
        throw err;
      });
    }
    return this.wasmModulePromise;
  }

  private async ensureClangRes(
    onLog?: (line: string) => void
  ): Promise<{ resourceDir: string; files: Record<string, string> }> {
    if (!this.clangResPromise) {
      const relPath = 'toolchain/clang-res-bundle.json.gz';
      const url = joinUrl(this.assetsBaseUrl, relPath);
      const contentHash = await this.getAssetContentHash(relPath);
      let cacheHit = false;
      const prog = makeProgressReporter('clang-res-bundle.json.gz', onLog);
      this.clangResPromise = fetchGzipJson<ClangResBundle & Record<string, unknown>>(
        url,
        undefined,
        (loaded, total) => {
          if (!cacheHit) prog(loaded, total);
        },
        {
          contentHash,
          onCacheHit: (bytes) => {
            cacheHit = true;
            onLog?.(`[cache] 本地缓存命中 clang-res-bundle.json.gz (${formatBytesMb(bytes)})`);
          },
        }
      )
        .then((b) => {
          const rawDir = (b.resourceDir ?? (b.resourceVersion ? `/clang/${b.resourceVersion}` : '/clang/22')).replace(/\/+$/, '');
          const cleanPrefix = rawDir.replace(/^\/+/, '');
          const rawFiles =
            b.files && typeof b.files === 'object' ? b.files : (b as unknown as Record<string, string>);
          const files: Record<string, string> = {};
          for (const [rel, text] of Object.entries(rawFiles)) {
            if (typeof text !== 'string') continue;
            const cleanRel = rel.replace(/^clang-res\//, '').replace(/^\/+/, '');
            files[`${cleanPrefix}/${cleanRel}`] = text;
          }
          return { resourceDir: `/${cleanPrefix}`, files };
        })
        .catch((err) => {
          this.clangResPromise = undefined;
          throw err;
        });
    }
    return this.clangResPromise;
  }

  private async loadBoardSdkVariant(
    board: SupportedBoardId,
    variant: SdkVariant,
    onLog?: (line: string) => void
  ): Promise<LoadedBoardSdkBundle> {
    const cacheKey: SdkCacheKey = `${board}:${variant}`;
    let cached = this.sdkCache.get(cacheKey);
    if (!cached) {
      const sdkDir = variant === 'tracing' ? `${board}-tracing` : board;
      const variantLabel = variant === 'tracing' ? `${board}-tracing (SystemView)` : board;
      onLog?.(`[sdk] 首次加载板卡 SDK (${variantLabel})...`);
      cached = runWithNotificationProgress(
        `Mambo Web IDE: 加载 ${variantLabel} 板卡 SDK`,
        async (report) => {
          report('拉取清单 manifest.json...');
          const manifestUrl = joinUrl(this.assetsBaseUrl, `sdk/${sdkDir}/manifest.json`);
          const manifestResp = await fetch(manifestUrl);
          if (!manifestResp.ok) {
            throw new Error(`无法加载板卡清单 ${manifestUrl} (HTTP ${manifestResp.status})`);
          }
          const ct = manifestResp.headers?.get?.('content-type')?.toLowerCase() ?? '';
          if (ct.includes('text/html')) {
            throw new Error(`无法加载板卡清单 ${manifestUrl} (返回了 HTML 回退页)`);
          }
          const rawManifest = (await manifestResp.json()) as RawManifest;
          const manifest = normalizeManifest(rawManifest, board);

          const sourcesRel = `sdk/${sdkDir}/sdk-sources.json.gz`;
          const sourcesUrl = joinUrl(this.assetsBaseUrl, sourcesRel);
          const sourcesHash = await this.getAssetContentHash(sourcesRel);
          const srcLogProg = makeProgressReporter(`${sdkDir}/sdk-sources.json.gz`, onLog);
          let srcCacheHit = false;
          const bundle = await fetchGzipJson<SdkTextBundle & { pythonFileCount?: number }>(
            sourcesUrl,
            undefined,
            (loaded, total) => {
              if (srcCacheHit) return;
              srcLogProg(loaded, total);
              report(
                total
                  ? `下载源码包 ${Math.round((loaded / total) * 100)}% (${formatBytesMb(loaded)} / ${formatBytesMb(total)})`
                  : `下载源码包 ${formatBytesMb(loaded)}`
              );
            },
            {
              contentHash: sourcesHash,
              onCacheHit: (bytes) => {
                srcCacheHit = true;
                onLog?.(`[cache] 本地缓存命中 ${sdkDir}/sdk-sources.json.gz (${formatBytesMb(bytes)})`);
                report(`源码包本地缓存命中 (${formatBytesMb(bytes)})`);
              },
            }
          );
          const sdkFiles: Record<string, string | Uint8Array> = {};
          const pythonEntries: Record<string, string> = {};
          for (const [k, v] of Object.entries(bundle.files ?? {})) {
            const norm = k.replace(/^\/+/, '');
            sdkFiles[norm] = v;
            if (norm.startsWith('sdk/python/')) {
              pythonEntries[norm] = v;
            }
          }

          // 将 /sdk/python/ 以只读参考树写入 mambo-fs，供用户直接查阅 west 与 Zephyr Python 源码
          if (!this.pythonSyncedBoards.has(board) && Object.keys(pythonEntries).length > 0) {
            this.pythonSyncedBoards.add(board);
            await this.fs.writeReadonlyReferenceFiles(pythonEntries).catch(() => {});
          }

          // 注入对应变体的 SDK 基准配置，供未配置外部 Pyodide Worker 时走确定性增量合并
          const baseCfg = rawManifest.baselineConfig;
          const dotConfigPath = (baseCfg?.dotConfig ?? 'sdk/build/zephyr/.config').replace(/^\/+/, '');
          const dtsPath = (baseCfg?.zephyrDts ?? 'sdk/build/zephyr/zephyr.dts').replace(/^\/+/, '');
          const autoconfPath = (
            baseCfg?.autoconfH ?? 'sdk/build/zephyr/include/generated/zephyr/autoconf.h'
          ).replace(/^\/+/, '');
          const dtGenPath = (
            baseCfg?.devicetreeGeneratedH ?? 'sdk/build/zephyr/include/generated/zephyr/devicetree_generated.h'
          ).replace(/^\/+/, '');

          const dotConfig = typeof sdkFiles[dotConfigPath] === 'string' ? (sdkFiles[dotConfigPath] as string) : '';
          const zephyrDts = typeof sdkFiles[dtsPath] === 'string' ? (sdkFiles[dtsPath] as string) : '';
          const autoconfH = typeof sdkFiles[autoconfPath] === 'string' ? (sdkFiles[autoconfPath] as string) : '';
          const devicetreeGeneratedH =
            typeof sdkFiles[dtGenPath] === 'string' ? (sdkFiles[dtGenPath] as string) : '';
          if (dotConfig || zephyrDts) {
            this.getCodegen(variant).seedBoardBaseline(board, {
              dotConfig,
              zephyrDts,
              autoconfH,
              devicetreeGeneratedH,
              kconfigValues: parseDotConfig(dotConfig),
            });
          }

          // Tier-3: prewarmed .o bundle (支持 MOB1 与 MSDK 容器，按 variant 独立导入避免互相污染)
          report('加载预热对象包 prewarmed-objs.bin.gz...');
          const objectCache = this.getObjectCache(board, variant);
          let prewarmedObjectCount = rawManifest.tiers?.prewarmedObjs?.objectCount ?? 0;
          let prewarmRawBytes: Uint8Array | undefined;
          try {
            const prewarmRel = `sdk/${sdkDir}/prewarmed-objs.bin.gz`;
            const prewarmUrl = joinUrl(this.assetsBaseUrl, prewarmRel);
            const prewarmHash = await this.getAssetContentHash(prewarmRel);
            let prewarmHit = false;
            const prewarmProg = makeProgressReporter(`${sdkDir}/prewarmed-objs.bin.gz`, onLog);
            const bytes = await fetchGzipAndValidate(prewarmUrl, {
              expected: 'any',
              contentHash: prewarmHash,
              onCacheHit: (b) => {
                prewarmHit = true;
                onLog?.(`[cache] 本地缓存命中 ${sdkDir}/prewarmed-objs.bin.gz (${formatBytesMb(b)})`);
              },
              onProgress: (l, t) => {
                if (!prewarmHit) prewarmProg(l, t);
              },
            });
            prewarmRawBytes = bytes;
            prewarmedObjectCount = await objectCache.importPrewarmedBundle(bytes);
          } catch {
            // Graceful fallback: live compile via Wasm Clang
          }

          // Tier-1: ISA runtime archive bundle (单次流式拉取并解包 MSDK 提取 libc.a / libm.a / libgcc.a)
          report('加载运行时静态库 isa-runtime.bin.gz...');
          const archiveNames: string[] = [...manifest.tier1Archives];
          try {
            const isaRel = `sdk/${sdkDir}/isa-runtime.bin.gz`;
            const isaUrl = joinUrl(this.assetsBaseUrl, isaRel);
            const isaHash = await this.getAssetContentHash(isaRel);
            let isaHit = false;
            const isaProg = makeProgressReporter(`${sdkDir}/isa-runtime.bin.gz`, onLog);
            const rawIsa = await fetchGzipAndValidate(isaUrl, {
              expected: 'any',
              contentHash: isaHash,
              onCacheHit: (b) => {
                isaHit = true;
                onLog?.(`[cache] 本地缓存命中 ${sdkDir}/isa-runtime.bin.gz (${formatBytesMb(b)})`);
              },
              onProgress: (l, t) => {
                if (!isaHit) isaProg(l, t);
              },
            });
            try {
              const unpacked = await decodeMsdkContainer(rawIsa);
              for (const item of unpacked) {
                sdkFiles[item.name.replace(/^\/+/, '')] = item.bytes;
                if (!archiveNames.includes(item.name)) archiveNames.push(item.name);
              }
            } catch {
              sdkFiles['__tier1__/isa-runtime.bin'] = rawIsa;
            }
          } catch {
            // Optional during early bootstrap
          }

          const meta: SdkMetadataSnapshot = {
            board,
            fullName: rawManifest.fullName,
            mcu: rawManifest.mcu,
            mamboCommit: rawManifest.mamboCommit ?? null,
            zephyrCommit: rawManifest.zephyrCommit ?? null,
            tier1Archives: archiveNames,
            sourceCount: Object.keys(sdkFiles).length,
            pythonFileCount: Object.keys(pythonEntries).length || rawManifest.pythonFileCount || 0,
            prewarmedObjectCount,
            linkerScript: manifest.linkerScriptPath,
            linkerFlags: [...(manifest.linkerFlags ?? [])],
            baselineConfig: baseCfg,
          };

          onLog?.(
            `[sdk] ${variantLabel} 就绪: ${meta.sourceCount} 个源码文件 (Python=${meta.pythonFileCount}), ${meta.prewarmedObjectCount} 个预热对象。`
          );
          return { variant, manifest, rawManifest, meta, sdkFiles, prewarmRawBytes };
        }
      ).catch((err) => {
        this.sdkCache.delete(cacheKey);
        throw err;
      });
      this.sdkCache.set(cacheKey, cached);
    }
    return cached;
  }

  private async ensureBoardSdk(
    board: SupportedBoardId,
    options?: { tracing?: boolean; onLog?: (line: string) => void } | ((line: string) => void)
  ): Promise<LoadedBoardSdkBundle> {
    const opts = typeof options === 'function' ? { onLog: options } : (options ?? {});
    const onLog = opts.onLog;
    const fallbackLog = () => {
      onLog?.(
        `[sdk] 当前站点尚未部署 ${board}-tracing SystemView Board SDK，将自动回退标准 SDK（仍可使用 Mode A 零改动追踪与 Mode B mambo_trace.h 纳秒埋点；如需完整 SystemView 内核事件流，请在仓库运行 release-wasm-sdk.yml 生成 -tracing SDK）。`
      );
    };

    if (opts.tracing) {
      const available = await this.hasTracingSdk(board);
      if (!available) {
        fallbackLog();
        return this.loadBoardSdkVariant(board, 'standard', onLog);
      }
      try {
        return await this.loadBoardSdkVariant(board, 'tracing', onLog);
      } catch {
        this.tracingSdkAvailability.set(board, false);
        fallbackLog();
        return this.loadBoardSdkVariant(board, 'standard', onLog);
      }
    }

    return this.loadBoardSdkVariant(board, 'standard', onLog);
  }

  async getSdkMetadata(board: SupportedBoardId): Promise<SdkMetadataSnapshot> {
    const bundle = await this.ensureBoardSdk(board);
    return bundle.meta;
  }

  async getSdkOverlayBundle(board: SupportedBoardId): Promise<{
    sdkFiles: Record<string, string | Uint8Array>;
    zephyrCommit?: string;
    includeDirs: string[];
    defines: string[];
  }> {
    const bundle = await this.ensureBoardSdk(board, { tracing: false });
    return {
      sdkFiles: bundle.sdkFiles,
      zephyrCommit: bundle.meta.zephyrCommit ?? undefined,
      includeDirs: [...bundle.manifest.includeDirs],
      defines: [...bundle.manifest.commonDefines],
    };
  }

  async regenerateConfigWithPyodide(
    board: SupportedBoardId,
    app: string,
    prjConfText: string,
    overlayText: string,
    runPython?: (code: string) => Promise<{ stdout: string; stderr: string; exitCode: number }>
  ): Promise<{
    engine: 'pyodide-real' | 'deterministic-fallback';
    durationMs: number;
    warnings: string[];
    dotConfig: string;
    autoconfH: string;
    zephyrDts: string;
    devicetreeGeneratedH: string;
  }> {
    const startMs = Date.now();
    const sdkBundle = await this.ensureBoardSdk(board, { tracing: false });
    const baseCfg = sdkBundle.rawManifest.baselineConfig;
    const readSdkText = (rawPath: string): string => {
      const norm = rawPath.replace(/^\/+/, '');
      const entry = sdkBundle.sdkFiles[norm];
      if (typeof entry === 'string') return entry;
      if (entry instanceof Uint8Array) return textDecoder.decode(entry);
      return '';
    };

    const baseDotConfig = readSdkText(baseCfg?.dotConfig ?? 'sdk/build/zephyr/.config');
    const baseZephyrDts = readSdkText(baseCfg?.zephyrDts ?? 'sdk/build/zephyr/zephyr.dts');
    const baseAutoconfH = readSdkText(
      baseCfg?.autoconfH ?? 'sdk/build/zephyr/include/generated/zephyr/autoconf.h'
    );
    const baseDtGenH = readSdkText(
      baseCfg?.devicetreeGeneratedH ??
        'sdk/build/zephyr/include/generated/zephyr/devicetree_generated.h'
    );

    const baseline: ConfigCodegenArtifacts = {
      dotConfig: baseDotConfig,
      autoconfH: baseAutoconfH,
      zephyrDts: baseZephyrDts,
      devicetreeGeneratedH: baseDtGenH,
      kconfigValues: parseDotConfig(baseDotConfig),
    };

    const spec = BOARD_SPECS[board];
    const boardDts = readSdkText(spec.defaultDtsPath) || baseZephyrDts;
    const boardDefconfig = readSdkText(spec.defaultDefconfigPath);
    const normApp = app.trim().replace(/^\/+|\/+$/g, '');
    const appPrefix = normApp && normApp !== '.' ? `${normApp}/` : '';
    const boardConfPath = `${appPrefix}boards/${board}.conf`;
    const boardOverlayPath = `${appPrefix}boards/${board}.overlay`;
    const boardConf = this.fs.hasFile(boardConfPath) ? this.fs.readTextFile(boardConfPath) : '';
    const boardOverlay = this.fs.hasFile(boardOverlayPath)
      ? this.fs.readTextFile(boardOverlayPath)
      : '';

    const mergedPrjConf = [prjConfText, boardConf].filter((s) => s.trim().length > 0).join('\n');
    const mergedOverlay = [overlayText, boardOverlay]
      .filter((s) => s.trim().length > 0)
      .join('\n\n');

    const effectiveRunPython =
      runPython ??
      (async () => ({
        stdout: '',
        stderr: '未注入浏览器 Pyodide Python 执行器，自动降级为增强确定性合并',
        exitCode: 1,
      }));

    let engine: 'pyodide-real' | 'deterministic-fallback' = 'deterministic-fallback';
    let warnings: string[] = [];

    const runner = createBrowserConfigCodegenRunner(effectiveRunPython, {
      getBaseline: () => baseline,
    });
    const scheduler = new PyodideConfigScheduler({
      runEdtlibAndKconfiglib: async (input, fingerprint) => {
        const res = (await runner(input, fingerprint)) as BrowserConfigCodegenResult;
        engine = res.engine;
        warnings = [...res.warnings];
        return res;
      },
    });

    const generated = await scheduler.generate({
      board,
      boardDts,
      boardDefconfig,
      prjConf: mergedPrjConf,
      appOverlay: mergedOverlay || undefined,
    });

    const dotConfig = generated.dotConfig;
    const autoconfH = generated.autoconfH;
    const zephyrDts = generated.zephyrDts;
    const devicetreeGeneratedH = generated.devicetreeGeneratedH;

    await Promise.all([
      this.fs.writeTextFile('build/zephyr/.config', dotConfig),
      this.fs.writeTextFile('build/zephyr/zephyr.dts', zephyrDts),
      this.fs.writeTextFile('build/zephyr/include/generated/zephyr/autoconf.h', autoconfH),
      this.fs.writeTextFile(
        'build/zephyr/include/generated/zephyr/devicetree_generated.h',
        devicetreeGeneratedH
      ),
    ]);

    if (generated.success && generated.fingerprint) {
      this.getCodegen('standard').seedBaseline(generated.fingerprint, {
        dotConfig,
        autoconfH,
        zephyrDts,
        devicetreeGeneratedH,
        kconfigValues: parseDotConfig(dotConfig),
      });
    }

    return {
      engine,
      durationMs: Date.now() - startMs,
      warnings,
      dotConfig,
      autoconfH,
      zephyrDts,
      devicetreeGeneratedH,
    };
  }

  async getSdkTraceMetadata(
    board: SupportedBoardId,
    tracing?: boolean
  ): Promise<{ dotConfig?: string; offsetsH?: string; cpuFreqHz?: number }> {
    let bundle: LoadedBoardSdkBundle | undefined;
    try {
      if (tracing === true) {
        bundle = await this.ensureBoardSdk(board, { tracing: true });
      } else if (tracing === false) {
        bundle = await this.ensureBoardSdk(board, { tracing: false });
      } else {
        const cached = this.getLoadedSdkPromise(board);
        bundle = cached ? await cached : await this.ensureBoardSdk(board, { tracing: false });
      }
    } catch {
      bundle = undefined;
    }

    const readSdkText = (candidates: Array<string | undefined>): string | undefined => {
      if (!bundle) return undefined;
      for (const raw of candidates) {
        if (!raw) continue;
        const norm = raw.replace(/^\/+/, '');
        const entry = bundle.sdkFiles[norm];
        if (typeof entry === 'string' && entry.length > 0) return entry;
        if (entry instanceof Uint8Array && entry.byteLength > 0) return textDecoder.decode(entry);
      }
      return undefined;
    };

    let dotConfig = readSdkText([
      bundle?.rawManifest.baselineConfig?.dotConfig,
      'sdk/build/zephyr/.config',
      'build/zephyr/.config',
    ]);
    if (!dotConfig && this.fs.hasFile('build/zephyr/.config')) {
      dotConfig = this.fs.readTextFile('build/zephyr/.config');
    }

    let offsetsH = readSdkText([
      'sdk/build/zephyr/include/generated/zephyr/offsets.h',
      'sdk/build/zephyr/include/generated/offsets.h',
      'build/zephyr/include/generated/zephyr/offsets.h',
    ]);
    if (!offsetsH && bundle) {
      const offsetKey = Object.keys(bundle.sdkFiles).find(
        (k) => k === 'offsets.h' || k.endsWith('/offsets.h')
      );
      if (offsetKey) {
        offsetsH = readSdkText([offsetKey]);
      }
    }
    if (!offsetsH && this.fs.hasFile('build/zephyr/include/generated/zephyr/offsets.h')) {
      offsetsH = this.fs.readTextFile('build/zephyr/include/generated/zephyr/offsets.h');
    }

    const cpuFreqHz = parseCpuFreqHzFromDotConfig(dotConfig, board);
    return { dotConfig, offsetsH, cpuFreqHz };
  }

  private createToolchainRunner(
    wasmModule: WebAssembly.Module,
    clangRes: { resourceDir: string; files: Record<string, string> }
  ): PipelineToolchainRunner {
    const baseFilesystem = flatMapToFileTree(clangRes.files);
    const runTool = async (
      toolName: string,
      args: string[],
      files: Record<string, Uint8Array>
    ): Promise<ToolchainExecResult> => {
      const app = createWasiLlvmApplication({ wasmModule, baseFilesystem });
      const outChunks: string[] = [];
      const errChunks: string[] = [];
      const inTree = flatMapToFileTree(files);
      const effectiveArgs =
        toolName === 'clang' && !args.includes('-resource-dir')
          ? ['-resource-dir', clangRes.resourceDir, '-isystem', `${clangRes.resourceDir}/include`, ...args]
          : args;
      try {
        const outTree = await app.run([toolName, ...effectiveArgs], inTree, {
          stdout: (b) => {
            if (b) outChunks.push(textDecoder.decode(b));
          },
          stderr: (b) => {
            if (b) errChunks.push(textDecoder.decode(b));
          },
        });
        return {
          exitCode: 0,
          stdout: outChunks.join(''),
          stderr: errChunks.join(''),
          files: fileTreeToFlatMap(outTree),
        };
      } catch (err) {
        const code =
          err && typeof err === 'object' && 'code' in err ? Number((err as { code: unknown }).code) : 1;
        return {
          exitCode: Number.isFinite(code) ? code : 1,
          stdout: outChunks.join(''),
          stderr: errChunks.join('') + (err instanceof Error ? `\n${err.message}` : ''),
          files: {},
        };
      }
    };

    return {
      maxWorkers: 1,
      runClang: (args, files) => runTool('clang', args, files),
      runLld: (args, files) => runTool('ld.lld', args, files),
      runObjcopy: (args, files) => runTool('llvm-objcopy', args, files),
      runSize: (args, files) => runTool('llvm-size', args, files),
    };
  }

  async buildFirmware(
    options: BuildOptions,
    fsFiles: Map<string, string>
  ): Promise<BuildArtifactResult> {
    const startMs = Date.now();
    try {
      const [wasmModule, clangRes, sdkBundle] = await Promise.all([
        this.ensureWasmModule(options.onLog),
        this.ensureClangRes(options.onLog),
        this.ensureBoardSdk(options.board, {
          tracing: Boolean(options.tracing),
          onLog: options.onLog,
        }),
      ]);

      // 按 SDK 变体使用隔离的 ObjectCache 与 Codegen，防止 standard / tracing 构建产物互相污染
      const objectCache = this.getObjectCache(options.board, sdkBundle.variant);
      const codegen = this.getCodegen(sdkBundle.variant);

      // 若跨会话或手动清理导致 IndexedDB 缺失预热基线，幂等重导 prewarmed-objs
      const sampleKey = objectCache.getSamplePrewarmKey();
      if (
        sdkBundle.prewarmRawBytes &&
        (!sampleKey || !(await objectCache.has(sampleKey)))
      ) {
        await objectCache.importPrewarmedBundle(sdkBundle.prewarmRawBytes);
      }

      const rawApp = options.app.trim().replace(/^\/+|\/+$/g, '');
      const isRootApp = rawApp === '' || rawApp === '.';
      const appPrefix = isRootApp ? '' : rawApp;
      const appFiles: Record<string, string> = {};
      for (const [path, content] of fsFiles.entries()) {
        const rel = path.replace(/^\/+/, '');
        if (isRootApp) {
          if (!rel.startsWith('build/') && !rel.startsWith('sdk/')) {
            appFiles[rel] = content;
          }
        } else if (rel.startsWith(`${appPrefix}/`)) {
          // 剥离应用目录前缀，使 src/*.c、prj.conf、app.overlay 位于构建工作区根目录
          appFiles[rel.slice(appPrefix.length + 1)] = content;
        }
      }

      // 递归解析 CMakeLists.txt（支持 add_subdirectory / include / compile_definitions / compile_options）
      const cmakeResult = appFiles['CMakeLists.txt']
        ? parseCMakeLists(appFiles['CMakeLists.txt'], {
            baseDir: '',
            availableFiles: Object.keys(appFiles),
            readFile: (posixPath) => {
              const norm = posixPath.replace(/^\/+/, '');
              return appFiles[norm] ?? fsFiles.get(norm);
            },
          })
        : undefined;

      // 自动读取板卡级应用 overlay 与 conf
      const boardOverlay = appFiles[`boards/${options.board}.overlay`];
      const boardConf = appFiles[`boards/${options.board}.conf`];
      const readOptFile = (raw?: string): string | undefined => {
        if (!raw?.trim()) return undefined;
        const p = raw.trim().replace(/^\/+/, '');
        return appFiles[p] ?? fsFiles.get(p) ?? raw;
      };
      const extraOverlay = readOptFile(options.extraOverlay);
      const rawExtraConf = readOptFile(options.extraConf);

      // 自动探测工作区中对底层 drivers/ / lib/ / boards/ / include/ 的脏文件修改，
      // 以及 ZephyrOverlay 中用户已解锁覆写的 zephyr/ / modules/ 文件，作为 sdkOverrides 现场重编
      const sdkOverrides: Record<string, string | Uint8Array> = {};
      for (const d of this.fs.getDirtyFiles()) {
        if (d.status === 'deleted') continue;
        if (/^(?:mambo\/)?(?:drivers|lib|boards|include)\//.test(d.path) && fsFiles.has(d.path)) {
          const text = fsFiles.get(d.path)!;
          sdkOverrides[d.path] = text;
          if (!d.path.startsWith('workspace/')) {
            sdkOverrides[`workspace/${d.path.startsWith('mambo/') ? d.path : `mambo/${d.path}`}`] = text;
          }
        }
      }

      const fsWithOverlay = this.fs as MamboFsProvider & {
        getZephyrOverlay?: () =>
          | { getSdkOverridesMap?: () => Record<string, string | Uint8Array> }
          | undefined;
      };
      const overlayOverrides = fsWithOverlay.getZephyrOverlay?.()?.getSdkOverridesMap?.();
      if (overlayOverrides) {
        for (const [k, v] of Object.entries(overlayOverrides)) {
          sdkOverrides[k] = v;
        }
      }

      // 将 SDK variant（tracing / standard）与所有 sdkOverrides 路径+内容哈希显式纳入配置指纹注释行
      // （不影响 Kconfig 解析，但确保修改 .h 头文件后未改动 .c 时绝不会误命中旧 .o 对象缓存）
      const extraConfLines: string[] = [];
      if (rawExtraConf) extraConfLines.push(rawExtraConf);
      if (sdkBundle.variant === 'tracing') {
        extraConfLines.push('# mambo-sdk-variant=tracing');
      }
      const overrideKeys = Object.keys(sdkOverrides).sort();
      if (overrideKeys.length > 0) {
        const hashParts: Array<string | Uint8Array> = [];
        for (const key of overrideKeys) {
          hashParts.push(key, '\0', toBytes(sdkOverrides[key]), '\n');
        }
        const overridesHash = await sha256Hex(hashParts);
        extraConfLines.push(`# mambo-sdk-overrides-sha256=${overridesHash}`);
      }
      const extraConf = extraConfLines.length > 0 ? extraConfLines.join('\n') : undefined;

      const runner = this.createToolchainRunner(wasmModule, clangRes);
      const pipeline = new MamboCompilerPipeline({
        manifests: { [options.board]: sdkBundle.manifest } as Record<
          SupportedBoardId,
          PipelineBoardManifest
        >,
        toolchain: runner,
        codegen,
        objectCache,
      });

      const result = await pipeline.build(
        {
          board: options.board,
          appFiles,
          sdkFiles: sdkBundle.sdkFiles,
          sdkOverrides,
          verbose: options.verbose,
          pristine: options.pristine,
          debug: options.debug,
          optLevel: options.optLevel,
          optAll: options.optAll,
          dryRun: options.dryRun,
          extraOverlay,
          extraConf,
          boardOverlay,
          boardConf,
          cmakeResult,
          appRootPath: appPrefix || '.',
          externalRepoInfo: options.externalRepoInfo,
        },
        options.onLog
      );

      // Persist all transparent build outputs back into mambo-fs
      for (const [outRelPath, data] of Object.entries(result.buildOutputs)) {
        const bytes = typeof data === 'string' ? textEncoder.encode(data) : data;
        await this.fs.writeFile(
          { scheme: 'mambo-fs', path: `/mambo/${outRelPath}` } as never,
          bytes,
          { create: true, overwrite: true }
        );
      }

      const elfBytes = result.buildOutputs['build/zephyr/zephyr.elf'];
      const binBytes = result.buildOutputs['build/zephyr/zephyr.bin'];
      const elfBuf = elfBytes instanceof Uint8Array ? elfBytes : undefined;
      const binBuf = binBytes instanceof Uint8Array ? binBytes : undefined;

      const boardSpec = BOARD_SPECS[options.board];
      const mem = result.memoryUsage;
      return {
        success: result.success,
        board: options.board,
        app: options.app,
        elfBytes: elfBuf,
        binBytes: binBuf,
        elfPath: elfBuf ? 'build/zephyr/zephyr.elf' : undefined,
        binPath: binBuf ? 'build/zephyr/zephyr.bin' : undefined,
        durationMs: Date.now() - startMs,
        flashUsedBytes: mem?.flashUsedBytes,
        flashTotalBytes: mem?.flashTotalBytes ?? boardSpec.flashSizeBytes,
        sramUsedBytes: mem?.ramUsedBytes,
        sramTotalBytes: mem?.ramTotalBytes ?? boardSpec.sramSizeBytes,
        diagnostics: result.diagnostics,
        stdout: result.logs.join('\n'),
      };
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err);
      return {
        success: false,
        board: options.board,
        app: options.app,
        durationMs: Date.now() - startMs,
        diagnostics: [
          {
            file: options.app,
            line: 1,
            column: 1,
            severity: 'error',
            message: msg,
            stage: 'wasm-build',
          },
        ],
        stdout: `[mambo-build] ${msg}`,
      };
    }
  }

  async flashFirmware(options: {
    board: SupportedBoardId;
    expectedSerial?: string;
    runner: FlashRunnerId;
    binBytes?: Uint8Array;
    elfBytes?: Uint8Array;
    swdSpeedKhz?: number;
    verify?: boolean;
    reset?: boolean;
    onProgress?: (line: string) => void;
  }): Promise<FlashResult> {
    const t0 = Date.now();
    if (!options.binBytes || options.binBytes.byteLength === 0) {
      return {
        success: false,
        runner: options.runner,
        board: options.board,
        bytesWritten: 0,
        verified: false,
        resetIssued: false,
        durationMs: Date.now() - t0,
        message: '未找到待烧录的 build/zephyr/zephyr.bin，请先执行 west build。',
      };
    }

    const validation = validateFirmwareImage(
      options.binBytes,
      options.elfBytes,
      BOARD_SPECS[options.board]
    );
    if (!validation.valid) {
      return {
        success: false,
        runner: options.runner,
        board: options.board,
        bytesWritten: 0,
        verified: false,
        resetIssued: false,
        durationMs: Date.now() - t0,
        message: `固件静态安全校验未通过: ${validation.errors.join('; ')}`,
      };
    }

    const explicitSpeedKhz =
      options.swdSpeedKhz !== undefined && Number.isFinite(options.swdSpeedKhz) && options.swdSpeedKhz > 0
        ? options.swdSpeedKhz
        : undefined;
    const verify = options.verify !== false;
    const reset = options.reset !== false;
    const speedTag = explicitSpeedKhz
      ? explicitSpeedKhz >= 1000
        ? `${Number((explicitSpeedKhz / 1000).toFixed(2))} MHz`
        : `${Math.round(explicitSpeedKhz)} kHz`
      : 'Auto';
    const summaryFlags = [
      `SWD ${speedTag}`,
      verify ? '100% 回读校验' : '跳过校验',
      reset ? '已复位运行' : '保持停核',
    ].join(' / ');

    let lastPhase = '';
    let lastPct = -20;
    const onFlashProgress = (ev: { phase: string; percent: number; message: string }) => {
      if (
        ev.phase !== lastPhase ||
        ev.percent === 100 ||
        ev.percent - lastPct >= 20
      ) {
        lastPhase = ev.phase;
        lastPct = ev.percent;
        options.onProgress?.(`[${options.runner}] ${ev.percent}% ${ev.message}`);
      }
    };

    if (options.runner === 'cmsis-dap') {
      const hidDevice = await this.requestPreferredCmsisDap();
      const dap = new WebHidCmsisDapDriver(hidDevice);
      const release = this.trackProbeCloser(() => dap.close());
      try {
        await dap.flashBinary(BOARD_SPECS[options.board], options.binBytes, onFlashProgress, {
          expectedSerial: options.expectedSerial,
          swdSpeedKhz: explicitSpeedKhz,
          verify,
          reset,
        });
      } finally {
        await release();
      }
      return {
        success: true,
        runner: 'cmsis-dap',
        board: options.board,
        bytesWritten: options.binBytes.byteLength,
        verified: verify,
        resetIssued: reset,
        durationMs: Date.now() - t0,
        message: `CMSIS-DAP 烧录成功 (${options.binBytes.byteLength} B，${summaryFlags})`,
      };
    }

    if (options.runner === 'dfu') {
      return {
        success: false,
        runner: 'dfu',
        board: options.board,
        bytesWritten: 0,
        verified: false,
        resetIssued: false,
        durationMs: Date.now() - t0,
        message: '当前浏览器端仅支持 stlink (WebUSB) 与 cmsis-dap (WebHID)；DFU 模式请使用本地 dfu-util 或 STM32CubeProgrammer。',
      };
    }

    const device = await this.requestPreferredStLink();
    const driver = new WebUsbStLinkDriver(device);
    if (options.expectedSerial && options.expectedSerial !== driver.serialNumber) {
      throw new Error('ST-Link 序列号发生变化，已取消烧录');
    }
    const release = this.trackProbeCloser(() => driver.close());
    try {
      await driver.flashBinary(BOARD_SPECS[options.board], options.binBytes, onFlashProgress, {
        swdSpeedKhz: explicitSpeedKhz,
        verify,
        reset,
      });
    } finally {
      await release();
    }

    return {
      success: true,
      runner: 'stlink',
      board: options.board,
      bytesWritten: options.binBytes.byteLength,
      verified: verify,
      resetIssued: reset,
      durationMs: Date.now() - t0,
      message: `ST-Link 烧录成功 (${options.binBytes.byteLength} B，${summaryFlags})`,
    };
  }

  async queryElfSymbols(elfBytes: Uint8Array, filter?: string): Promise<ElfSymbolEntry[]> {
    return parseElfSymtab(elfBytes, filter);
  }

  async runBinutil(
    tool: string,
    args: string[],
    extraFiles: Record<string, Uint8Array> = {}
  ): Promise<{
    exitCode: number;
    stdout: string;
    stderr: string;
    outputFiles: Record<string, Uint8Array>;
  }> {
    const llvmTool = resolveLlvmBinutilName(tool);
    if (!Object.values(BINUTIL_ALIAS_MAP).includes(llvmTool)) {
      return {
        exitCode: 127,
        stdout: '',
        stderr: `不支持的 binutils 工具: ${tool}（支持: objdump, readelf, readobj, addr2line, symbolizer, nm, size, objcopy, strip, ar, ranlib, c++filt）\n`,
        outputFiles: {},
      };
    }

    let wasmModule: WebAssembly.Module;
    let clangRes: { resourceDir: string; files: Record<string, string> };
    try {
      [wasmModule, clangRes] = await Promise.all([this.ensureWasmModule(), this.ensureClangRes()]);
    } catch (err) {
      return {
        exitCode: 1,
        stdout: '',
        stderr: `[${llvmTool}] 无法加载 Wasm LLVM 工具链: ${err instanceof Error ? err.message : String(err)}\n`,
        outputFiles: {},
      };
    }

    const baseFilesystem = flatMapToFileTree(clangRes.files);
    const normalizedInputs: Record<string, Uint8Array> = {};
    for (const [rawPath, bytes] of Object.entries(extraFiles)) {
      const norm = normalizeVirtualPath(rawPath);
      if (norm) normalizedInputs[norm] = bytes;
    }
    const inTree = flatMapToFileTree(normalizedInputs);

    const app = createWasiLlvmApplication({ wasmModule, baseFilesystem });
    const outChunks: Uint8Array[] = [];
    const errChunks: Uint8Array[] = [];

    try {
      const outTree = await app.run([llvmTool, ...args], inTree, {
        stdout: (b) => {
          if (b && b.byteLength > 0) outChunks.push(b);
        },
        stderr: (b) => {
          if (b && b.byteLength > 0) errChunks.push(b);
        },
      });
      return {
        exitCode: 0,
        stdout: decodeChunks(outChunks),
        stderr: decodeChunks(errChunks),
        outputFiles: fileTreeToFlatMap(outTree),
      };
    } catch (err) {
      const code =
        err && typeof err === 'object' && 'code' in err ? Number((err as { code: unknown }).code) : 1;
      const errFiles =
        err && typeof err === 'object' && 'files' in err
          ? ((err as { files?: VirtualFileTree }).files ?? {})
          : {};
      const stderrText = decodeChunks(errChunks);
      const isWasiExit = err instanceof Error && err.name === 'WasiExitError';
      return {
        exitCode: Number.isFinite(code) ? code : 1,
        stdout: decodeChunks(outChunks),
        stderr: isWasiExit ? stderrText : `${stderrText}${err instanceof Error ? `${stderrText ? '\n' : ''}${err.message}` : ''}`,
        outputFiles: fileTreeToFlatMap(errFiles),
      };
    }
  }

  async readFaultRegisters(
    runner: FlashRunnerId = 'stlink',
    swdSpeedKhz?: number
  ): Promise<TargetFaultSnapshot> {
    const explicitSpeedKhz =
      swdSpeedKhz !== undefined && Number.isFinite(swdSpeedKhz) && swdSpeedKhz > 0
        ? swdSpeedKhz
        : undefined;
    if (runner === 'cmsis-dap') {
      const hid = await this.requestPreferredCmsisDap();
      const dap = new WebHidCmsisDapDriver(hid);
      const release = this.trackProbeCloser(() => dap.close());
      try {
        const report = await dap.readFaultDiagnostics(explicitSpeedKhz);
        return {
          cfsr: report.cfsr,
          hfsr: report.hfsr,
          mmfar: report.mmfar,
          bfar: report.bfar,
          source: 'swd',
          rawText: report.summary,
        };
      } finally {
        await release();
      }
    }
    const device = await this.requestPreferredStLink();
    const driver = new WebUsbStLinkDriver(device);
    const release = this.trackProbeCloser(() => driver.close());
    try {
      await driver.open();
      await driver.enterSwd(stlinkKhzToSwdDivisor(explicitSpeedKhz), explicitSpeedKhz);
      const report = await driver.readFaultDiagnostics();
      return {
        cfsr: report.cfsr,
        hfsr: report.hfsr,
        mmfar: report.mmfar,
        bfar: report.bfar,
        source: 'swd',
        rawText: report.summary,
      };
    } finally {
      await release();
    }
  }

  /**
   * 完整崩溃现场采集（非停核 SWD 通道，绝不向 DHCSR 写 C_HALT 搞挂 ST-Link）：
   * - 采集全套 SCB 故障寄存器（CFSR/HFSR/DFSR/MMFAR/BFAR/AFSR/SHCSR/ICSR）；
   * - 若目标内核已处于停核态（DHCSR.S_HALT=1），安全读取 R0-R12/SP/LR/PC/xPSR/MSP/PSP 与异常栈帧并重建 Backtrace；
   * - 自动传入 build/zephyr/zephyr.elf 执行符号反解与 Thumb-2 BL/BLX 验证，输出详尽中文病因诊断。
   */
  async inspectCrash(
    runner: FlashRunnerId,
    board: SupportedBoardId,
    swdSpeedKhz?: number
  ): Promise<CrashInspectionReport> {
    const elfBytes = this.fs.hasFile('build/zephyr/zephyr.elf')
      ? this.fs.readBinaryFile('build/zephyr/zephyr.elf')
      : undefined;

    const transport = await this.openSwdTraceTransport(runner, board, swdSpeedKhz);
    try {
      let isHalted = false;
      try {
        const dhcsr = await transport.readMem32(CORTEX_M_DHCSR_ADDR);
        isHalted = (dhcsr & DHCSR_S_HALT) !== 0;
      } catch {
        isHalted = false;
      }

      const writeMem32 = transport.writeMem32;
      const readCoreReg =
        isHalted && typeof writeMem32 === 'function'
          ? async (regIndex: number): Promise<number> => {
              await writeMem32(CORTEX_M_DCRSR_ADDR, regIndex & 0x7f);
              for (let attempt = 0; attempt < 20; attempt++) {
                const status = await transport.readMem32(CORTEX_M_DHCSR_ADDR);
                if ((status & DHCSR_S_REGRDY) !== 0) break;
              }
              return (await transport.readMem32(CORTEX_M_DCRDR_ADDR)) >>> 0;
            }
          : undefined;

      return await inspectCortexMCrash({
        board,
        transport,
        readCoreReg,
        elfBytes,
      });
    } finally {
      await transport.close();
    }
  }

  async readSwdSymbol(
    address: number,
    size: number,
    type?: string,
    runner: FlashRunnerId = 'stlink'
  ): Promise<unknown> {
    const scalarType =
      type === 'u8' || type === 'i8' || type === 'u16' || type === 'i16' || type === 'u32' || type === 'i32' || type === 'f32'
        ? type
        : size === 1
          ? 'u8'
          : size === 2
            ? 'u16'
            : 'u32';
    if (runner === 'cmsis-dap') {
      const hid = await this.requestPreferredCmsisDap();
      const dap = new WebHidCmsisDapDriver(hid);
      const release = this.trackProbeCloser(() => dap.close());
      try {
        return await dap.readWriteMemorySymbol(address, scalarType);
      } finally {
        await release();
      }
    }
    const device = await this.requestPreferredStLink();
    const driver = new WebUsbStLinkDriver(device);
    const release = this.trackProbeCloser(() => driver.close());
    try {
      await driver.open();
      await driver.enterSwd();
      return await driver.readWriteMemorySymbol(address, scalarType);
    } finally {
      await release();
    }
  }

  async writeSwdSymbol(
    address: number,
    value: number | string,
    type?: string,
    runner: FlashRunnerId = 'stlink'
  ): Promise<unknown> {
    const numVal = typeof value === 'string' ? Number(value) : value;
    const scalarType =
      type === 'u8' || type === 'i8' || type === 'u16' || type === 'i16' || type === 'u32' || type === 'i32' || type === 'f32'
        ? type
        : 'f32';
    if (runner === 'cmsis-dap') {
      const hid = await this.requestPreferredCmsisDap();
      const dap = new WebHidCmsisDapDriver(hid);
      const release = this.trackProbeCloser(() => dap.close());
      try {
        return await dap.readWriteMemorySymbol(address, scalarType, numVal);
      } finally {
        await release();
      }
    }
    const device = await this.requestPreferredStLink();
    const driver = new WebUsbStLinkDriver(device);
    const release = this.trackProbeCloser(() => driver.close());
    try {
      await driver.open();
      await driver.enterSwd();
      return await driver.readWriteMemorySymbol(address, scalarType, numVal);
    } finally {
      await release();
    }
  }

  async controlTarget(
    action: 'reset' | 'halt' | 'resume',
    runner: FlashRunnerId = 'stlink'
  ): Promise<void> {
    if (runner === 'cmsis-dap') {
      const hid = await this.requestPreferredCmsisDap();
      const dap = new WebHidCmsisDapDriver(hid);
      const release = this.trackProbeCloser(() => dap.close());
      try {
        await dap.controlTarget(action);
      } finally {
        await release();
      }
      return;
    }
    const device = await this.requestPreferredStLink();
    const driver = new WebUsbStLinkDriver(device);
    const release = this.trackProbeCloser(() => driver.close());
    try {
      await driver.open();
      await driver.enterSwd();
      await driver.controlTarget(action);
    } finally {
      await release();
    }
  }

  async syntaxCheckFile(filePath: string, content: string, board: SupportedBoardId) {
    if (!/\.(c|h|cpp|hpp)$/i.test(filePath)) return [];
    const loadedSdk = this.getLoadedSdkPromise(board);
    if (!this.wasmModulePromise || !this.clangResPromise || !loadedSdk) {
      return [];
    }
    try {
      const [wasmModule, clangRes, sdkBundle] = await Promise.all([
        this.wasmModulePromise,
        this.clangResPromise,
        loadedSdk,
      ]);
      const runner = this.createToolchainRunner(wasmModule, clangRes);
      const spec = BOARD_SPECS[board];
      const files: Record<string, Uint8Array> = {};
      for (const [k, v] of Object.entries(sdkBundle.sdkFiles)) {
        files[k] = typeof v === 'string' ? textEncoder.encode(v) : v;
      }
      const normPath = normalizeVirtualPath(filePath);
      files[normPath] = textEncoder.encode(content);
      const args = [
        `--target=${spec.targetTriple}`,
        ...spec.cpuFlags,
        ...sdkBundle.manifest.commonFlags,
        ...sdkBundle.manifest.commonDefines.map((d) => (d.startsWith('-D') ? d : `-D${d}`)),
        ...sdkBundle.manifest.includeDirs.flatMap((d) => ['-I', normalizeVirtualPath(d)]),
        '-fsyntax-only',
        normPath,
      ];
      const res = await runner.runClang(args, files);
      if (!res.stderr) return [];
      return parseCompilerDiagnostics(res.stderr, 'compile').map((d) => ({
        file: d.file || filePath,
        line: d.line,
        column: d.column,
        severity: d.severity,
        message: d.message,
      }));
    } catch {
      return [];
    }
  }

  async targetIo(
    action: 'read' | 'write',
    payload?: string,
    elfBytes?: Uint8Array
  ): Promise<{ output: string }> {
    if (!elfBytes || elfBytes.byteLength === 0) {
      throw new Error(
        '未找到当前构建的 zephyr.elf，无法定位 _SEGGER_RTT 控制块；请先执行 west build（启用 CONFIG_USE_SEGGER_RTT）。'
      );
    }
    const rttSyms = parseElfSymtab(elfBytes, '_SEGGER_RTT');
    const rttSym = rttSyms.find((s) => s.name === '_SEGGER_RTT') ?? rttSyms[0];
    if (!rttSym) {
      throw new Error(
        '未在当前 zephyr.elf 中找到 _SEGGER_RTT 符号；请先启用 CONFIG_USE_SEGGER_RTT 构建固件，或使用 mambo_swd_access_symbol 读写参数。'
      );
    }
    const device = await this.requestPreferredStLink();
    const driver = new WebUsbStLinkDriver(device);
    const release = this.trackProbeCloser(() => driver.close());
    try {
      await driver.open();
      await driver.enterSwd();
      if (action === 'write') {
        const bytes = textEncoder.encode(payload ?? '');
        const written = await driver.writeRttDownBuffer(rttSym.address, bytes);
        return { output: `written ${written}/${bytes.byteLength} bytes to _SEGGER_RTT @ ${rttSym.addressHex}` };
      }
      const snap = await driver.readRttSnapshot(rttSym.address, 150);
      return { output: snap.text };
    } finally {
      await release();
    }
  }

  private gdbAssetsPromise?: Promise<GdbWasmAssets>;
  private readonly svdCache = new Map<SupportedBoardId, Promise<string | null>>();
  private readonly externalSourceCache = new Map<string, { content: string; origin?: string; mimeType?: string } | null>();

  hasGdbJspi(): boolean {
    return hasWasmJspi();
  }

  private detectPinnedZephyrRevision(metaZephyrCommit?: string | null): string {
    const cleanCommit = metaZephyrCommit?.trim();
    if (cleanCommit && /^[0-9a-f]{7,40}$/i.test(cleanCommit)) {
      return cleanCommit;
    }
    try {
      if (this.fs.hasFile('west.yml')) {
        const westText = this.fs.readTextFile('west.yml');
        const m = westText.match(/name:\s*zephyr[\s\S]{0,240}?revision:\s*([0-9a-fA-F]{7,40}|v[\w.-]+)/);
        if (m?.[1]) return m[1].trim();
      }
    } catch {
      // 忽略 west.yml 读取异常
    }
    return '6085aadeb337f27ee7411fa2ecbe8cf49164e360';
  }

  async resolveExternalSource(
    board: SupportedBoardId,
    rawPath: string
  ): Promise<{ content: string; origin?: string; mimeType?: string } | null> {
    const normalized = rawPath
      .replace(/\\/g, '/')
      .replace(/^mambo-fs:\/\/[^/]*/i, '')
      .replace(/^mambo-fs:/i, '')
      .replace(/^\/+__w\/[^/]+\/[^/]+\//, '')
      .replace(/^\/+home\/runner\/work\/[^/]+\/[^/]+\//, '')
      .replace(/^\/+workspace\//, '')
      .replace(/^\/+/, '');
    if (!normalized) return null;

    const cacheKey = `${board}:${normalized}`;
    if (this.externalSourceCache.has(cacheKey)) {
      return this.externalSourceCache.get(cacheKey) ?? null;
    }

    // 1. 若剥离 mambo/ 前缀后就在工作区本地，直接返回
    const mamboRel = normalized.replace(/^mambo\//i, '');
    if (this.fs.hasFile(mamboRel)) {
      const hit = { content: this.fs.readTextFile(mamboRel), origin: 'Mambo Workspace', mimeType: 'text/x-csrc' };
      this.externalSourceCache.set(cacheKey, hit);
      return hit;
    }

    // 2. 查已缓存的 Board SDK 源码包（零网络开销）
    let zephyrCommit: string | null = null;
    const sdkPromise = this.getLoadedSdkPromise(board);
    if (sdkPromise) {
      try {
        const bundle = await sdkPromise;
        zephyrCommit = bundle.meta.zephyrCommit ?? null;
        const candidates = [
          normalized,
          `/${normalized}`,
          normalized.replace(/^zephyr\//, ''),
          normalized.replace(/^build\//, ''),
        ];
        for (const c of candidates) {
          const entry = bundle.sdkFiles[c];
          if (typeof entry === 'string') {
            const hit = { content: entry, origin: `Mambo Board SDK (${board})`, mimeType: 'text/x-csrc' };
            this.externalSourceCache.set(cacheKey, hit);
            return hit;
          }
          if (entry instanceof Uint8Array && entry.byteLength > 0 && entry.byteLength < 512 * 1024) {
            const hit = {
              content: textDecoder.decode(entry),
              origin: `Mambo Board SDK (${board})`,
              mimeType: 'text/x-csrc',
            };
            this.externalSourceCache.set(cacheKey, hit);
            return hit;
          }
        }
      } catch {
        // 忽略 SDK 缓存读取异常，继续尝试精确 commit 远程只读拉取
      }
    }

    // 3. 对 Zephyr 内核/驱动路径，严格按精确锁定 commit 从 GitHub raw 单文件只读拉取（杜绝行号漂移）
    const zephyrMatch = normalized.match(/(?:^|\/)zephyr\/(.+)$/);
    if (zephyrMatch?.[1] && typeof fetch === 'function') {
      const subPath = zephyrMatch[1];
      const rev = this.detectPinnedZephyrRevision(zephyrCommit);
      const rawUrl = `https://raw.githubusercontent.com/zephyrproject-rtos/zephyr/${encodeURIComponent(rev)}/${subPath}`;
      try {
        const controller = typeof AbortController === 'function' ? new AbortController() : undefined;
        const timer = controller ? setTimeout(() => controller.abort(), 6000) : undefined;
        try {
          const resp = await fetch(rawUrl, { signal: controller?.signal });
          if (resp.ok) {
            const content = await resp.text();
            if (content.length > 0 && !/^\s*<!doctype html/i.test(content)) {
              const hit = {
                content,
                origin: `Zephyr RTOS @ ${rev.slice(0, 10)} (只读)`,
                mimeType: subPath.endsWith('.h') ? 'text/x-chdr' : 'text/x-csrc',
              };
              this.externalSourceCache.set(cacheKey, hit);
              return hit;
            }
          }
        } finally {
          if (timer) clearTimeout(timer);
        }
      } catch {
        // 离线或网络受限时回退到只读说明，不缓存失败结果以便恢复联网后重试
        return null;
      }
    }

    this.externalSourceCache.set(cacheKey, null);
    return null;
  }

  async loadSvdText(board: SupportedBoardId): Promise<string | null> {
    let cached = this.svdCache.get(board);
    if (!cached) {
      cached = (async () => {
        // 1. 优先自动扫描工作区 boards/**/<board>/**/*.svd，支持用户自定义新板卡零配置自动适配
        try {
          const allFiles = this.fs.listAllPaths();
          const boardNeedle = `/${board.toLowerCase()}/`;
          const autoMatch = allFiles.find((p) => {
            const lower = `/${p.toLowerCase()}`;
            return lower.endsWith('.svd') && lower.includes(boardNeedle);
          });
          if (autoMatch && this.fs.hasFile(autoMatch)) {
            const localSvd = this.fs.readTextFile(autoMatch);
            if (localSvd.length > 100) return localSvd;
          }
        } catch {
          // 回落到同源压缩 SVD 资产
        }

        // 2. 拉取同源按板卡打包的 .svd.gz（懒加载，仅 ~85-197 KB）
        const candidates = [
          joinUrl(this.assetsBaseUrl, `svd/${board}.svd.gz`),
          joinUrl(this.assetsBaseUrl, `../svd/${board}.svd.gz`),
        ];
        for (const url of candidates) {
          try {
            const bytes = await fetchGzipAndValidate(url, { expected: 'any' });
            if (bytes.byteLength > 100) {
              return textDecoder.decode(bytes);
            }
          } catch {
            // Try next fallback URL
          }
        }
        const localPaths: Record<SupportedBoardId, string> = {
          robomaster_board_c: 'boards/dji/robomaster_board_c/support/stm32f407.svd',
          robomaster_board_a: 'boards/dji/robomaster_board_a/support/STM32F427.svd',
          dm_mc02: 'boards/damiao/dm_mc02/support/STM32H723.svd',
        };
        const fsPath = localPaths[board];
        if (fsPath && this.fs.hasFile(fsPath)) {
          return this.fs.readTextFile(fsPath);
        }
        return null;
      })();
      this.svdCache.set(board, cached);
    }
    const text = await cached;
    if (!text) {
      this.svdCache.delete(board);
    }
    return text;
  }

  async readSwdBlock(
    address: number,
    length: number,
    runner: FlashRunnerId = 'stlink'
  ): Promise<Uint8Array | null> {
    const alignedLen = Math.max(4, Math.ceil(length / 4) * 4);
    if (runner === 'cmsis-dap') {
      const hid = await this.requestPreferredCmsisDap();
      const dap = new WebHidCmsisDapDriver(hid);
      const release = this.trackProbeCloser(() => dap.close());
      try {
        await dap.open();
        await dap.connectSwd();
        return await dap.readMem32Block(address >>> 0, alignedLen);
      } finally {
        await release();
      }
    }
    const device = await this.requestPreferredStLink();
    const driver = new WebUsbStLinkDriver(device);
    const release = this.trackProbeCloser(() => driver.close());
    try {
      await driver.open();
      await driver.enterSwd();
      return await driver.readMem32(address >>> 0, alignedLen);
    } finally {
      await release();
    }
  }

  /**
   * 打开非停核实时 SWD 内存追踪通道（绝不 halt CPU，供 Perfetto / SystemView / Mode A 采样复用）。
   * 调用方在结束或异常后必须调用 `close()`，以彻底释放 USB/HID 接口与设备句柄。
   */
  async openSwdTraceTransport(
    runner: FlashRunnerId,
    board: SupportedBoardId,
    swdSpeedKhz?: number
  ): Promise<SwdTraceTransport> {
    if (runner === 'dfu') {
      throw new Error(
        `DFU 模式不支持实时 SWD 性能追踪 (${board})，请将烧录器切换为 stlink (WebUSB) 或 cmsis-dap (WebHID)。`
      );
    }

    const explicitSpeedKhz =
      swdSpeedKhz !== undefined && Number.isFinite(swdSpeedKhz) && swdSpeedKhz > 0
        ? swdSpeedKhz
        : undefined;

    let opChain: Promise<unknown> = Promise.resolve();
    const enqueue = <T>(fn: () => Promise<T>): Promise<T> => {
      const next = opChain.then(fn, fn);
      opChain = next.catch(() => {});
      return next;
    };

    if (runner === 'cmsis-dap') {
      const hid = await this.requestPreferredCmsisDap();
      const dap = new WebHidCmsisDapDriver(hid);
      const release = this.trackProbeCloser(() => dap.close());
      try {
        await dap.open();
        // 仅连接 SWD DP/MEM-AP，不写 DHCSR.C_HALT，保持目标芯片全速运行
        await dap.connectSwd(explicitSpeedKhz ? Math.round(explicitSpeedKhz * 1000) : 4_000_000);
      } catch (err) {
        await release();
        throw err;
      }

      let closed = false;
      const assertOpen = (): void => {
        if (closed) throw new Error('SWD 追踪通道已关闭');
      };

      return {
        probeName: dap.probeName,
        serialNumber: dap.serialNumber,
        readMemory: (addr: number, length: number) =>
          enqueue(async () => {
            assertOpen();
            return readAlignedSwdMemory(
              (a, l) => dap.readMem32Block(a, l),
              addr,
              length
            );
          }),
        readMem32: (addr: number) =>
          enqueue(async () => {
            assertOpen();
            return dap.readMemU32(addr >>> 0);
          }),
        writeMem32: (addr: number, value: number) =>
          enqueue(async () => {
            assertOpen();
            await dap.writeMemU32(addr >>> 0, value >>> 0);
          }),
        close: async () => {
          if (closed) return;
          closed = true;
          await opChain.catch(() => {});
          await release();
        },
      };
    }

    const device = await this.requestPreferredStLink();
    const driver = new WebUsbStLinkDriver(device);
    const release = this.trackProbeCloser(() => driver.close());
    try {
      await driver.open();
      // 仅使用非停核 SWD 连接 (ENTER_SWD)，严禁调用 haltCore 或发送 DHCSR.C_HALT
      await driver.enterSwd(stlinkKhzToSwdDivisor(explicitSpeedKhz), explicitSpeedKhz);
    } catch (err) {
      await release();
      throw err;
    }

    let closed = false;
    const assertOpen = (): void => {
      if (closed) throw new Error('SWD 追踪通道已关闭');
    };

    return {
      probeName: driver.probeName,
      serialNumber: driver.serialNumber,
      readMemory: (addr: number, length: number) =>
        enqueue(async () => {
          assertOpen();
          return readAlignedSwdMemory(
            (a, l) => driver.readMem32(a, l),
            addr,
            length
          );
        }),
      readMem32: (addr: number) =>
        enqueue(async () => {
          assertOpen();
          return driver.readU32(addr >>> 0);
        }),
      writeMem32: (addr: number, value: number) =>
        enqueue(async () => {
          assertOpen();
          await driver.writeU32(addr >>> 0, value >>> 0);
        }),
      close: async () => {
        if (closed) return;
        closed = true;
        await opChain.catch(() => {});
        await release();
      },
    };
  }

  async openGdbRspSession(opts: {
    board: SupportedBoardId;
    runner: FlashRunnerId;
    swdSpeedKhz?: number;
    elfBytes?: Uint8Array;
    onReply: (bytes: Uint8Array) => void;
    onLog?: (msg: string) => void;
  }): Promise<{
    feedBytes(bytes: Uint8Array): void;
    readTargetMemory(addr: number, length: number): Promise<Uint8Array>;
    writeTargetU32(addr: number, value: number): Promise<void>;
    dispose(): Promise<void>;
  }> {
    const explicitSpeedKhz =
      opts.swdSpeedKhz !== undefined && Number.isFinite(opts.swdSpeedKhz) && opts.swdSpeedKhz > 0
        ? opts.swdSpeedKhz
        : undefined;
    // 在拉起探针前提前提取 Zephyr RTOS 线程感知所需的 ELF 符号与 SDK offsets.h/.config（失败不影响纯裸机调试）
    let zephyrRtos:
      | {
          symbols: Array<{ name: string; address: number; size: number; type?: string }>;
          dotConfig?: string;
          offsetsH?: string;
        }
      | undefined;
    if (opts.elfBytes && opts.elfBytes.byteLength > 64) {
      try {
        const elfSymbols = await this.queryElfSymbols(opts.elfBytes).catch(() => []);
        if (elfSymbols.some((s) => s.name === '_kernel')) {
          const isTracingElf = elfSymbols.some(
            (s) => s.name === '_SEGGER_RTT' || s.name.startsWith('SEGGER_SYSVIEW_')
          );
          const traceMeta = await this.getSdkTraceMetadata(opts.board, isTracingElf).catch(
            () => undefined
          );
          zephyrRtos = {
            symbols: elfSymbols.map((s) => ({
              name: s.name,
              address: s.address >>> 0,
              size: s.size >>> 0,
              type: s.type,
            })),
            dotConfig: traceMeta?.dotConfig,
            offsetsH: traceMeta?.offsetsH,
          };
        }
      } catch {
        zephyrRtos = undefined;
      }
    }

    let closeProbe: () => Promise<void>;
    let transport;
    if (opts.runner === 'cmsis-dap') {
      const hid = await this.requestPreferredCmsisDap();
      const dap = new WebHidCmsisDapDriver(hid);
      const release = this.trackProbeCloser(() => dap.close());
      try {
        await dap.open();
        await dap.connectSwd(explicitSpeedKhz ? Math.round(explicitSpeedKhz * 1000) : 4_000_000);
      } catch (err) {
        await release();
        throw err;
      }
      transport = createCmsisDapDebugTransport(dap, explicitSpeedKhz);
      closeProbe = release;
    } else {
      const device = await this.requestPreferredStLink();
      const driver = new WebUsbStLinkDriver(device);
      const release = this.trackProbeCloser(() => driver.close());
      try {
        await driver.open();
        await driver.enterSwd(stlinkKhzToSwdDivisor(explicitSpeedKhz), explicitSpeedKhz);
      } catch (err) {
        await release();
        throw err;
      }
      transport = createStLinkDebugTransport(driver, explicitSpeedKhz);
      closeProbe = release;
    }

    const server = new CortexMRspServer({
      transport,
      board: opts.board,
      onReply: opts.onReply,
      onLog: opts.onLog,
      zephyrRtos,
    });
    try {
      const info = await server.attach();
      opts.onLog?.(
        `[Mambo GDB] SWD 已连接 ${info.board.id} (${info.probeName}): FPB v${info.fpbRev} (${info.fpbNumCode} 硬件断点), DWT (${info.dwtNumComp} 观察点)${zephyrRtos ? ', Zephyr RTOS 多线程感知已启用' : ''}`
      );
    } catch (err) {
      await closeProbe();
      throw err;
    }

    return {
      feedBytes: (bytes) => server.feedBytes(bytes),
      readTargetMemory: (addr, len) => server.readTargetMemory(addr, len),
      writeTargetU32: (addr, val) => server.writeTargetU32(addr, val),
      dispose: async () => {
        try {
          await server.dispose();
        } finally {
          await closeProbe();
        }
      },
    };
  }

  async clearAssetCache(): Promise<{ cacheDeleted: boolean; idbDeleted: boolean }> {
    const res = await clearPersistentAssetCache();
    this.wasmModulePromise = undefined;
    this.clangResPromise = undefined;
    this.gdbAssetsPromise = undefined;
    this.clangFormatWasmPromise = undefined;
    this.treeSitterAssetsPromise = undefined;
    this.stm32PackageIndexPromise = undefined;
    this.sdkCache.clear();
    this.assetsManifestPromise = undefined;
    return res;
  }

  async startGdbSession(opts: {
    files: Record<string, Uint8Array>;
    args: string[];
    onStdout: (text: string) => void;
    onStderr: (text: string) => void;
    onRemote: (bytes: Uint8Array) => void;
    onProgress?: (msg: string) => void;
  }): Promise<{
    stdin(text: string): void;
    remote(bytes: Uint8Array): void;
    exited: Promise<unknown>;
    terminate?(): void;
  }> {
    if (!this.gdbAssetsPromise) {
      const wasmRel = 'toolchain/gdb.wasm.gz';
      const wasmGzUrl = joinUrl(this.assetsBaseUrl, wasmRel);
      const gdbJsUrl = joinUrl(this.assetsBaseUrl, 'toolchain/gdb.js');
      const wasmContentHash = await this.getAssetContentHash(wasmRel);
      opts.onProgress?.('[Mambo GDB] 加载 arm-none-eabi-gdb.wasm.gz (优先命中本地缓存)...');
      this.gdbAssetsPromise = runWithNotificationProgress(
        'Mambo Web IDE: 加载 Web GDB (arm-none-eabi-gdb.wasm)',
        async (report) => {
          report('加载 gdb.wasm.gz (~2.3 MB)...');
          return loadGdbWasmAssets({
            wasmGzUrl,
            gdbJsUrl,
            wasmContentHash,
            onCacheHit: (bytes) => {
              opts.onProgress?.(`[cache] 本地缓存命中 gdb.wasm.gz (${formatBytesMb(bytes)}，0 网络下载)`);
              report(`gdb.wasm.gz 本地缓存命中 (${formatBytesMb(bytes)})`);
            },
            onProgress: (p) => {
              if (p.phase === 'wasm' && p.totalBytes) {
                const pct = Math.min(100, Math.round((p.loadedBytes / p.totalBytes) * 100));
                report(`gdb.wasm.gz ${pct}%`);
                opts.onProgress?.(`[download] gdb.wasm.gz: ${pct}%`);
              } else if (p.phase === 'js') {
                report('加载 gdb.js 运行时...');
              }
            },
          });
        }
      ).catch((err) => {
        this.gdbAssetsPromise = undefined;
        throw err;
      });
    }
    const assets = await this.gdbAssetsPromise;
    return startArmGdbSession({
      createGdb: assets.createGdb,
      wasm: assets.wasm,
      files: opts.files,
      args: opts.args,
      onStdout: opts.onStdout,
      onStderr: opts.onStderr,
      onRemote: opts.onRemote,
    });
  }
}
