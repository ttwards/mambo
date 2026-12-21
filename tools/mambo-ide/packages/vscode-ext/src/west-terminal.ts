// SPDX-License-Identifier: Apache-2.0

import * as vscode from 'vscode';
import {
  Bash,
  defineCommand,
  getCommandNames,
  type BufferEncoding,
  type Command,
  type CpOptions,
  type CreateExclusiveOptions,
  type FileContent,
  type FsStat,
  type IFileSystem,
  type MkdirOptions,
  type ResolvedCommandContext,
  type RmOptions,
} from 'just-bash/browser';

type ReadFileOptions = { encoding?: BufferEncoding | null };
type WriteFileOptions = { encoding?: BufferEncoding };
import { MamboFsProvider, normalizeMamboPath } from './mambo-fs-provider';
import { HardwareArbiter, classifyUsbError } from './hardware-arbiter';
import { runPrecommitChecks } from '../../core/src/index.ts';
import {
  RepoWorkspaceManager,
  compareWestManifestWithSdk,
  importGitHubRepo,
  parseWestYml,
  resolveProjectGitHubUrl,
} from './repo-workspace-manager';
import {
  GitHubAuthManager,
  formatTokenKindLabel,
} from './github-auth';
import {
  SUPPORTED_BOARDS,
  type BuildArtifactResult,
  type BuildOptLevel,
  type BuildOptions,
  type FlashRunnerId,
  type MamboCoreAdapter,
  type SupportedBoardId,
  type TargetFaultSnapshot,
} from './types';

const DEFAULT_UPSTREAM_REPO = 'ttwards/Mambo';
const DEFAULT_PYODIDE_INDEX_URL = 'https://cdn.jsdelivr.net/pyodide/v0.26.4/full/';
const HEX_DUMP_MAX_BYTES = 256 * 1024;

const textEncoder = new TextEncoder();
const textDecoder = new TextDecoder();

export type TerminalLocale = 'zh' | 'en';

export function detectTerminalLocale(overrideLang?: string): TerminalLocale {
  const nav = (globalThis as { navigator?: { language?: string; languages?: readonly string[] } }).navigator;
  const vscodeLang = (vscode.env as { language?: string } | undefined)?.language;
  const nodeLang = typeof process !== 'undefined' ? process.env?.LANG : undefined;
  const candidate = overrideLang || nav?.language || nav?.languages?.[0] || vscodeLang || nodeLang || 'en';
  return /^zh\b|^zh[_-]/i.test(candidate.trim()) ? 'zh' : 'en';
}

export function buildWelcomeBanner(locale: TerminalLocale = detectTerminalLocale()): string[] {
  const W = '\x1b[38;2;244;248;252m';
  const T = '\x1b[38;2;45;212;191m';
  const O = '\x1b[38;2;249;115;22m';
  const R = '\x1b[0m';

  const logo = [
    `${W}    ___   _____    ${T}______${R}  ${O}_____${R}`,
    `${W}   /   / /____ \\  ${T}/_____/${R} ${O}/ ___/${R}`,
    `${W}  / /| /  ___/ /  ${T}_____${R}   ${O}\\_ \\ ${R}`,
    `${W} / / | /  \\  \\   ${T}/____/${R} ${O}___/ / ${R}`,
    `${W}/___/|_/   \\_________/${R} ${O}/____/  ${R}`,
  ];

  if (locale === 'zh') {
    return [
      ...logo,
      '',
      '\x1b[36mMambo Web Shell · just-bash POSIX 沙盒 + Wasm LLVM/binutils (非完整 Linux 虚拟机)\x1b[0m',
      '输入 \x1b[33mhelp\x1b[0m 查看支持的命令清单（west / ARM binutils / 60+ Unix 管道工具 / git & gh）。',
    ];
  }

  return [
    ...logo,
    '',
    '\x1b[36mMambo Web Shell · just-bash POSIX Sandbox + Wasm LLVM/binutils (Not a full Linux VM)\x1b[0m',
    "Type '\x1b[33mhelp\x1b[0m' to view supported commands (west / ARM binutils / 60+ Unix pipe tools / git & gh).",
  ];
}

export interface TerminalCommandResult {
  exitCode: number;
  output: string;
  command: string;
}

export interface PrRequest {
  repo?: string;
  base?: string;
  branch?: string;
  title: string;
  body: string;
}

export interface PrResult {
  ok: boolean;
  url?: string;
  branch?: string;
  method: 'github-api' | 'gh-cli' | 'none';
  message: string;
}

export type WestTraceMode = 'swd-kernel' | 'mambo-ring' | 'sysview-rtt';

export interface WestTraceHost {
  openPanel(initialOptions?: { mode?: WestTraceMode; app?: string }): Promise<void>;
  startCapture(opts?: {
    mode?: WestTraceMode;
    app?: string;
    durationMs?: number;
    watchSymbols?: string[];
  }): Promise<unknown>;
  stopCapture?(): void;
}

export interface WestBuiltElfEntry {
  elfBytes: Uint8Array;
  app: string;
  board: SupportedBoardId;
}

export interface WestTerminalStateHooks {
  onTracingFlagChange?: (tracing: boolean) => void;
  onBuildArtifact?: (entry: WestBuiltElfEntry) => void;
  onBuildDiagnostics?: (result: BuildArtifactResult) => void;
  onCleanArtifacts?: () => void;
}

export interface MamboWestTerminalOptions {
  onOpenBuildAnalyzer?: () => Promise<void>;
  onOpenPinoutInspector?: () => Promise<void>;
  onOpenMenuconfig?: () => Promise<void>;
  onOpenTargetConsole?: () => Promise<void>;
  onManageProbes?: (subArgs: string[]) => Promise<string | void>;
  onReproBundle?: (subArgs: string[]) => Promise<string | void>;
  onFormatFile?: (targetPath?: string) => Promise<string | void>;
  onManageOverrides?: (subArgs: string[]) => Promise<string | void>;
  onCreateAppRepo?: (subArgs: string[]) => Promise<string | void>;
  githubAuth?: GitHubAuthManager;
}

function toDisplayDiagnosticPath(rawPath: string): string {
  const norm = rawPath.replace(/\\/g, '/').replace(/^\/+/, '');
  if (norm.startsWith('workspace/mambo/')) return norm.slice('workspace/mambo/'.length);
  if (norm.startsWith('workspace/')) return norm.slice('workspace/'.length);
  return rawPath;
}

function formatDiagnosticLines(
  diagnostics: BuildArtifactResult['diagnostics'],
  ansi: boolean,
  maxItems = 30
): string[] {
  const out: string[] = [];
  for (const d of diagnostics.slice(0, maxItems)) {
    const file = toDisplayDiagnosticPath(d.file || '<build>');
    const loc = `${file}:${d.line}:${d.column}`;
    if (ansi) {
      const color = d.severity === 'error' ? '\x1b[31m' : d.severity === 'warning' ? '\x1b[33m' : '\x1b[36m';
      out.push(`  ${color}${loc}: ${d.severity}:\x1b[0m ${d.message}`);
    } else {
      out.push(`  ${loc}: ${d.severity}: ${d.message}`);
    }
    if (Array.isArray(d.notes)) {
      for (const note of d.notes.slice(0, 4)) {
        const noteFile = toDisplayDiagnosticPath(note.file);
        const noteLoc = `${noteFile}:${note.line}:${note.column}`;
        if (ansi) {
          out.push(`    \x1b[36mnote:\x1b[0m ${noteLoc}: ${note.message}`);
        } else {
          out.push(`    note: ${noteLoc}: ${note.message}`);
        }
      }
    }
  }
  if (diagnostics.length > maxItems) {
    out.push(`  ... 另有 ${diagnostics.length - maxItems} 条诊断，请在 VS Code Problems 面板查看全部并点击跳转`);
  }
  return out;
}

const TRACE_MODE_ALIASES: Record<string, WestTraceMode> = {
  swd: 'swd-kernel',
  'swd-kernel': 'swd-kernel',
  ring: 'mambo-ring',
  'mambo-ring': 'mambo-ring',
  sysview: 'sysview-rtt',
  'sysview-rtt': 'sysview-rtt',
};

function formatTraceCaptureSummary(result: unknown, fallbackMode: WestTraceMode): string[] {
  const lines: string[] = [];
  if (!result || typeof result !== 'object') {
    lines.push(`[west trace] 采集完成 (mode=${fallbackMode})。`);
    lines.push('  提示: 请在 Perfetto Trace 面板中浏览时间线，或点击「导出 .pftrace」保存离线分析文件。');
    return lines;
  }

  const root = result as Record<string, unknown>;
  const nested =
    (root.summary && typeof root.summary === 'object' ? (root.summary as Record<string, unknown>) : undefined) ??
    (root.stats && typeof root.stats === 'object' ? (root.stats as Record<string, unknown>) : undefined);
  const pick = (key: string): unknown => root[key] ?? nested?.[key];

  const mode = typeof root.mode === 'string' ? root.mode : fallbackMode;
  const durationMs = typeof pick('durationMs') === 'number' ? (pick('durationMs') as number) : undefined;
  const sampleCountRaw = pick('sampleCount') ?? pick('samples') ?? pick('eventCount') ?? pick('events');
  const sampleCount =
    typeof sampleCountRaw === 'number'
      ? sampleCountRaw
      : Array.isArray(sampleCountRaw)
        ? sampleCountRaw.length
        : undefined;

  const threadCountRaw = pick('threadCount') ?? pick('threads');
  const threadCount =
    typeof threadCountRaw === 'number'
      ? threadCountRaw
      : Array.isArray(threadCountRaw)
        ? threadCountRaw.length
        : undefined;

  const bytesRaw = root.pftraceBytes ?? root.traceBytes ?? root.bytes;
  const byteLen =
    bytesRaw instanceof Uint8Array
      ? bytesRaw.byteLength
      : typeof pick('byteLength') === 'number'
        ? (pick('byteLength') as number)
        : typeof pick('sizeBytes') === 'number'
          ? (pick('sizeBytes') as number)
          : undefined;

  const headerParts = [`mode=${mode}`];
  if (durationMs !== undefined) headerParts.push(`耗时=${(durationMs / 1000).toFixed(2)}s`);
  if (sampleCount !== undefined) headerParts.push(`采样/事件=${sampleCount}`);
  if (threadCount !== undefined) headerParts.push(`线程数=${threadCount}`);
  if (byteLen !== undefined) headerParts.push(`轨迹大小=${(byteLen / 1024).toFixed(1)} KB`);
  lines.push(`[west trace] 录制完成: ${headerParts.join(' | ')}`);

  const rawHotspots =
    pick('hotspots') ?? pick('topFunctions') ?? pick('topHotspots') ?? pick('hotFunctions');
  if (Array.isArray(rawHotspots) && rawHotspots.length > 0) {
    lines.push('  热点函数 Top-3:');
    for (let i = 0; i < Math.min(3, rawHotspots.length); i++) {
      const item = rawHotspots[i];
      if (typeof item === 'string') {
        lines.push(`    #${i + 1} ${item}`);
        continue;
      }
      if (item && typeof item === 'object') {
        const h = item as Record<string, unknown>;
        const name = String(h.name ?? h.symbol ?? h.fn ?? h.functionName ?? '<unknown>');
        const pct =
          typeof h.percent === 'number'
            ? `${h.percent.toFixed(1)}%`
            : typeof h.pct === 'number'
              ? `${h.pct.toFixed(1)}%`
              : typeof h.ratio === 'number'
                ? `${(h.ratio * 100).toFixed(1)}%`
                : undefined;
        const cnt =
          typeof h.samples === 'number'
            ? `${h.samples} samples`
            : typeof h.count === 'number'
              ? `${h.count} hits`
              : undefined;
        const detail = [pct, cnt].filter(Boolean).join(', ');
        lines.push(`    #${i + 1} ${name}${detail ? ` (${detail})` : ''}`);
      }
    }
  }

  lines.push('  导出提示: 可在 Perfetto Trace 面板中点击「导出 .pftrace」保存文件，并在 ui.perfetto.dev 或本面板中进一步分析。');
  return lines;
}

const BINUTIL_CANONICAL_TOOLS: ReadonlyArray<{ short: string; llvm: string }> = [
  { short: 'objdump', llvm: 'llvm-objdump' },
  { short: 'readelf', llvm: 'llvm-readelf' },
  { short: 'readobj', llvm: 'llvm-readobj' },
  { short: 'addr2line', llvm: 'llvm-addr2line' },
  { short: 'symbolizer', llvm: 'llvm-symbolizer' },
  { short: 'nm', llvm: 'llvm-nm' },
  { short: 'size', llvm: 'llvm-size' },
  { short: 'objcopy', llvm: 'llvm-objcopy' },
  { short: 'strip', llvm: 'llvm-strip' },
  { short: 'ar', llvm: 'llvm-ar' },
  { short: 'ranlib', llvm: 'llvm-ranlib' },
  { short: 'c++filt', llvm: 'llvm-cxxfilt' },
];

const BINUTIL_OUTPUT_CAPABLE = new Set([
  'llvm-objcopy',
  'llvm-strip',
  'llvm-ar',
  'llvm-ranlib',
]);

const BINUTIL_NON_PATH_VALUE_FLAGS = new Set([
  '-O',
  '-I',
  '-B',
  '-F',
  '-j',
  '-R',
  '-m',
  '-e',
  '-t',
  '--output-target',
  '--input-target',
  '--binary-architecture',
  '--only-section',
  '--remove-section',
  '--section',
  '--target',
  '--mcpu',
  '--mattr',
  '--arch-name',
  '--disassemble-symbols',
  '--adjust-vma',
  '--start-address',
  '--stop-address',
  '--set-start',
  '--change-start',
  '--pad-to',
  '--gap-fill',
  '--prefix-symbols',
  '--rename-section',
  '--add-symbol',
  '--strip-symbol',
  '--keep-symbol',
  '--globalize-symbol',
  '--localize-symbol',
  '--weaken-symbol',
  '--entry',
  '--format',
]);

const SANDBOX_BOUNDARY_MESSAGES: Record<string, string> = {
  apt: '当前为浏览器 WASI + just-bash POSIX 沙盒（非完整 Linux VM），不支持 apt 包管理。可使用内置 BusyBox 命令（ls/grep/rg/sed/awk/jq/yq/find/diff/xxd/hexdump），或切换到本地桌面终端。',
  'apt-get':
    '当前为浏览器 WASI + just-bash POSIX 沙盒（非完整 Linux VM），不支持 apt-get 包管理。可使用内置 POSIX 工具，或在本地桌面环境安装依赖。',
  sudo: '当前为浏览器沙盒环境，不存在 root 权限或提权机制，无需也不能执行 sudo。',
  su: '当前为浏览器沙盒环境，不支持切换系统用户 (su)。',
  systemctl: '当前为浏览器沙盒环境，没有 systemd/内核服务进程管理，不支持 systemctl。',
  docker: '当前为浏览器沙盒环境，无法启动 Docker 容器引擎。固件构建请直接使用 `west build -b <board> [app]`。',
  ssh: '当前为浏览器沙盒环境，无法发起原生 TCP/SSH 会话。远程调试请使用本地桌面终端。',
  vim: '当前为浏览器沙盒终端，不支持全屏 TUI 编辑器 vim。请运行 `code <文件路径>` 在原生 VS Code 编辑器标签页中打开编辑。',
  vi: '当前为浏览器沙盒终端，不支持全屏 TUI 编辑器 vi。请运行 `code <文件路径>` 在原生 VS Code 编辑器标签页中打开编辑。',
  nano: '当前为浏览器沙盒终端，不支持全屏 TUI 编辑器 nano。请运行 `code <文件路径>` 在原生 VS Code 编辑器标签页中打开编辑。',
  cmake:
    '当前为浏览器 WASI 沙盒，不直接运行原生 cmake。请使用 `west build -b <board> [app]`，核心管线会自动透明解析 CMakeLists.txt 并调用 Wasm Clang/LLD 构建。',
  ninja:
    '当前为浏览器 WASI 沙盒，不直接运行原生 ninja。请使用 `west build -b <board> [app]` 执行增量编译与链接。',
  make: '当前为浏览器 WASI 沙盒，不直接运行原生 make。请使用 `west build -b <board> [app]` 构建固件。',
  gcc: '当前为浏览器 WASI 沙盒，未内置原生 GCC。请使用 `west build -b <board> [app]`（底层为 Wasm Clang + LLD），或使用 `objdump`/`readelf`/`nm`/`size` 分析产物。',
  'arm-zephyr-eabi-gcc':
    '当前为浏览器 WASI 沙盒，未内置原生 arm-zephyr-eabi-gcc。请使用 `west build -b <board> [app]`（底层为 Wasm Clang + LLD，并支持完整 ARM LLVM binutils）。',
  gdb: '当前为浏览器 WASI 沙盒，不支持原生 GDB 交互式调试。请使用 `west fault-dump` 读取 HardFault 寄存器、`west rtt` 查看实时波形，或使用 `arm-zephyr-eabi-objdump` / `arm-zephyr-eabi-addr2line` / `readelf` 离线定位。',
  openocd:
    '当前为浏览器沙盒环境，无法运行本地 OpenOCD 守护进程。请使用 `west flash -r stlink`（基于浏览器 WebUSB/WebHID 直驱）或 `west fault-dump` / `west rtt`。',
  jlink:
    '当前为浏览器沙盒环境，无法运行本地 J-Link 工具链。请使用 `west flash -r stlink|cmsis-dap` 或 `west rtt`（通过 WebUSB/WebHID 探针）。',
};

const WEST_SUBCOMMANDS = [
  'build',
  'flash',
  'debug',
  'trace',
  'rtt',
  'fault-dump',
  'boards',
  'clean',
  'inspect',
  'which',
  'topdir',
  'list',
  'config',
  'status',
  'import',
  'update',
  'analyze',
  'pinout',
  'menuconfig',
  'console',
  'probe',
  'repro',
  'format',
  'override',
] as const;

const WEST_PYTHON_SOURCE_MAP: Record<string, string> = {
  build: 'sdk/python/zephyr/scripts/west_commands/build.py',
  flash: 'sdk/python/zephyr/scripts/west_commands/flash.py',
  debug: 'sdk/python/zephyr/scripts/west_commands/debug.py',
  attach: 'sdk/python/zephyr/scripts/west_commands/attach.py',
  rtt: 'sdk/python/zephyr/scripts/west_commands/rtt.py',
  boards: 'sdk/python/zephyr/scripts/west_commands/boards.py',
  twister: 'sdk/python/zephyr/scripts/west_commands/twister_cmd.py',
  init: 'sdk/python/west/app/project.py',
  update: 'sdk/python/west/app/project.py',
  list: 'sdk/python/west/app/project.py',
  topdir: 'sdk/python/west/app/main.py',
  config: 'sdk/python/west/app/config.py',
  status: 'sdk/python/west/app/project.py',
  manifest: 'sdk/python/west/app/project.py',
};
const BOARD_IDS = Object.keys(SUPPORTED_BOARDS) as SupportedBoardId[];
const RUNNER_IDS: FlashRunnerId[] = ['stlink', 'cmsis-dap'];
const BUILD_OPT_LEVELS: readonly BuildOptLevel[] = ['default', 'Og', 'O0', 'O2', 'Os'];
const SWD_SPEED_COMPLETIONS = ['auto', '4M', '1.8M', '950k', '480k', '240k', '125k'] as const;

/**
 * 解析 SWD 时钟频率字符串为 kHz：
 * - `4M` / `4MHz` -> `4000`
 * - `1.8M` / `1.8MHz` -> `1800`
 * - `950k` / `950kHz` -> `950`
 * - `480` -> `480`
 * - `1800000` (>= 100000 按 Hz 换算) -> `1800`
 * - `auto` / `0` -> `0`
 * - 非法输入 -> `undefined`
 */
export function parseSwdSpeedKhz(raw: string): number | undefined {
  const s = raw.trim().toLowerCase();
  if (!s) return undefined;
  if (s === 'auto' || s === '0') return 0;

  const match = /^(\d+(?:\.\d+)?)\s*(mhz|m|khz|k|hz)?$/.exec(s);
  if (!match) return undefined;

  const num = Number(match[1]);
  if (!Number.isFinite(num) || num < 0) return undefined;
  if (num === 0) return 0;

  const unit = match[2];
  let khz: number;
  if (unit === 'm' || unit === 'mhz') {
    khz = Math.round(num * 1000);
  } else if (unit === 'k' || unit === 'khz') {
    khz = Math.round(num);
  } else if (unit === 'hz') {
    khz = Math.round(num / 1000);
  } else {
    khz = num >= 100_000 ? Math.round(num / 1000) : Math.round(num);
  }

  if (!Number.isFinite(khz) || khz <= 0 || khz > 50_000) {
    return undefined;
  }
  return khz;
}

function parseBuildOptLevel(raw: string): BuildOptLevel | undefined {
  const cleaned = raw.trim().replace(/^-/, '');
  if (cleaned === 'default') return 'default';
  if (cleaned === 'Og' || cleaned === 'O0' || cleaned === 'O2' || cleaned === 'Os') {
    return cleaned;
  }
  return undefined;
}

function formatSwdSpeedText(khz: number): string {
  if (!Number.isFinite(khz) || khz <= 0) return 'Auto';
  if (khz >= 1000) return `${Number((khz / 1000).toFixed(2))} MHz`;
  return `${Math.round(khz)} kHz`;
}

/**
 * 解析 `west trace --duration` 时长参数为毫秒：
 * - `3` / `3s` / `3.5s` -> `3000` / `3000` / `3500`
 * - `3000ms` / `500ms` -> `3000` / `500`
 * - 允许范围：0.1s ~ 300s (100ms ~ 300000ms)，非法返回 `undefined`
 */
export function parseTraceDurationMs(raw: string): number | undefined {
  const s = raw.trim().toLowerCase();
  if (!s) return undefined;
  const match = /^(\d+(?:\.\d+)?)\s*(ms|s)?$/.exec(s);
  if (!match) return undefined;
  const num = Number(match[1]);
  if (!Number.isFinite(num) || num <= 0) return undefined;
  const unit = match[2];
  const ms = unit === 'ms' ? Math.round(num) : Math.round(num * 1000);
  if (!Number.isFinite(ms) || ms < 100 || ms > 300_000) return undefined;
  return ms;
}

/**
 * 解码 ARM Cortex-M Fault 寄存器 (CFSR/HFSR/MMFAR/BFAR)
 */
export function decodeCortexMFault(snapshot: TargetFaultSnapshot): string[] {
  const findings: string[] = [];
  const cfsr = snapshot.cfsr ?? 0;
  const hfsr = snapshot.hfsr ?? 0;

  if (hfsr & (1 << 30)) findings.push('HFSR.FORCED: 可配置故障升级为 HardFault。');
  if (hfsr & (1 << 1)) findings.push('HFSR.VECTTBL: 中断向量表读取总线错误。');

  const mmfsr = cfsr & 0xff;
  if (mmfsr & (1 << 0)) findings.push('MemManage.IACCVIOL: 指令访问违例。');
  if (mmfsr & (1 << 1)) findings.push('MemManage.DACCVIOL: 数据访问违例。');
  if (mmfsr & (1 << 4)) findings.push('MemManage.MSTKERR: 异常压栈 MemManage 违例（检查线程栈溢出）。');
  if (mmfsr & (1 << 7)) findings.push(`MemManage.MMARVALID: MMFAR=0x${(snapshot.mmfar ?? 0).toString(16).toUpperCase()}`);

  const bfsr = (cfsr >>> 8) & 0xff;
  if (bfsr & (1 << 0)) findings.push('BusFault.IBUSERR: 取指总线错误。');
  if (bfsr & (1 << 1)) findings.push('BusFault.PRECISERR: 精确数据总线错误。');
  if (bfsr & (1 << 2)) findings.push('BusFault.IMPRECISERR: 非精确数据总线错误。');
  if (bfsr & (1 << 7)) findings.push(`BusFault.BFARVALID: BFAR=0x${(snapshot.bfar ?? 0).toString(16).toUpperCase()}`);

  const ufsr = (cfsr >>> 16) & 0xffff;
  if (ufsr & (1 << 0)) findings.push('UsageFault.UNDEFINSTR: 执行未定义指令。');
  if (ufsr & (1 << 1)) findings.push('UsageFault.INVSTATE: 非法处理器状态（检查 Thumb 位）。');
  if (ufsr & (1 << 2)) findings.push('UsageFault.INVPC: 非法 PC 加载。');
  if (ufsr & (1 << 3)) findings.push('UsageFault.NOCP: 协处理器未使能（检查 FPU 配置）。');
  if (ufsr & (1 << 8)) findings.push('UsageFault.UNALIGNED: 非对齐访问错误。');
  if (ufsr & (1 << 9)) findings.push('UsageFault.DIVBYZERO: 除零错误。');

  if (findings.length === 0) {
    findings.push('未检测到活跃的 HardFault / MemManage / BusFault / UsageFault 标志位。');
  }
  return findings;
}

function posixNormalize(rawPath: string): string {
  const parts = rawPath.replace(/\\/g, '/').split('/');
  const out: string[] = [];
  for (const part of parts) {
    if (!part || part === '.') continue;
    if (part === '..') {
      out.pop();
    } else {
      out.push(part);
    }
  }
  return out.length === 0 ? '/' : `/${out.join('/')}`;
}

function posixDirname(absPath: string): string {
  const norm = posixNormalize(absPath);
  if (norm === '/') return '/';
  const idx = norm.lastIndexOf('/');
  return idx <= 0 ? '/' : norm.slice(0, idx);
}

function toRelPath(absPath: string): string {
  const norm = posixNormalize(absPath);
  return norm === '/' ? '' : norm.slice(1);
}

function fsError(code: string, message: string): Error {
  const err = new Error(`${code}: ${message}`) as Error & { code: string };
  err.code = code;
  return err;
}

function uint8ToBase64(bytes: Uint8Array): string {
  if (typeof globalThis.btoa === 'function') {
    let bin = '';
    for (let i = 0; i < bytes.byteLength; i++) {
      bin += String.fromCharCode(bytes[i]);
    }
    return globalThis.btoa(bin);
  }
  return Buffer.from(bytes).toString('base64');
}

function base64ToUint8(b64: string): Uint8Array {
  if (typeof globalThis.atob === 'function') {
    const bin = globalThis.atob(b64);
    const out = new Uint8Array(bin.length);
    for (let i = 0; i < bin.length; i++) out[i] = bin.charCodeAt(i);
    return out;
  }
  return new Uint8Array(Buffer.from(b64, 'base64'));
}

function uint8ToHex(bytes: Uint8Array): string {
  let out = '';
  for (let i = 0; i < bytes.byteLength; i++) {
    out += bytes[i].toString(16).padStart(2, '0');
  }
  return out;
}

function hexToUint8(hex: string): Uint8Array {
  const clean = hex.replace(/\s+/g, '');
  const len = Math.floor(clean.length / 2);
  const out = new Uint8Array(len);
  for (let i = 0; i < len; i++) {
    out[i] = parseInt(clean.slice(i * 2, i * 2 + 2), 16) & 0xff;
  }
  return out;
}

function uint8ToLatin1(bytes: Uint8Array): string {
  const chunks: string[] = [];
  const step = 0x8000;
  for (let i = 0; i < bytes.byteLength; i += step) {
    const slice = bytes.subarray(i, Math.min(bytes.byteLength, i + step));
    chunks.push(String.fromCharCode(...slice));
  }
  return chunks.join('');
}

function latin1ToUint8(str: string): Uint8Array {
  const out = new Uint8Array(str.length);
  for (let i = 0; i < str.length; i++) {
    out[i] = str.charCodeAt(i) & 0xff;
  }
  return out;
}

function decodeWithEncoding(bytes: Uint8Array, encoding?: BufferEncoding | null): string {
  if (encoding === 'binary' || encoding === 'latin1') return uint8ToLatin1(bytes);
  if (encoding === 'base64') return uint8ToBase64(bytes);
  if (encoding === 'hex') return uint8ToHex(bytes);
  return textDecoder.decode(bytes);
}

function encodeWithEncoding(content: FileContent, encoding?: BufferEncoding): Uint8Array {
  if (content instanceof Uint8Array) return content;
  if (encoding === 'binary' || encoding === 'latin1') return latin1ToUint8(content);
  if (encoding === 'base64') return base64ToUint8(content);
  if (encoding === 'hex') return hexToUint8(content);
  return textEncoder.encode(content);
}

function bytesEqual(a: Uint8Array, b: Uint8Array): boolean {
  if (a.byteLength !== b.byteLength) return false;
  for (let i = 0; i < a.byteLength; i++) {
    if (a[i] !== b[i]) return false;
  }
  return true;
}

function parseIntArg(raw: string): number {
  const trimmed = raw.trim();
  if (/^0x/i.test(trimmed)) return parseInt(trimmed, 16);
  return parseInt(trimmed, 10);
}

function formatXxd(
  bytes: Uint8Array,
  opts: { offset: number; length?: number; cols: number; group: number; plain: boolean; upper: boolean }
): string {
  const start = Math.max(0, Math.min(opts.offset, bytes.byteLength));
  const rawEnd = opts.length !== undefined ? Math.min(bytes.byteLength, start + Math.max(0, opts.length)) : bytes.byteLength;
  const end = Math.min(rawEnd, start + HEX_DUMP_MAX_BYTES);
  const view = bytes.subarray(start, end);
  const hexByte = (b: number) => {
    const s = b.toString(16).padStart(2, '0');
    return opts.upper ? s.toUpperCase() : s;
  };

  if (opts.plain) {
    const cols = Math.max(1, opts.cols || 30);
    const lines: string[] = [];
    for (let i = 0; i < view.byteLength; i += cols) {
      let row = '';
      for (let j = i; j < Math.min(view.byteLength, i + cols); j++) {
        row += hexByte(view[j]);
      }
      lines.push(row);
    }
    return lines.length > 0 ? `${lines.join('\n')}\n` : '';
  }

  const cols = Math.max(1, opts.cols || 16);
  const group = Math.max(1, opts.group || 2);
  const lines: string[] = [];
  for (let i = 0; i < view.byteLength; i += cols) {
    const addr = (start + i).toString(16).padStart(8, '0');
    let hexPart = '';
    let asciiPart = '';
    for (let j = 0; j < cols; j++) {
      if (j > 0 && j % group === 0) hexPart += ' ';
      if (i + j < view.byteLength) {
        const b = view[i + j];
        hexPart += hexByte(b);
        asciiPart += b >= 0x20 && b <= 0x7e ? String.fromCharCode(b) : '.';
      } else {
        hexPart += '  ';
      }
    }
    lines.push(`${addr}: ${hexPart}  ${asciiPart}`);
  }
  return lines.length > 0 ? `${lines.join('\n')}\n` : '';
}

function formatHexdump(
  bytes: Uint8Array,
  opts: { canonical: boolean; offset: number; length?: number }
): string {
  const start = Math.max(0, Math.min(opts.offset, bytes.byteLength));
  const rawEnd = opts.length !== undefined ? Math.min(bytes.byteLength, start + Math.max(0, opts.length)) : bytes.byteLength;
  const end = Math.min(rawEnd, start + HEX_DUMP_MAX_BYTES);
  const view = bytes.subarray(start, end);
  if (view.byteLength === 0) return '';

  const lines: string[] = [];
  for (let i = 0; i < view.byteLength; i += 16) {
    const addr = (start + i).toString(16).padStart(8, '0');
    if (opts.canonical) {
      let left = '';
      let right = '';
      let ascii = '';
      for (let j = 0; j < 8; j++) {
        if (i + j < view.byteLength) {
          const b = view[i + j];
          left += `${b.toString(16).padStart(2, '0')} `;
          ascii += b >= 0x20 && b <= 0x7e ? String.fromCharCode(b) : '.';
        } else {
          left += '   ';
        }
      }
      for (let j = 8; j < 16; j++) {
        if (i + j < view.byteLength) {
          const b = view[i + j];
          right += `${b.toString(16).padStart(2, '0')} `;
          ascii += b >= 0x20 && b <= 0x7e ? String.fromCharCode(b) : '.';
        } else {
          right += '   ';
        }
      }
      lines.push(`${addr}  ${left} ${right} |${ascii}|`);
    } else {
      const words: string[] = [];
      for (let j = 0; j < 16 && i + j < view.byteLength; j += 2) {
        const lo = view[i + j];
        const hi = i + j + 1 < view.byteLength ? view[i + j + 1] : 0;
        words.push(((hi << 8) | lo).toString(16).padStart(4, '0'));
      }
      lines.push(`${addr.slice(1)} ${words.join(' ')}`);
    }
  }
  lines.push(end.toString(16).padStart(opts.canonical ? 8 : 7, '0'));
  return `${lines.join('\n')}\n`;
}

function longestCommonPrefix(items: string[]): string {
  if (items.length === 0) return '';
  let prefix = items[0];
  for (let i = 1; i < items.length; i++) {
    while (!items[i].startsWith(prefix) && prefix.length > 0) {
      prefix = prefix.slice(0, -1);
    }
  }
  return prefix;
}

/**
 * 实现 `just-bash` 的 `IFileSystem` 接口，零拷贝桥接 `MamboFsProvider`。
 * 支持文本与二进制 (`Uint8Array`) 读写、目录遍历/创建/删除、`cp`、`mv` 与 POSIX 路径解析。
 */
export class MamboJustBashFs implements IFileSystem {
  constructor(private readonly fs: MamboFsProvider) {}

  resolvePath(base: string, target: string): string {
    if (!target) return posixNormalize(base || '/');
    if (target.startsWith('/')) return posixNormalize(target);
    const normBase = posixNormalize(base || '/');
    return posixNormalize(normBase === '/' ? `/${target}` : `${normBase}/${target}`);
  }

  private toUri(absPath: string): vscode.Uri {
    return this.fs.toUri(toRelPath(absPath));
  }

  private resolveEncoding(options?: ReadFileOptions | WriteFileOptions | BufferEncoding): BufferEncoding | null {
    if (!options) return 'utf8';
    if (typeof options === 'string') return options;
    return options.encoding ?? 'utf8';
  }

  async readFile(path: string, options?: ReadFileOptions | BufferEncoding): Promise<string> {
    const bytes = await this.readFileBuffer(path);
    return decodeWithEncoding(bytes, this.resolveEncoding(options));
  }

  async readFileBytes(path: string): Promise<ReturnType<NonNullable<IFileSystem['readFileBytes']>> extends Promise<infer T> ? T : never> {
    const bytes = await this.readFileBuffer(path);
    return uint8ToLatin1(bytes) as never;
  }

  async readFileBuffer(path: string): Promise<Uint8Array> {
    const norm = posixNormalize(path);
    const rel = toRelPath(norm);
    if (!this.fs.hasFile(rel)) {
      if (rel === '' || this.fs.hasDirectory(rel)) {
        throw fsError('EISDIR', `illegal operation on a directory, read '${norm}'`);
      }
      throw fsError('ENOENT', `no such file or directory, open '${norm}'`);
    }
    return this.fs.readFile(this.fs.toUri(rel));
  }

  async writeFile(
    path: string,
    content: FileContent,
    options?: WriteFileOptions | BufferEncoding
  ): Promise<void> {
    const norm = posixNormalize(path);
    const rel = toRelPath(norm);
    if (rel === '' || this.fs.hasDirectory(rel)) {
      throw fsError('EISDIR', `illegal operation on a directory, open '${norm}'`);
    }
    const enc = this.resolveEncoding(options) ?? 'utf8';
    const bytes = encodeWithEncoding(content, enc);
    await this.fs.writeFile(this.fs.toUri(rel), bytes, { create: true, overwrite: true });
  }

  async appendFile(
    path: string,
    content: FileContent,
    options?: WriteFileOptions | BufferEncoding
  ): Promise<void> {
    const norm = posixNormalize(path);
    const rel = toRelPath(norm);
    const enc = this.resolveEncoding(options) ?? 'utf8';
    const extra = encodeWithEncoding(content, enc);
    if (!this.fs.hasFile(rel)) {
      await this.fs.writeFile(this.fs.toUri(rel), extra, { create: true, overwrite: true });
      return;
    }
    const prev = this.fs.readFile(this.fs.toUri(rel));
    const merged = new Uint8Array(prev.byteLength + extra.byteLength);
    merged.set(prev, 0);
    merged.set(extra, prev.byteLength);
    await this.fs.writeFile(this.fs.toUri(rel), merged, { create: true, overwrite: true });
  }

  async exists(path: string): Promise<boolean> {
    const rel = toRelPath(path);
    if (rel === '') return true;
    return this.fs.hasFile(rel) || this.fs.hasDirectory(rel);
  }

  async stat(path: string): Promise<FsStat> {
    const norm = posixNormalize(path);
    const rel = toRelPath(norm);
    if (rel === '') {
      return {
        isFile: false,
        isDirectory: true,
        isSymbolicLink: false,
        mode: 0o040755,
        size: 0,
        mtime: new Date(0),
      };
    }
    try {
      const st = this.fs.stat(this.fs.toUri(rel));
      const isDir = st.type === vscode.FileType.Directory;
      return {
        isFile: !isDir,
        isDirectory: isDir,
        isSymbolicLink: false,
        mode: isDir ? 0o040755 : 0o100644,
        size: st.size,
        mtime: new Date(st.mtime || 0),
      };
    } catch {
      throw fsError('ENOENT', `no such file or directory, stat '${norm}'`);
    }
  }

  async lstat(path: string): Promise<FsStat> {
    return this.stat(path);
  }

  async mkdir(path: string, options?: MkdirOptions): Promise<void> {
    const norm = posixNormalize(path);
    const rel = toRelPath(norm);
    if (rel === '') {
      if (!options?.recursive) {
        throw fsError('EEXIST', `file already exists, mkdir '${norm}'`);
      }
      return;
    }
    if (this.fs.hasFile(rel)) {
      throw fsError('EEXIST', `file already exists, mkdir '${norm}'`);
    }
    if (this.fs.hasDirectory(rel)) {
      if (!options?.recursive) {
        throw fsError('EEXIST', `file already exists, mkdir '${norm}'`);
      }
      return;
    }
    if (!options?.recursive) {
      const parentRel = toRelPath(posixDirname(norm));
      if (parentRel !== '' && !this.fs.hasDirectory(parentRel)) {
        throw fsError('ENOENT', `no such file or directory, mkdir '${norm}'`);
      }
    }
    this.fs.createDirectory(this.fs.toUri(rel));
  }

  async createExclusive(path: string, options: CreateExclusiveOptions): Promise<void> {
    const norm = posixNormalize(path);
    const rel = toRelPath(norm);
    if (rel === '' || this.fs.hasFile(rel) || this.fs.hasDirectory(rel)) {
      throw fsError('EEXIST', `file already exists '${norm}'`);
    }
    const parentRel = toRelPath(posixDirname(norm));
    if (parentRel !== '' && !this.fs.hasDirectory(parentRel)) {
      throw fsError('ENOENT', `no such file or directory '${norm}'`);
    }
    if (options.directory) {
      this.fs.createDirectory(this.fs.toUri(rel));
    } else {
      await this.fs.writeFile(this.fs.toUri(rel), new Uint8Array(0), { create: true, overwrite: false });
    }
  }

  async readdir(path: string): Promise<string[]> {
    const norm = posixNormalize(path);
    const rel = toRelPath(norm);
    if (rel !== '' && this.fs.hasFile(rel)) {
      throw fsError('ENOTDIR', `not a directory, scandir '${norm}'`);
    }
    if (rel !== '' && !this.fs.hasDirectory(rel)) {
      throw fsError('ENOENT', `no such file or directory, scandir '${norm}'`);
    }
    return this.fs.readDirectory(this.fs.toUri(rel)).map(([name]) => name);
  }

  async readdirWithFileTypes(path: string): Promise<
    Array<{ name: string; isFile: boolean; isDirectory: boolean; isSymbolicLink: boolean }>
  > {
    const norm = posixNormalize(path);
    const rel = toRelPath(norm);
    if (rel !== '' && this.fs.hasFile(rel)) {
      throw fsError('ENOTDIR', `not a directory, scandir '${norm}'`);
    }
    if (rel !== '' && !this.fs.hasDirectory(rel)) {
      throw fsError('ENOENT', `no such file or directory, scandir '${norm}'`);
    }
    return this.fs.readDirectory(this.fs.toUri(rel)).map(([name, fileType]) => {
      const isDirectory = fileType === vscode.FileType.Directory;
      return {
        name,
        isFile: !isDirectory,
        isDirectory,
        isSymbolicLink: false,
      };
    });
  }

  async rm(path: string, options?: RmOptions): Promise<void> {
    const norm = posixNormalize(path);
    const rel = toRelPath(norm);
    if (rel === '') {
      throw fsError('EINVAL', `cannot remove root directory '/'`);
    }
    const exists = this.fs.hasFile(rel) || this.fs.hasDirectory(rel);
    if (!exists) {
      if (options?.force) return;
      throw fsError('ENOENT', `no such file or directory, rm '${norm}'`);
    }
    await this.fs.delete(this.fs.toUri(rel), { recursive: Boolean(options?.recursive) });
  }

  async cp(src: string, dest: string, options?: CpOptions): Promise<void> {
    const srcNorm = posixNormalize(src);
    const destNorm = posixNormalize(dest);
    const srcRel = toRelPath(srcNorm);
    const destRel = toRelPath(destNorm);

    if (this.fs.hasFile(srcRel)) {
      const data = this.fs.readFile(this.fs.toUri(srcRel));
      await this.fs.writeFile(this.fs.toUri(destRel), data, { create: true, overwrite: true });
      return;
    }

    if (srcRel === '' || this.fs.hasDirectory(srcRel)) {
      if (!options?.recursive) {
        throw fsError('EISDIR', `cannot copy directory '${srcNorm}' without -r`);
      }
      this.fs.createDirectory(this.fs.toUri(destRel));
      const entries = this.fs.readDirectory(this.fs.toUri(srcRel));
      for (const [name, type] of entries) {
        const childSrc = srcNorm === '/' ? `/${name}` : `${srcNorm}/${name}`;
        const childDest = destNorm === '/' ? `/${name}` : `${destNorm}/${name}`;
        if (type === vscode.FileType.Directory) {
          await this.cp(childSrc, childDest, options);
        } else {
          const data = this.fs.readFile(this.toUri(childSrc));
          await this.fs.writeFile(this.toUri(childDest), data, { create: true, overwrite: true });
        }
      }
      return;
    }

    throw fsError('ENOENT', `no such file or directory, cp '${srcNorm}'`);
  }

  async mv(src: string, dest: string): Promise<void> {
    const srcNorm = posixNormalize(src);
    const destNorm = posixNormalize(dest);
    if (srcNorm === destNorm) return;
    const srcRel = toRelPath(srcNorm);
    const destRel = toRelPath(destNorm);

    if (this.fs.hasFile(srcRel)) {
      await this.fs.rename(this.fs.toUri(srcRel), this.fs.toUri(destRel), { overwrite: true });
      return;
    }

    if (this.fs.hasDirectory(srcRel)) {
      await this.cp(srcNorm, destNorm, { recursive: true });
      await this.fs.delete(this.fs.toUri(srcRel), { recursive: true });
      return;
    }

    throw fsError('ENOENT', `no such file or directory, mv '${srcNorm}'`);
  }

  getAllPaths(): string[] {
    const result: string[] = ['/'];
    const walk = (relDir: string): void => {
      let entries: [string, vscode.FileType][];
      try {
        entries = this.fs.readDirectory(this.fs.toUri(relDir));
      } catch {
        return;
      }
      for (const [name, fileType] of entries) {
        const childRel = relDir ? `${relDir}/${name}` : name;
        result.push(`/${childRel}`);
        if (fileType === vscode.FileType.Directory) {
          walk(childRel);
        }
      }
    };
    walk('');
    return result;
  }

  async chmod(path: string): Promise<void> {
    if (!(await this.exists(path))) {
      throw fsError('ENOENT', `no such file or directory, chmod '${posixNormalize(path)}'`);
    }
  }

  async symlink(): Promise<never> {
    throw fsError('ENOSYS', 'symlinks are not supported in mambo-fs');
  }

  async link(): Promise<never> {
    throw fsError('ENOSYS', 'hard links are not supported in mambo-fs');
  }

  async readlink(path: string): Promise<never> {
    throw fsError('EINVAL', `invalid argument, readlink '${posixNormalize(path)}'`);
  }

  async realpath(path: string): Promise<string> {
    const norm = posixNormalize(path);
    if (!(await this.exists(norm))) {
      throw fsError('ENOENT', `no such file or directory, realpath '${norm}'`);
    }
    return norm;
  }

  async utimes(path: string): Promise<void> {
    if (!(await this.exists(path))) {
      throw fsError('ENOENT', `no such file or directory, utimes '${posixNormalize(path)}'`);
    }
  }
}

/**
 * 原生 `vscode.Pseudoterminal` (`Mambo West`) 交互式终端。
 * 底层基于 `just-bash`（Apache-2.0，60+ BusyBox 级 POSIX 命令与真管道/重定向），
 * 注入 `west`、全套 ARM LLVM `binutils`、`xxd`/`hexdump`、`code`、`git`、`gh`、
 * `pre-commit` 及友好中文沙盒边界拦截命令。
 */
export class MamboWestTerminal implements vscode.Pseudoterminal {
  private readonly writeEmitter = new vscode.EventEmitter<string>();
  private readonly closeEmitter = new vscode.EventEmitter<number>();
  readonly onDidWrite = this.writeEmitter.event;
  readonly onDidClose = this.closeEmitter.event;

  private readonly bashFs: MamboJustBashFs;
  private readonly bash: Bash;
  private readonly registeredCommandNames: string[];

  private terminal: vscode.Terminal | undefined;
  private cwd = '';
  private oldPwd = '/';
  private lineBuffer = '';
  private cursorPos = 0;
  private savedDraftLine = '';
  private readonly history: string[] = [];
  private historyIndex = 0;
  private readonly stagedPaths = new Set<string>();
  private readonly commitLog: Array<{ hash: string; message: string; files: number; date: string }> = [];
  private readonly recentLines: string[] = [];
  private activeBuild: BuildArtifactResult | null = null;
  private readonly builtElfByApp = new Map<string, WestBuiltElfEntry>();
  private traceHost: WestTraceHost | undefined;
  private stateHooks: WestTerminalStateHooks = {};
  private terminalOptions: MamboWestTerminalOptions;
  private fallbackGitHubAuth: GitHubAuthManager | undefined;

  private getGitHubAuth(): GitHubAuthManager {
    if (this.terminalOptions.githubAuth) {
      return this.terminalOptions.githubAuth;
    }
    if (!this.fallbackGitHubAuth) {
      this.fallbackGitHubAuth = new GitHubAuthManager(this.context);
    }
    return this.fallbackGitHubAuth;
  }
  private running = false;
  private atPrompt = false;
  private pyodidePromise?: Promise<unknown>;
  private pyodideWorker?: {
    run(
      files: Array<[string, string]>,
      runnerCode: string
    ): Promise<{ stdout: string; stderr: string; exitCode: number; changedFiles: Array<[string, string]> }>;
  };
  private readonly repoManager: RepoWorkspaceManager;

  constructor(
    private readonly context: vscode.ExtensionContext,
    private readonly fs: MamboFsProvider,
    private readonly arbiter: HardwareArbiter,
    private readonly getCoreAdapter: () => MamboCoreAdapter | undefined,
    private readonly getDefaults: () => {
      app: string;
      board: SupportedBoardId;
      runner: FlashRunnerId;
      tracing?: boolean;
      swdSpeedKhz?: number;
      flashVerify?: boolean;
      flashReset?: boolean;
      optLevel?: BuildOptLevel;
      optAll?: boolean;
    },
    repoManager?: RepoWorkspaceManager,
    private readonly onWorkspaceUpdated?: () => void,
    options?: MamboWestTerminalOptions
  ) {
    this.repoManager = repoManager ?? new RepoWorkspaceManager();
    this.terminalOptions = options ? { ...options } : {};
    this.bashFs = new MamboJustBashFs(fs);
    const customCommands = this.buildCustomCommands();
    this.bash = new Bash({
      fs: this.bashFs,
      cwd: '/',
      env: {
        HOME: '/',
        PATH: '/usr/local/bin:/usr/bin:/bin',
        SHELL: '/bin/sh',
        TERM: 'xterm-256color',
        MAMBO_SHELL: 'just-bash-posix-sandbox',
      },
      customCommands,
    });
    const nameSet = new Set<string>([
      ...getCommandNames(),
      ...customCommands.map((c) => c.name),
    ]);
    this.registeredCommandNames = Array.from(nameSet).sort();
  }

  attachTerminal(terminal: vscode.Terminal): void {
    this.terminal = terminal;
  }

  setPerfettoTraceHost(host: WestTraceHost | undefined): void {
    this.traceHost = host;
  }

  setStateHooks(hooks: WestTerminalStateHooks): void {
    this.stateHooks = hooks;
  }

  setTerminalOptions(options: MamboWestTerminalOptions): void {
    this.terminalOptions = { ...this.terminalOptions, ...options };
  }

  getLastBuild(): BuildArtifactResult | null {
    return this.activeBuild;
  }

  getLastBuiltElf(app?: string): WestBuiltElfEntry | undefined {
    if (app !== undefined) {
      const norm = normalizeMamboPath(app);
      const hit = this.builtElfByApp.get(norm);
      if (hit) return hit;
      if (
        this.activeBuild?.success &&
        this.activeBuild.elfBytes &&
        normalizeMamboPath(this.activeBuild.app) === norm
      ) {
        return {
          elfBytes: this.activeBuild.elfBytes,
          app: norm,
          board: this.activeBuild.board,
        };
      }
      return undefined;
    }
    if (this.activeBuild?.success && this.activeBuild.elfBytes) {
      return {
        elfBytes: this.activeBuild.elfBytes,
        app: normalizeMamboPath(this.activeBuild.app),
        board: this.activeBuild.board,
      };
    }
    return undefined;
  }

  private recordBuiltArtifact(res: BuildArtifactResult): void {
    this.activeBuild = res;
    this.stateHooks.onBuildDiagnostics?.(res);
    if (res.success && res.elfBytes && res.elfBytes.byteLength > 0) {
      const normApp = normalizeMamboPath(res.app);
      const entry: WestBuiltElfEntry = {
        elfBytes: res.elfBytes,
        app: normApp,
        board: res.board,
      };
      this.builtElfByApp.set(normApp, entry);
      this.stateHooks.onBuildArtifact?.(entry);
    }
  }

  getRecentOutput(maxLines = 80): string {
    return this.recentLines.slice(-maxLines).join('\n');
  }

  getShell(): Bash {
    return this.bash;
  }

  open(): void {
    for (const line of buildWelcomeBanner(detectTerminalLocale())) {
      this.println(line);
    }
    this.prompt();
  }

  close(): void {
    this.terminal = undefined;
  }

  private emit(text: string): void {
    this.writeEmitter.fire(text.replace(/\r?\n/g, '\r\n'));
  }

  private println(line = ''): void {
    const clean = line.replace(/\x1b\[[0-9;]*m/g, '');
    this.recentLines.push(clean);
    if (this.recentLines.length > 500) this.recentLines.shift();
    this.atPrompt = false;
    this.emit(`${line}\n`);
  }

  private formatPrompt(): string {
    const loc = this.cwd ? `/${this.cwd}` : '/';
    return `\x1b[32mmambo\x1b[0m:\x1b[34m${loc}\x1b[0m$ `;
  }

  private prompt(): void {
    this.emit(this.formatPrompt());
    this.atPrompt = true;
  }

  private recordHistory(cmd: string): void {
    const trimmed = cmd.trim();
    if (!trimmed) return;
    if (this.history[this.history.length - 1] !== trimmed) {
      this.history.push(trimmed);
      if (this.history.length > 200) this.history.shift();
    }
    this.historyIndex = this.history.length;
    this.savedDraftLine = '';
  }

  private charDisplayWidth(ch: string): number {
    const cp = ch.codePointAt(0) ?? 0;
    if (cp >= 0x1100 && cp <= 0x115f) return 2;
    if (cp >= 0x2e80 && cp <= 0xa4cf) return 2;
    if (cp >= 0xac00 && cp <= 0xd7a3) return 2;
    if (cp >= 0xf900 && cp <= 0xfaff) return 2;
    if (cp >= 0xfe10 && cp <= 0xfe6f) return 2;
    if (cp >= 0xff00 && cp <= 0xff60) return 2;
    if (cp >= 0xffe0 && cp <= 0xffe6) return 2;
    return 1;
  }

  private redrawLine(): void {
    this.emit(`\r\x1b[2K${this.formatPrompt()}${this.lineBuffer}`);
    if (this.cursorPos < this.lineBuffer.length) {
      let backCols = 0;
      for (const ch of this.lineBuffer.slice(this.cursorPos)) {
        backCols += this.charDisplayWidth(ch);
      }
      if (backCols > 0) {
        this.emit(`\x1b[${backCols}D`);
      }
    }
    this.atPrompt = true;
  }

  private syncCwdFromExec(resEnv?: Record<string, string>): void {
    const rawNext = resEnv?.PWD || this.bash.getCwd();
    const next = posixNormalize(rawNext);
    const prev = this.cwd ? `/${this.cwd}` : '/';
    if (next !== prev) {
      this.oldPwd = prev;
    } else if (resEnv?.OLDPWD) {
      this.oldPwd = posixNormalize(resEnv.OLDPWD);
    }
    this.cwd = next === '/' ? '' : next.slice(1);
  }

  private resolvePath(input: string, baseCwd?: string): string {
    const base = baseCwd !== undefined ? posixNormalize(baseCwd) : this.cwd ? `/${this.cwd}` : '/';
    if (!input || input === '.') return toRelPath(base);
    return toRelPath(this.bashFs.resolvePath(base, input));
  }

  handleInput(data: string): void {
    if (this.running) {
      if (data.includes('\x03')) {
        this.println('^C (当前操作不可强制中断硬件事务，等待安全收尾)');
      }
      return;
    }

    const moveHistory = (delta: -1 | 1): void => {
      if (delta === -1) {
        if (this.history.length === 0 || this.historyIndex <= 0) return;
        if (this.historyIndex === this.history.length) {
          this.savedDraftLine = this.lineBuffer;
        }
        this.historyIndex--;
        this.lineBuffer = this.history[this.historyIndex] ?? '';
        this.cursorPos = this.lineBuffer.length;
        this.redrawLine();
      } else {
        if (this.historyIndex >= this.history.length) return;
        this.historyIndex++;
        this.lineBuffer =
          this.historyIndex >= this.history.length
            ? this.savedDraftLine
            : (this.history[this.historyIndex] ?? '');
        this.cursorPos = this.lineBuffer.length;
        this.redrawLine();
      }
    };

    let i = 0;
    while (i < data.length) {
      // 转义序列：CSI (\x1b[...) 与 SS3 (\x1bO...)
      if (data[i] === '\x1b') {
        const rest = data.slice(i);
        const csiMatch = /^\x1b\[([0-9;]*)([A-Za-z~])/.exec(rest);
        if (csiMatch) {
          const params = csiMatch[1];
          const finalCh = csiMatch[2];
          i += csiMatch[0].length;
          if (finalCh === 'A') { moveHistory(-1); continue; }
          if (finalCh === 'B') { moveHistory(1); continue; }
          if (finalCh === 'D') {
            if (this.cursorPos > 0) {
              this.cursorPos--;
              this.redrawLine();
            }
            continue;
          }
          if (finalCh === 'C') {
            if (this.cursorPos < this.lineBuffer.length) {
              this.cursorPos++;
              this.redrawLine();
            }
            continue;
          }
          if (finalCh === 'H' || (finalCh === '~' && (params === '1' || params === '7'))) {
            this.cursorPos = 0;
            this.redrawLine();
            continue;
          }
          if (finalCh === 'F' || (finalCh === '~' && (params === '4' || params === '8'))) {
            this.cursorPos = this.lineBuffer.length;
            this.redrawLine();
            continue;
          }
          if (finalCh === '~' && params === '3') {
            if (this.cursorPos < this.lineBuffer.length) {
              this.lineBuffer =
                this.lineBuffer.slice(0, this.cursorPos) + this.lineBuffer.slice(this.cursorPos + 1);
              this.redrawLine();
            }
            continue;
          }
          continue;
        }
        const ss3Match = /^\x1bO([A-Z])/.exec(rest);
        if (ss3Match) {
          const ch = ss3Match[1];
          i += 3;
          if (ch === 'A') { moveHistory(-1); continue; }
          if (ch === 'B') { moveHistory(1); continue; }
          if (ch === 'D') {
            if (this.cursorPos > 0) {
              this.cursorPos--;
              this.redrawLine();
            }
            continue;
          }
          if (ch === 'C') {
            if (this.cursorPos < this.lineBuffer.length) {
              this.cursorPos++;
              this.redrawLine();
            }
            continue;
          }
          if (ch === 'H') { this.cursorPos = 0; this.redrawLine(); continue; }
          if (ch === 'F') { this.cursorPos = this.lineBuffer.length; this.redrawLine(); continue; }
          continue;
        }
        i++;
        continue;
      }

      const ch = data[i++];
      if (ch === '\t') {
        this.handleTabCompletion();
        continue;
      }

      if (ch === '\r' || ch === '\n') {
        if (ch === '\r' && data[i] === '\n') i++;
        const cmd = this.lineBuffer.trim();
        this.lineBuffer = '';
        this.cursorPos = 0;
        this.savedDraftLine = '';
        this.atPrompt = false;
        this.emit('\n');
        if (cmd) {
          this.recordHistory(cmd);
          void this.executeInternal(cmd, false).finally(() => this.prompt());
          return;
        }
        this.prompt();
        continue;
      }

      if (ch === '\x7f' || ch === '\b') {
        if (this.cursorPos > 0) {
          if (this.cursorPos === this.lineBuffer.length) {
            this.lineBuffer = this.lineBuffer.slice(0, -1);
            this.cursorPos--;
            this.emit('\b \b');
          } else {
            this.lineBuffer =
              this.lineBuffer.slice(0, this.cursorPos - 1) + this.lineBuffer.slice(this.cursorPos);
            this.cursorPos--;
            this.redrawLine();
          }
        }
        continue;
      }

      if (ch === '\x01') { this.cursorPos = 0; this.redrawLine(); continue; } // Ctrl+A
      if (ch === '\x05') { this.cursorPos = this.lineBuffer.length; this.redrawLine(); continue; } // Ctrl+E
      if (ch === '\x15') { // Ctrl+U
        this.lineBuffer = this.lineBuffer.slice(this.cursorPos);
        this.cursorPos = 0;
        this.redrawLine();
        continue;
      }
      if (ch === '\x0b') { // Ctrl+K
        this.lineBuffer = this.lineBuffer.slice(0, this.cursorPos);
        this.redrawLine();
        continue;
      }
      if (ch === '\x17') { // Ctrl+W
        const left = this.lineBuffer.slice(0, this.cursorPos).replace(/\S+\s*$/, '');
        this.lineBuffer = left + this.lineBuffer.slice(this.cursorPos);
        this.cursorPos = left.length;
        this.redrawLine();
        continue;
      }
      if (ch === '\x0c') { // Ctrl+L
        this.emit('\x1b[2J\x1b[H');
        this.redrawLine();
        continue;
      }
      if (ch === '\x03') { // Ctrl+C
        this.lineBuffer = '';
        this.cursorPos = 0;
        this.savedDraftLine = '';
        this.historyIndex = this.history.length;
        this.emit('^C\n');
        this.prompt();
        continue;
      }

      if (ch >= ' ' && ch !== '\x7f') {
        if (this.cursorPos === this.lineBuffer.length) {
          this.lineBuffer += ch;
          this.cursorPos++;
          this.emit(ch);
        } else {
          this.lineBuffer =
            this.lineBuffer.slice(0, this.cursorPos) + ch + this.lineBuffer.slice(this.cursorPos);
          this.cursorPos++;
          this.redrawLine();
        }
      }
    }
  }

  private replaceLine(next: string): void {
    this.lineBuffer = next;
    this.cursorPos = next.length;
    this.redrawLine();
  }

  /**
   * 计算 Tab 自动补全候选项（支持命令名、west/git/gh 子命令、板卡/烧录器名及当前 cwd 路径）。
   */
  getCompletions(line: string): { replaceStart: number; candidates: string[]; suffixIfUnique: string } {
    // 找到当前管段（最后一个 | ; && || 之后）
    const segMatch = line.match(/(?:^|[|;&]{1,2}\s*)([^|;&]*)$/);
    const segStart = segMatch ? line.length - segMatch[1].length : 0;
    const segment = line.slice(segStart);
    const trimmedLeading = segment.trimStart();
    const leadingSpaces = segment.length - trimmedLeading.length;

    const lastSpaceIdx = Math.max(segment.lastIndexOf(' '), segment.lastIndexOf('\t'));
    const inFirstToken = lastSpaceIdx < leadingSpaces;

    if (inFirstToken) {
      const prefix = trimmedLeading;
      const matches = this.registeredCommandNames.filter((n) => n.startsWith(prefix));
      return { replaceStart: segStart + leadingSpaces, candidates: matches, suffixIfUnique: ' ' };
    }

    const tokenStart = segStart + lastSpaceIdx + 1;
    const partial = line.slice(tokenStart);
    const beforeToken = trimmedLeading.slice(0, trimmedLeading.length - partial.length);
    const prevTokens = beforeToken.trim().split(/\s+/).filter(Boolean);
    const cmd = prevTokens[0] ?? '';
    const lastFlag = prevTokens[prevTokens.length - 1] ?? '';

    let fixedCandidates: string[] | null = null;
    if (cmd === 'west' && prevTokens.length === 1) {
      fixedCandidates = [...WEST_SUBCOMMANDS];
    } else if (cmd === 'west' && (lastFlag === '-b' || lastFlag === '--board')) {
      fixedCandidates = [...BOARD_IDS];
    } else if (cmd === 'west' && (lastFlag === '-r' || lastFlag === '--runner')) {
      fixedCandidates = [...RUNNER_IDS];
    } else if (cmd === 'west' && (lastFlag === '--speed' || lastFlag === '--freq')) {
      fixedCandidates = [...SWD_SPEED_COMPLETIONS];
    } else if (cmd === 'west' && prevTokens[1] === 'build' && lastFlag === '--opt') {
      fixedCandidates = [...BUILD_OPT_LEVELS];
    } else if (cmd === 'west' && prevTokens[1] === 'trace' && lastFlag === '--mode') {
      fixedCandidates = ['swd', 'ring', 'sysview'];
    } else if (cmd === 'west' && prevTokens[1] === 'trace' && lastFlag === '--app') {
      fixedCandidates = this.fs.listApps();
    } else if (cmd === 'west' && prevTokens[1] === 'trace' && partial.startsWith('-')) {
      fixedCandidates = ['--mode', '--duration', '--app', '--watch', '--help'];
    } else if (cmd === 'west' && prevTokens[1] === 'build' && partial.startsWith('-')) {
      fixedCandidates = [
        '-b',
        '--pristine',
        '--debug',
        '--opt',
        '--opt-all',
        '-O0',
        '-Og',
        '-O2',
        '-Os',
        '--tracing',
        '-v',
        '--dry-run',
        '--extra-dtc-overlay',
        '--extra-conf',
      ];
    } else if (cmd === 'west' && prevTokens[1] === 'flash' && partial.startsWith('-')) {
      fixedCandidates = [
        '-b',
        '--board',
        '-r',
        '--runner',
        '--speed',
        '--freq',
        '--verify',
        '--no-verify',
        '--reset',
        '--no-reset',
      ];
    } else if (cmd === 'west' && prevTokens[1] === 'fault-dump' && partial.startsWith('-')) {
      fixedCandidates = ['-r', '--runner', '--speed', '--freq'];
    } else if (cmd === 'west' && prevTokens[1] === 'probe' && prevTokens.length === 2) {
      fixedCandidates = ['list', 'select', 'alias', 'info', '--help'];
    } else if (cmd === 'west' && prevTokens[1] === 'repro' && prevTokens.length === 2) {
      fixedCandidates = ['export', 'import', 'share', 'inspect', '--help'];
    } else if (cmd === 'west' && prevTokens[1] === 'override' && prevTokens.length === 2) {
      fixedCandidates = ['list', 'unlock', 'revert', 'diff', 'export-patch', '--help'];
    } else if (cmd === 'west' && prevTokens[1] === 'format' && partial.startsWith('-')) {
      fixedCandidates = ['--help'];
    } else if (cmd === 'pre-commit' && prevTokens.length === 1) {
      fixedCandidates = ['run'];
    } else if (cmd === 'pre-commit' && prevTokens[1] === 'run' && partial.startsWith('-')) {
      fixedCandidates = ['--all-files'];
    } else if (cmd === 'git' && prevTokens.length === 1) {
      fixedCandidates = ['status', 'diff', 'add', 'commit', 'log'];
    } else if (cmd === 'gh' && prevTokens.length === 1) {
      fixedCandidates = ['auth', 'pr'];
    } else if (cmd === 'gh' && prevTokens[1] === 'auth' && prevTokens.length === 2) {
      fixedCandidates = ['login', 'status', 'logout'];
    } else if (cmd === 'gh' && prevTokens[1] === 'pr' && prevTokens.length === 2) {
      fixedCandidates = ['create'];
    }

    if (fixedCandidates) {
      const matches = fixedCandidates.filter((c) => c.startsWith(partial)).sort();
      return { replaceStart: tokenStart, candidates: matches, suffixIfUnique: ' ' };
    }

    // 文件 / 目录路径补全
    const slashIdx = partial.lastIndexOf('/');
    const dirPart = slashIdx >= 0 ? partial.slice(0, slashIdx + 1) : '';
    const basePart = slashIdx >= 0 ? partial.slice(slashIdx + 1) : partial;
    const baseCwd = this.cwd ? `/${this.cwd}` : '/';
    const searchAbs = dirPart ? this.bashFs.resolvePath(baseCwd, dirPart) : baseCwd;
    const searchRel = toRelPath(searchAbs);

    if (!this.fs.hasDirectory(searchRel) && searchRel !== '') {
      return { replaceStart: tokenStart, candidates: [], suffixIfUnique: '' };
    }

    let entries: [string, vscode.FileType][];
    try {
      entries = this.fs.readDirectory(this.fs.toUri(searchRel));
    } catch {
      return { replaceStart: tokenStart, candidates: [], suffixIfUnique: '' };
    }

    const matches = entries
      .filter(([name]) => name.startsWith(basePart))
      .map(([name, fileType]) => `${dirPart}${name}${fileType === vscode.FileType.Directory ? '/' : ''}`);

    const suffix = matches.length === 1 && !matches[0].endsWith('/') ? ' ' : '';
    return { replaceStart: tokenStart, candidates: matches, suffixIfUnique: suffix };
  }

  private handleTabCompletion(): void {
    const { replaceStart, candidates, suffixIfUnique } = this.getCompletions(this.lineBuffer);
    if (candidates.length === 0) return;

    if (candidates.length === 1) {
      const next = this.lineBuffer.slice(0, replaceStart) + candidates[0] + suffixIfUnique;
      this.replaceLine(next);
      return;
    }

    const common = longestCommonPrefix(candidates);
    const currentPartial = this.lineBuffer.slice(replaceStart);
    if (common.length > currentPartial.length) {
      this.replaceLine(this.lineBuffer.slice(0, replaceStart) + common);
      return;
    }

    this.emit('\n');
    this.emit(`${candidates.join('  ')}\n`);
    this.prompt();
    this.emit(this.lineBuffer);
  }

  /**
   * 程序化执行命令并在底部 `Mambo West` 终端同步回显（满足快捷面板按钮契约，并写入 ↑/↓ 历史栈）
   */
  async runCommand(command: string, reveal = true): Promise<TerminalCommandResult> {
    if (reveal && this.terminal) {
      this.terminal.show(true);
    }
    this.recordHistory(command);
    if (this.lineBuffer.length > 0 || this.cursorPos > 0) {
      this.lineBuffer = '';
      this.cursorPos = 0;
      this.redrawLine();
    }
    if (!this.atPrompt) {
      this.prompt();
    }
    this.println(command);
    const result = await this.executeInternal(command, true);
    this.prompt();
    return result;
  }

  private printOutputText(text: string, isError = false): void {
    if (!text) return;
    if (text === '\x1b[2J\x1b[H') {
      this.emit(text);
      return;
    }
    const normalized = text.endsWith('\n') ? text.slice(0, -1) : text;
    if (!normalized) return;
    for (const line of normalized.split('\n')) {
      if (isError && !line.includes('\x1b[')) {
        this.println(`\x1b[31m${line}\x1b[0m`);
      } else {
        this.println(line);
      }
    }
  }

  private async executeInternal(command: string, capture: boolean): Promise<TerminalCommandResult> {
    this.running = true;
    const startIdx = this.recentLines.length;
    let exitCode = 0;

    try {
      const trimmed = command.trim();
      if (!trimmed) return { exitCode: 0, output: '', command };
      if (trimmed === 'clear') {
        this.emit('\x1b[2J\x1b[H');
        return { exitCode: 0, output: '', command };
      }
      if (trimmed === 'help') {
        this.printOutputText(this.buildHelpText(), false);
        exitCode = 0;
        const output = capture ? this.recentLines.slice(startIdx).join('\n') : '';
        return { exitCode, output, command };
      }

      const currentCwd = this.cwd ? `/${this.cwd}` : '/';
      const res = await this.bash.exec(trimmed, {
        cwd: currentCwd,
        env: { OLDPWD: this.oldPwd },
      });
      this.syncCwdFromExec(res.env);
      if (res.stdout) this.printOutputText(res.stdout, false);
      if (res.stderr) this.printOutputText(res.stderr, true);
      exitCode = res.exitCode;
    } catch (err) {
      this.println(`\x1b[31m[error] ${err instanceof Error ? err.message : String(err)}\x1b[0m`);
      exitCode = 1;
    } finally {
      this.running = false;
    }

    const output = capture ? this.recentLines.slice(startIdx).join('\n') : '';
    return { exitCode, output, command };
  }

  getRepoManager(): RepoWorkspaceManager {
    return this.repoManager;
  }

  private buildHelpText(locale: TerminalLocale = detectTerminalLocale()): string {
    if (locale === 'en') {
      return [
        '\x1b[36mMambo Web Shell (just-bash POSIX Sandbox + Wasm LLVM/binutils + On-Demand Pyodide)\x1b[0m',
        '',
        '1. Embedded Build, Inspection & Multi-Repo:',
        '   west build [-b <board>] [-p] [--debug] [--opt default|Og|O0|O2|Os | -O0|-Og|-O2|-Os] [--opt-all] [--tracing] [-v] [--dry-run] [app]',
        '   west trace [--mode swd|ring|sysview] [--duration <3|3s|3000ms>] [--app <app>] [--watch <sym1,sym2>]',
        '   west inspect [--json] [build|cmake|kconfig|dts|linker|sdk|python|env]',
        '   west which <subcommand>                              Locate Python source for a west command',
        '   west topdir / list / config / status                 Inspect workspace & mounted repos',
        '   west new [app] [--repo <name>] [--public|--private|--local]  Scaffold new app & optional GitHub repo',
        '   west import <owner/repo|url> [--ref r] [--into dir]  Mount external public/private GitHub repo',
        '   west update [--project <name>]                       Pull modules declared in west.yml',
        '   west flash [-b <id>] [-r stlink|cmsis-dap] [--speed 4M|1.8M|950k|auto] [--no-verify] [--no-reset]',
        '   west rtt / fault-dump [-r <runner>] [--speed <freq>] / boards / clean',
        '   west analyze / pinout / menuconfig / console         Open Build Analyzer, Pinout, Kconfig UI & Target Console',
        '   west probe [list|select|alias] / repro [export|import]  Manage multi-probes & repro bundles',
        '   west format [file] / override [list|unlock|revert|export-patch]  Format C/H & manage SDK overrides',
        '   pre-commit run [--all-files]                         Run formatting & SPDX checks',
        '',
        '2. ARM LLVM binutils & Binary Inspection (short / llvm-* / arm-zephyr-eabi-* / arm-none-eabi-*):',
        '   objdump / readelf / readobj / addr2line / symbolizer / nm / size',
        '   objcopy / strip / ar / ranlib / c++filt / xxd / hexdump',
        '',
        '3. POSIX Text, Python, Files & Multi-Repo Git:',
        '   ls, cd, pwd, cat, head, tail, grep, rg, sed, awk, jq, yq, find, tree',
        '   wc, sort, uniq, cut, tr, diff, base64, md5sum, sha256sum, strings, od',
        '   code <file>, python3 [-c code | script.py | -m mod] (lazy-loads Pyodide CPython)',
        '   git (status|diff|add|commit|log), gh (auth login|status|logout | pr create --auto-route)',
        '',
        '4. Sandbox & Shortcuts:',
        '   Supports |, >, >>, 2>&1, &&, ||, for/while/if loops & Tab completion',
        '   Ctrl+L Clear  ·  Up/Down History  ·  apt/sudo/vim/cmake/gcc/gdb/openocd show boundary tips',
      ].join('\n') + '\n';
    }
    return [
      '\x1b[36mMambo Web Shell (just-bash POSIX 沙盒 + Wasm LLVM/binutils + 按需 Pyodide)\x1b[0m',
      '',
      '1. 嵌入式构建、全透明检视与分仓协作:',
      '   west build [-b <board>] [-p] [--debug] [--opt default|Og|O0|O2|Os | -O0|-Og|-O2|-Os] [--opt-all] [--tracing] [-v] [--dry-run] [app]',
      '   west trace [--mode swd|ring|sysview] [--duration <3|3s|3000ms>] [--app <app>] [--watch <sym1,sym2>]',
      '   west inspect [--json] [build|cmake|kconfig|dts|linker|sdk|python|env]',
      '   west which <subcommand>                              定位 west 子命令对应的 Python 源码',
      '   west topdir / list / config / status                 检视工作区与已挂载的多仓列表',
      '   west new [app] [--repo <name>] [--public|--private|--local]  一键新建标准 App 并可选自动创建 GitHub 仓库',
      '   west import <owner/repo|url> [--ref r] [--into dir]  导入公开/私有独立兵种仓或驱动仓',
      '   west update [--project <name>]                       按 west.yml 拉取外部模块源码',
      '   west flash [-b <id>] [-r stlink|cmsis-dap] [--speed 4M|1.8M|950k|auto] [--no-verify] [--no-reset]',
      '   west rtt / fault-dump [-r <runner>] [--speed <freq>] / boards / clean',
      '   west analyze / pinout / menuconfig / console         打开内存分析器、引脚/DTS 检视、Kconfig 面板与目标板控制台',
      '   west probe [list|select|alias] / repro [export|import]  多探针管理切换与一键现场分享包导出/还原',
      '   west format [file] / override [list|unlock|revert|export-patch]  C/H 代码格式化与上游 SDK 覆写管理',
      '   pre-commit run [--all-files]                         代码规范与 SPDX 静态检查',
      '',
      '2. ARM LLVM binutils 与二进制检视 (短名 / llvm-* / arm-zephyr-eabi-* / arm-none-eabi-*):',
      '   objdump / readelf / readobj / addr2line / symbolizer / nm / size',
      '   objcopy / strip / ar / ranlib / c++filt / xxd / hexdump',
      '',
      '3. POSIX 文本、Python 与多仓 Git 协作:',
      '   ls, cd, pwd, cat, head, tail, grep, rg, sed, awk, jq, yq, find, tree',
      '   wc, sort, uniq, cut, tr, diff, base64, md5sum, sha256sum, strings, od',
      '   code <file>, python3 [-c 代码 | script.py | -m 模块] (首次调用按需加载真实 Pyodide)',
      '   git (status|diff|add|commit|log), gh (auth login|status|logout | pr create 自动分仓路由)',
      '',
      '4. 沙盒与快捷操作:',
      '   支持 |、>、>>、2>&1、&&、||、for/while/if 循环脚本与 Tab 自动补全',
      '   Ctrl+L 清屏  ·  ↑/↓ 历史记录  ·  apt/sudo/vim/cmake/gcc/gdb/openocd 已配置边界指引',
    ].join('\n') + '\n';
  }

  private buildCustomCommands(): Command[] {
    const commands: Command[] = [];

    commands.push(
      defineCommand('help', async (_args, ctx) => ({
        stdout: this.buildHelpText(detectTerminalLocale(ctx.env?.get('LANG'))),
        stderr: '',
        exitCode: 0,
      }))
    );

    commands.push(
      defineCommand('clear', async () => ({
        stdout: '\x1b[2J\x1b[H',
        stderr: '',
        exitCode: 0,
      }))
    );

    commands.push(
      defineCommand('west', async (args, ctx) => this.execWest(args, ctx))
    );

    commands.push(
      defineCommand('pre-commit', async (args) => this.execPrecommit(args))
    );

    commands.push(
      defineCommand('git', async (args, ctx) => this.execGit(args, ctx))
    );

    commands.push(
      defineCommand('gh', async (args) => this.execGh(args))
    );

    commands.push(
      defineCommand('xxd', async (args, ctx) => this.execXxd(args, ctx))
    );

    commands.push(
      defineCommand('hexdump', async (args, ctx) => this.execHexdump(args, ctx))
    );

    commands.push(
      defineCommand('code', async (args, ctx) => this.execCode(args, ctx))
    );

    for (const pyName of ['python', 'python3']) {
      commands.push(
        defineCommand(pyName, async (args, ctx) => this.execPython(pyName, args, ctx))
      );
    }

    // 注册全套 ARM binutils：短名 / llvm-* / arm-zephyr-eabi-* / arm-none-eabi-*
    for (const entry of BINUTIL_CANONICAL_TOOLS) {
      const aliases = new Set<string>([
        entry.short,
        entry.llvm,
        `arm-zephyr-eabi-${entry.short}`,
        `arm-none-eabi-${entry.short}`,
      ]);
      if (entry.short === 'c++filt') {
        aliases.add('cxxfilt');
      }
      for (const alias of aliases) {
        commands.push(
          defineCommand(alias, async (args, ctx) => this.execBinutil(alias, entry.llvm, args, ctx))
        );
      }
    }

    // 友好中文沙盒边界拦截命令
    for (const [cmdName, message] of Object.entries(SANDBOX_BOUNDARY_MESSAGES)) {
      commands.push(
        defineCommand(cmdName, async () => ({
          stdout: '',
          stderr: `[沙盒边界] ${cmdName}: ${message}\n`,
          exitCode: 1,
        }))
      );
    }

    return commands;
  }

  private async execBinutil(
    invokedName: string,
    llvmTool: string,
    args: string[],
    ctx: ResolvedCommandContext
  ): Promise<{ stdout: string; stderr: string; exitCode: number }> {
    const core = this.getCoreAdapter();
    if (!core?.runBinutil) {
      return {
        stdout: '',
        stderr: `[${invokedName}] 当前运行时尚未注入 Wasm LLVM binutils (core.runBinutil)。\n请等待工具链加载完成，或先执行 west build 生成 build/zephyr/zephyr.elf。\n`,
        exitCode: 1,
      };
    }

    const extraFiles: Record<string, Uint8Array> = {};
    const inputSnapshot = new Map<string, Uint8Array>();
    const mountFile = (relPath: string): void => {
      if (!relPath || inputSnapshot.has(relPath)) return;
      if (this.fs.hasFile(relPath)) {
        const bytes = this.fs.readFile(this.fs.toUri(relPath));
        extraFiles[relPath] = bytes;
        inputSnapshot.set(relPath, bytes);
      }
    };

    const wantsSource =
      llvmTool === 'llvm-objdump' &&
      args.some((a) => a === '-S' || a === '--source' || a.startsWith('--source-comment') || /^-[a-zA-Z]*S/.test(a));

    if (wantsSource) {
      for (const absPath of this.bashFs.getAllPaths()) {
        if (/\.(c|h|cc|cpp|hpp|s|S)$/.test(absPath)) {
          mountFile(toRelPath(absPath));
        }
      }
    }

    const outputCapable = BINUTIL_OUTPUT_CAPABLE.has(llvmTool);
    const rewrittenArgs: string[] = [];
    for (let i = 0; i < args.length; i++) {
      const a = args[i];
      if (a.startsWith('-')) {
        const eqIdx = a.indexOf('=');
        if (eqIdx > 0) {
          const val = a.slice(eqIdx + 1);
          const rel = this.resolvePath(val, ctx.cwd);
          if (rel && this.fs.hasFile(rel)) {
            mountFile(rel);
            rewrittenArgs.push(`${a.slice(0, eqIdx + 1)}${rel}`);
            continue;
          }
        }
        rewrittenArgs.push(a);
        continue;
      }

      const rel = this.resolvePath(a, ctx.cwd);
      const prev = i > 0 ? args[i - 1] : '';
      const isOutputOpt = prev === '-o' || prev === '--output';
      const isNonPathValue = BINUTIL_NON_PATH_VALUE_FLAGS.has(prev);
      const looksLikePath = a.includes('/') || a.includes('.');
      if (isNonPathValue) {
        rewrittenArgs.push(a);
      } else if (rel && this.fs.hasFile(rel)) {
        mountFile(rel);
        rewrittenArgs.push(rel);
      } else if (rel && (isOutputOpt || (outputCapable && looksLikePath))) {
        rewrittenArgs.push(rel);
      } else {
        rewrittenArgs.push(a);
      }
    }

    const res = await core.runBinutil(llvmTool, rewrittenArgs, extraFiles);

    // 仅将新增或字节发生变更的输出文件写回 MamboFsProvider，避免污染只读输入文件
    for (const [rawOutPath, outBytes] of Object.entries(res.outputFiles ?? {})) {
      const normOut = toRelPath(posixNormalize(rawOutPath));
      if (!normOut) continue;
      const prevBytes = inputSnapshot.get(normOut);
      if (prevBytes && bytesEqual(prevBytes, outBytes)) continue;
      await this.fs.writeFile(this.fs.toUri(normOut), outBytes, { create: true, overwrite: true });
    }

    return {
      stdout: res.stdout,
      stderr: res.stderr,
      exitCode: res.exitCode,
    };
  }

  private async execXxd(
    args: string[],
    ctx: ResolvedCommandContext
  ): Promise<{ stdout: string; stderr: string; exitCode: number }> {
    let offset = 0;
    let length: number | undefined;
    let cols = 16;
    let group = 2;
    let plain = false;
    let upper = false;
    const files: string[] = [];

    for (let i = 0; i < args.length; i++) {
      const a = args[i];
      if (a === '-l' && args[i + 1]) {
        length = parseIntArg(args[++i]);
      } else if (a === '-s' && args[i + 1]) {
        offset = parseIntArg(args[++i]);
      } else if (a === '-c' && args[i + 1]) {
        cols = parseIntArg(args[++i]);
      } else if (a === '-g' && args[i + 1]) {
        group = parseIntArg(args[++i]);
      } else if (a === '-p' || a === '-ps' || a === '-plain') {
        plain = true;
      } else if (a === '-u') {
        upper = true;
      } else if (a === '-') {
        files.push('-');
      } else if (a.startsWith('-')) {
        return { stdout: '', stderr: `xxd: 不支持的选项 ${a}\n`, exitCode: 1 };
      } else {
        files.push(a);
      }
    }

    let bytes: Uint8Array;
    if (files.length === 0 || files[0] === '-') {
      bytes = latin1ToUint8(String(ctx.stdin ?? ''));
    } else {
      const abs = ctx.fs.resolvePath(ctx.cwd, files[0]);
      try {
        bytes = await ctx.fs.readFileBuffer(abs);
      } catch (err) {
        return {
          stdout: '',
          stderr: `xxd: ${files[0]}: ${err instanceof Error ? err.message : String(err)}\n`,
          exitCode: 1,
        };
      }
    }

    const truncated =
      (length === undefined ? bytes.byteLength - Math.min(offset, bytes.byteLength) : Math.min(length, bytes.byteLength - Math.min(offset, bytes.byteLength))) >
      HEX_DUMP_MAX_BYTES;
    return {
      stdout: formatXxd(bytes, { offset, length, cols, group, plain, upper }),
      stderr: truncated ? `xxd: 输出已按 ${HEX_DUMP_MAX_BYTES} 字节截断，请使用 -s/-l 分段查看。\n` : '',
      exitCode: 0,
    };
  }

  private async execHexdump(
    args: string[],
    ctx: ResolvedCommandContext
  ): Promise<{ stdout: string; stderr: string; exitCode: number }> {
    let canonical = false;
    let offset = 0;
    let length: number | undefined;
    const files: string[] = [];

    for (let i = 0; i < args.length; i++) {
      const a = args[i];
      if (a === '-C') {
        canonical = true;
      } else if (a === '-n' && args[i + 1]) {
        length = parseIntArg(args[++i]);
      } else if (a === '-s' && args[i + 1]) {
        offset = parseIntArg(args[++i]);
      } else if (a === '-') {
        files.push('-');
      } else if (a.startsWith('-')) {
        return { stdout: '', stderr: `hexdump: 不支持的选项 ${a}\n`, exitCode: 1 };
      } else {
        files.push(a);
      }
    }

    let bytes: Uint8Array;
    if (files.length === 0 || files[0] === '-') {
      bytes = latin1ToUint8(String(ctx.stdin ?? ''));
    } else {
      const abs = ctx.fs.resolvePath(ctx.cwd, files[0]);
      try {
        bytes = await ctx.fs.readFileBuffer(abs);
      } catch (err) {
        return {
          stdout: '',
          stderr: `hexdump: ${files[0]}: ${err instanceof Error ? err.message : String(err)}\n`,
          exitCode: 1,
        };
      }
    }

    const truncated =
      (length === undefined ? bytes.byteLength - Math.min(offset, bytes.byteLength) : Math.min(length, bytes.byteLength - Math.min(offset, bytes.byteLength))) >
      HEX_DUMP_MAX_BYTES;
    return {
      stdout: formatHexdump(bytes, { canonical, offset, length }),
      stderr: truncated ? `hexdump: 输出已按 ${HEX_DUMP_MAX_BYTES} 字节截断，请使用 -s/-n 分段查看。\n` : '',
      exitCode: 0,
    };
  }

  private async execCode(
    args: string[],
    ctx: ResolvedCommandContext
  ): Promise<{ stdout: string; stderr: string; exitCode: number }> {
    const target = args.find((a) => !a.startsWith('-'));
    if (!target) {
      return { stdout: '', stderr: 'usage: code <file>\n', exitCode: 1 };
    }
    const rel = this.resolvePath(target, ctx.cwd);
    if (!this.fs.hasFile(rel)) {
      return { stdout: '', stderr: `code: 文件不存在: ${rel}\n`, exitCode: 1 };
    }
    await vscode.commands.executeCommand('vscode.open', this.fs.toUri(rel));
    return { stdout: `已在编辑器打开: ${rel}\n`, stderr: '', exitCode: 0 };
  }

  private getPyodideIndexUrl(): string {
    try {
      const cfg = vscode.workspace.getConfiguration('mambo');
      const custom = cfg.get<string>('pyodide.indexUrl', '');
      if (custom && custom.trim()) {
        return custom.endsWith('/') ? custom : `${custom}/`;
      }
    } catch {
      // ignore in unit tests
    }
    return DEFAULT_PYODIDE_INDEX_URL;
  }

  private createClassicPyodideWorker(indexUrl: string) {
    const WorkerCtor = (globalThis as { Worker?: typeof Worker }).Worker;
    if (typeof WorkerCtor !== 'function' || typeof Blob !== 'function' || typeof URL?.createObjectURL !== 'function') {
      throw new Error('当前环境不支持 Classic Worker');
    }
    const workerSrc = `
let pyPromise = null;
function ensurePy(url) {
  if (!pyPromise) {
    pyPromise = (async () => {
      importScripts(url + 'pyodide.js');
      return await loadPyodide({ indexURL: url });
    })();
  }
  return pyPromise;
}
self.onmessage = async (ev) => {
  const { id, indexUrl, files, code } = ev.data || {};
  try {
    const py = await ensurePy(indexUrl);
    const before = new Map();
    py.FS.mkdirTree('/workspace');
    for (const [rel, text] of files) {
      const full = '/workspace/' + rel;
      const dir = full.slice(0, full.lastIndexOf('/'));
      if (dir) py.FS.mkdirTree(dir);
      py.FS.writeFile(full, text);
      before.set(rel, text);
    }
    const res = await py.runPythonAsync(code);
    const tuple = res && typeof res.toJs === 'function' ? res.toJs() : res;
    const stdout = String((tuple && tuple[0]) || '');
    const stderr = String((tuple && tuple[1]) || '');
    const exitCode = Number((tuple && tuple[2]) || 0);
    const changedFiles = [];
    const walk = (dirAbs) => {
      let names = [];
      try { names = py.FS.readdir(dirAbs); } catch { return; }
      for (const name of names) {
        if (name === '.' || name === '..') continue;
        const full = dirAbs === '/' ? '/' + name : dirAbs + '/' + name;
        const rel = full.replace(/^\\/workspace\\/?/, '');
        if (rel.startsWith('sdk/python')) continue;
        let st;
        try { st = py.FS.stat(full); } catch { continue; }
        if (py.FS.isDir(st.mode)) { walk(full); continue; }
        const bytes = py.FS.readFile(full);
        const text = new TextDecoder().decode(bytes);
        if (before.get(rel) !== text) changedFiles.push([rel, text]);
      }
    };
    walk('/workspace');
    self.postMessage({ id, ok: true, stdout, stderr, exitCode, changedFiles });
  } catch (err) {
    self.postMessage({ id, ok: false, error: err && err.message ? err.message : String(err) });
  }
};
`;
    const blobUrl = URL.createObjectURL(new Blob([workerSrc], { type: 'text/javascript' }));
    const worker = new WorkerCtor(blobUrl);
    // Worker 加载脚本后释放 Blob URL，避免会话级内存泄漏
    setTimeout(() => {
      try { URL.revokeObjectURL(blobUrl); } catch { /* ignore */ }
    }, 5000);
    let seq = 0;
    const pending = new Map<
      number,
      {
        resolve: (v: { stdout: string; stderr: string; exitCode: number; changedFiles: Array<[string, string]> }) => void;
        reject: (e: Error) => void;
      }
    >();
    worker.onmessage = (ev: MessageEvent) => {
      const data = ev.data ?? {};
      const entry = pending.get(data.id);
      if (!entry) return;
      pending.delete(data.id);
      if (data.ok) {
        entry.resolve({
          stdout: data.stdout,
          stderr: data.stderr,
          exitCode: data.exitCode,
          changedFiles: data.changedFiles ?? [],
        });
      } else {
        entry.reject(new Error(String(data.error || 'Pyodide Worker 执行失败')));
      }
    };
    worker.onerror = (ev) => {
      const msg = ev instanceof ErrorEvent ? ev.message : 'Pyodide Worker 启动失败';
      for (const entry of pending.values()) entry.reject(new Error(msg));
      pending.clear();
    };
    return {
      run(files: Array<[string, string]>, runnerCode: string) {
        const id = ++seq;
        return new Promise<{ stdout: string; stderr: string; exitCode: number; changedFiles: Array<[string, string]> }>(
          (resolve, reject) => {
            pending.set(id, { resolve, reject });
            worker.postMessage({ id, indexUrl, files, code: runnerCode });
          }
        );
      },
    };
  }

  private async loadPyodideInstance(): Promise<{
    FS: {
      mkdirTree(p: string): void;
      writeFile(p: string, data: Uint8Array | string): void;
      readdir(p: string): string[];
      stat(p: string): { mode: number };
      isDir(mode: number): boolean;
      readFile(p: string): Uint8Array;
    };
    runPythonAsync(code: string): Promise<unknown>;
    globals: { set(k: string, v: unknown): void; get(k: string): unknown };
  }> {
    if (!this.pyodidePromise) {
      const indexUrl = this.getPyodideIndexUrl();
      this.println(`[python3] 首次按需加载 Pyodide CPython 运行时 (~11 MB, ${indexUrl})...`);
      const loadFn = async () => {
        const modUrl = `${indexUrl}pyodide.mjs`;
        const mod = (await import(/* @vite-ignore */ modUrl)) as {
          loadPyodide: (opts: { indexURL: string }) => Promise<unknown>;
        };
        const py = await mod.loadPyodide({ indexURL: indexUrl });
        this.println('[python3] Pyodide CPython 运行时已就绪。');
        return py;
      };
      const win = vscode.window as unknown as {
        withProgress?: <R>(
          options: { location: number; title: string; cancellable?: boolean },
          cb: (progress: { report(v: { message?: string }): void }) => Promise<R>
        ) => PromiseLike<R>;
      };
      const loc = (vscode as { ProgressLocation?: { Notification?: number } }).ProgressLocation?.Notification ?? 15;
      this.pyodidePromise =
        typeof win?.withProgress === 'function'
          ? Promise.resolve(
              win.withProgress({ location: loc, title: 'Mambo Web IDE: 首次加载 Pyodide Python (~11 MB)', cancellable: false }, (p) => {
                p.report({ message: '正在下载并初始化 CPython Wasm...' });
                return loadFn();
              })
            )
          : loadFn();
    }
    return this.pyodidePromise as Promise<{
      FS: {
        mkdirTree(p: string): void;
        writeFile(p: string, data: Uint8Array | string): void;
        readdir(p: string): string[];
        stat(p: string): { mode: number };
        isDir(mode: number): boolean;
        readFile(p: string): Uint8Array;
      };
      runPythonAsync(code: string): Promise<unknown>;
      globals: { set(k: string, v: unknown): void; get(k: string): unknown };
    }>;
  }

  private async execPython(
    invoked: string,
    args: string[],
    ctx: ResolvedCommandContext
  ): Promise<{ stdout: string; stderr: string; exitCode: number }> {
    if (args[0] === '--version' || args[0] === '-V') {
      return {
        stdout: `${invoked}: Pyodide CPython (on-demand lazy loader -> ${this.getPyodideIndexUrl()})\n`,
        stderr: '',
        exitCode: 0,
      };
    }

    let mode: 'code' | 'module' | 'file' | null = null;
    let payload = '';
    let scriptArgs: string[] = [];

    if (args[0] === '-c' && args.length >= 2) {
      mode = 'code';
      payload = args[1];
      scriptArgs = args.slice(2);
    } else if (args[0] === '-m' && args.length >= 2) {
      mode = 'module';
      payload = args[1];
      scriptArgs = args.slice(2);
    } else if (args[0] && !args[0].startsWith('-')) {
      const rel = this.resolvePath(args[0], ctx.cwd);
      if (!this.fs.hasFile(rel)) {
        return {
          stdout: '',
          stderr: `${invoked}: can't open file '${args[0]}': No such file or directory\n`,
          exitCode: 2,
        };
      }
      mode = 'file';
      payload = `/workspace/${rel}`;
      scriptArgs = args.slice(1);
    } else {
      return {
        stdout: '',
        stderr: `[${invoked}] 用法: ${invoked} -c "<code>" | ${invoked} <script.py> [args...] | ${invoked} -m <module> [args...]\n提示: 首次调用将按需懒加载 Pyodide CPython，自动挂载 mambo-fs 到 /workspace 并注入 /workspace/sdk/python 到 sys.path。\n`,
        exitCode: 1,
      };
    }

    const allFiles = this.fs.getAllTextFiles();
    const workDir = ctx.cwd && ctx.cwd !== '/' ? `/workspace/${toRelPath(ctx.cwd)}` : '/workspace';
    const runnerCode = `
import io, os, runpy, sys, traceback
from contextlib import redirect_stdout, redirect_stderr

for _p in [
    '/workspace/sdk/python',
    '/workspace/sdk/python/zephyr/scripts/dts/python-devicetree/src',
    '/workspace/sdk/python/zephyr/scripts/kconfig',
    '/workspace/sdk/python/zephyr/scripts/west_commands',
    '/workspace/sdk/python/mambo/scripts',
    '/workspace/scripts',
]:
    if os.path.isdir(_p) and _p not in sys.path:
        sys.path.insert(0, _p)

if os.path.isdir(${JSON.stringify(workDir)}):
    os.chdir(${JSON.stringify(workDir)})
else:
    os.chdir('/workspace')

_stdout = io.StringIO()
_stderr = io.StringIO()
_exit = 0
sys.argv = [${JSON.stringify(mode === 'file' ? payload : mode === 'module' ? payload : '-c')}, *${JSON.stringify(scriptArgs)}]
try:
    with redirect_stdout(_stdout), redirect_stderr(_stderr):
        if ${JSON.stringify(mode)} == 'code':
            exec(compile(${JSON.stringify(payload)}, '<string>', 'exec'), {'__name__': '__main__'})
        elif ${JSON.stringify(mode)} == 'file':
            runpy.run_path(${JSON.stringify(payload)}, run_name='__main__')
        elif ${JSON.stringify(mode)} == 'module':
            runpy.run_module(${JSON.stringify(payload)}, run_name='__main__')
except SystemExit as _e:
    _exit = _e.code if isinstance(_e.code, int) else (0 if _e.code is None else 1)
except BaseException:
    _stderr.write(traceback.format_exc())
    _exit = 1
(_stdout.getvalue(), _stderr.getvalue(), int(_exit))
`;

    // VS Code Web Extension Host blocks importScripts(); retry in an isolated classic Worker if needed.
    if (this.pyodideWorker) {
      const filesArr = Array.from(allFiles.entries()).filter(([rel]) => !rel.startsWith('build/obj/'));
      const res = await this.pyodideWorker.run(filesArr, runnerCode);
      for (const [rel, text] of res.changedFiles) {
        await this.fs.writeTextFile(rel, text);
      }
      return { stdout: res.stdout, stderr: res.stderr, exitCode: res.exitCode };
    }

    // 浏览器 Extension Host Worker 中优先直走 Classic Worker（避免 import(pyodide.mjs) 必抛 importScripts 错误）
    const isWebWorkerHost =
      typeof document === 'undefined' && typeof (globalThis as { Worker?: unknown }).Worker === 'function';
    if (isWebWorkerHost && !this.pyodideWorker) {
      try {
        this.println(`[python3] 首次按需加载 Pyodide CPython 运行时 (~11 MB, ${this.getPyodideIndexUrl()})...`);
        const workerProxy = this.createClassicPyodideWorker(this.getPyodideIndexUrl());
        const filesArr = Array.from(allFiles.entries()).filter(([rel]) => !rel.startsWith('build/obj/'));
        const res = await workerProxy.run(filesArr, runnerCode);
        this.pyodideWorker = workerProxy;
        for (const [rel, text] of res.changedFiles) {
          await this.fs.writeTextFile(rel, text);
        }
        return { stdout: res.stdout, stderr: res.stderr, exitCode: res.exitCode };
      } catch (workerErr) {
        const wMsg = workerErr instanceof Error ? workerErr.message : String(workerErr);
        return {
          stdout: '',
          stderr: `[${invoked}] Classic Worker 加载 Pyodide 失败: ${wMsg}\n你可以先用 \`west inspect python\` / \`code sdk/python/...\` 查阅源码。\n`,
          exitCode: 1,
        };
      }
    }

    let pyodide;
    try {
      pyodide = await this.loadPyodideInstance();
    } catch (err) {
      this.pyodidePromise = undefined;
      const errMsg = err instanceof Error ? err.message : String(err);
      if (/importScripts/i.test(errMsg) && typeof (globalThis as { Worker?: unknown }).Worker === 'function') {
        try {
          const workerProxy = this.createClassicPyodideWorker(this.getPyodideIndexUrl());
          const filesArr = Array.from(allFiles.entries()).filter(([rel]) => !rel.startsWith('build/obj/'));
          const res = await workerProxy.run(filesArr, runnerCode);
          this.pyodideWorker = workerProxy;
          for (const [rel, text] of res.changedFiles) {
            await this.fs.writeTextFile(rel, text);
          }
          return { stdout: res.stdout, stderr: res.stderr, exitCode: res.exitCode };
        } catch (workerErr) {
          const wMsg = workerErr instanceof Error ? workerErr.message : String(workerErr);
          return {
            stdout: '',
            stderr: `[${invoked}] Classic Worker 加载 Pyodide 失败: ${wMsg}\n你可以先用 \`west inspect python\` / \`code sdk/python/...\` 查阅源码。\n`,
            exitCode: 1,
          };
        }
      }
      return {
        stdout: '',
        stderr: `[${invoked}] 按需加载 Pyodide CPython 失败（当前可能处于离线/受限环境）: ${errMsg}\n你可以先用 \`west inspect python\` / \`code sdk/python/...\` 查阅源码，或使用内置 awk/sed/jq/yq 与本地桌面 Python。\n`,
        exitCode: 1,
      };
    }

    // 同步当前工作区文本文件到 Pyodide MEMFS `/workspace`
    const beforeContents = new Map<string, string>();
    pyodide.FS.mkdirTree('/workspace');
    for (const [rel, text] of allFiles.entries()) {
      if (rel.startsWith('build/obj/')) continue;
      const full = `/workspace/${rel}`;
      const dir = full.slice(0, full.lastIndexOf('/'));
      if (dir) pyodide.FS.mkdirTree(dir);
      pyodide.FS.writeFile(full, text);
      beforeContents.set(rel, text);
    }

    try {
      const pyRes = (await pyodide.runPythonAsync(runnerCode)) as { toJs?: () => unknown[] } | unknown[];
      const tuple =
        pyRes && typeof (pyRes as { toJs?: () => unknown[] }).toJs === 'function'
          ? (pyRes as { toJs: () => unknown[] }).toJs()
          : (pyRes as unknown[]);
      const stdout = String(tuple?.[0] ?? '');
      const stderr = String(tuple?.[1] ?? '');
      const exitCode = Number(tuple?.[2] ?? 0);

      // 回写被脚本新增或修改的文件（跳过 sdk/python 只读参考树）
      const syncBack = async (dirAbs: string): Promise<void> => {
        let names: string[] = [];
        try {
          names = pyodide.FS.readdir(dirAbs);
        } catch {
          return;
        }
        for (const name of names) {
          if (name === '.' || name === '..') continue;
          const full = dirAbs === '/' ? `/${name}` : `${dirAbs}/${name}`;
          const rel = full.replace(/^\/workspace\/?/, '');
          if (rel.startsWith('sdk/python')) continue;
          let st;
          try {
            st = pyodide.FS.stat(full);
          } catch {
            continue;
          }
          if (pyodide.FS.isDir(st.mode)) {
            await syncBack(full);
          } else {
            const bytes = pyodide.FS.readFile(full);
            const text = textDecoder.decode(bytes);
            if (beforeContents.get(rel) !== text) {
              await this.fs.writeFile(this.fs.toUri(rel), bytes, { create: true, overwrite: true });
            }
          }
        }
      };
      await syncBack('/workspace');

      return { stdout, stderr, exitCode: Number.isFinite(exitCode) ? exitCode : 0 };
    } catch (err) {
      return {
        stdout: '',
        stderr: `[${invoked}] 执行异常: ${err instanceof Error ? err.message : String(err)}\n`,
        exitCode: 1,
      };
    }
  }

  async runWestBuild(options: BuildOptions): Promise<BuildArtifactResult> {
    const core = this.getCoreAdapter();
    if (!core?.buildFirmware) {
      const msg =
        'Wasm 编译引擎 (@mambo/core) 尚未注入当前运行时；请在配置 Wasm 工具链后重试，或使用本地桌面西向构建环境。';
      this.println(`\x1b[33m[west build] ${msg}\x1b[0m`);
      return {
        success: false,
        board: options.board,
        app: options.app,
        durationMs: 0,
        diagnostics: [{ file: options.app, line: 1, column: 1, severity: 'warning', message: msg }],
        stdout: msg,
      };
    }

    let streamed = false;
    const res = await core.buildFirmware(
      {
        ...options,
        onLog: (line) => {
          streamed = true;
          this.println(line);
        },
      },
      this.fs.getAllTextFiles()
    );
    this.recordBuiltArtifact(res);
    if (!streamed && res.stdout) this.println(res.stdout);
    if (res.success) {
      this.println(
        `\x1b[32m[west build] SUCCESS (${res.durationMs} ms) board=${res.board} app=${res.app}\x1b[0m`
      );
      if (res.flashTotalBytes && res.flashUsedBytes !== undefined) {
        const pct = ((res.flashUsedBytes / res.flashTotalBytes) * 100).toFixed(1);
        this.println(`  FLASH: ${res.flashUsedBytes} / ${res.flashTotalBytes} B (${pct}%)`);
      }
      if (res.sramTotalBytes && res.sramUsedBytes !== undefined) {
        const pct = ((res.sramUsedBytes / res.sramTotalBytes) * 100).toFixed(1);
        this.println(`  SRAM : ${res.sramUsedBytes} / ${res.sramTotalBytes} B (${pct}%)`);
      }
    } else {
      this.println(`\x1b[31m[west build] FAILED (${res.diagnostics.length} diagnostics)\x1b[0m`);
      for (const line of formatDiagnosticLines(res.diagnostics, true)) {
        this.println(line);
      }
    }
    return res;
  }

  private formatBuildResult(res: BuildArtifactResult): string {
    const lines: string[] = [];
    if (res.stdout) lines.push(res.stdout);
    if (res.success) {
      lines.push(`[west build] SUCCESS (${res.durationMs} ms) board=${res.board} app=${res.app}`);
      if (res.flashTotalBytes && res.flashUsedBytes !== undefined) {
        const pct = ((res.flashUsedBytes / res.flashTotalBytes) * 100).toFixed(1);
        lines.push(`  FLASH: ${res.flashUsedBytes} / ${res.flashTotalBytes} B (${pct}%)`);
      }
      if (res.sramTotalBytes && res.sramUsedBytes !== undefined) {
        const pct = ((res.sramUsedBytes / res.sramTotalBytes) * 100).toFixed(1);
        lines.push(`  SRAM : ${res.sramUsedBytes} / ${res.sramTotalBytes} B (${pct}%)`);
      }
    } else {
      lines.push(`[west build] FAILED (${res.diagnostics.length} diagnostics)`);
      lines.push(...formatDiagnosticLines(res.diagnostics, false));
    }
    return `${lines.join('\n')}\n`;
  }

  private async execWest(
    args: string[],
    _ctx: ResolvedCommandContext
  ): Promise<{ stdout: string; stderr: string; exitCode: number }> {
    const sub = args[0];
    const defaults = this.getDefaults();

    if (sub === 'boards') {
      const lines = BOARD_IDS.map((id) => {
        const meta = SUPPORTED_BOARDS[id];
        return `${meta.id.padEnd(20)} ${meta.mcu.padEnd(14)} Flash=${meta.flashBytes / 1024}KB SRAM=${meta.sramBytes / 1024}KB runner=${meta.defaultRunner} (${meta.displayName})`;
      });
      return { stdout: `${lines.join('\n')}\n`, stderr: '', exitCode: 0 };
    }

    if (sub === 'clean') {
      this.activeBuild = null;
      this.builtElfByApp.clear();
      this.stateHooks.onCleanArtifacts?.();
      if (this.fs.hasDirectory('build')) {
        await this.fs.delete(this.fs.toUri('build'), { recursive: true });
        return { stdout: '[west clean] 已清理 build/ 构建产物目录。\n', stderr: '', exitCode: 0 };
      }
      return { stdout: '[west clean] build/ 目录不存在，无需清理。\n', stderr: '', exitCode: 0 };
    }

    if (sub === 'build') {
      const buildUsage =
        'usage: west build [-b <board>] [-p|--pristine] [--debug|-g] [--opt <default|Og|O0|O2|Os> | -O0|-Og|-O2|-Os] [--opt-all] [--tracing|--no-tracing] [-v] [--dry-run] [--extra-dtc-overlay <file>] [--extra-conf <file>] [app]\n';
      if (args.includes('-h') || args.includes('--help')) {
        return { stdout: buildUsage, stderr: '', exitCode: 0 };
      }

      let board = defaults.board;
      let app = defaults.app;
      let pristine = false;
      let debug = false;
      let optLevel: BuildOptLevel = defaults.optLevel ?? 'default';
      let optAll = Boolean(defaults.optAll);
      let verbose = false;
      let tracing = false;
      let tracingSpecified = false;
      let dryRun = false;
      let extraOverlay = '';
      let extraConf = '';

      for (let i = 1; i < args.length; i++) {
        const a = args[i];
        if (a === '-b' && args[i + 1]) {
          board = args[++i] as SupportedBoardId;
        } else if (a === '-p' || a === '--pristine') {
          pristine = true;
        } else if (a === '--debug' || a === '-g') {
          debug = true;
        } else if (a === '--opt' || a.startsWith('--opt=')) {
          const rawOpt = a.startsWith('--opt=') ? a.slice('--opt='.length) : args[++i];
          const parsedOpt = rawOpt ? parseBuildOptLevel(rawOpt) : undefined;
          if (!parsedOpt) {
            return {
              stdout: '',
              stderr: `[west build] 无效的优化等级 --opt: "${rawOpt ?? ''}"（仅支持 default | Og | O0 | O2 | Os）。\n${buildUsage}`,
              exitCode: 1,
            };
          }
          optLevel = parsedOpt;
        } else if (a === '--opt-all') {
          optAll = true;
        } else if (a === '--no-opt-all') {
          optAll = false;
        } else if (a === '-O0' || a === '-Og' || a === '-O2' || a === '-Os') {
          optLevel = a.slice(1) as BuildOptLevel;
        } else if (a === '--tracing') {
          tracing = true;
          tracingSpecified = true;
        } else if (a === '--no-tracing') {
          tracing = false;
          tracingSpecified = true;
        } else if (a === '-v' || a === '--verbose') {
          verbose = true;
        } else if (a === '--dry-run' || a === '-n') {
          dryRun = true;
        } else if (a === '--extra-dtc-overlay' && args[i + 1]) {
          extraOverlay = args[++i];
        } else if (a === '--extra-conf' && args[i + 1]) {
          extraConf = args[++i];
        } else if (a === '--') {
          continue;
        } else if (a.startsWith('-DDTC_OVERLAY_FILE=')) {
          extraOverlay = a.slice('-DDTC_OVERLAY_FILE='.length);
        } else if (a.startsWith('-DEXTRA_CONF_FILE=')) {
          extraConf = a.slice('-DEXTRA_CONF_FILE='.length);
        } else if (!a.startsWith('-')) {
          app = a === '.' ? '.' : normalizeMamboPath(a);
        }
      }

      if (tracingSpecified) {
        this.stateHooks.onTracingFlagChange?.(tracing);
      }

      const core = this.getCoreAdapter();
      if (!core?.buildFirmware) {
        const msg =
          'Wasm 编译引擎 (@mambo/core) 尚未注入当前运行时；请在配置 Wasm 工具链后重试，或使用本地桌面西向构建环境。';
        return { stdout: '', stderr: `[west build] ${msg}\n`, exitCode: 1 };
      }
      const mountedRepo = this.repoManager.findRepoForPath(app);
      let streamed = false;
      const res = await core.buildFirmware(
        {
          app,
          board,
          pristine,
          debug,
          optLevel,
          optAll: optAll && optLevel !== 'default',
          verbose,
          tracing,
          dryRun,
          extraOverlay,
          extraConf,
          externalRepoInfo: mountedRepo
            ? { repo: mountedRepo.repo, ref: mountedRepo.ref, mountPrefix: mountedRepo.mountPrefix }
            : undefined,
          onLog: (line) => {
            streamed = true;
            this.println(line);
          },
        },
        this.fs.getAllTextFiles()
      );
      if (!dryRun) {
        this.recordBuiltArtifact(res);
      }
      const formatted = this.formatBuildResult(streamed ? { ...res, stdout: '' } : res);
      return res.success
        ? { stdout: formatted, stderr: '', exitCode: 0 }
        : { stdout: '', stderr: formatted, exitCode: 1 };
    }

    if (sub === 'flash') {
      const flashUsage =
        'usage: west flash [-b|--board <board>] [-r|--runner stlink|cmsis-dap] [--speed|--freq <4M|1.8M|950k|480|auto>] [--verify|--no-verify] [--reset|--no-reset]\n';
      if (args.includes('-h') || args.includes('--help')) {
        return { stdout: flashUsage, stderr: '', exitCode: 0 };
      }

      let board = defaults.board;
      let runner = defaults.runner;
      let swdSpeedKhz = defaults.swdSpeedKhz ?? 0;
      let verify = defaults.flashVerify ?? true;
      let reset = defaults.flashReset ?? true;

      for (let i = 1; i < args.length; i++) {
        const a = args[i];
        if ((a === '-b' || a === '--board') && args[i + 1]) {
          board = args[++i] as SupportedBoardId;
        } else if ((a === '-r' || a === '--runner') && args[i + 1]) {
          runner = args[++i] as FlashRunnerId;
        } else if (a === '--speed' || a === '--freq' || a.startsWith('--speed=') || a.startsWith('--freq=')) {
          const rawSpeed = a.includes('=') ? a.slice(a.indexOf('=') + 1) : args[++i];
          const parsedSpeed = rawSpeed !== undefined ? parseSwdSpeedKhz(rawSpeed) : undefined;
          if (parsedSpeed === undefined) {
            return {
              stdout: '',
              stderr: `[west flash] 无效的 SWD 频率参数 "${rawSpeed ?? ''}"（示例：4M / 1.8M / 950k / 480 / 1800000 / auto）。\n${flashUsage}`,
              exitCode: 1,
            };
          }
          swdSpeedKhz = parsedSpeed;
        } else if (a === '--verify') {
          verify = true;
        } else if (a === '--no-verify') {
          verify = false;
        } else if (a === '--reset') {
          reset = true;
        } else if (a === '--no-reset') {
          reset = false;
        }
      }

      let binBytes =
        this.activeBuild?.board === board ? this.activeBuild.binBytes : undefined;
      let elfBytes =
        this.activeBuild?.board === board ? this.activeBuild.elfBytes : undefined;
      if (!binBytes && this.fs.hasFile('build/zephyr/zephyr.bin')) {
        binBytes = this.fs.readBinaryFile('build/zephyr/zephyr.bin');
      }
      if (!elfBytes && this.fs.hasFile('build/zephyr/zephyr.elf')) {
        elfBytes = this.fs.readBinaryFile('build/zephyr/zephyr.elf');
      }

      if (!binBytes || binBytes.byteLength === 0) {
        const core = this.getCoreAdapter();
        if (core?.buildFirmware) {
          this.println(`[west flash] 当前尚无已构建固件，先自动执行 west build -b ${board} ${defaults.app}...`);
          const autoBuild = await core.buildFirmware(
            {
              app: defaults.app,
              board,
              tracing: Boolean(defaults.tracing),
              optLevel: defaults.optLevel,
              optAll: Boolean(defaults.optAll) && Boolean(defaults.optLevel && defaults.optLevel !== 'default'),
              onLog: (line) => this.println(line),
            },
            this.fs.getAllTextFiles()
          );
          this.recordBuiltArtifact(autoBuild);
          if (!autoBuild.success || !autoBuild.binBytes) {
            const errText = this.formatBuildResult(autoBuild);
            return {
              stdout: '',
              stderr: `[west flash] 自动构建失败，已中止烧录。\n${errText}`,
              exitCode: 1,
            };
          }
          binBytes = autoBuild.binBytes;
          elfBytes = autoBuild.elfBytes;
        } else {
          return {
            stdout: '',
            stderr: '[west flash] 未找到待烧录固件 build/zephyr/zephyr.bin，请先执行 `west build`。\n',
            exitCode: 1,
          };
        }
      }

      const speedText = formatSwdSpeedText(swdSpeedKhz);
      const flagsText = `SWD=${speedText}, verify=${verify ? 'on' : 'off'}, reset=${reset ? 'on' : 'off'}`;
      this.println(
        `[west flash] 正在通过 ${runner} 烧录 ${board} (${binBytes.byteLength} B, ${flagsText})...（首次连接请在页面顶部授权栏或浏览器弹窗中授权调试器）`
      );
      const res = await this.arbiter.flashAtomic({
        board,
        runner,
        binBytes,
        elfBytes,
        elfFileName: 'zephyr.elf',
        swdSpeedKhz: swdSpeedKhz > 0 ? swdSpeedKhz : undefined,
        verify,
        reset,
        initiator: 'user',
        onProgress: (line) => this.println(line),
      });
      if (res.success) {
        return {
          stdout: `[west flash] ${res.message} (${res.durationMs} ms)\n`,
          stderr: '',
          exitCode: 0,
        };
      }
      const tips =
        res.troubleshooting && res.troubleshooting.length > 0
          ? `\n${res.troubleshooting.map((t) => `  - ${t}`).join('\n')}`
          : '';
      return {
        stdout: '',
        stderr: `[west flash] ${res.message}${tips}\n`,
        exitCode: 1,
      };
    }

    if (sub === 'debug') {
      await vscode.commands.executeCommand('mambo.debug');
      return {
        stdout: `[west debug] 已触发 Web GDB 硬件调试会话 (board=${defaults.board}, runner=${defaults.runner})。\n`,
        stderr: '',
        exitCode: 0,
      };
    }

    if (sub === 'trace') {
      const usageText =
        'usage: west trace [--mode swd|ring|sysview] [--duration <3|3s|3000ms>] [--app <app>] [--watch <sym1,sym2>]\n' +
        '  模式说明: swd -> swd-kernel (零改动 SWD 采样) | ring -> mambo-ring (mambo_trace.h 纳秒环) | sysview -> sysview-rtt (SystemView 内核流)\n';

      if (args.includes('-h') || args.includes('--help')) {
        return { stdout: usageText, stderr: '', exitCode: 0 };
      }

      let mode: WestTraceMode = 'swd-kernel';
      let durationMs: number | undefined;
      let explicitApp: string | undefined;
      const watchSymbols: string[] = [];

      for (let i = 1; i < args.length; i++) {
        const a = args[i];
        if ((a === '--mode' || a === '-m') && args[i + 1]) {
          const rawMode = args[++i].trim().toLowerCase();
          const mapped = TRACE_MODE_ALIASES[rawMode];
          if (!mapped) {
            return {
              stdout: '',
              stderr: `[west trace] 不支持的追踪模式: ${rawMode}（仅支持 swd | ring | sysview）。\n${usageText}`,
              exitCode: 1,
            };
          }
          mode = mapped;
        } else if (
          a === '--duration' ||
          a === '-d' ||
          a.startsWith('--duration=') ||
          a.startsWith('-d=')
        ) {
          const rawDur = a.includes('=') ? a.slice(a.indexOf('=') + 1) : args[++i];
          const parsedMs = rawDur !== undefined ? parseTraceDurationMs(rawDur) : undefined;
          if (parsedMs === undefined) {
            return {
              stdout: '',
              stderr: `[west trace] 无效的录制时长 --duration "${rawDur ?? ''}"（请输入 0.1s ~ 300s，如 3 / 3s / 3.5s / 3000ms）。\n${usageText}`,
              exitCode: 1,
            };
          }
          durationMs = parsedMs;
        } else if ((a === '--app' || a === '-a') && args[i + 1]) {
          explicitApp = normalizeMamboPath(args[++i]);
        } else if ((a === '--watch' || a === '-w') && args[i + 1]) {
          const list = args[++i]
            .split(',')
            .map((s) => s.trim())
            .filter(Boolean);
          for (const sym of list) {
            if (!watchSymbols.includes(sym)) watchSymbols.push(sym);
          }
        } else if (a.startsWith('-')) {
          return {
            stdout: '',
            stderr: `[west trace] 未知参数: ${a}\n${usageText}`,
            exitCode: 1,
          };
        } else if (!explicitApp) {
          explicitApp = normalizeMamboPath(a);
        }
      }

      if (!this.traceHost) {
        await vscode.commands.executeCommand('mambo.openPerfettoTrace');
        return {
          stdout: `[west trace] 已打开 Perfetto Trace 视图 (mode=${mode})；当前终端尚未绑定实时采集宿主。\n`,
          stderr: '',
          exitCode: 0,
        };
      }

      const availableApps = this.fs.listApps();
      if (explicitApp && availableApps.length > 0 && !availableApps.includes(explicitApp)) {
        return {
          stdout: '',
          stderr: `[west trace] 未在工作区找到目标应用 "${explicitApp}"。\n可用应用: ${availableApps.join(', ')}\n`,
          exitCode: 1,
        };
      }

      const panelSelectedApp =
        defaults.app && (availableApps.length === 0 || availableApps.includes(defaults.app))
          ? normalizeMamboPath(defaults.app)
          : undefined;
      const targetApp = explicitApp ?? panelSelectedApp;

      if (!targetApp) {
        await this.traceHost.openPanel({ mode });
        const appHint = availableApps.length > 0 ? `可用应用: ${availableApps.join(', ')}` : '请先创建或导入包含 CMakeLists.txt 的应用目录';
        return {
          stdout:
            `[west trace] 未指定目标应用（--app），且侧边栏未显式选定有效应用；已打开 Perfetto Trace 面板 (mode=${mode})。\n` +
            `  请在面板中选择目标 App 后开始采集，或运行: west trace --app <app> --mode swd|ring|sysview [--duration <sec>]\n` +
            `  ${appHint}\n`,
          stderr: '',
          exitCode: 0,
        };
      }

      const durLabel = durationMs !== undefined ? `${(durationMs / 1000).toFixed(1)}s` : '默认';
      this.println(
        `[west trace] 正在打开 Perfetto Trace 面板并开始采集: app=${targetApp}, mode=${mode}, duration=${durLabel}${watchSymbols.length > 0 ? `, watch=[${watchSymbols.join(', ')}]` : ''}...`
      );
      try {
        await this.traceHost.openPanel({ mode, app: targetApp });
        const result = await this.traceHost.startCapture({
          mode,
          app: targetApp,
          durationMs,
          watchSymbols: watchSymbols.length > 0 ? watchSymbols : undefined,
        });
        if (!result) {
          return {
            stdout: '[west trace] 采集已取消或未生成轨迹数据。\n',
            stderr: '',
            exitCode: 0,
          };
        }
        const summaryLines = formatTraceCaptureSummary(result, mode);
        return {
          stdout: `${summaryLines.join('\n')}\n`,
          stderr: '',
          exitCode: 0,
        };
      } catch (err) {
        const classified = classifyUsbError(err);
        const tips = classified.suggestions.map((s) => `  - ${s}`).join('\n');
        return {
          stdout: '',
          stderr: `[west trace] ${classified.headline}\n${tips}\n`,
          exitCode: 1,
        };
      }
    }

    if (sub === 'rtt') {
      let board = defaults.board;
      for (let i = 1; i < args.length; i++) {
        if ((args[i] === '-b' || args[i] === '--board') && args[i + 1]) {
          board = args[++i] as SupportedBoardId;
        }
      }
      const api = await this.arbiter.ensurePlotterApi();
      const elfBytes =
        this.activeBuild?.elfBytes ??
        (this.fs.hasFile('build/zephyr/zephyr.elf')
          ? this.fs.readBinaryFile('build/zephyr/zephyr.elf')
          : undefined);
      if (api) {
        if (elfBytes && api.loadElf) {
          await api.loadElf(elfBytes, 'zephyr.elf').catch(() => {});
        }
        await api.openSession?.({ mode: 'rtt', board }).catch(() => {});
        return {
          stdout: `[west rtt] 已打开 ARES Plotter RTT 调试会话 (board=${board})。\n`,
          stderr: '',
          exitCode: 0,
        };
      }
      await vscode.commands.executeCommand('serialPlotter.openDefaultPanels');
      return {
        stdout: `[west rtt] 已打开 ARES Plotter 调试视图 (board=${board})。\n`,
        stderr: '',
        exitCode: 0,
      };
    }

    if (sub === 'fault-dump') {
      let runner = defaults.runner;
      let swdSpeedKhz = defaults.swdSpeedKhz ?? 0;
      for (let i = 1; i < args.length; i++) {
        const a = args[i];
        if ((a === '-r' || a === '--runner') && args[i + 1]) {
          runner = args[++i] as FlashRunnerId;
        } else if (a === '--speed' || a === '--freq' || a.startsWith('--speed=') || a.startsWith('--freq=')) {
          const rawSpeed = a.includes('=') ? a.slice(a.indexOf('=') + 1) : args[++i];
          const parsedSpeed = rawSpeed !== undefined ? parseSwdSpeedKhz(rawSpeed) : undefined;
          if (parsedSpeed === undefined) {
            return {
              stdout: '',
              stderr: `[west fault-dump] 无效的 SWD 频率参数 "${rawSpeed ?? ''}"（示例：4M / 1.8M / 950k / 480 / auto）。\n`,
              exitCode: 1,
            };
          }
          swdSpeedKhz = parsedSpeed;
        }
      }
      try {
        const dump = await this.runFaultDump(runner, swdSpeedKhz > 0 ? swdSpeedKhz : undefined);
        return { stdout: `${dump.summary}\n`, stderr: '', exitCode: 0 };
      } catch (err) {
        const classified = classifyUsbError(err);
        const tips = classified.suggestions.map((s) => `  - ${s}`).join('\n');
        return {
          stdout: '',
          stderr: `[west fault-dump] ${classified.headline}\n${tips}\n`,
          exitCode: 1,
        };
      }
    }

    if (sub === 'inspect') {
      const jsonMode = args.includes('--json');
      const topic = args.slice(1).find((a) => !a.startsWith('-')) ?? 'build';
      return this.execWestInspect(topic, jsonMode, defaults.board);
    }

    if (sub === 'which') {
      const target = args[1];
      if (!target) {
        return { stdout: '', stderr: 'usage: west which <subcommand>\n', exitCode: 1 };
      }
      return this.execWestWhich(target);
    }

    if (sub === 'topdir') {
      return { stdout: '/\n', stderr: '', exitCode: 0 };
    }

    if (sub === 'list') {
      const repos = this.repoManager.getMountedRepos();
      const lines: string[] = [];
      for (const r of repos) {
        lines.push(`${r.repo.padEnd(32)} /${r.mountPrefix.padEnd(24)} ${r.ref.padEnd(16)} (${r.source}, ${r.fileCount} files)`);
      }
      if (this.fs.hasFile('west.yml')) {
        const manifest = parseWestYml(this.fs.readTextFile('west.yml'));
        for (const p of manifest.projects) {
          lines.push(`${p.name.padEnd(32)} /${(p.path ?? p.name).padEnd(24)} ${(p.revision ?? 'HEAD').slice(0, 12).padEnd(16)} (west.yml)`);
        }
      }
      if (lines.length === 0) {
        lines.push('(当前仅挂载默认 Mambo 种子工作区，可执行 `west import <owner/repo>` 挂载外部兵种仓)');
      }
      return { stdout: `${lines.join('\n')}\n`, stderr: '', exitCode: 0 };
    }

    if (sub === 'config') {
      const lines = [
        `manifest.path=/`,
        `manifest.file=west.yml`,
        `build.board=${defaults.board}`,
        `build.app=${defaults.app}`,
        `build.optLevel=${defaults.optLevel ?? 'default'}`,
        `build.optAll=${defaults.optAll ?? false}`,
        `flash.runner=${defaults.runner}`,
        `flash.swdSpeedKhz=${defaults.swdSpeedKhz ?? 0}`,
        `flash.verify=${defaults.flashVerify ?? true}`,
        `flash.reset=${defaults.flashReset ?? true}`,
        `shell.backend=just-bash-posix-sandbox`,
        `python.pyodide=${this.getPyodideIndexUrl()}`,
        `repos.mounted=${this.repoManager.getMountedRepos().length}`,
      ];
      return { stdout: `${lines.join('\n')}\n`, stderr: '', exitCode: 0 };
    }

    if (sub === 'status') {
      const dirty = this.fs.getDirtyFiles();
      const routes = this.repoManager.resolveRepoForDirtyFiles(dirty, DEFAULT_UPSTREAM_REPO, 'master', defaults.app);
      if (dirty.length === 0) {
        return { stdout: '=== Mambo West Status ===\n所有仓库工作树均干净（0 个未提交修改）。\n', stderr: '', exitCode: 0 };
      }
      const lines = ['=== Mambo West Status (按仓库分组) ==='];
      for (const route of routes) {
        lines.push(`repo: ${route.repo} (base=${route.baseBranch}, mount=/${route.mountPrefix})`);
        for (const f of route.files) {
          lines.push(`  ${f.status.padEnd(8)} ${f.repoRelativePath}`);
        }
      }
      return { stdout: `${lines.join('\n')}\n`, stderr: '', exitCode: 0 };
    }

    if (sub === 'new') {
      if (args.includes('-h') || args.includes('--help')) {
        return {
          stdout:
            'usage: west new [app-name] [--repo <repo-name>] [--public|--private|--local]\n' +
            '一键生成带 SPDX 头与 west.yml 的标准 Mambo App，并可选在 GitHub 自动新建独立仓库。\n',
          stderr: '',
          exitCode: 0,
        };
      }
      if (!this.terminalOptions.onCreateAppRepo) {
        return {
          stdout: '',
          stderr: '[west new] 当前宿主未注册新建 App/创仓回调，请使用命令面板 `Mambo: 一键新建 App 并自动创建 GitHub 仓库`。\n',
          exitCode: 1,
        };
      }
      try {
        const msg = await this.terminalOptions.onCreateAppRepo(args.slice(1));
        if (!msg) {
          return { stdout: '[west new] 已取消。\n', stderr: '', exitCode: 1 };
        }
        return { stdout: `[west new] ${msg}\n`, stderr: '', exitCode: 0 };
      } catch (err) {
        return {
          stdout: '',
          stderr: `[west new] ${err instanceof Error ? err.message : String(err)}\n`,
          exitCode: 1,
        };
      }
    }

    if (sub === 'import') {
      const spec = args.slice(1).find((a, idx, arr) => {
        if (a.startsWith('-')) return false;
        const prev = idx > 0 ? arr[idx - 1] : '';
        return prev !== '--ref' && prev !== '--into';
      });
      if (!spec) {
        return {
          stdout: '',
          stderr: 'usage: west import <owner/repo|https://github.com/owner/repo> [--ref <branch|tag|sha>] [--into <mountDir>]\n',
          exitCode: 1,
        };
      }
      let ref: string | undefined;
      let mountPrefix: string | undefined;
      for (let i = 1; i < args.length; i++) {
        if (args[i] === '--ref' && args[i + 1]) ref = args[++i];
        else if (args[i] === '--into' && args[i + 1]) mountPrefix = args[++i];
      }
      const auth = this.getGitHubAuth();
      let resolvedAuth = await auth.getToken({ requirePrivateRepo: true });
      let res = await importGitHubRepo({
        repoSpec: spec,
        ref,
        mountPrefix,
        token: resolvedAuth?.token,
        fs: this.fs,
        onProgress: (m) => this.println(m),
      });
      if (!res.ok && res.needsAuth) {
        const loginNow = '登录 GitHub 并重试';
        const pick = await vscode.window.showWarningMessage(
          `无法访问仓库 ${spec}：若为私有仓库，请先登录 GitHub（勾选 repo 权限）。`,
          loginNow,
          '取消'
        );
        if (pick === loginNow) {
          resolvedAuth = await auth.interactiveLogin({
            reason: `导入私有仓库 ${spec}`,
            requirePrivateRepo: true,
          });
          if (resolvedAuth?.token) {
            res = await importGitHubRepo({
              repoSpec: spec,
              ref,
              mountPrefix,
              token: resolvedAuth.token,
              fs: this.fs,
              onProgress: (m) => this.println(m),
            });
          }
        }
      }
      if (!res.ok || !res.info) {
        return { stdout: '', stderr: `[west import] ${res.message}\n`, exitCode: 1 };
      }
      this.repoManager.registerRepo(res.info);
      const lines = [`[west import] ${res.message}`];
      if (res.detectedApps.length > 0) {
        lines.push(`  检测到应用: ${res.detectedApps.join(', ')}`);
      }
      if (res.info.westManifest) {
        const core = this.getCoreAdapter();
        const sdkMeta = core?.getSdkMetadata ? await core.getSdkMetadata(defaults.board).catch(() => undefined) : undefined;
        const cmp = compareWestManifestWithSdk(res.info.westManifest, sdkMeta);
        lines.push(`  west.yml 声明模块: ${res.info.westManifest.projects.map((p) => `${p.name}@${(p.revision ?? 'HEAD').slice(0, 10)}`).join(', ') || '(无)'}`);
        for (const n of cmp.notes) lines.push(`  ${n}`);
      }
      this.onWorkspaceUpdated?.();
      return { stdout: `${lines.join('\n')}\n`, stderr: '', exitCode: 0 };
    }

    if (sub === 'update') {
      let targetProject: string | undefined;
      const pIdx = args.indexOf('--project');
      if (pIdx >= 0 && args[pIdx + 1]) targetProject = args[pIdx + 1];
      const candidates: Array<{ westPath: string; mountPrefix: string }> = [];
      for (const r of this.repoManager.getMountedRepos()) {
        if (r.westManifest) {
          candidates.push({ westPath: r.mountPrefix ? `${r.mountPrefix}/west.yml` : 'west.yml', mountPrefix: r.mountPrefix });
        }
      }
      if (this.fs.hasFile('west.yml') && !candidates.some((c) => c.westPath === 'west.yml')) {
        candidates.push({ westPath: 'west.yml', mountPrefix: '' });
      }
      if (candidates.length === 0) {
        return { stdout: '', stderr: '[west update] 未找到任何 west.yml 清单。\n', exitCode: 1 };
      }
      const resolvedAuth = await this.getGitHubAuth().getToken({ requirePrivateRepo: true });
      const token = resolvedAuth?.token;
      const lines: string[] = [];
      let pulled = 0;
      for (const c of candidates) {
        const manifest = parseWestYml(this.fs.readTextFile(c.westPath));
        for (const proj of manifest.projects) {
          if (targetProject && proj.name.toLowerCase() !== targetProject.toLowerCase()) continue;
          const url = resolveProjectGitHubUrl(proj, manifest.remotes);
          if (!url || !/github\.com\//i.test(url)) {
            lines.push(`  [跳过] ${proj.name}: 非 GitHub URL (${url ?? '未配置'})`);
            continue;
          }
          const dest = proj.path ?? (proj.name.toLowerCase() === 'mambo' ? 'mambo' : `modules/${proj.name}`);
          const res = await importGitHubRepo({
            repoSpec: url,
            ref: proj.revision,
            mountPrefix: dest,
            token,
            fs: this.fs,
            maxFiles: 250,
          });
          if (res.ok && res.info) {
            this.repoManager.registerRepo(res.info);
            lines.push(`  [OK] ${res.message}`);
            pulled++;
          } else {
            lines.push(`  [ERR] ${proj.name}: ${res.message}`);
          }
        }
      }
      this.onWorkspaceUpdated?.();
      return {
        stdout: `[west update] 完成（已拉取 ${pulled} 个项目）\n${lines.join('\n')}\n`,
        stderr: '',
        exitCode: pulled > 0 ? 0 : 1,
      };
    }

    if (sub === 'analyze') {
      if (args.includes('-h') || args.includes('--help')) {
        return { stdout: 'usage: west analyze\n打开构建内存分析器 (Build Analyzer)，可视化查看 Flash/RAM 占用与符号排行。\n', stderr: '', exitCode: 0 };
      }
      try {
        if (this.terminalOptions.onOpenBuildAnalyzer) {
          await this.terminalOptions.onOpenBuildAnalyzer();
        } else {
          await vscode.commands.executeCommand('mambo.openBuildAnalyzer');
        }
        return { stdout: '[west analyze] 已打开构建内存分析器 (Build Analyzer)。\n', stderr: '', exitCode: 0 };
      } catch (err) {
        return {
          stdout: '',
          stderr: `[west analyze] 打开失败: ${err instanceof Error ? err.message : String(err)}\n`,
          exitCode: 1,
        };
      }
    }

    if (sub === 'pinout') {
      if (args.includes('-h') || args.includes('--help')) {
        return { stdout: 'usage: west pinout\n打开板卡引脚复用与 DeviceTree 冲突检视器。\n', stderr: '', exitCode: 0 };
      }
      try {
        if (this.terminalOptions.onOpenPinoutInspector) {
          await this.terminalOptions.onOpenPinoutInspector();
        } else {
          await vscode.commands.executeCommand('mambo.openPinoutInspector');
        }
        return {
          stdout: `[west pinout] 已打开板卡引脚与 DeviceTree 检视器 (board=${defaults.board})。\n`,
          stderr: '',
          exitCode: 0,
        };
      } catch (err) {
        return {
          stdout: '',
          stderr: `[west pinout] 打开失败: ${err instanceof Error ? err.message : String(err)}\n`,
          exitCode: 1,
        };
      }
    }

    if (sub === 'menuconfig') {
      if (args.includes('-h') || args.includes('--help')) {
        return { stdout: 'usage: west menuconfig\n打开浏览器端可视化 Kconfig Menuconfig 编辑器。\n', stderr: '', exitCode: 0 };
      }
      try {
        if (this.terminalOptions.onOpenMenuconfig) {
          await this.terminalOptions.onOpenMenuconfig();
        } else {
          await vscode.commands.executeCommand('mambo.openMenuconfig');
        }
        return {
          stdout: `[west menuconfig] 已打开可视化 Kconfig Menuconfig (app=${defaults.app}, board=${defaults.board})。\n`,
          stderr: '',
          exitCode: 0,
        };
      } catch (err) {
        return {
          stdout: '',
          stderr: `[west menuconfig] 打开失败: ${err instanceof Error ? err.message : String(err)}\n`,
          exitCode: 1,
        };
      }
    }

    if (sub === 'console') {
      if (args.includes('-h') || args.includes('--help')) {
        return { stdout: 'usage: west console\n打开目标板彩色日志与 Zephyr Shell 交互控制台。\n', stderr: '', exitCode: 0 };
      }
      try {
        if (this.terminalOptions.onOpenTargetConsole) {
          await this.terminalOptions.onOpenTargetConsole();
        } else {
          await vscode.commands.executeCommand('mambo.openTargetConsole');
        }
        return {
          stdout: `[west console] 已打开目标板彩色日志与 Zephyr Shell 控制台 (board=${defaults.board})。\n`,
          stderr: '',
          exitCode: 0,
        };
      } catch (err) {
        return {
          stdout: '',
          stderr: `[west console] 打开失败: ${err instanceof Error ? err.message : String(err)}\n`,
          exitCode: 1,
        };
      }
    }

    if (sub === 'probe') {
      const subArgs = args.slice(1);
      if (subArgs.includes('-h') || subArgs.includes('--help')) {
        return {
          stdout: 'usage: west probe [list|select <id|serial>|alias <id> <name>|info]\n管理、枚举、别名标记或切换多台 ST-Link / CMSIS-DAP 调试探针。\n',
          stderr: '',
          exitCode: 0,
        };
      }
      try {
        if (this.terminalOptions.onManageProbes) {
          const msg = await this.terminalOptions.onManageProbes(subArgs);
          const out = typeof msg === 'string' && msg.trim().length > 0
            ? (msg.endsWith('\n') ? msg : `${msg}\n`)
            : '[west probe] 探针管理操作已完成。\n';
          return { stdout: out, stderr: '', exitCode: 0 };
        }
        const core = this.getCoreAdapter();
        if ((subArgs.length === 0 || subArgs[0] === 'list') && core?.listConnectedProbes) {
          const list = await core.listConnectedProbes();
          if (list.length === 0) {
            return {
              stdout: '[west probe] 当前未检测到已授权在线探针；请点击侧边栏探针选择或运行 `west flash` 完成首次浏览器授权。\n',
              stderr: '',
              exitCode: 0,
            };
          }
          const lines = list.map((p, idx) => {
            const vid = p.vendorId.toString(16).padStart(4, '0');
            const pid = p.productId.toString(16).padStart(4, '0');
            return `  [${idx}] ${p.kind.padEnd(10)} ${vid}:${pid}  SN=${p.serialNumber || '(none)'}  ${p.productName || ''}`.trimEnd();
          });
          return { stdout: `[west probe] 在线探针 (${list.length}):\n${lines.join('\n')}\n`, stderr: '', exitCode: 0 };
        }
        await vscode.commands.executeCommand('mambo.selectProbe');
        return { stdout: '[west probe] 已打开多探针管理与切换面板。\n', stderr: '', exitCode: 0 };
      } catch (err) {
        return {
          stdout: '',
          stderr: `[west probe] 操作失败: ${err instanceof Error ? err.message : String(err)}\n`,
          exitCode: 1,
        };
      }
    }

    if (sub === 'repro') {
      const subArgs = args.slice(1);
      if (subArgs.includes('-h') || subArgs.includes('--help')) {
        return {
          stdout: 'usage: west repro [export|import <file>|share|inspect]\n导出、导入或分享一键可复现现场包 (.mambo-repro.json)。\n',
          stderr: '',
          exitCode: 0,
        };
      }
      try {
        if (this.terminalOptions.onReproBundle) {
          const msg = await this.terminalOptions.onReproBundle(subArgs);
          const out = typeof msg === 'string' && msg.trim().length > 0
            ? (msg.endsWith('\n') ? msg : `${msg}\n`)
            : '[west repro] 现场分享包操作已完成。\n';
          return { stdout: out, stderr: '', exitCode: 0 };
        }
        if (subArgs[0] === 'import') {
          await vscode.commands.executeCommand('mambo.importReproBundle');
          return { stdout: '[west repro] 已触发可复现现场包导入流程。\n', stderr: '', exitCode: 0 };
        }
        await vscode.commands.executeCommand('mambo.exportReproBundle');
        return { stdout: '[west repro] 已触发可复现现场包导出流程。\n', stderr: '', exitCode: 0 };
      } catch (err) {
        return {
          stdout: '',
          stderr: `[west repro] 操作失败: ${err instanceof Error ? err.message : String(err)}\n`,
          exitCode: 1,
        };
      }
    }

    if (sub === 'format') {
      const subArgs = args.slice(1);
      if (subArgs.includes('-h') || subArgs.includes('--help')) {
        return {
          stdout: 'usage: west format [path/to/file.c]\n使用仓库 .clang-format 格式化指定（或当前活动编辑器中的）C/C++ 源码。\n',
          stderr: '',
          exitCode: 0,
        };
      }
      const rawTarget = subArgs.find((a) => !a.startsWith('-'));
      const targetPath = rawTarget ? this.resolvePath(rawTarget, _ctx.cwd) : undefined;
      try {
        if (this.terminalOptions.onFormatFile) {
          const msg = await this.terminalOptions.onFormatFile(targetPath);
          const out = typeof msg === 'string' && msg.trim().length > 0
            ? (msg.endsWith('\n') ? msg : `${msg}\n`)
            : `[west format] 格式化完成${targetPath ? `: ${targetPath}` : ''}。\n`;
          return { stdout: out, stderr: '', exitCode: 0 };
        }
        if (targetPath && !this.fs.hasFile(targetPath)) {
          return { stdout: '', stderr: `[west format] 文件不存在: ${targetPath}\n`, exitCode: 1 };
        }
        await vscode.commands.executeCommand('mambo.formatDocument');
        return {
          stdout: `[west format] 已触发 .clang-format 格式化${targetPath ? ` (${targetPath})` : ''}。\n`,
          stderr: '',
          exitCode: 0,
        };
      } catch (err) {
        return {
          stdout: '',
          stderr: `[west format] 格式化失败: ${err instanceof Error ? err.message : String(err)}\n`,
          exitCode: 1,
        };
      }
    }

    if (sub === 'override') {
      const subArgs = args.slice(1);
      if (subArgs.includes('-h') || subArgs.includes('--help')) {
        return {
          stdout: 'usage: west override [list|unlock <path>|revert <path>|diff|export-patch]\n管理上游 Zephyr / HAL SDK 只读树的文件解锁覆写与独立补丁导出。\n',
          stderr: '',
          exitCode: 0,
        };
      }
      try {
        if (this.terminalOptions.onManageOverrides) {
          const msg = await this.terminalOptions.onManageOverrides(subArgs);
          const out = typeof msg === 'string' && msg.trim().length > 0
            ? (msg.endsWith('\n') ? msg : `${msg}\n`)
            : '[west override] SDK 覆写管理操作已完成。\n';
          return { stdout: out, stderr: '', exitCode: 0 };
        }
        const fsWithOverlay = this.fs as MamboFsProvider & {
          getZephyrOverlay?: () =>
            | {
                listOverrides?: () => Array<{ path: string; modified: boolean; byteLength: number }>;
                exportOverridesPatch?: () => string;
              }
            | undefined;
        };
        const overlay = fsWithOverlay.getZephyrOverlay?.();
        if (subArgs[0] === 'export-patch' || subArgs[0] === 'diff') {
          if (overlay?.exportOverridesPatch) {
            const patch = overlay.exportOverridesPatch();
            return {
              stdout: patch ? `${patch}\n` : '[west override] 当前无已修改的 SDK 覆写补丁。\n',
              stderr: '',
              exitCode: 0,
            };
          }
          await vscode.commands.executeCommand('mambo.exportSdkOverridePatch');
          return { stdout: '[west override] 已触发 SDK 覆写独立补丁导出。\n', stderr: '', exitCode: 0 };
        }
        const list = overlay?.listOverrides?.() ?? [];
        if (list.length === 0) {
          return {
            stdout: '[west override] 当前无已解锁的上游 SDK 覆写文件（可在资源管理器右键点击 zephyr/ 或 modules/ 文件解锁）。\n',
            stderr: '',
            exitCode: 0,
          };
        }
        const lines = list.map(
          (item) => `  [OVR${item.modified ? '*' : ''}] ${item.path} (${item.byteLength} B)`
        );
        return {
          stdout: `[west override] 已解锁 SDK 覆写 (${list.length}):\n${lines.join('\n')}\n`,
          stderr: '',
          exitCode: 0,
        };
      } catch (err) {
        return {
          stdout: '',
          stderr: `[west override] 操作失败: ${err instanceof Error ? err.message : String(err)}\n`,
          exitCode: 1,
        };
      }
    }

    // 检查自定义 west-commands.yml 扩展命令
    if (sub) {
      const customCmd = this.findCustomWestCommand(sub);
      if (customCmd) {
        const pyRes = await this.execPython('python3', [customCmd.scriptPath, ...args.slice(1)], _ctx);
        if (pyRes.exitCode === 0) return pyRes;
        return {
          stdout: pyRes.stdout,
          stderr: `[west ${sub}] 命中自定义扩展命令 (${customCmd.scriptPath})\n${pyRes.stderr}`,
          exitCode: pyRes.exitCode,
        };
      }
    }

    return {
      stdout: '',
      stderr: `usage: west <${WEST_SUBCOMMANDS.join('|')}> [options]\n`,
      exitCode: 1,
    };
  }

  private findCustomWestCommand(sub: string): { name: string; scriptPath: string; className?: string; help?: string } | null {
    const manifestPaths = ['west.yml', ...this.repoManager.getMountedRepos().map((r) => (r.mountPrefix ? `${r.mountPrefix}/west.yml` : 'west.yml'))];
    const seen = new Set<string>();
    for (const mp of manifestPaths) {
      if (seen.has(mp) || !this.fs.hasFile(mp)) continue;
      seen.add(mp);
      const manifest = parseWestYml(this.fs.readTextFile(mp));
      if (!manifest.selfWestCommands) continue;
      const baseDir = mp.includes('/') ? mp.slice(0, mp.lastIndexOf('/')) : '';
      const cmdYml = baseDir ? `${baseDir}/${manifest.selfWestCommands}` : manifest.selfWestCommands;
      if (!this.fs.hasFile(cmdYml)) continue;
      const cmds = this.repoManager.parseWestCommandsYml(this.fs.readTextFile(cmdYml));
      const matched = cmds.find((c) => c.name === sub);
      if (matched) {
        const ymlDir = cmdYml.includes('/') ? cmdYml.slice(0, cmdYml.lastIndexOf('/')) : '';
        const scriptPath = ymlDir ? `${ymlDir}/${matched.file}` : matched.file;
        return { name: matched.name, scriptPath, className: matched.className, help: matched.help };
      }
    }
    return null;
  }

  private execWestWhich(sub: string): { stdout: string; stderr: string; exitCode: number } {
    const custom = this.findCustomWestCommand(sub);
    if (custom) {
      return {
        stdout: `${custom.scriptPath} (custom west-commands.yml${custom.className ? `, class=${custom.className}` : ''})\n提示: 执行 \`code ${custom.scriptPath}\` 可直接在编辑器中阅读源码。\n`,
        stderr: '',
        exitCode: 0,
      };
    }
    const mapped = WEST_PYTHON_SOURCE_MAP[sub];
    if (mapped) {
      const exists = this.fs.hasFile(mapped);
      return {
        stdout: `${mapped}${exists ? ' (已挂载到工作区，可执行 `code ' + mapped + '` 打开阅读)' : ' (将在加载板卡 SDK 后自动挂载到 /sdk/python/)'}\n`,
        stderr: '',
        exitCode: 0,
      };
    }
    return {
      stdout: '',
      stderr: `west which: 未找到子命令 '${sub}' 的 Python 源码映射。可运行 \`west inspect python\` 查看全部已挂载脚本。\n`,
      exitCode: 1,
    };
  }

  private async execWestInspect(
    topic: string,
    jsonMode: boolean,
    board: SupportedBoardId
  ): Promise<{ stdout: string; stderr: string; exitCode: number }> {
    const readIfExists = (p: string) => (this.fs.hasFile(p) ? this.fs.readTextFile(p) : undefined);

    if (topic === 'build' || topic === 'cmake') {
      const traceRaw = readIfExists('build/west-trace.json');
      if (!traceRaw) {
        return {
          stdout: '',
          stderr: '[west inspect] 尚未发现 build/west-trace.json，请先执行 `west build` 或 `west build --dry-run`。\n',
          exitCode: 1,
        };
      }
      if (jsonMode) return { stdout: `${traceRaw.trim()}\n`, stderr: '', exitCode: 0 };
      const trace = JSON.parse(traceRaw) as Record<string, unknown>;
      if (topic === 'cmake') {
        return { stdout: `${JSON.stringify(trace.cmake ?? {}, null, 2)}\n`, stderr: '', exitCode: 0 };
      }
      const lines = [
        `=== West Build Trace ===`,
        `board=${String(trace.board)}  app=${String(trace.appRootPath)}  dryRun=${String(trace.dryRun)}`,
        `configMode=${String(trace.configMode)}  configFingerprint=${String(trace.configFingerprint).slice(0, 16)}`,
        `units=${String(trace.unitCount)} (user=${String(trace.userUnitCount)}, sdk=${String(trace.sdkUnitCount)})  concurrency=${String(trace.effectiveConcurrency)}`,
        `compiled=${String(trace.compiledCount)}  cached=${String(trace.cachedCount)}  success=${String(trace.success)}`,
        `stageTimesMs=${JSON.stringify(trace.stageTimesMs ?? {})}`,
        `overrides=${JSON.stringify(trace.overrides ?? [])}`,
        `externalRepo=${JSON.stringify(trace.externalRepoInfo ?? null)}`,
        `linkerCommand=${Array.isArray(trace.linkerCommand) ? trace.linkerCommand.slice(0, 20).join(' ') + (trace.linkerCommand.length > 20 ? ' ...' : '') : ''}`,
      ];
      return { stdout: `${lines.join('\n')}\n`, stderr: '', exitCode: 0 };
    }

    if (topic === 'kconfig') {
      const text = readIfExists('build/zephyr/.config') ?? readIfExists('sdk/build/zephyr/.config');
      if (!text) return { stdout: '', stderr: '[west inspect kconfig] 未找到 .config，请先执行 `west build`。\n', exitCode: 1 };
      const active = text.split('\n').filter((l) => l.startsWith('CONFIG_'));
      return { stdout: `${jsonMode ? JSON.stringify(active, null, 2) : active.slice(0, 120).join('\n')}\n`, stderr: '', exitCode: 0 };
    }

    if (topic === 'dts') {
      const text = readIfExists('build/zephyr/zephyr.dts') ?? readIfExists('sdk/build/zephyr/zephyr.dts');
      if (!text) return { stdout: '', stderr: '[west inspect dts] 未找到 zephyr.dts，请先执行 `west build`。\n', exitCode: 1 };
      return { stdout: `${text.slice(0, 8000)}${text.length > 8000 ? '\n... (更多内容请运行 `code build/zephyr/zephyr.dts`)' : ''}\n`, stderr: '', exitCode: 0 };
    }

    if (topic === 'linker') {
      const mapText = readIfExists('build/zephyr/zephyr.map');
      const cleaned = readIfExists('build/zephyr/linker.cleaned.cmd');
      if (!mapText && !cleaned) {
        return { stdout: '', stderr: '[west inspect linker] 未找到 zephyr.map 或 linker.cleaned.cmd。\n', exitCode: 1 };
      }
      const lines = [
        `linker.cleaned.cmd: ${cleaned ? `${cleaned.length} bytes` : '(无)'}`,
        `zephyr.map        : ${mapText ? `${mapText.length} bytes` : '(无)'}`,
      ];
      if (mapText) lines.push('--- zephyr.map (前 40 行) ---', ...mapText.split('\n').slice(0, 40));
      return { stdout: `${lines.join('\n')}\n`, stderr: '', exitCode: 0 };
    }

    if (topic === 'sdk') {
      const core = this.getCoreAdapter();
      if (!core?.getSdkMetadata) {
        return { stdout: '', stderr: '[west inspect sdk] 当前运行时未提供 getSdkMetadata。\n', exitCode: 1 };
      }
      const meta = await core.getSdkMetadata(board);
      return { stdout: `${JSON.stringify(meta, null, 2)}\n`, stderr: '', exitCode: 0 };
    }

    if (topic === 'python') {
      const pyFiles = Array.from(this.fs.getAllTextFiles().keys())
        .filter((p) => p.startsWith('sdk/python/') || p.startsWith('scripts/'))
        .sort();
      if (jsonMode) return { stdout: `${JSON.stringify(pyFiles, null, 2)}\n`, stderr: '', exitCode: 0 };
      if (pyFiles.length === 0) {
        return {
          stdout: '尚未同步 /sdk/python/ 源码树（请先执行一次 `west build` 或 `west inspect sdk` 触发板卡 SDK 加载）。\n',
          stderr: '',
          exitCode: 0,
        };
      }
      return {
        stdout: `已挂载 ${pyFiles.length} 个 west / Zephyr / Mambo Python 内部脚本（可用 \`code <path>\` 阅读，或 \`python3 <path>\` 执行）：\n${pyFiles.join('\n')}\n`,
        stderr: '',
        exitCode: 0,
      };
    }

    if (topic === 'env') {
      const envObj = {
        board,
        shell: 'just-bash-posix-sandbox',
        pyodideIndexUrl: this.getPyodideIndexUrl(),
        mountedRepos: this.repoManager.getMountedRepos().map((r) => ({ repo: r.repo, ref: r.ref, mount: r.mountPrefix })),
        workspaceMode: this.fs.getWorkspaceMode(),
      };
      return { stdout: `${JSON.stringify(envObj, null, 2)}\n`, stderr: '', exitCode: 0 };
    }

    return {
      stdout: '',
      stderr: 'usage: west inspect [--json] <build|cmake|kconfig|dts|linker|sdk|python|env>\n',
      exitCode: 1,
    };
  }

  async runFaultDump(
    runner?: FlashRunnerId,
    swdSpeedKhz?: number
  ): Promise<{ snapshot: TargetFaultSnapshot; findings: string[]; summary: string }> {
    const core = this.getCoreAdapter();
    const defaults = this.getDefaults();
    const effectiveRunner = runner ?? defaults.runner;
    const effectiveSpeed =
      swdSpeedKhz !== undefined
        ? swdSpeedKhz
        : defaults.swdSpeedKhz && defaults.swdSpeedKhz > 0
          ? defaults.swdSpeedKhz
          : undefined;

    if (core?.inspectCrash) {
      const report = await core.inspectCrash(effectiveRunner, defaults.board, effectiveSpeed);
      const snapshot: TargetFaultSnapshot = {
        cfsr: report.registers.cfsr,
        hfsr: report.registers.hfsr,
        dfsr: report.registers.dfsr,
        afsr: report.registers.afsr,
        mmfar: report.registers.mmfar,
        bfar: report.registers.bfar,
        pc: report.exceptionFrame?.pc ?? report.coreRegs?.pc,
        lr: report.exceptionFrame?.lr ?? report.coreRegs?.lr,
        sp: report.exceptionFrame?.frameAddress ?? report.coreRegs?.sp,
        psr: report.exceptionFrame?.xpsr ?? report.coreRegs?.xpsr,
        source: 'swd',
        rawText: report.summary,
      };
      const findings =
        report.diagnoses.length > 0
          ? report.diagnoses.map((d) => `${d.title}: ${d.explanation}`)
          : decodeCortexMFault(snapshot);
      const hex32 = (v: number) => `0x${(v >>> 0).toString(16).padStart(8, '0')}`;
      const lines: string[] = [
        `[fault-dump] source=swd board=${report.board}`,
        `  状态: ${report.faultTitle}`,
        `  CFSR=${hex32(report.registers.cfsr)}  HFSR=${hex32(report.registers.hfsr)}  DFSR=${hex32(report.registers.dfsr)}`,
        `  MMFAR=${hex32(report.registers.mmfar)}  BFAR=${hex32(report.registers.bfar)}  ICSR=${hex32(report.registers.icsr)} (${report.icsr.activeExceptionName})`,
      ];
      if (snapshot.pc !== undefined || snapshot.lr !== undefined || snapshot.sp !== undefined) {
        lines.push(
          [
            snapshot.pc !== undefined ? `PC=${hex32(snapshot.pc)}` : '',
            snapshot.lr !== undefined ? `LR=${hex32(snapshot.lr)}` : '',
            snapshot.sp !== undefined ? `SP=${hex32(snapshot.sp)}` : '',
            snapshot.psr !== undefined ? `xPSR=${hex32(snapshot.psr)}` : '',
          ]
            .filter(Boolean)
            .join('  ')
            .replace(/^/, '  ')
        );
      }
      for (const diag of report.diagnoses) {
        lines.push(`  -> [${diag.code}] ${diag.title}`);
        lines.push(`     原因: ${diag.explanation}`);
        if (diag.suggestions.length > 0) {
          lines.push(`     建议: ${diag.suggestions[0]}`);
        }
      }
      if (report.diagnoses.length === 0) {
        for (const f of findings) {
          lines.push(`  -> ${f}`);
        }
      }
      if (report.backtrace.length > 0) {
        lines.push('  调用栈 (Backtrace):');
        for (const frame of report.backtrace.slice(0, 8)) {
          lines.push(
            `    #${frame.frameIndex} ${frame.addressHex} ${frame.symbol}+0x${frame.offset.toString(16)} [${frame.confidence}]`
          );
        }
      }
      if (report.warnings.length > 0) {
        for (const w of report.warnings) {
          lines.push(`  [warn] ${w}`);
        }
      }
      return { snapshot, findings, summary: lines.join('\n') };
    }

    let snapshot: TargetFaultSnapshot;
    if (core?.readFaultRegisters) {
      snapshot = await core.readFaultRegisters(effectiveRunner, effectiveSpeed);
    } else {
      snapshot = {
        source: 'mock',
        cfsr: 0,
        hfsr: 0,
        rawText: 'No live SWD fault register reader attached; returning clean diagnostic template.',
      };
    }
    const findings = decodeCortexMFault(snapshot);
    const lines = [
      `[fault-dump] source=${snapshot.source}`,
      snapshot.cfsr !== undefined ? `  CFSR=0x${snapshot.cfsr.toString(16).padStart(8, '0')}` : '',
      snapshot.hfsr !== undefined ? `  HFSR=0x${snapshot.hfsr.toString(16).padStart(8, '0')}` : '',
      snapshot.pc !== undefined ? `  PC  =0x${snapshot.pc.toString(16).padStart(8, '0')}` : '',
      snapshot.lr !== undefined ? `  LR  =0x${snapshot.lr.toString(16).padStart(8, '0')}` : '',
      ...findings.map((f) => `  -> ${f}`),
    ].filter(Boolean);
    return { snapshot, findings, summary: lines.join('\n') };
  }

  async runPrecommit(allFiles = false): Promise<{ ok: boolean; issues: string[] }> {
    const targetPaths = allFiles
      ? Array.from(this.fs.getAllTextFiles().keys()).filter(
          (p) => !p.startsWith('build/') && !p.startsWith('sdk/')
        )
      : this.fs.getDirtyFiles().filter((d) => d.status !== 'deleted').map((d) => d.path);
    const fileMap: Record<string, string> = {};
    for (const p of targetPaths) {
      if (!this.fs.hasFile(p)) continue;
      fileMap[p] = this.fs.readTextFile(p);
    }
    const res = await runPrecommitChecks(fileMap);
    const issues = res.issues.map(
      (i) => `${i.file}${i.line ? `:${i.line}` : ''} [${i.rule}]: ${i.message}`
    );
    return { ok: res.passed, issues };
  }

  private async execPrecommit(
    args: string[]
  ): Promise<{ stdout: string; stderr: string; exitCode: number }> {
    if (args[0] !== 'run') {
      return { stdout: '', stderr: 'usage: pre-commit run [--all-files]\n', exitCode: 1 };
    }
    const allFiles = args.includes('--all-files');
    const res = await this.runPrecommit(allFiles);
    if (res.ok) {
      return { stdout: '[pre-commit] Passed (0 issues)\n', stderr: '', exitCode: 0 };
    }
    const lines = [
      `[pre-commit] Found ${res.issues.length} issue(s):`,
      ...res.issues.slice(0, 40).map((issue) => `  - ${issue}`),
    ];
    return { stdout: `${lines.join('\n')}\n`, stderr: '', exitCode: 1 };
  }

  private async execGit(
    args: string[],
    ctx: ResolvedCommandContext
  ): Promise<{ stdout: string; stderr: string; exitCode: number }> {
    const sub = args[0];
    if (sub === 'status') {
      const dirty = this.fs.getDirtyFiles();
      if (dirty.length === 0) {
        return { stdout: 'nothing to commit, working tree clean\n', stderr: '', exitCode: 0 };
      }
      const lines = dirty.map((item) => {
        const flag = this.stagedPaths.has(item.path) ? '[staged]' : '[unstaged]';
        return `  ${flag} ${item.status.padEnd(8)} ${item.path}`;
      });
      return { stdout: `${lines.join('\n')}\n`, stderr: '', exitCode: 0 };
    }
    if (sub === 'diff') {
      const diff = this.fs.exportUnifiedDiff();
      return { stdout: `${diff || '(no diff)'}\n`, stderr: '', exitCode: 0 };
    }
    if (sub === 'add') {
      const targets = args.slice(1);
      if (targets.length === 0 || targets.includes('.') || targets.includes('-A')) {
        for (const d of this.fs.getDirtyFiles()) this.stagedPaths.add(d.path);
      } else {
        for (const t of targets) this.stagedPaths.add(this.resolvePath(t, ctx.cwd));
      }
      return { stdout: `staged ${this.stagedPaths.size} file(s)\n`, stderr: '', exitCode: 0 };
    }
    if (sub === 'commit') {
      const mIdx = args.indexOf('-m');
      const msg = mIdx >= 0 ? args[mIdx + 1] : undefined;
      if (!msg) {
        return { stdout: '', stderr: 'usage: git commit -m "<message>"\n', exitCode: 1 };
      }
      const committed = await this.fs.markAllCommitted();
      this.stagedPaths.clear();
      const hash = Date.now().toString(16).slice(-7).padStart(7, '0');
      this.commitLog.unshift({
        hash,
        message: msg,
        files: committed.length,
        date: new Date().toISOString(),
      });
      return { stdout: `[commit ${hash}] ${msg} (${committed.length} file(s))\n`, stderr: '', exitCode: 0 };
    }
    if (sub === 'log') {
      if (this.commitLog.length === 0) {
        return { stdout: '(当前会话尚无本地提交记录)\n', stderr: '', exitCode: 0 };
      }
      const oneline = args.includes('--oneline');
      const lines = this.commitLog.map((entry) =>
        oneline
          ? `${entry.hash} ${entry.message}`
          : `commit ${entry.hash}\nDate:   ${entry.date}\n\n    ${entry.message} (${entry.files} file(s))`
      );
      return { stdout: `${lines.join(oneline ? '\n' : '\n\n')}\n`, stderr: '', exitCode: 0 };
    }
    return { stdout: '', stderr: 'usage: git <status|diff|add|commit|log>\n', exitCode: 1 };
  }

  /**
   * 零后端 GitHub REST API (Fork -> Blobs -> Tree -> Commit -> Ref -> PR)
   * 兼容本地 SecretStorage PAT 与桌面端 VS Code 原生 GitHub OAuth 会话。
   */
  async createGitHubPr(req: PrRequest): Promise<PrResult> {
    const resolvedAuth = await this.getGitHubAuth().getToken();
    const token = resolvedAuth?.token;
    const repo = req.repo || DEFAULT_UPSTREAM_REPO;
    const base = req.base || 'master';
    const branch = req.branch || `feat/mambo-ide-${Date.now()}`;

    if (token) {
      const headers = {
        Authorization: `Bearer ${token}`,
        Accept: 'application/vnd.github+json',
        'X-GitHub-Api-Version': '2022-11-28',
        'Content-Type': 'application/json',
      };
      const dirty = this.fs.getDirtyFiles();
      if (dirty.length === 0) {
        return { ok: false, method: 'github-api', message: '工作区没有待提交改动。' };
      }

      const [owner, name] = repo.split('/');
      if (!owner || !name) {
        return { ok: false, method: 'github-api', message: `无效仓库名: ${repo}` };
      }

      const fineGrainedHint =
        resolvedAuth?.tokenKind === 'fine-grained-pat'
          ? '（检测到你使用的是 Fine-grained PAT：GitHub 限制其 Fork 外部公开仓或跨仓提 PR，请运行 `gh auth login` 切换为自动勾选 public_repo 的 Classic PAT）'
          : '';

      // 1. 解析当前登录用户；若目标即本人仓库则直接提同仓 PR，否则 Fork 后提跨仓 PR
      let forkFull = `${owner}/${name}`;
      let headOwner = owner;
      const userResp = await fetch('https://api.github.com/user', { headers });
      if (userResp.status === 401) {
        return {
          ok: false,
          method: 'github-api',
          message: 'GitHub Token 已失效或被撤销 (HTTP 401)，请运行 `gh auth login` 或点击侧边栏「GitHub 登录」重新配置。',
        };
      }
      const currentLogin = userResp.ok
        ? ((await userResp.json()) as { login?: string }).login ?? ''
        : '';
      if (!currentLogin || currentLogin.toLowerCase() !== owner.toLowerCase()) {
        const forkResp = await fetch(`https://api.github.com/repos/${owner}/${name}/forks`, {
          method: 'POST',
          headers,
        });
        if (!forkResp.ok) {
          const hint = forkResp.status === 403 ? fineGrainedHint : '';
          return { ok: false, method: 'github-api', message: `Fork 失败: HTTP ${forkResp.status}${hint}` };
        }
        const forkData = (await forkResp.json()) as { full_name: string; owner: { login: string } };
        forkFull = forkData.full_name;
        headOwner = forkData.owner.login;
      }

      // 2. 获取 base branch commit SHA
      const refResp = await fetch(`https://api.github.com/repos/${owner}/${name}/git/ref/heads/${base}`, {
        headers,
      });
      if (!refResp.ok) {
        return { ok: false, method: 'github-api', message: `读取基线分支 ${base} 失败: HTTP ${refResp.status}` };
      }
      const baseRef = (await refResp.json()) as { object: { sha: string } };

      const commitResp = await fetch(`https://api.github.com/repos/${owner}/${name}/git/commits/${baseRef.object.sha}`, {
        headers,
      });
      const baseCommit = (await commitResp.json()) as { tree: { sha: string } };

      // 3. 构建 Git Tree（自动支持按 mountPrefix 剥离前缀）
      const matchedRepo = this.repoManager.getMountedRepos().find((r) => r.repo === repo);
      const mountPrefix = matchedRepo?.mountPrefix ?? '';
      const filteredDirty = mountPrefix
        ? dirty.filter((item) => item.path === mountPrefix || item.path.startsWith(`${mountPrefix}/`))
        : dirty;
      const effectiveDirty = filteredDirty.length > 0 ? filteredDirty : dirty;
      const treeItems = effectiveDirty.map((item) => {
        const repoRelPath =
          mountPrefix && item.path.startsWith(`${mountPrefix}/`)
            ? item.path.slice(mountPrefix.length + 1)
            : item.path;
        if (item.status === 'deleted') {
          return { path: repoRelPath, mode: '100644', type: 'blob', sha: null };
        }
        return {
          path: repoRelPath,
          mode: '100644',
          type: 'blob',
          content: this.fs.readTextFile(item.path),
        };
      });

      const treeResp = await fetch(`https://api.github.com/repos/${forkFull}/git/trees`, {
        method: 'POST',
        headers,
        body: JSON.stringify({ base_tree: baseCommit.tree.sha, tree: treeItems }),
      });
      if (!treeResp.ok) {
        return { ok: false, method: 'github-api', message: `创建 Tree 失败: HTTP ${treeResp.status}` };
      }
      const treeData = (await treeResp.json()) as { sha: string };

      // 4. 创建 Commit
      const newCommitResp = await fetch(`https://api.github.com/repos/${forkFull}/git/commits`, {
        method: 'POST',
        headers,
        body: JSON.stringify({
          message: req.title,
          tree: treeData.sha,
          parents: [baseRef.object.sha],
        }),
      });
      if (!newCommitResp.ok) {
        return { ok: false, method: 'github-api', message: `创建 Commit 失败: HTTP ${newCommitResp.status}` };
      }
      const newCommit = (await newCommitResp.json()) as { sha: string };

      // 5. 创建或强制更新分支 Ref
      const createRefResp = await fetch(`https://api.github.com/repos/${forkFull}/git/refs`, {
        method: 'POST',
        headers,
        body: JSON.stringify({ ref: `refs/heads/${branch}`, sha: newCommit.sha }),
      });
      if (createRefResp.status === 422) {
        const updateRefResp = await fetch(`https://api.github.com/repos/${forkFull}/git/refs/heads/${branch}`, {
          method: 'PATCH',
          headers,
          body: JSON.stringify({ sha: newCommit.sha, force: true }),
        });
        if (!updateRefResp.ok) {
          return { ok: false, method: 'github-api', message: `更新分支 ${branch} 失败: HTTP ${updateRefResp.status}` };
        }
      } else if (!createRefResp.ok) {
        return { ok: false, method: 'github-api', message: `创建分支 ${branch} 失败: HTTP ${createRefResp.status}` };
      }

      // 6. 发起 PR
      const prResp = await fetch(`https://api.github.com/repos/${owner}/${name}/pulls`, {
        method: 'POST',
        headers,
        body: JSON.stringify({
          title: req.title,
          body: req.body,
          head: `${headOwner}:${branch}`,
          base,
        }),
      });
      if (!prResp.ok) {
        const hint = prResp.status === 403 ? fineGrainedHint : '';
        return { ok: false, method: 'github-api', message: `创建 PR 失败: HTTP ${prResp.status}${hint}` };
      }
      const prData = (await prResp.json()) as { html_url: string };
      return { ok: true, method: 'github-api', url: prData.html_url, branch, message: `PR created: ${prData.html_url}` };
    }

    return {
      ok: false,
      method: 'none',
      message: '未登录 GitHub。请点击侧边栏「GitHub 登录」或运行 `gh auth login` 按向导生成并粘贴 PAT（桌面版支持原生 OAuth）。',
    };
  }

  private async execGh(
    args: string[]
  ): Promise<{ stdout: string; stderr: string; exitCode: number }> {
    const auth = this.getGitHubAuth();
    if (args[0] === 'auth') {
      if (args[1] === 'login') {
        const logged = await auth.interactiveLogin();
        if (!logged) {
          return { stdout: '', stderr: '已取消 gh auth login\n', exitCode: 1 };
        }
        const who = logged.login ? `@${logged.login}` : 'GitHub';
        const kind = logged.source === 'vscode-oauth' ? 'VS Code 原生 OAuth' : formatTokenKindLabel(logged.tokenKind);
        const scopesText = logged.scopes.length > 0 ? ` | scopes: ${logged.scopes.join(', ')}` : '';
        return {
          stdout: `[gh auth] 已登录 ${who}（${kind}${scopesText}）。\n`,
          stderr: '',
          exitCode: 0,
        };
      }
      if (args[1] === 'status') {
        const st = await auth.getStatus({ refreshRemote: true });
        if (!st.loggedIn) {
          return {
            stdout: 'Not logged in. 运行 `gh auth login` 或点击侧边栏「GitHub 登录」按向导配置。\n',
            stderr: '',
            exitCode: 1,
          };
        }
        const who = st.login ? `@${st.login}` : '(已存储令牌)';
        const src = st.source === 'vscode-oauth' ? 'VS Code 原生 OAuth' : `${formatTokenKindLabel(st.tokenKind)} (SecretStorage)`;
        const scopesText = st.scopes.length > 0 ? ` | scopes: ${st.scopes.join(', ')}` : '';
        return {
          stdout: `Logged in to github.com as ${who} (${src}${scopesText})\n`,
          stderr: '',
          exitCode: 0,
        };
      }
      if (args[1] === 'logout') {
        const res = await auth.logout();
        if (res.clearedPat) {
          return { stdout: 'Logged out (已清除本地 SecretStorage 中的 PAT).\n', stderr: '', exitCode: 0 };
        }
        if (res.hasVsCodeSession) {
          return {
            stdout: '当前使用 VS Code 原生 GitHub 会话，请在左下角「Accounts」图标处退出登录。\n',
            stderr: '',
            exitCode: 0,
          };
        }
        return { stdout: 'Logged out.\n', stderr: '', exitCode: 0 };
      }
    }

    if (args[0] === 'pr' && args[1] === 'create') {
      const dirty = this.fs.getDirtyFiles();
      if (dirty.length === 0) {
        return {
          stdout: '',
          stderr: '[gh pr] 工作区尚无未提交修改；请先编辑文件后再发起 PR。\n',
          exitCode: 1,
        };
      }
      const existingAuth = await auth.getToken();
      if (!existingAuth) {
        const logged = await auth.interactiveLogin({ reason: '提交 PR 前需要登录 GitHub' });
        if (!logged) {
          return {
            stdout: '',
            stderr: '[gh pr] 已取消：未登录 GitHub。可稍后点击侧边栏「GitHub 登录」或执行 `gh auth login` 再重试。\n',
            exitCode: 1,
          };
        }
      }
      let title = '';
      let body = '';
      let repo = '';
      let base = '';
      for (let i = 2; i < args.length; i++) {
        if ((args[i] === '--title' || args[i] === '-t') && args[i + 1]) title = args[++i];
        else if ((args[i] === '--body' || args[i] === '-b') && args[i + 1]) body = args[++i];
        else if ((args[i] === '--repo' || args[i] === '-R') && args[i + 1]) repo = args[++i];
        else if (args[i] === '--base' && args[i + 1]) base = args[++i];
      }
      if (!repo || !base) {
        const routes = this.repoManager.resolveRepoForDirtyFiles(
          this.fs.getDirtyFiles(),
          DEFAULT_UPSTREAM_REPO,
          'master',
          this.getDefaults().app
        );
        if (!repo) repo = routes[0]?.repo ?? DEFAULT_UPSTREAM_REPO;
        if (!base) base = routes[0]?.baseBranch ?? 'master';
      }
      if (!title) {
        title = (await vscode.window.showInputBox({ prompt: 'PR 标题 (Conventional Commit 风格)' })) ?? '';
      }
      if (!title) {
        return { stdout: '', stderr: '已取消 PR 创建（缺少标题）\n', exitCode: 1 };
      }
      const res = await this.createGitHubPr({
        repo,
        base,
        title,
        body: body || '## 概要\n通过 Mambo Web IDE 提交。\n\n## 硬件\n未在本次操作中声明硬件验证。',
      });
      return res.ok
        ? { stdout: `[gh pr] ${res.message}\n`, stderr: '', exitCode: 0 }
        : { stdout: '', stderr: `[gh pr] ${res.message}\n`, exitCode: 1 };
    }

    return {
      stdout: '',
      stderr: 'usage: gh auth <login|status|logout> | gh pr create --title <t> --body <b> [--repo owner/name] [--base master]\n',
      exitCode: 1,
    };
  }
}
