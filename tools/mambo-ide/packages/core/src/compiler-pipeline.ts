// SPDX-License-Identifier: Apache-2.0
/**
 * Mambo Web IDE 全源码透明增量编译流水线
 *
 * 分层架构：
 * - Tier-1：架构级预编译静态库（`libc.a`、`libm.a`、`libgcc.a`，保留 `picolibc/libc.a`）
 * - Tier-2：芯片 HAL / Zephyr / Mambo 源码（全源码透明，支持用户覆盖任意文件）
 * - Tier-3：SHA-256 `.o` 预热包与增量缓存（通过 `ObjectCache` 命中复用）
 *
 * 并发策略：
 * - 支持最多 8-Worker 并行编译；
 * - 当运行环境不支持 `SharedArrayBuffer` 或 `crossOriginIsolated === false` 时，优雅降级为单 Worker 顺序编译。
 */

import type { CMakeParseResult } from './cmake-parser.ts';
import { assertMagicBytes } from './gzip-loader.ts';
import { isValidArmElfObject, ObjectCache } from './object-cache.ts';
import { PyodideConfigScheduler, type ConfigCodegenInput } from './pyodide-kconfig-dts.ts';
import {
  ALL_STM32_SRAM_REGIONS,
  BOARD_SPECS,
  isAddressInSram,
  normalizePosixPath,
  parseCompilerDiagnostics,
  sha256Hex,
  toBytes,
  toText,
  type BoardSpec,
  type CompileCommandEntry,
  type CompilerDiagnostic,
  type KconfigMap,
  type MemoryUsageSummary,
  type SupportedBoardId,
} from './types.ts';

const ELF_MAGIC = 0x464c457f; // "\x7fELF" LE
const EM_ARM = 40;
const PT_LOAD = 1;

export const BUILD_OUTPUT_PATHS = {
  compileCommands: 'build/compile_commands.json',
  dotConfig: 'build/zephyr/.config',
  zephyrDts: 'build/zephyr/zephyr.dts',
  autoconfH: 'build/zephyr/include/generated/zephyr/autoconf.h',
  devicetreeGeneratedH: 'build/zephyr/include/generated/zephyr/devicetree_generated.h',
  linkerCleanedCmd: 'build/zephyr/linker.cleaned.cmd',
  zephyrMap: 'build/zephyr/zephyr.map',
  zephyrElf: 'build/zephyr/zephyr.elf',
  zephyrBin: 'build/zephyr/zephyr.bin',
  buildLog: 'build/build.log',
  westTrace: 'build/west-trace.json',
} as const;

export interface BuildSourceUnit {
  path: string;
  tier?: 'tier2-sdk' | 'user' | 'override';
  whenAll?: readonly string[];
  whenAny?: readonly string[];
  extraFlags?: readonly string[];
  extraIncludes?: readonly string[];
  extraDefines?: readonly string[];
}

export interface PipelineBoardManifest {
  board: SupportedBoardId;
  /** Tier-1 架构级静态库（如 picolibc/libc.a, libm.a, libgcc.a） */
  tier1Archives: readonly string[];
  commonFlags: readonly string[];
  commonDefines: readonly string[];
  includeDirs: readonly string[];
  linkerScriptPath: string;
  linkerFlags?: readonly string[];
  /** Tier-2 HAL / Zephyr / Mambo 源码单元 */
  sources: readonly BuildSourceUnit[];
}

export interface ToolchainExecResult {
  exitCode: number;
  stdout: string;
  stderr: string;
  files: Record<string, Uint8Array>;
}

/** 可插拔工具链执行器（接入 WASI LLVM Worker 池或测试 Mock） */
export interface PipelineToolchainRunner {
  readonly maxWorkers?: number;
  runClang(args: string[], files: Record<string, Uint8Array>): Promise<ToolchainExecResult>;
  runLld(args: string[], files: Record<string, Uint8Array>): Promise<ToolchainExecResult>;
  runObjcopy(args: string[], files: Record<string, Uint8Array>): Promise<ToolchainExecResult>;
  runSize(args: string[], files: Record<string, Uint8Array>): Promise<ToolchainExecResult>;
}

export type CompilerOptLevel = 'default' | 'Og' | 'O0' | 'O2' | 'Os';

export interface PipelineProjectInput {
  board: SupportedBoardId;
  appFiles: Record<string, string | Uint8Array>;
  sdkFiles: Record<string, string | Uint8Array>;
  /** 可选：对任意底层 HAL/Zephyr/Mambo 源码的覆写映射 */
  sdkOverrides?: Record<string, string | Uint8Array>;
  /** 可选：Debug 调试构建模式（用户源码优化标志降为 -Og 并确保携带 -g DWARF 调试信息） */
  debug?: boolean;
  /** 可选：显式指定用户源码优化等级（非 default 时覆盖已有 -O[0123sgz] 或追加） */
  optLevel?: CompilerOptLevel;
  /** 可选：是否连同底层 Zephyr / HAL / Mambo 驱动 (tier2-sdk) 一并按 optLevel 全源码重编并缓存 */
  optAll?: boolean;
  /** 可选：详细回显每条 clang / ld.lld / objcopy / size 命令行 */
  verbose?: boolean;
  /** 可选：强制清空 ObjectCache 后全量重编 */
  pristine?: boolean;
  /** 可选：仅计算配置与构建图谱，不执行实际编译链接 */
  dryRun?: boolean;
  /** 可选：额外 Kconfig 片段（--extra-conf） */
  extraConf?: string;
  /** 可选：额外 Devicetree overlay 片段（--extra-dtc-overlay） */
  extraOverlay?: string;
  /** 可选：板卡级应用 conf（boards/<board>.conf） */
  boardConf?: string;
  /** 可选：板卡级应用 overlay（boards/<board>.overlay） */
  boardOverlay?: string;
  /** 可选：多级 CMake 解析结果（来自 parseCMakeLists） */
  cmakeResult?: CMakeParseResult;
  /** 可选：应用根目录相对路径 */
  appRootPath?: string;
  /** 可选：外部兵种仓库元信息 */
  externalRepoInfo?: { repo: string; ref?: string; mountPrefix?: string };
  /** 可选：显式覆盖并发上限（默认 8；若 SAB 不可用则自动降级为 1） */
  requestedConcurrency?: number;
  /** 可选：显式覆盖环境 SAB 可用性（用于测试验证降级） */
  sharedArrayBufferAvailable?: boolean;
}

export interface FirmwareValidationResult {
  valid: boolean;
  initialMsp: number;
  resetHandler: number;
  flashBase: number;
  binSizeBytes: number;
  errors: string[];
  warnings: string[];
}

export interface PipelineBuildResult {
  success: boolean;
  board: SupportedBoardId;
  effectiveConcurrency: number;
  degradedSingleWorker: boolean;
  compiledCount: number;
  cachedCount: number;
  usedPyodide: boolean;
  memoryUsage?: MemoryUsageSummary;
  firmwareValidation?: FirmwareValidationResult;
  compileCommands: CompileCommandEntry[];
  /** 完整构建产物映射（严格包含 compile_commands.json、.config、zephyr.dts、autoconf.h、devicetree_generated.h、zephyr.elf、zephyr.bin） */
  buildOutputs: Record<string, Uint8Array>;
  diagnostics: CompilerDiagnostic[];
  logs: string[];
  durationMs: number;
}

/** 探测当前环境是否支持安全并发 SharedArrayBuffer */
export function detectSharedArrayBufferSupport(): boolean {
  if (typeof SharedArrayBuffer === 'undefined') return false;
  if (typeof globalThis.crossOriginIsolated === 'boolean') {
    return globalThis.crossOriginIsolated;
  }
  // Node.js 环境中无 crossOriginIsolated 属性，但 SAB 原生可用
  return true;
}

/** 根据 SAB 状态与请求值决定有效编译并发度（最多 8-Worker，SAB=false 降级为 1） */
export function resolveEffectiveConcurrency(
  requested = 8,
  runnerMax = 8,
  sabAvailable = detectSharedArrayBufferSupport()
): { effectiveConcurrency: number; degradedSingleWorker: boolean } {
  if (!sabAvailable) {
    return { effectiveConcurrency: 1, degradedSingleWorker: true };
  }
  const capped = Math.max(1, Math.min(8, Math.floor(requested), Math.floor(runnerMax)));
  return { effectiveConcurrency: capped, degradedSingleWorker: false };
}

/**
 * 预处理 Zephyr/GNU 链接脚本（`linker.cmd`）：
 * - 剥离 GNU ld 专有修饰符 `ALIGN_WITH_INPUT`（`ld.lld` 不支持该关键字）
 * - 保留 `picolibc` / `libc.a` 引用路径，确保标准 C 库符号完整链接
 */
export function preprocessLinkerScript(rawLinkerCmd: string): string {
  const withoutAlignWithInput = rawLinkerCmd.replace(/\bALIGN_WITH_INPUT\b/g, '');
  // 规范换行并清除多余连续空白（不破坏 GROUP/INPUT 中的 picolibc/libc.a 引用）
  return withoutAlignWithInput
    .replace(/\r\n/g, '\n')
    .replace(/[ \t]{2,}(?=[{;])/g, ' ');
}

/**
 * 解析 `llvm-size -B` 或 `llvm-size -A` 输出并结合板卡容量生成 FLASH/RAM/CCM 占用摘要
 */
export function parseLlvmSizeOutput(output: string, board: BoardSpec): MemoryUsageSummary {
  let flashUsedBytes = 0;
  let ramUsedBytes = 0;
  let ccmUsedBytes = 0;

  const lines = output.split(/\r?\n/).map((l) => l.trim()).filter(Boolean);
  let parsedSysV = false;

  // 优先解析 SysV (`-A`) 分段表，兼容 Zephyr 无前导点段名（rom_start/text/rodata/datas/bss/noinit）
  const sysvRe = /^([A-Za-z_.][A-Za-z0-9_.-]*)\s+(\d+)\s+(\d+|0x[0-9a-fA-F]+)$/;
  for (const line of lines) {
    const m = line.match(sysvRe);
    if (!m) continue;
    const [, secName, sizeStr, addrStr] = m;
    if (
      secName === 'Total' ||
      secName === 'section' ||
      secName.startsWith('.debug') ||
      secName.startsWith('.comment') ||
      secName.startsWith('.ARM') ||
      secName.startsWith('.gnu')
    ) {
      continue;
    }
    const size = Number(sizeStr);
    const addr = addrStr.startsWith('0x') ? Number.parseInt(addrStr, 16) : Number(addrStr);
    if (!Number.isFinite(size) || size <= 0) continue;
    parsedSysV = true;

    const inFlash = addr >= board.flashBase && addr < board.flashBase + board.flashSizeBytes;
    const inCcm =
      board.ccmRamBase !== undefined &&
      board.ccmRamSizeBytes !== undefined &&
      addr >= board.ccmRamBase &&
      addr < board.ccmRamBase + board.ccmRamSizeBytes;
    const inRam = addr >= board.sramBase && addr < board.sramBase + board.sramSizeBytes;

    if (inFlash) {
      flashUsedBytes += size;
    } else if (inCcm) {
      ccmUsedBytes += size;
    } else if (inRam) {
      ramUsedBytes += size;
    } else if (secName === '.text' || secName === '.rodata') {
      flashUsedBytes += size;
    } else if (secName === '.bss' || secName === '.data') {
      ramUsedBytes += size;
    }
  }

  // 回退解析 Berkeley (`-B`) 摘要格式：`text data bss dec hex filename`
  if (!parsedSysV) {
    for (const line of lines) {
      const m = line.match(/^(\d+)\s+(\d+)\s+(\d+)\s+(\d+)\s+[0-9a-fA-F]+\s+/);
      if (m) {
        const text = Number(m[1]);
        const data = Number(m[2]);
        const bss = Number(m[3]);
        flashUsedBytes = text + data;
        ramUsedBytes = data + bss;
        break;
      }
    }
  }

  const flashTotalBytes = board.flashSizeBytes;
  const ramTotalBytes = board.sramSizeBytes;
  const ccmTotalBytes = board.ccmRamSizeBytes ?? 0;

  return {
    flashUsedBytes,
    flashTotalBytes,
    flashPercent: Number(((flashUsedBytes / flashTotalBytes) * 100).toFixed(2)),
    ramUsedBytes,
    ramTotalBytes,
    ramPercent: Number(((ramUsedBytes / ramTotalBytes) * 100).toFixed(2)),
    ccmUsedBytes,
    ccmTotalBytes,
    ccmPercent: ccmTotalBytes === 0 ? 0 : Number(((ccmUsedBytes / ccmTotalBytes) * 100).toFixed(2)),
  };
}

/**
 * 静态安全校验 ARM Cortex-M 固件 ELF / BIN 向量表
 * - ELF：魔数、32-bit LE、EM_ARM、至少一个 PT_LOAD 段
 * - BIN：非空、>= 8B、不超 Flash 容量、Initial MSP 落在合法 SRAM、Reset_Handler 处于 Thumb 态且落在 Flash 区间
 */
export function validateFirmwareImage(
  binBytes: Uint8Array,
  elfBytes?: Uint8Array,
  boardSpec?: BoardSpec
): FirmwareValidationResult {
  const errors: string[] = [];
  const warnings: string[] = [];
  const flashBase = boardSpec?.flashBase ?? 0x08000000;
  const flashSizeBytes = boardSpec?.flashSizeBytes ?? 2 * 1024 * 1024;
  const sramRegions = boardSpec?.validSramRegions ?? ALL_STM32_SRAM_REGIONS;

  // 1. 校验 ELF 头（仅当提供 ELF 文件时执行）
  if (elfBytes && elfBytes.byteLength > 0) {
    try {
      assertMagicBytes(elfBytes, 'elf', BUILD_OUTPUT_PATHS.zephyrElf);
      if (elfBytes.byteLength < 52) {
        errors.push(`ELF 文件头过短 (${elfBytes.byteLength}B < 52B)`);
      } else {
        const ev = new DataView(elfBytes.buffer, elfBytes.byteOffset, elfBytes.byteLength);
        if (ev.getUint32(0, true) !== ELF_MAGIC) {
          errors.push('ELF 魔数无效');
        }
        const elfClass = elfBytes[4];
        const elfData = elfBytes[5];
        const eMachine = ev.getUint16(18, true);
        const phoff = ev.getUint32(28, true);
        const phentsize = ev.getUint16(42, true);
        const phnum = ev.getUint16(44, true);

        if (elfClass !== 1 || elfData !== 1) {
          errors.push(`仅支持 32-bit Little-Endian ELF（实测 class=${elfClass}, data=${elfData}）`);
        }
        if (eMachine !== EM_ARM) {
          errors.push(`ELF 目标架构非 ARM（实测 e_machine=${eMachine}，期望 ${EM_ARM}）`);
        }
        let loadCount = 0;
        for (let i = 0; i < phnum; i++) {
          const off = phoff + i * phentsize;
          if (off + 4 <= elfBytes.byteLength && ev.getUint32(off, true) === PT_LOAD) {
            loadCount++;
          }
        }
        if (loadCount === 0) {
          errors.push('ELF 缺少可加载的 PT_LOAD 段');
        }
      }
    } catch (err) {
      errors.push(err instanceof Error ? err.message : String(err));
    }
  }

  // 2. 校验 BIN 向量表
  let initialMsp = 0;
  let resetHandler = 0;
  if (binBytes.byteLength < 8) {
    errors.push(`BIN 镜像过小 (${binBytes.byteLength}B < 8B)，缺少 Cortex-M 初始向量表`);
  } else {
    if (binBytes.byteLength > flashSizeBytes) {
      errors.push(`BIN 镜像大小 (${binBytes.byteLength}B) 超出 Flash 容量 (${flashSizeBytes}B)`);
    }
    const bv = new DataView(binBytes.buffer, binBytes.byteOffset, binBytes.byteLength);
    initialMsp = bv.getUint32(0, true);
    resetHandler = bv.getUint32(4, true);

    if (initialMsp === 0 || initialMsp === 0xffffffff) {
      errors.push(`向量表 Initial MSP 非法: 0x${initialMsp.toString(16).padStart(8, '0')}`);
    } else {
      // Initial MSP 指向栈顶，允许等于 region.base + region.sizeBytes（所以用 msp - 4 校验区间）
      const mspValid = isAddressInSram((initialMsp - 4) >>> 0, 4, sramRegions);
      if (!mspValid) {
        errors.push(
          `向量表 Initial MSP (0x${initialMsp.toString(16).padStart(8, '0')}) 未落在合法 SRAM 区间`
        );
      }
      if ((initialMsp & 0x07) !== 0) {
        warnings.push(`向量表 Initial MSP (0x${initialMsp.toString(16).padStart(8, '0')}) 未按 AAPCS 8 字节对齐`);
      }
    }

    if ((resetHandler & 1) === 0) {
      errors.push(
        `向量表 Reset_Handler (0x${resetHandler.toString(16).padStart(8, '0')}) 缺少 Thumb 位 (bit0=1)`
      );
    }
    const resetPc = resetHandler & ~1;
    if (resetPc < flashBase || resetPc >= flashBase + flashSizeBytes) {
      errors.push(
        `向量表 Reset_Handler (0x${resetHandler.toString(16).padStart(8, '0')}) 越出 Flash 区间 [0x${flashBase.toString(16)}, 0x${(flashBase + flashSizeBytes).toString(16)})`
      );
    }
  }

  return {
    valid: errors.length === 0,
    initialMsp,
    resetHandler,
    flashBase,
    binSizeBytes: binBytes.byteLength,
    errors,
    warnings,
  };
}

/**
 * 为用户源码 (`tier: 'user'`) 注入 DWARF `-g` 调试信息与按需 Debug 优化级 (`-Og`)：
 * - 普通构建默认补 `-g`（如尚未包含 `-g*`，0 字节 Flash 增量，仅保留在 ELF 中）
 * - `debugMode = true` 时将 `-O1`/`-O2`/`-O3`/`-Os` 替换为 `-Og` 并确保附带 `-g`
 */
export function applyUserDebugFlags(flags: readonly string[], debugMode = false): string[] {
  let out = [...flags];
  if (debugMode) {
    let hasOpt = false;
    out = out.map((flag) => {
      if (/^-O([123s])$/.test(flag)) {
        hasOpt = true;
        return '-Og';
      }
      if (flag === '-Og' || flag === '-O0') {
        hasOpt = true;
      }
      if (flag === '-g0') {
        return '-g';
      }
      return flag;
    });
    if (!hasOpt) {
      out.push('-Og');
    }
  }
  if (!out.some((flag) => flag === '-g' || flag.startsWith('-g'))) {
    out.push('-g');
  }
  return out;
}

/**
 * 为用户源码显式覆盖编译器优化等级（`optLevel` 非 `'default'` 时生效）：
 * - 替换已有 `-O[0123sgz]` 为 `-${optLevel}`
 * - 若未包含任何 `-O*` 优化标志则追加 `-${optLevel}`
 */
export function applyUserOptLevelFlag(
  flags: readonly string[],
  optLevel?: CompilerOptLevel
): string[] {
  if (!optLevel || optLevel === 'default') {
    return [...flags];
  }
  const targetFlag = `-${optLevel}`;
  let replaced = false;
  const out = flags.map((flag) => {
    if (/^-O[0123sgz]$/.test(flag)) {
      replaced = true;
      return targetFlag;
    }
    return flag;
  });
  if (!replaced) {
    out.push(targetFlag);
  }
  return out;
}

function isRuleEnabled(unit: BuildSourceUnit, kconfig: KconfigMap): boolean {
  const check = (key: string) => {
    const val = kconfig[key];
    return val === true || val === 'y' || (typeof val === 'number' && val !== 0);
  };
  if (unit.whenAll && unit.whenAll.length > 0 && !unit.whenAll.every(check)) {
    return false;
  }
  if (unit.whenAny && unit.whenAny.length > 0 && !unit.whenAny.some(check)) {
    return false;
  }
  return true;
}

async function runWithConcurrency<T>(
  items: readonly T[],
  limit: number,
  worker: (item: T) => Promise<void>
): Promise<void> {
  if (items.length === 0) return;
  let cursor = 0;
  const count = Math.min(limit, items.length);
  const workers = Array.from({ length: count }, async () => {
    while (true) {
      const idx = cursor++;
      if (idx >= items.length) break;
      await worker(items[idx]);
    }
  });
  await Promise.all(workers);
}

export interface MamboCompilerPipelineOptions {
  toolchain: PipelineToolchainRunner;
  codegen?: PyodideConfigScheduler;
  objectCache?: ObjectCache;
  manifests: Record<SupportedBoardId, PipelineBoardManifest>;
  virtualWorkspaceRoot?: string;
}

/**
 * 全源码透明增量编译流水线
 */
export class MamboCompilerPipeline {
  private readonly toolchain: PipelineToolchainRunner;
  private readonly codegen: PyodideConfigScheduler;
  private readonly objectCache: ObjectCache;
  private readonly manifests: Record<SupportedBoardId, PipelineBoardManifest>;
  private readonly workspaceRoot: string;

  constructor(options: MamboCompilerPipelineOptions) {
    this.toolchain = options.toolchain;
    this.codegen = options.codegen ?? new PyodideConfigScheduler();
    this.objectCache = options.objectCache ?? new ObjectCache();
    this.manifests = options.manifests;
    this.workspaceRoot = options.virtualWorkspaceRoot ?? '/workspace';
  }

  public getObjectCache(): ObjectCache {
    return this.objectCache;
  }

  public async build(
    project: PipelineProjectInput,
    onLog?: (message: string) => void
  ): Promise<PipelineBuildResult> {
    const startMs = performance.now();
    const logs: string[] = [];
    const log = (msg: string) => {
      logs.push(msg);
      onLog?.(msg);
    };

    const boardSpec = BOARD_SPECS[project.board];
    const manifest = this.manifests[project.board];
    if (project.pristine) {
      await this.objectCache.clearIncremental();
      log('[pristine] 已清空增量编译缓存，保留 SDK 预热基线后重新编译。');
    }

    const { effectiveConcurrency, degradedSingleWorker } = resolveEffectiveConcurrency(
      project.requestedConcurrency ?? 8,
      this.toolchain.maxWorkers ?? 8,
      project.sharedArrayBufferAvailable
    );
    log(
      degradedSingleWorker
        ? '当前站点采用单 Worker Wasm 增量编译模式（静态托管无 COOP/COEP 响应头，单核实测约 2 秒完成增量构建）。'
        : `启用并发编译模式：${effectiveConcurrency} Worker(s)。`
    );

    const diagnostics: CompilerDiagnostic[] = [];
    const compileCommands: CompileCommandEntry[] = [];
    const buildOutputs: Record<string, Uint8Array> = {};
    const stageTimesMs: Record<string, number> = {};

    // 合并工作区文件：Tier-2 SDK -> 用户 appFiles -> 显式 sdkOverrides（覆写透明生效）
    const workspace: Record<string, Uint8Array> = {};
    for (const [k, v] of Object.entries(project.sdkFiles)) {
      workspace[normalizePosixPath(k)] = toBytes(v);
    }
    for (const [k, v] of Object.entries(project.appFiles)) {
      workspace[normalizePosixPath(k)] = toBytes(v);
    }
    const overrideSet = new Set<string>();
    for (const [k, v] of Object.entries(project.sdkOverrides ?? {})) {
      const norm = normalizePosixPath(k);
      workspace[norm] = toBytes(v);
      overrideSet.add(norm);
    }
    if (overrideSet.size > 0 && project.verbose) {
      log(`[overrides] 检测到 ${overrideSet.size} 个底层 SDK 覆写文件: ${Array.from(overrideSet).slice(0, 10).join(', ')}`);
    }

    // 阶段 1：DeviceTree & Kconfig 配置生成（快路径 <20ms / 确定性合并回退 / 慢路径懒加载 Pyodide）
    const tCfg = performance.now();
    const mergedOverlayParts = [
      workspace['app.overlay'] ? toText(workspace['app.overlay']) : '',
      project.boardOverlay ?? '',
      project.extraOverlay ?? '',
    ].filter((s) => s.trim().length > 0);
    const mergedConfParts = [
      workspace['prj.conf'] ? toText(workspace['prj.conf']) : '',
      project.boardConf ?? '',
      project.extraConf ?? '',
    ].filter((s) => s.trim().length > 0);

    const cfgInput: ConfigCodegenInput = {
      board: project.board,
      boardDts: workspace[boardSpec.defaultDtsPath] ? toText(workspace[boardSpec.defaultDtsPath]) : '',
      appOverlay: mergedOverlayParts.length > 0 ? mergedOverlayParts.join('\n\n') : undefined,
      boardDefconfig: workspace[boardSpec.defaultDefconfigPath]
        ? toText(workspace[boardSpec.defaultDefconfigPath])
        : '',
      prjConf: mergedConfParts.join('\n'),
      extraConf: project.extraConf,
    };
    const cfgRes = await this.codegen.generate(cfgInput);
    stageTimesMs.codegen = Number((performance.now() - tCfg).toFixed(2));
    diagnostics.push(...cfgRes.diagnostics);

    // 注入生成文件到工作区及最终 buildOutputs
    buildOutputs[BUILD_OUTPUT_PATHS.dotConfig] = toBytes(cfgRes.dotConfig);
    buildOutputs[BUILD_OUTPUT_PATHS.zephyrDts] = toBytes(cfgRes.zephyrDts);
    buildOutputs[BUILD_OUTPUT_PATHS.autoconfH] = toBytes(cfgRes.autoconfH);
    buildOutputs[BUILD_OUTPUT_PATHS.devicetreeGeneratedH] = toBytes(cfgRes.devicetreeGeneratedH);

    workspace[BUILD_OUTPUT_PATHS.dotConfig] = buildOutputs[BUILD_OUTPUT_PATHS.dotConfig];
    workspace[BUILD_OUTPUT_PATHS.zephyrDts] = buildOutputs[BUILD_OUTPUT_PATHS.zephyrDts];
    workspace[BUILD_OUTPUT_PATHS.autoconfH] = buildOutputs[BUILD_OUTPUT_PATHS.autoconfH];
    workspace[BUILD_OUTPUT_PATHS.devicetreeGeneratedH] = buildOutputs[BUILD_OUTPUT_PATHS.devicetreeGeneratedH];

    if (!cfgRes.success) {
      buildOutputs[BUILD_OUTPUT_PATHS.compileCommands] = toBytes('[]');
      buildOutputs[BUILD_OUTPUT_PATHS.buildLog] = toBytes(logs.join('\n') + '\n');
      return {
        success: false,
        board: project.board,
        effectiveConcurrency,
        degradedSingleWorker,
        compiledCount: 0,
        cachedCount: 0,
        usedPyodide: cfgRes.usedPyodide,
        compileCommands,
        buildOutputs,
        diagnostics,
        logs,
        durationMs: Number((performance.now() - startMs).toFixed(2)),
      };
    }
    log(
      cfgRes.fastPathHit
        ? `配置指纹命中基准缓存（快路径 ${cfgRes.durationMs}ms, fp=${cfgRes.fingerprint.slice(0, 12)}）。`
        : cfgRes.deterministicMerge
          ? `配置变更，已执行确定性增量合并回退（${cfgRes.durationMs}ms, fp=${cfgRes.fingerprint.slice(0, 12)}）。`
          : `配置变更，已通过 Pyodide edtlib/kconfiglib 重生成（${cfgRes.durationMs}ms, fp=${cfgRes.fingerprint.slice(0, 12)}）。`
    );

    // 阶段 2：编译计划（Tier-2 SDK + 多级 CMake 源码/用户 src/*.c），计算 SHA-256 增量键
    const tPlan = performance.now();
    const cmakeIncludes = (project.cmakeResult?.includeDirs ?? []).map(normalizePosixPath);
    const cmakeDefines = (project.cmakeResult?.defines ?? []).map((d) => (d.startsWith('-D') ? d : `-D${d}`));
    const cmakeOptions = project.cmakeResult?.compileOptions ?? [];
    const commonFlags = [
      `--target=${boardSpec.targetTriple}`,
      ...boardSpec.cpuFlags,
      ...manifest.commonFlags,
      ...manifest.commonDefines.map((d) => (d.startsWith('-D') ? d : `-D${d}`)),
      ...cmakeDefines,
      ...cmakeOptions,
      '-Ibuild/zephyr/include/generated',
      '-Ibuild/zephyr/include/generated/zephyr',
      ...cmakeIncludes.flatMap((d) => ['-I', d]),
      ...manifest.includeDirs.flatMap((d) => ['-I', normalizePosixPath(d)]),
      '-include',
      BUILD_OUTPUT_PATHS.autoconfH,
    ];

    const effectiveOptLevel: CompilerOptLevel =
      project.optLevel && project.optLevel !== 'default' ? project.optLevel : 'default';
    const effectiveOptAll = Boolean(project.optAll) && effectiveOptLevel !== 'default';
    const configHash =
      effectiveOptLevel === 'default'
        ? cfgRes.fingerprint
        : await sha256Hex([
            cfgRes.fingerprint,
            `optLevel=${effectiveOptLevel}`,
            `optAll=${effectiveOptAll ? '1' : '0'}`,
          ]);
    if (effectiveOptAll) {
      log(
        `[opt-all] 已启用全源码优化重编 (-${effectiveOptLevel})：将连同底层 Zephyr / HAL / Mambo 驱动一起编译并写入本地 IndexedDB 缓存（首次约需 1.5~2.5 分钟，后续修改应用代码仍可秒级增量构建）。`
      );
    }
    const enabledUnits: Array<{
      srcPath: string;
      objPath: string;
      flags: string[];
      priority: number;
      tier: 'tier2-sdk' | 'user' | 'override';
    }> = [];

    for (const unit of manifest.sources) {
      if (!isRuleEnabled(unit, cfgRes.kconfigValues)) continue;
      const srcPath = normalizePosixPath(unit.path);
      const objPath = `build/obj/${srcPath}.o`;
      const isOverride = overrideSet.has(srcPath);
      const flags = [
        ...commonFlags,
        ...(unit.extraDefines ?? []).map((d) => (d.startsWith('-D') ? d : `-D${d}`)),
        ...(unit.extraIncludes ?? []).flatMap((d) => ['-I', normalizePosixPath(d)]),
        ...(unit.extraFlags ?? []),
      ];
      enabledUnits.push({
        srcPath,
        objPath,
        flags,
        priority: isOverride ? 0 : 2,
        tier: isOverride ? 'override' : unit.tier ?? 'tier2-sdk',
      });
    }

    const cmakeSources = (project.cmakeResult?.sources ?? [])
      .map(normalizePosixPath)
      .filter((p) => /\.(c|cpp|cc|cxx|S|s)$/.test(p));
    const appFallbackSources = Object.keys(project.appFiles)
      .map(normalizePosixPath)
      .filter((p) => p.startsWith('src/') && (p.endsWith('.c') || p.endsWith('.cpp')))
      .sort();
    const userSourceSet = cmakeSources.length > 0 ? cmakeSources : appFallbackSources;

    for (const srcPath of userSourceSet) {
      if (enabledUnits.some((u) => u.srcPath === srcPath)) continue;
      if (!workspace[srcPath]) continue;
      enabledUnits.push({
        srcPath,
        objPath: `build/obj/${srcPath}.o`,
        flags: [...commonFlags],
        priority: 1,
        tier: 'user',
      });
    }

    // 为用户源码统一应用默认 -g（0 字节 Flash 增量）、按需 debug: true (-Og) 及显式 optLevel 覆盖；
    // 当启用 optAll 且 optLevel 非 default 时，连同底层 tier2-sdk 与 override 单元一并按 optLevel 重编
    for (const u of enabledUnits) {
      if (u.tier === 'user') {
        u.flags = applyUserDebugFlags(u.flags, Boolean(project.debug));
        u.flags = applyUserOptLevelFlag(u.flags, effectiveOptLevel);
      } else if (u.tier === 'override' && effectiveOptLevel !== 'default') {
        u.flags = applyUserOptLevelFlag(u.flags, effectiveOptLevel);
      } else if (effectiveOptAll && u.tier === 'tier2-sdk') {
        u.flags = applyUserOptLevelFlag(u.flags, effectiveOptLevel);
      }
    }

    // 确定性排序：用户/覆写 .o 排在前，确保链接时优先级高于静态库
    enabledUnits.sort((a, b) => a.priority - b.priority || a.srcPath.localeCompare(b.srcPath));

    for (const u of enabledUnits) {
      compileCommands.push({
        directory: this.workspaceRoot,
        file: u.srcPath,
        arguments: ['clang', ...u.flags, '-c', u.srcPath, '-o', u.objPath],
      });
    }
    buildOutputs[BUILD_OUTPUT_PATHS.compileCommands] = toBytes(JSON.stringify(compileCommands, null, 2));

    // 预处理 linker.cmd（剥离 ALIGN_WITH_INPUT，保留 picolibc/libc.a）
    const linkerPath = normalizePosixPath(manifest.linkerScriptPath);
    const cleanedLinkerPath = BUILD_OUTPUT_PATHS.linkerCleanedCmd;
    if (workspace[linkerPath]) {
      const cleaned = preprocessLinkerScript(toText(workspace[linkerPath]));
      workspace[cleanedLinkerPath] = toBytes(cleaned);
      buildOutputs[cleanedLinkerPath] = workspace[cleanedLinkerPath];
    }

    const plannedLldArgs = [
      '-T',
      workspace[cleanedLinkerPath] ? cleanedLinkerPath : linkerPath,
      ...enabledUnits.map((u) => u.objPath),
      '--start-group',
      ...manifest.tier1Archives.map(normalizePosixPath),
      '--end-group',
      ...(manifest.linkerFlags ?? ['--gc-sections']),
      `-Map=${BUILD_OUTPUT_PATHS.zephyrMap}`,
      '-o',
      BUILD_OUTPUT_PATHS.zephyrElf,
    ];
    stageTimesMs.plan = Number((performance.now() - tPlan).toFixed(2));

    const writeTrace = (extra: Record<string, unknown>) => {
      const trace = {
        schemaVersion: 1,
        board: project.board,
        appRootPath: project.appRootPath ?? '',
        externalRepoInfo: project.externalRepoInfo ?? null,
        dryRun: Boolean(project.dryRun),
        debug: Boolean(project.debug),
        optLevel: effectiveOptLevel,
        optAll: effectiveOptAll,
        verbose: Boolean(project.verbose),
        pristine: Boolean(project.pristine),
        configFingerprint: configHash,
        configMode: cfgRes.fastPathHit
          ? 'fast-path-cache'
          : cfgRes.deterministicMerge
            ? 'deterministic-merge'
            : 'pyodide',
        effectiveConcurrency,
        degradedSingleWorker,
        overrides: Array.from(overrideSet).sort(),
        cmake: project.cmakeResult
          ? {
              sources: project.cmakeResult.sources,
              includeDirs: project.cmakeResult.includeDirs,
              defines: project.cmakeResult.defines,
              compileOptions: project.cmakeResult.compileOptions,
              subdirectories: project.cmakeResult.subdirectories,
              includedFiles: project.cmakeResult.includedFiles,
            }
          : null,
        unitCount: enabledUnits.length,
        userUnitCount: enabledUnits.filter((u) => u.tier === 'user').length,
        sdkUnitCount: enabledUnits.filter((u) => u.tier === 'tier2-sdk').length,
        linkerCommand: ['ld.lld', ...plannedLldArgs],
        stageTimesMs,
        ...extra,
      };
      buildOutputs[BUILD_OUTPUT_PATHS.westTrace] = toBytes(JSON.stringify(trace, null, 2));
      buildOutputs[BUILD_OUTPUT_PATHS.buildLog] = toBytes(logs.join('\n') + '\n');
    };

    if (project.dryRun) {
      log(`[dry-run] 编译单元总数: ${enabledUnits.length} (用户=${enabledUnits.filter((u) => u.tier === 'user').length}, SDK=${enabledUnits.filter((u) => u.tier === 'tier2-sdk').length}, 覆写=${overrideSet.size})`);
      if (project.cmakeResult) {
        log(`[dry-run] CMake 展开子目录: ${project.cmakeResult.subdirectories.join(', ') || '(无)'}`);
        log(`[dry-run] CMake 展开头文件目录: ${cmakeIncludes.join(', ') || '(无)'}`);
        log(`[dry-run] CMake 宏定义: ${cmakeDefines.join(' ') || '(无)'}`);
      }
      for (let i = 0; i < enabledUnits.length; i++) {
        const u = enabledUnits[i];
        log(`  [${i + 1}/${enabledUnits.length}] [${u.tier}] ${u.srcPath} -> ${u.objPath}`);
      }
      log(`[dry-run] 链接命令: ld.lld ${plannedLldArgs.join(' ')}`);
      writeTrace({ compiledCount: 0, cachedCount: 0, success: true });
      return {
        success: true,
        board: project.board,
        effectiveConcurrency,
        degradedSingleWorker,
        compiledCount: 0,
        cachedCount: 0,
        usedPyodide: cfgRes.usedPyodide,
        compileCommands,
        buildOutputs,
        diagnostics,
        logs,
        durationMs: Number((performance.now() - startMs).toFixed(2)),
      };
    }

    const tCompile = performance.now();
    let compiledCount = 0;
    let cachedCount = 0;
    let stepCursor = 0;
    const totalUnits = enabledUnits.length;
    const objectPaths: string[] = [];
    const failedMessages: Array<{ file: string; hasParsedError: boolean; message: string }> = [];

    await runWithConcurrency(enabledUnits, effectiveConcurrency, async (job) => {
      const idx = ++stepCursor;
      const srcBytes = workspace[job.srcPath];
      if (!srcBytes) {
        failedMessages.push({
          file: job.srcPath,
          hasParsedError: false,
          message: `找不到源文件: ${job.srcPath}`,
        });
        return;
      }
      const cacheKey = await sha256Hex([job.srcPath, srcBytes, job.flags.join('\0'), configHash]);
      let cachedObj = await this.objectCache.get(cacheKey);
      let cacheSource = 'sha256';
      if (!cachedObj && !effectiveOptAll && job.tier === 'tier2-sdk' && !overrideSet.has(job.srcPath)) {
        cachedObj = await this.objectCache.get(`prewarm:${job.srcPath}`);
        cacheSource = 'prewarm';
      }
      if (cachedObj && !isValidArmElfObject(cachedObj)) {
        cachedObj = null;
      }
      if (cachedObj) {
        workspace[job.objPath] = cachedObj;
        objectPaths.push(job.objPath);
        cachedCount++;
        if (project.verbose) {
          log(`[${idx}/${totalUnits}] [CACHE HIT:${cacheSource}] ${job.srcPath}`);
        }
        return;
      }
      const isAsm = /\.(S|s)$/.test(job.srcPath);
      const clangArgs = [...job.flags, ...(isAsm ? ['-x', 'assembler-with-cpp'] : []), '-c', job.srcPath, '-o', job.objPath];
      if (project.verbose) {
        log(`[${idx}/${totalUnits}] [WASI CLANG] clang ${clangArgs.join(' ')}`);
      }
      const res = await this.toolchain.runClang(clangArgs, workspace);
      const parsedUnitDiags = res.stderr ? parseCompilerDiagnostics(res.stderr, 'compile') : [];
      if (parsedUnitDiags.length > 0) {
        diagnostics.push(...parsedUnitDiags);
      }
      if (res.stderr && (res.exitCode !== 0 || project.verbose || parsedUnitDiags.some((d) => d.severity === 'error'))) {
        const rawLines = res.stderr.trimEnd().split(/\r?\n/);
        const maxLines = 80;
        const snippet =
          rawLines.length > maxLines
            ? `${rawLines.slice(0, maxLines).join('\n')}\n... (已省略其余 ${rawLines.length - maxLines} 行，详见完整构建日志)`
            : rawLines.join('\n');
        log(`[CLANG ${res.exitCode !== 0 ? 'ERROR' : 'DIAG'} ${job.srcPath}]\n${snippet}`);
      }
      if (res.exitCode !== 0 || !res.files[job.objPath]) {
        const hasUnitError = parsedUnitDiags.some((d) => d.severity === 'error');
        const detail = !hasUnitError && res.stderr ? `: ${res.stderr.trim().slice(0, 400)}` : '';
        failedMessages.push({
          file: job.srcPath,
          hasParsedError: hasUnitError,
          message: `编译失败: ${job.srcPath} (exit=${res.exitCode})${detail}`,
        });
        return;
      }
      const objBytes = res.files[job.objPath];
      workspace[job.objPath] = objBytes;
      objectPaths.push(job.objPath);
      compiledCount++;
      await this.objectCache.set(cacheKey, objBytes);
    });
    stageTimesMs.compile = Number((performance.now() - tCompile).toFixed(2));

    if (failedMessages.length > 0) {
      for (const fail of failedMessages) {
        if (!fail.hasParsedError) {
          diagnostics.push({
            stage: 'compile',
            file: fail.file,
            line: 1,
            column: 1,
            severity: 'error',
            message: fail.message,
          });
        }
      }
      writeTrace({ compiledCount, cachedCount, success: false, failedMessages: failedMessages.map((f) => f.message) });
      return {
        success: false,
        board: project.board,
        effectiveConcurrency,
        degradedSingleWorker,
        compiledCount,
        cachedCount,
        usedPyodide: cfgRes.usedPyodide,
        compileCommands,
        buildOutputs,
        diagnostics,
        logs,
        durationMs: Number((performance.now() - startMs).toFixed(2)),
      };
    }

    // 阶段 3：链接（输出 zephyr.elf 与 zephyr.map）
    const tLink = performance.now();
    const orderedObjects = enabledUnits
      .map((u) => u.objPath)
      .filter((p) => objectPaths.includes(p));

    const lldArgs = [
      '-T',
      workspace[cleanedLinkerPath] ? cleanedLinkerPath : linkerPath,
      ...orderedObjects,
      '--start-group',
      ...manifest.tier1Archives.map(normalizePosixPath),
      '--end-group',
      ...(manifest.linkerFlags ?? ['--gc-sections']),
      ...(manifest.linkerFlags?.some((f) => f.startsWith('-Map=')) ? [] : [`-Map=${BUILD_OUTPUT_PATHS.zephyrMap}`]),
      '-o',
      BUILD_OUTPUT_PATHS.zephyrElf,
    ];
    if (project.verbose) {
      log(`[LINK] ld.lld ${lldArgs.join(' ')}`);
    }
    const linkRes = await this.toolchain.runLld(lldArgs, workspace);
    stageTimesMs.link = Number((performance.now() - tLink).toFixed(2));
    if (linkRes.stderr) {
      log(`[LINK stderr]\n${linkRes.stderr.trim()}`);
      diagnostics.push(...parseCompilerDiagnostics(linkRes.stderr, 'link'));
    }
    if (linkRes.files[BUILD_OUTPUT_PATHS.zephyrMap]) {
      buildOutputs[BUILD_OUTPUT_PATHS.zephyrMap] = linkRes.files[BUILD_OUTPUT_PATHS.zephyrMap];
    }
    const elfBytes = linkRes.files[BUILD_OUTPUT_PATHS.zephyrElf];
    if (linkRes.exitCode !== 0 || !elfBytes) {
      if (!diagnostics.some((d) => d.stage === 'link' && d.severity === 'error')) {
        diagnostics.push({
          stage: 'link',
          file: BUILD_OUTPUT_PATHS.zephyrElf,
          line: 1,
          column: 1,
          severity: 'error',
          message: (linkRes.stderr || `ld.lld exited with code ${linkRes.exitCode}`).slice(0, 1000),
        });
      }
      writeTrace({ compiledCount, cachedCount, success: false, linkExitCode: linkRes.exitCode });
      return {
        success: false,
        board: project.board,
        effectiveConcurrency,
        degradedSingleWorker,
        compiledCount,
        cachedCount,
        usedPyodide: cfgRes.usedPyodide,
        compileCommands,
        buildOutputs,
        diagnostics,
        logs,
        durationMs: Number((performance.now() - startMs).toFixed(2)),
      };
    }
    workspace[BUILD_OUTPUT_PATHS.zephyrElf] = elfBytes;
    buildOutputs[BUILD_OUTPUT_PATHS.zephyrElf] = elfBytes;

    // 阶段 4：调用 llvm-objcopy 生成 .bin，并调用 llvm-size 解析 FLASH/RAM/CCM
    const tPost = performance.now();
    const objcopyArgs = ['-O', 'binary', BUILD_OUTPUT_PATHS.zephyrElf, BUILD_OUTPUT_PATHS.zephyrBin];
    if (project.verbose) log(`[OBJCOPY] llvm-objcopy ${objcopyArgs.join(' ')}`);
    const objcopyRes = await this.toolchain.runObjcopy(objcopyArgs, workspace);
    const binBytes = objcopyRes.files[BUILD_OUTPUT_PATHS.zephyrBin];
    if (objcopyRes.exitCode !== 0 || !binBytes) {
      diagnostics.push({
        stage: 'link',
        file: BUILD_OUTPUT_PATHS.zephyrBin,
        line: 1,
        column: 1,
        severity: 'error',
        message: objcopyRes.stderr || 'llvm-objcopy 生成 zephyr.bin 失败',
      });
      writeTrace({ compiledCount, cachedCount, success: false, objcopyExitCode: objcopyRes.exitCode });
      return {
        success: false,
        board: project.board,
        effectiveConcurrency,
        degradedSingleWorker,
        compiledCount,
        cachedCount,
        usedPyodide: cfgRes.usedPyodide,
        compileCommands,
        buildOutputs,
        diagnostics,
        logs,
        durationMs: Number((performance.now() - startMs).toFixed(2)),
      };
    }
    buildOutputs[BUILD_OUTPUT_PATHS.zephyrBin] = binBytes;

    const sizeArgs = ['-A', BUILD_OUTPUT_PATHS.zephyrElf];
    if (project.verbose) log(`[SIZE] llvm-size ${sizeArgs.join(' ')}`);
    const sizeRes = await this.toolchain.runSize(sizeArgs, workspace);
    const memoryUsage = parseLlvmSizeOutput(sizeRes.stdout || sizeRes.stderr, boardSpec);
    stageTimesMs.postProcess = Number((performance.now() - tPost).toFixed(2));

    // 阶段 5：静态安全校验 ELF / BIN 向量表
    const firmwareValidation = validateFirmwareImage(binBytes, elfBytes, boardSpec);
    for (const err of firmwareValidation.errors) {
      diagnostics.push({
        stage: 'verify',
        file: BUILD_OUTPUT_PATHS.zephyrBin,
        line: 1,
        column: 1,
        severity: 'error',
        message: err,
      });
    }
    for (const warn of firmwareValidation.warnings) {
      diagnostics.push({
        stage: 'verify',
        file: BUILD_OUTPUT_PATHS.zephyrBin,
        line: 1,
        column: 1,
        severity: 'warning',
        message: warn,
      });
    }

    log(
      `构建完成：编译 ${compiledCount} 个，缓存命中 ${cachedCount} 个；FLASH ${memoryUsage.flashUsedBytes}B / RAM ${memoryUsage.ramUsedBytes}B / CCM ${memoryUsage.ccmUsedBytes}B。`
    );
    writeTrace({ compiledCount, cachedCount, success: firmwareValidation.valid, memoryUsage });

    return {
      success: firmwareValidation.valid,
      board: project.board,
      effectiveConcurrency,
      degradedSingleWorker,
      compiledCount,
      cachedCount,
      usedPyodide: cfgRes.usedPyodide,
      memoryUsage,
      firmwareValidation,
      compileCommands,
      buildOutputs,
      diagnostics,
      logs,
      durationMs: Number((performance.now() - startMs).toFixed(2)),
    };
  }
}
