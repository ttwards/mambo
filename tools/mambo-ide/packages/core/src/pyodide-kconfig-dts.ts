// SPDX-License-Identifier: Apache-2.0
/**
 * DeviceTree / Kconfig 指纹计算与 Pyodide 懒加载调度器
 *
 * 策略：
 * 1. 基于 SHA-256 计算板卡 + DTS/overlay + defconfig + prj.conf 完整指纹；
 * 2. 若命中预置或上次生成的基准指纹，走快路径（<20ms）零开销复用 4 份生成文件：
 *    `zephyr.dts`, `devicetree_generated.h`, `.config`, `autoconf.h`；
 * 3. 若指纹变化，才按需懒加载同源 Pyodide Worker，调用 Zephyr 原版 `edtlib` 与 `kconfiglib` 重生成。
 */

import {
  sha256Hex,
  type CompilerDiagnostic,
  type KconfigMap,
  type SupportedBoardId,
} from './types.ts';

export interface ConfigCodegenInput {
  board: SupportedBoardId;
  /** 板卡基础 DTS 或预处理文本 */
  boardDts: string;
  /** 用户 app.overlay（可选） */
  appOverlay?: string;
  /** 板卡默认 defconfig */
  boardDefconfig: string;
  /** 用户 prj.conf */
  prjConf: string;
  /** 额外 conf 片段（可选） */
  extraConf?: string;
  /** 额外参与指纹的头文件或 bindings 摘要（可选） */
  extraFingerprintParts?: readonly string[];
}

export interface ConfigCodegenArtifacts {
  zephyrDts: string;
  devicetreeGeneratedH: string;
  dotConfig: string;
  autoconfH: string;
  kconfigValues: KconfigMap;
}

export interface ConfigCodegenResult extends ConfigCodegenArtifacts {
  success: boolean;
  fingerprint: string;
  fastPathHit: boolean;
  usedPyodide: boolean;
  deterministicMerge?: boolean;
  durationMs: number;
  diagnostics: CompilerDiagnostic[];
}

export interface PyodideWorkerRequest {
  type: 'codegen';
  requestId: string;
  input: ConfigCodegenInput;
  fingerprint: string;
}

export interface PyodideWorkerResponse {
  type: 'codegen-result';
  requestId: string;
  success: boolean;
  artifacts?: ConfigCodegenArtifacts;
  diagnostics?: CompilerDiagnostic[];
  error?: string;
}

export interface PyodideWorkerLike {
  postMessage(message: PyodideWorkerRequest): void;
  addEventListener(type: 'message', listener: (ev: { data: PyodideWorkerResponse }) => void): void;
  removeEventListener(type: 'message', listener: (ev: { data: PyodideWorkerResponse }) => void): void;
  terminate?(): void;
}

export interface PyodideCodegenSchedulerOptions {
  /** 同源 Pyodide Worker URL（仅在配置变更触发慢路径时才创建） */
  pyodideWorkerUrl?: string;
  /** 自定义 Worker 工厂（便于测试或 bundler `new Worker(new URL(...))`） */
  createWorker?: () => PyodideWorkerLike;
  /** 直接注入执行函数（便于 Node.js 测试或自定义后端） */
  runEdtlibAndKconfiglib?: (
    input: ConfigCodegenInput,
    fingerprint: string
  ) => Promise<{
    success: boolean;
    artifacts?: ConfigCodegenArtifacts;
    diagnostics?: CompilerDiagnostic[];
  }>;
  /** 预置基准生成产物（键为指纹或板卡默认指纹） */
  baselineCache?: Record<string, ConfigCodegenArtifacts>;
  /** Worker 单次调用超时（毫秒，默认 120000ms） */
  timeoutMs?: number;
}

/** 计算 DeviceTree 与 Kconfig 组合的确定性 SHA-256 指纹 */
export async function computeConfigFingerprint(input: ConfigCodegenInput): Promise<string> {
  const parts: string[] = [
    `board:${input.board}`,
    `dts:${input.boardDts}`,
    `overlay:${input.appOverlay ?? ''}`,
    `defconfig:${input.boardDefconfig}`,
    `prjconf:${input.prjConf}`,
    `extraconf:${input.extraConf ?? ''}`,
  ];
  if (input.extraFingerprintParts) {
    for (const extra of input.extraFingerprintParts) {
      parts.push(`extra:${extra}`);
    }
  }
  return sha256Hex(parts);
}

/** 从 `.config` 文本解析基础 Kconfig 键值表（y/n/数值/字符串） */
export function parseDotConfig(dotConfig: string): KconfigMap {
  const map: KconfigMap = {};
  for (const rawLine of dotConfig.split(/\r?\n/)) {
    const line = rawLine.trim();
    if (!line) continue;
    const unset = line.match(/^#\s*(CONFIG_[A-Z0-9_]+)\s+is not set$/);
    if (unset) {
      map[unset[1]] = false;
      continue;
    }
    if (line.startsWith('#')) continue;
    const eq = line.indexOf('=');
    if (eq <= 0) continue;
    const key = line.slice(0, eq).trim();
    const val = line.slice(eq + 1).trim();
    if (val === 'y') {
      map[key] = true;
    } else if (val === 'n') {
      map[key] = false;
    } else if (val.startsWith('"') && val.endsWith('"')) {
      map[key] = val.slice(1, -1);
    } else if (/^-?(?:0x[0-9a-fA-F]+|\d+)$/.test(val)) {
      map[key] = Number(val);
    } else {
      map[key] = val;
    }
  }
  return map;
}

/**
 * 确定性增量合并回退：
 * 在未注入外部 Pyodide Worker 时，基于 SDK 基准生成文件合并用户 prj.conf / extraConf 与 app.overlay / extraOverlay，
 * 更新 `.config`、`autoconf.h` 与 `zephyr.dts`，保证无网络或轻量浏览器下也能继续编译并透明检视变更。
 */
export function applyDeterministicConfigMerge(
  baseline: ConfigCodegenArtifacts,
  input: ConfigCodegenInput
): ConfigCodegenArtifacts {
  const confFragments = [input.boardDefconfig, input.prjConf, input.extraConf ?? ''].filter(Boolean);
  const overrides = new Map<string, string | false>();

  for (const fragment of confFragments) {
    for (const rawLine of fragment.split(/\r?\n/)) {
      const line = rawLine.trim();
      if (!line) continue;
      const unset = line.match(/^#\s*(CONFIG_[A-Z0-9_]+)\s+is not set$/);
      if (unset) {
        overrides.set(unset[1], false);
        continue;
      }
      if (line.startsWith('#')) continue;
      const eq = line.indexOf('=');
      if (eq <= 0) continue;
      const key = line.slice(0, eq).trim();
      const val = line.slice(eq + 1).trim();
      if (!key.startsWith('CONFIG_')) continue;
      if (val === 'n') {
        overrides.set(key, false);
      } else {
        overrides.set(key, val);
      }
    }
  }

  // 合并 .config
  const dotLines = baseline.dotConfig ? baseline.dotConfig.split(/\r?\n/) : [];
  const seenKeys = new Set<string>();
  const nextDotLines = dotLines.map((raw) => {
    const trimmed = raw.trim();
    const unset = trimmed.match(/^#\s*(CONFIG_[A-Z0-9_]+)\s+is not set$/);
    const kv = !trimmed.startsWith('#') ? trimmed.match(/^(CONFIG_[A-Z0-9_]+)=/) : null;
    const key = unset?.[1] ?? kv?.[1];
    if (!key || !overrides.has(key)) return raw;
    seenKeys.add(key);
    const val = overrides.get(key)!;
    return val === false ? `# ${key} is not set` : `${key}=${val}`;
  });
  for (const [key, val] of overrides.entries()) {
    if (seenKeys.has(key)) continue;
    nextDotLines.push(val === false ? `# ${key} is not set` : `${key}=${val}`);
  }
  const dotConfig = nextDotLines.join('\n').replace(/\n*$/, '\n');

  // 合并 autoconf.h
  const autoLines = baseline.autoconfH ? baseline.autoconfH.split(/\r?\n/) : [];
  const autoSeen = new Set<string>();
  const formatMacro = (key: string, val: string | false): string => {
    if (val === false) return `/* #undef ${key} */`;
    if (val === 'y') return `#define ${key} 1`;
    return `#define ${key} ${val}`;
  };
  const nextAutoLines = autoLines.map((raw) => {
    const mDef = raw.match(/^#define\s+(CONFIG_[A-Z0-9_]+)\b/);
    const mUndef = raw.match(/^\/\*\s*#undef\s+(CONFIG_[A-Z0-9_]+)\s*\*\//);
    const key = mDef?.[1] ?? mUndef?.[1];
    if (!key || !overrides.has(key)) return raw;
    autoSeen.add(key);
    return formatMacro(key, overrides.get(key)!);
  });
  for (const [key, val] of overrides.entries()) {
    if (autoSeen.has(key)) continue;
    nextAutoLines.push(formatMacro(key, val));
  }
  const autoconfH = nextAutoLines.join('\n').replace(/\n*$/, '\n');

  // 合并 zephyr.dts（保留基准完整 DTS，追加用户 overlay 片段以便检视）
  const overlays = [input.appOverlay ?? ''].filter((s) => s.trim().length > 0);
  const zephyrDts =
    overlays.length > 0
      ? `${baseline.zephyrDts.trimEnd()}\n\n/* --- merged app.overlay (deterministic fallback) --- */\n${overlays.join('\n\n')}\n`
      : baseline.zephyrDts;

  return {
    zephyrDts,
    devicetreeGeneratedH: baseline.devicetreeGeneratedH,
    dotConfig,
    autoconfH,
    kconfigValues: parseDotConfig(dotConfig),
  };
}

/**
 * 调度 Zephyr `edtlib` / `kconfiglib` 的快慢双路径引擎
 */
export class PyodideConfigScheduler {
  private readonly options: PyodideCodegenSchedulerOptions;
  private readonly cache = new Map<string, ConfigCodegenArtifacts>();
  private boardBaselines = new Map<string, ConfigCodegenArtifacts>();
  private worker: PyodideWorkerLike | null = null;
  private reqSeq = 0;

  constructor(options: PyodideCodegenSchedulerOptions = {}) {
    this.options = options;
    for (const [fp, artifacts] of Object.entries(options.baselineCache ?? {})) {
      this.cache.set(fp, artifacts);
    }
  }

  /** 注册或预热一份已知指纹的基准生成结果 */
  public seedBaseline(fingerprint: string, artifacts: ConfigCodegenArtifacts): void {
    this.cache.set(fingerprint, artifacts);
  }

  /** 注册某块板卡的 SDK 基准配置，供未配置 Pyodide Worker 时做确定性增量合并 */
  public seedBoardBaseline(board: SupportedBoardId, artifacts: ConfigCodegenArtifacts): void {
    this.boardBaselines.set(board, artifacts);
  }

  public hasPyodideLoaded(): boolean {
    return this.worker !== null;
  }

  public dispose(): void {
    this.worker?.terminate?.();
    this.worker = null;
  }

  private getOrCreateWorker(): PyodideWorkerLike {
    if (this.worker) return this.worker;
    if (this.options.createWorker) {
      this.worker = this.options.createWorker();
      return this.worker;
    }
    if (this.options.pyodideWorkerUrl && typeof Worker !== 'undefined') {
      this.worker = new Worker(this.options.pyodideWorkerUrl, { type: 'module' }) as unknown as PyodideWorkerLike;
      return this.worker;
    }
    throw new Error('配置已变更，但未配置同源 Pyodide Worker 或 runEdtlibAndKconfiglib 执行器');
  }

  private invokeWorker(input: ConfigCodegenInput, fingerprint: string): Promise<PyodideWorkerResponse> {
    const worker = this.getOrCreateWorker();
    const requestId = `cfg-${++this.reqSeq}`;
    const timeoutMs = this.options.timeoutMs ?? 120_000;

    return new Promise<PyodideWorkerResponse>((resolve, reject) => {
      const timer = setTimeout(() => {
        worker.removeEventListener('message', onMsg);
        reject(new Error(`Pyodide edtlib/kconfiglib 重生成超时 (${timeoutMs}ms)`));
      }, timeoutMs);

      const onMsg = (ev: { data: PyodideWorkerResponse }) => {
        const msg = ev.data;
        if (!msg || msg.type !== 'codegen-result' || msg.requestId !== requestId) return;
        clearTimeout(timer);
        worker.removeEventListener('message', onMsg);
        resolve(msg);
      };

      worker.addEventListener('message', onMsg);
      worker.postMessage({
        type: 'codegen',
        requestId,
        input,
        fingerprint,
      });
    });
  }

  /**
   * 执行配置生成：
   * - 指纹命中基准缓存：立即返回（快路径 `<20ms`，不启动 Pyodide）；
   * - 指纹未命中：懒加载同源 Pyodide Worker 运行 `edtlib` / `kconfiglib` 并写入缓存。
   */
  public async generate(input: ConfigCodegenInput): Promise<ConfigCodegenResult> {
    const startMs = performance.now();
    const fingerprint = await computeConfigFingerprint(input);

    const cached = this.cache.get(fingerprint);
    if (cached) {
      return {
        ...cached,
        success: true,
        fingerprint,
        fastPathHit: true,
        usedPyodide: false,
        durationMs: Number((performance.now() - startMs).toFixed(2)),
        diagnostics: [],
      };
    }

    if (this.options.runEdtlibAndKconfiglib) {
      const res = await this.options.runEdtlibAndKconfiglib(input, fingerprint);
      const diagnostics = res.diagnostics ?? [];
      if (!res.success || !res.artifacts) {
        return {
          success: false,
          fingerprint,
          fastPathHit: false,
          usedPyodide: true,
          durationMs: Number((performance.now() - startMs).toFixed(2)),
          zephyrDts: '',
          devicetreeGeneratedH: '',
          dotConfig: '',
          autoconfH: '',
          kconfigValues: {},
          diagnostics,
        };
      }
      this.cache.set(fingerprint, res.artifacts);
      return {
        ...res.artifacts,
        success: true,
        fingerprint,
        fastPathHit: false,
        usedPyodide: true,
        durationMs: Number((performance.now() - startMs).toFixed(2)),
        diagnostics,
      };
    }

    // 若未配置外部 Pyodide Worker 且存在板卡 SDK 基准，自动执行确定性增量合并（不阻断编译）
    if (!this.options.createWorker && !this.options.pyodideWorkerUrl) {
      const boardBase = this.boardBaselines.get(input.board);
      if (boardBase) {
        const merged = applyDeterministicConfigMerge(boardBase, input);
        this.cache.set(fingerprint, merged);
        return {
          ...merged,
          success: true,
          fingerprint,
          fastPathHit: false,
          usedPyodide: false,
          deterministicMerge: true,
          durationMs: Number((performance.now() - startMs).toFixed(2)),
          diagnostics: input.appOverlay?.trim()
            ? [
                {
                  stage: 'devicetree',
                  file: 'app.overlay',
                  line: 1,
                  column: 1,
                  severity: 'warning',
                  message:
                    '当前使用确定性增量合并回退；如新增了 Devicetree 节点/属性，请配置 Pyodide Worker 或运行 python3 调用 /sdk/python/zephyr/scripts/dts/gen_defines.py 重生成。',
                },
              ]
            : [],
        };
      }
    }

    const res = await this.invokeWorker(input, fingerprint);
    const diagnostics: CompilerDiagnostic[] = res.diagnostics ? [...res.diagnostics] : [];
    if (!res.success || !res.artifacts) {
      if (res.error && diagnostics.length === 0) {
        diagnostics.push({
          stage: 'kconfig',
          file: 'prj.conf',
          line: 1,
          column: 1,
          severity: 'error',
          message: res.error,
        });
      }
      return {
        success: false,
        fingerprint,
        fastPathHit: false,
        usedPyodide: true,
        durationMs: Number((performance.now() - startMs).toFixed(2)),
        zephyrDts: '',
        devicetreeGeneratedH: '',
        dotConfig: '',
        autoconfH: '',
        kconfigValues: {},
        diagnostics,
      };
    }

    this.cache.set(fingerprint, res.artifacts);
    return {
      ...res.artifacts,
      success: true,
      fingerprint,
      fastPathHit: false,
      usedPyodide: true,
      durationMs: Number((performance.now() - startMs).toFixed(2)),
      diagnostics,
    };
  }
}
