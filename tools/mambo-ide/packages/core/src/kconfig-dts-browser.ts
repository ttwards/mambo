// SPDX-License-Identifier: Apache-2.0
/**
 * Mambo Web IDE 浏览器端 Kconfig / DeviceTree 可视化 menuconfig 与热重生成引擎
 *
 * 零外部依赖，纯 TypeScript 实现：
 * 1. `parseKconfigCatalog`：解析 `.config`、`autoconf.h`、`prj.conf` 与工作区 `Kconfig*` 源文件，
 *    自动提取类型/默认值/依赖/select/help 帮助文档并按子系统分组，标注 App 覆写状态
 * 2. `applyKconfigEditsToPrjConf`：保留注释结构与 LF 换行，原地更新/追加/取消 `prj.conf` 配置项
 * 3. `buildPyodideConfigCodegenScript`：生成可在 Pyodide 中调用真实 Zephyr `kconfiglib` / `edtlib` 的 Python 脚本
 * 4. `createBrowserConfigCodegenRunner`：对接 `PyodideCodegenSchedulerOptions.runEdtlibAndKconfiglib`，
 *    优先跑通真实 Pyodide 引擎，失败时无缝降级为增强确定性合并（同步更新 `autoconf.h` 与 overlay `DT_N_NODELABEL_*` 宏），永不阻塞构建
 */

import { parseDeviceTree, type DtsNode } from './dts-pinout-analyzer.ts';
import {
  applyDeterministicConfigMerge,
  parseDotConfig,
  type ConfigCodegenArtifacts,
  type ConfigCodegenInput,
  type PyodideCodegenSchedulerOptions,
} from './pyodide-kconfig-dts.ts';
import type { CompilerDiagnostic, KconfigScalar, SupportedBoardId } from './types.ts';

// ==================== 公共类型定义 ====================

export type KconfigValueType = 'bool' | 'tristate' | 'int' | 'hex' | 'string';

export type KconfigGroupName =
  | 'ARES / Mambo'
  | 'Zephyr Kernel'
  | 'Drivers / CAN & Motor'
  | 'Tracing & Logging'
  | 'Networking & USB'
  | 'Other';

export interface KconfigSourceSymbolDef {
  /** 始终带 `CONFIG_` 前缀 */
  key: string;
  /** 原始 Kconfig 符号名（无 `CONFIG_` 前缀） */
  symbolName: string;
  isMenuConfig: boolean;
  type: KconfigValueType;
  prompt?: string;
  menuTitle?: string;
  defaultValue?: KconfigScalar;
  range?: [number, number];
  dependsOn: string[];
  selects: string[];
  implies: string[];
  help: string;
  sourceFile: string;
  line: number;
}

export interface KconfigCatalogItem {
  key: string;
  symbolName: string;
  type: KconfigValueType;
  prompt: string;
  category: KconfigGroupName;
  menuPath: string[];
  currentValue: KconfigScalar;
  baselineValue?: KconfigScalar;
  defaultValue?: KconfigScalar;
  overriddenByApp: boolean;
  appValue?: KconfigScalar;
  inAutoconfH: boolean;
  dependsOn: string[];
  selects: string[];
  help: string;
  sourceFile?: string;
  line?: number;
}

export interface KconfigCatalogGroup {
  name: KconfigGroupName;
  items: KconfigCatalogItem[];
  enabledCount: number;
  overriddenCount: number;
}

export interface KconfigCatalog {
  items: KconfigCatalogItem[];
  groups: KconfigCatalogGroup[];
  byKey: Record<string, KconfigCatalogItem>;
  stats: {
    total: number;
    enabledCount: number;
    overriddenCount: number;
    documentedCount: number;
  };
}

export interface ParseKconfigCatalogInput {
  dotConfigText: string;
  autoconfH?: string;
  kconfigSources?: Record<string, string>;
  appPrjConf?: string;
  /** 可选：SDK 默认板卡 `.config`，用于准确计算每个选项的基线值 */
  baselineDotConfigText?: string;
}

export type KconfigEditValue = string | boolean | number | null;

export interface PyodidePythonExecResult {
  stdout: string;
  stderr: string;
  exitCode: number;
}

export type PyodidePythonRunner = (code: string) => Promise<PyodidePythonExecResult>;

export interface PyodideCodegenScriptOptions {
  /** Pyodide 虚拟文件系统中的 Zephyr/SDK Python 根目录（默认 `/workspace/sdk/python`） */
  sdkPythonRoot?: string;
  /** 可选直接内嵌到脚本中的输入载荷（留空则脚本从 `MAMBO_CODEGEN_INPUT_JSON` 读取） */
  input?: ConfigCodegenInput;
}

export interface BrowserConfigCodegenResult {
  success: boolean;
  engine: 'pyodide-real' | 'deterministic-fallback';
  artifacts?: ConfigCodegenArtifacts;
  warnings: string[];
  diagnostics: CompilerDiagnostic[];
}

export interface BrowserConfigCodegenRunnerOptions {
  sdkPythonRoot?: string;
  /** 各板卡 SDK 基准产物（降级确定性合并时优先复用） */
  baselines?: Partial<Record<SupportedBoardId, ConfigCodegenArtifacts>>;
  /** 动态获取基准产物的回调 */
  getBaseline?: (board: SupportedBoardId) => ConfigCodegenArtifacts | undefined;
}

// ==================== 工具函数 ====================

const JSON_MARKER_BEGIN = '__MAMBO_CODEGEN_JSON_BEGIN__';
const JSON_MARKER_END = '__MAMBO_CODEGEN_JSON_END__';

function normalizeConfigKey(key: string): string {
  const trimmed = key.trim();
  return trimmed.startsWith('CONFIG_') ? trimmed : `CONFIG_${trimmed}`;
}

function stripConfigPrefix(key: string): string {
  return key.startsWith('CONFIG_') ? key.slice('CONFIG_'.length) : key;
}

function parseKconfigScalarToken(raw: string, typeHint?: KconfigValueType): KconfigScalar {
  const val = raw.trim();
  if (val === 'y' || val === 'true') return true;
  if (val === 'n' || val === 'false') return false;
  if (val.startsWith('"') && val.endsWith('"') && val.length >= 2) {
    return val.slice(1, -1).replace(/\\"/g, '"').replace(/\\\\/g, '\\');
  }
  if (typeHint === 'hex') {
    if (/^0x[0-9a-fA-F]+$/i.test(val)) return val.toLowerCase();
    if (/^\d+$/.test(val)) return `0x${Number.parseInt(val, 10).toString(16)}`;
    return val;
  }
  if (/^0x[0-9a-fA-F]+$/i.test(val)) {
    return typeHint === 'int' ? Number.parseInt(val, 16) : val.toLowerCase();
  }
  if (/^-?\d+$/.test(val)) {
    return Number.parseInt(val, 10);
  }
  return val;
}

function inferTypeFromValue(val: KconfigScalar): KconfigValueType {
  if (typeof val === 'boolean') return 'bool';
  if (typeof val === 'number') return 'int';
  if (/^0x[0-9a-fA-F]+$/i.test(val)) return 'hex';
  return 'string';
}

function classifyKconfigGroup(key: string, menuTitle?: string): KconfigGroupName {
  const upperKey = key.toUpperCase();
  const menuLower = (menuTitle ?? '').toLowerCase();

  // 1. 优先按明确的 CONFIG_* 子系统前缀分类
  if (
    upperKey.startsWith('CONFIG_ARES_') ||
    upperKey.startsWith('CONFIG_MAMBO_') ||
    upperKey.startsWith('CONFIG_CHASSIS_') ||
    upperKey.startsWith('CONFIG_GIMBAL_') ||
    upperKey.startsWith('CONFIG_SBUS') ||
    upperKey.startsWith('CONFIG_DJI_') ||
    upperKey.startsWith('CONFIG_DM_MOTOR') ||
    upperKey.startsWith('CONFIG_IMU_')
  ) {
    return 'ARES / Mambo';
  }

  if (
    upperKey.startsWith('CONFIG_LOG') ||
    upperKey.startsWith('CONFIG_PRINTK') ||
    upperKey.startsWith('CONFIG_CONSOLE') ||
    upperKey.startsWith('CONFIG_SHELL') ||
    upperKey.startsWith('CONFIG_TRACING') ||
    upperKey.startsWith('CONFIG_SEGGER_') ||
    upperKey.startsWith('CONFIG_RTT_') ||
    upperKey.startsWith('CONFIG_CBPRINTF') ||
    upperKey.startsWith('CONFIG_FAULT_DUMP') ||
    upperKey.startsWith('CONFIG_DEBUG') ||
    upperKey.startsWith('CONFIG_THREAD_ANALYZER')
  ) {
    return 'Tracing & Logging';
  }

  if (
    upperKey.startsWith('CONFIG_USB') ||
    upperKey.startsWith('CONFIG_CDC_') ||
    upperKey.startsWith('CONFIG_NET') ||
    upperKey.startsWith('CONFIG_BT') ||
    upperKey.startsWith('CONFIG_WIFI') ||
    upperKey.startsWith('CONFIG_ETH') ||
    upperKey.startsWith('CONFIG_MODBUS') ||
    upperKey.startsWith('CONFIG_MBEDTLS')
  ) {
    return 'Networking & USB';
  }

  if (
    upperKey.startsWith('CONFIG_CAN') ||
    upperKey.startsWith('CONFIG_MOTOR') ||
    upperKey.startsWith('CONFIG_SPI') ||
    upperKey.startsWith('CONFIG_I2C') ||
    upperKey.startsWith('CONFIG_UART') ||
    upperKey.startsWith('CONFIG_SERIAL') ||
    upperKey.startsWith('CONFIG_PWM') ||
    upperKey.startsWith('CONFIG_GPIO') ||
    upperKey.startsWith('CONFIG_DMA') ||
    upperKey.startsWith('CONFIG_SENSOR') ||
    upperKey.startsWith('CONFIG_ADC') ||
    upperKey.startsWith('CONFIG_DAC') ||
    upperKey.startsWith('CONFIG_FLASH') ||
    upperKey.startsWith('CONFIG_WATCHDOG') ||
    upperKey.startsWith('CONFIG_COUNTER') ||
    upperKey.startsWith('CONFIG_PINCTRL') ||
    upperKey.startsWith('CONFIG_CLOCK_CONTROL') ||
    upperKey.startsWith('CONFIG_BMI08') ||
    upperKey.startsWith('CONFIG_IST8310')
  ) {
    return 'Drivers / CAN & Motor';
  }

  if (
    upperKey.startsWith('CONFIG_MAIN_') ||
    upperKey.startsWith('CONFIG_HEAP_') ||
    upperKey.startsWith('CONFIG_ISR_') ||
    upperKey.startsWith('CONFIG_SYS_CLOCK_') ||
    upperKey.startsWith('CONFIG_SCHED_') ||
    upperKey.startsWith('CONFIG_THREAD_') ||
    upperKey.startsWith('CONFIG_TIMESLICING') ||
    upperKey.startsWith('CONFIG_NUM_PREEMPT_') ||
    upperKey.startsWith('CONFIG_NUM_COOP_') ||
    upperKey.startsWith('CONFIG_FPU') ||
    upperKey.startsWith('CONFIG_MPU') ||
    upperKey.startsWith('CONFIG_ASSERT') ||
    upperKey.startsWith('CONFIG_KERNEL') ||
    upperKey.startsWith('CONFIG_MULTITHREADING') ||
    upperKey.startsWith('CONFIG_BOOT_')
  ) {
    return 'Zephyr Kernel';
  }

  // 2. 前缀未命中时，按所在 Kconfig menu 标题归类
  if (menuLower.includes('driver') || menuLower.includes('motor') || menuLower.includes('can')) {
    return 'Drivers / CAN & Motor';
  }
  if (menuLower.includes('ares') || menuLower.includes('mambo')) {
    return 'ARES / Mambo';
  }
  if (menuLower.includes('logging') || menuLower.includes('tracing') || menuLower.includes('shell')) {
    return 'Tracing & Logging';
  }
  if (menuLower.includes('usb') || menuLower.includes('networking')) {
    return 'Networking & USB';
  }
  if (menuLower.includes('kernel')) {
    return 'Zephyr Kernel';
  }

  return 'Other';
}

// ==================== Kconfig 源文件解析器 ====================

function countIndent(line: string): number {
  let indent = 0;
  for (let i = 0; i < line.length; i++) {
    if (line[i] === ' ') indent += 1;
    else if (line[i] === '\t') indent += 8;
    else break;
  }
  return indent;
}

/** 解析单个或多个 Kconfig 源文件，提取 symbol 元数据、类型、默认值、依赖与 help 文档 */
export function parseKconfigSources(
  kconfigSources?: Record<string, string>
): Map<string, KconfigSourceSymbolDef> {
  const defs = new Map<string, KconfigSourceSymbolDef>();
  if (!kconfigSources) return defs;

  for (const [sourceFile, content] of Object.entries(kconfigSources)) {
    if (!content) continue;
    const lines = content.split(/\r?\n/);
    const menuStack: string[] = [];
    let current: KconfigSourceSymbolDef | null = null;
    let inHelp = false;
    let helpBaseIndent = -1;
    let helpLines: string[] = [];

    const flushHelp = (): void => {
      if (current && helpLines.length > 0) {
        const cleaned = helpLines.join('\n').trim();
        if (cleaned) {
          current.help = current.help ? `${current.help}\n${cleaned}` : cleaned;
        }
      }
      inHelp = false;
      helpBaseIndent = -1;
      helpLines = [];
    };

    const flushCurrent = (): void => {
      flushHelp();
      if (current) {
        const existing = defs.get(current.key);
        if (!existing || (!existing.prompt && current.prompt) || (!existing.help && current.help)) {
          defs.set(current.key, current);
        }
        current = null;
      }
    };

    for (let idx = 0; idx < lines.length; idx++) {
      const rawLine = lines[idx];
      const lineNum = idx + 1;
      const trimmed = rawLine.trim();

      if (inHelp) {
        if (!trimmed) {
          helpLines.push('');
          continue;
        }
        const ind = countIndent(rawLine);
        if (helpBaseIndent < 0) {
          if (ind === 0) {
            flushHelp();
          } else {
            helpBaseIndent = ind;
            helpLines.push(trimmed);
            continue;
          }
        } else if (ind >= helpBaseIndent) {
          helpLines.push(rawLine.slice(Math.min(rawLine.length, helpBaseIndent)).trimEnd());
          continue;
        } else {
          flushHelp();
        }
      }

      if (!trimmed || trimmed.startsWith('#')) continue;

      const menuMatch = trimmed.match(/^menu\s+"([^"]+)"/);
      if (menuMatch) {
        flushCurrent();
        menuStack.push(menuMatch[1]);
        continue;
      }
      if (trimmed === 'endmenu') {
        flushCurrent();
        menuStack.pop();
        continue;
      }

      const cfgMatch = trimmed.match(/^(config|menuconfig)\s+([A-Za-z0-9_]+)\b/);
      if (cfgMatch) {
        flushCurrent();
        const isMenuConfig = cfgMatch[1] === 'menuconfig';
        const symbolName = cfgMatch[2];
        const key = normalizeConfigKey(symbolName);
        current = {
          key,
          symbolName,
          isMenuConfig,
          type: 'bool',
          menuTitle: menuStack[menuStack.length - 1],
          dependsOn: [],
          selects: [],
          implies: [],
          help: '',
          sourceFile,
          line: lineNum,
        };
        continue;
      }

      // 遇到新的顶层块关键字（choice / endchoice / if / endif / source / rsource / comment）结束当前 config
      if (/^(?:choice|endchoice|if|endif|source|rsource|osource|orsource|comment)\b/.test(trimmed)) {
        if (countIndent(rawLine) === 0) {
          flushCurrent();
        }
        continue;
      }

      if (!current) continue;

      // 类型与提示：`bool "Enable foo"`, `int "Stack size"`, `hex`, `string "Name"`
      const typeMatch = trimmed.match(/^(bool|tristate|int|hex|string)(?:\s+"([^"]*)")?/);
      if (typeMatch) {
        current.type = typeMatch[1] as KconfigValueType;
        if (typeMatch[2]) {
          current.prompt = typeMatch[2];
        }
        continue;
      }

      const promptMatch = trimmed.match(/^prompt\s+"([^"]*)"/);
      if (promptMatch) {
        current.prompt = promptMatch[1];
        continue;
      }

      const defaultMatch = trimmed.match(/^default\s+(.+?)(?:\s+if\s+.+)?$/);
      if (defaultMatch && current.defaultValue === undefined) {
        current.defaultValue = parseKconfigScalarToken(defaultMatch[1], current.type);
        continue;
      }

      const rangeMatch = trimmed.match(/^range\s+(-?\d+|0x[0-9a-fA-F]+)\s+(-?\d+|0x[0-9a-fA-F]+)/);
      if (rangeMatch) {
        const minV = rangeMatch[1].startsWith('0x') ? Number.parseInt(rangeMatch[1], 16) : Number.parseInt(rangeMatch[1], 10);
        const maxV = rangeMatch[2].startsWith('0x') ? Number.parseInt(rangeMatch[2], 16) : Number.parseInt(rangeMatch[2], 10);
        if (Number.isFinite(minV) && Number.isFinite(maxV)) {
          current.range = [minV, maxV];
        }
        continue;
      }

      const dependsMatch = trimmed.match(/^depends\s+on\s+(.+)$/);
      if (dependsMatch) {
        current.dependsOn.push(dependsMatch[1].trim());
        continue;
      }

      const selectMatch = trimmed.match(/^select\s+([A-Za-z0-9_]+)/);
      if (selectMatch) {
        current.selects.push(normalizeConfigKey(selectMatch[1]));
        continue;
      }

      const implyMatch = trimmed.match(/^imply\s+([A-Za-z0-9_]+)/);
      if (implyMatch) {
        current.implies.push(normalizeConfigKey(implyMatch[1]));
        continue;
      }

      if (trimmed === 'help' || trimmed === '---help---') {
        inHelp = true;
        helpBaseIndent = -1;
        helpLines = [];
      }
    }

    flushCurrent();
  }

  return defs;
}

function parseAutoconfDefinedKeys(autoconfH?: string): Set<string> {
  const keys = new Set<string>();
  if (!autoconfH) return keys;
  const re = /^\s*#define\s+(CONFIG_[A-Z0-9_]+)\b/gm;
  let m: RegExpExecArray | null;
  while ((m = re.exec(autoconfH)) !== null) {
    keys.add(m[1]);
  }
  return keys;
}

/**
 * 解析 `.config`、`autoconf.h`、`prj.conf` 与 Kconfig 源码，构建供可视化 menuconfig 面板使用的完整目录
 */
export function parseKconfigCatalog(input: ParseKconfigCatalogInput): KconfigCatalog {
  const sourceDefs = parseKconfigSources(input.kconfigSources);
  const currentMap = parseDotConfig(input.dotConfigText);
  const appMap = input.appPrjConf ? parseDotConfig(input.appPrjConf) : {};
  const baselineMap = input.baselineDotConfigText ? parseDotConfig(input.baselineDotConfigText) : {};
  const autoconfKeys = parseAutoconfDefinedKeys(input.autoconfH);

  // 汇总全部出现过的 CONFIG_* 键
  const allKeys = new Set<string>([
    ...sourceDefs.keys(),
    ...Object.keys(currentMap),
    ...Object.keys(appMap),
  ]);

  const items: KconfigCatalogItem[] = [];
  const byKey: Record<string, KconfigCatalogItem> = {};

  for (const rawKey of allKeys) {
    const key = normalizeConfigKey(rawKey);
    const def = sourceDefs.get(key);
    const hasAppOverride = Object.prototype.hasOwnProperty.call(appMap, key);
    const appValue = hasAppOverride ? appMap[key] : undefined;

    // 决定当前值：优先 `.config`，其次 `prj.conf`，其次 Kconfig default，再否则 false
    let currentValue: KconfigScalar;
    if (Object.prototype.hasOwnProperty.call(currentMap, key)) {
      currentValue = currentMap[key];
    } else if (hasAppOverride && appValue !== undefined) {
      currentValue = appValue;
    } else if (def?.defaultValue !== undefined) {
      currentValue = def.defaultValue;
    } else {
      currentValue = false;
    }

    const type: KconfigValueType = def?.type ?? inferTypeFromValue(currentValue);
    // 若类型为 hex 但 parseDotConfig 解析成了 number，恢复规范十六进制字符串展示
    if (type === 'hex' && typeof currentValue === 'number') {
      currentValue = `0x${(currentValue >>> 0).toString(16)}`;
    }

    const baselineValue: KconfigScalar | undefined = Object.prototype.hasOwnProperty.call(baselineMap, key)
      ? baselineMap[key]
      : def?.defaultValue !== undefined
        ? def.defaultValue
        : !hasAppOverride
          ? currentValue
          : undefined;

    const category = classifyKconfigGroup(key, def?.menuTitle);
    const menuPath = def?.menuTitle ? [category, def.menuTitle] : [category];
    const prompt = def?.prompt || stripConfigPrefix(key).replace(/_/g, ' ');

    const item: KconfigCatalogItem = {
      key,
      symbolName: stripConfigPrefix(key),
      type,
      prompt,
      category,
      menuPath,
      currentValue,
      baselineValue,
      defaultValue: def?.defaultValue,
      overriddenByApp: hasAppOverride,
      appValue,
      inAutoconfH: autoconfKeys.has(key),
      dependsOn: def ? [...def.dependsOn] : [],
      selects: def ? [...def.selects] : [],
      help: def?.help ?? '',
      sourceFile: def?.sourceFile,
      line: def?.line,
    };

    items.push(item);
    byKey[key] = item;
  }

  // 排序：优先展示 App 覆写项与有文档项，同级按字母序
  items.sort((a, b) => a.key.localeCompare(b.key));

  const groupOrder: KconfigGroupName[] = [
    'ARES / Mambo',
    'Zephyr Kernel',
    'Drivers / CAN & Motor',
    'Tracing & Logging',
    'Networking & USB',
    'Other',
  ];

  const groups: KconfigCatalogGroup[] = [];
  for (const name of groupOrder) {
    const groupItems = items.filter((it) => it.category === name);
    if (groupItems.length === 0) continue;
    groups.push({
      name,
      items: groupItems,
      enabledCount: groupItems.filter((it) => it.currentValue === true || (typeof it.currentValue === 'number' && it.currentValue !== 0) || (typeof it.currentValue === 'string' && it.currentValue.length > 0)).length,
      overriddenCount: groupItems.filter((it) => it.overriddenByApp).length,
    });
  }

  return {
    items,
    groups,
    byKey,
    stats: {
      total: items.length,
      enabledCount: items.filter((it) => it.currentValue === true).length,
      overriddenCount: items.filter((it) => it.overriddenByApp).length,
      documentedCount: items.filter((it) => it.help.length > 0).length,
    },
  };
}

// ==================== prj.conf 优雅原地覆写 ====================

function formatPrjConfEntry(key: string, value: KconfigEditValue): string {
  if (value === null) {
    return `# ${key} is not set`;
  }
  if (typeof value === 'boolean') {
    return `${key}=${value ? 'y' : 'n'}`;
  }
  if (typeof value === 'number') {
    return `${key}=${Math.trunc(value)}`;
  }
  const trimmed = value.trim();
  if (trimmed === 'y' || trimmed === 'n' || /^0x[0-9a-fA-F]+$/i.test(trimmed)) {
    return `${key}=${trimmed}`;
  }
  if (trimmed.startsWith('"') && trimmed.endsWith('"') && trimmed.length >= 2) {
    return `${key}=${trimmed}`;
  }
  const escaped = value.replace(/\\/g, '\\\\').replace(/"/g, '\\"');
  return `${key}="${escaped}"`;
}

/**
 * 原地更新、追加或注释 `prj.conf` 中的 Kconfig 选项，完整保留原有注释结构与 LF 换行
 */
export function applyKconfigEditsToPrjConf(
  existingPrjConf: string,
  edits: Record<string, KconfigEditValue>
): string {
  const normalizedEdits = new Map<string, KconfigEditValue>();
  for (const [rawKey, val] of Object.entries(edits)) {
    if (!rawKey.trim()) continue;
    normalizedEdits.set(normalizeConfigKey(rawKey), val);
  }

  const normalizedSource = existingPrjConf.replace(/\r\n/g, '\n').replace(/\r/g, '\n');
  const rawLines = normalizedSource.length > 0 ? normalizedSource.split('\n') : [];
  // 去掉末尾拆分产生的多余空元素，便于追加时保持整洁
  while (rawLines.length > 0 && rawLines[rawLines.length - 1] === '') {
    rawLines.pop();
  }

  const handledKeys = new Set<string>();
  const outLines: string[] = [];

  for (const line of rawLines) {
    const trimmed = line.trim();
    const unsetMatch = trimmed.match(/^#\s*(CONFIG_[A-Z0-9_]+)\s+is not set$/);
    const assignMatch = !trimmed.startsWith('#') ? trimmed.match(/^(CONFIG_[A-Z0-9_]+)\s*=/) : null;
    const key = unsetMatch?.[1] ?? assignMatch?.[1];

    if (key && normalizedEdits.has(key)) {
      if (handledKeys.has(key)) {
        // 清理重复定义的旧行
        continue;
      }
      handledKeys.add(key);
      outLines.push(formatPrjConfEntry(key, normalizedEdits.get(key)!));
      continue;
    }

    outLines.push(line);
  }

  const appendedLines: string[] = [];
  for (const [key, val] of normalizedEdits.entries()) {
    if (handledKeys.has(key)) continue;
    // 对原本不在 prj.conf 中且编辑为 null 的项，无需追加冗余注释行
    if (val === null) continue;
    appendedLines.push(formatPrjConfEntry(key, val));
  }

  if (appendedLines.length > 0) {
    if (outLines.length > 0 && outLines[outLines.length - 1].trim() !== '') {
      outLines.push('');
    }
    outLines.push(...appendedLines);
  }

  if (outLines.length === 0) {
    return '';
  }
  return `${outLines.join('\n')}\n`;
}

// ==================== Pyodide 真·Kconfig/DTS 热重生成脚本 ====================

/**
 * 构建可在浏览器 Pyodide 中直接执行的标准 Python 脚本：
 * 尝试调用 `/workspace/sdk/python` 中的 Zephyr `kconfiglib` 与 `devicetree.edtlib` / `gen_defines.py`，
 * 将 `.config`、`autoconf.h`、`zephyr.dts`、`devicetree_generated.h` 以确定性 JSON 载荷输出。
 */
export function buildPyodideConfigCodegenScript(options: PyodideCodegenScriptOptions = {}): string {
  const sdkPythonRoot = options.sdkPythonRoot ?? '/workspace/sdk/python';
  const payloadJsonLiteral = options.input ? JSON.stringify(JSON.stringify(options.input)) : 'None';

  return `import json
import os
import sys
import tempfile
import traceback

MARKER_BEGIN = ${JSON.stringify(JSON_MARKER_BEGIN)}
MARKER_END = ${JSON.stringify(JSON_MARKER_END)}
SDK_PYTHON_ROOT = ${JSON.stringify(sdkPythonRoot)}
EMBEDDED_PAYLOAD_JSON = ${payloadJsonLiteral}


def _emit(payload):
    print(MARKER_BEGIN)
    print(json.dumps(payload, ensure_ascii=False, sort_keys=True))
    print(MARKER_END)


def _setup_sys_path(root):
    candidates = [
        root,
        os.path.join(root, "zephyr", "scripts", "kconfig"),
        os.path.join(root, "zephyr", "scripts", "dts"),
        os.path.join(root, "zephyr", "scripts", "dts", "python-devicetree", "src"),
    ]
    for p in candidates:
        if os.path.isdir(p) and p not in sys.path:
            sys.path.insert(0, p)


def _load_input():
    if EMBEDDED_PAYLOAD_JSON is not None:
        return json.loads(EMBEDDED_PAYLOAD_JSON)
    raw = os.environ.get("MAMBO_CODEGEN_INPUT_JSON", "")
    if not raw:
        raise RuntimeError("Missing MAMBO_CODEGEN_INPUT_JSON payload")
    return json.loads(raw)


def _run_kconfiglib(inp, workdir, warnings):
    import kconfiglib

    kconfig_entry = None
    for candidate in [
        "/workspace/Kconfig",
        "/workspace/mambo/Kconfig",
        os.path.join(SDK_PYTHON_ROOT, "zephyr", "Kconfig"),
        "/workspace/sdk/zephyr/Kconfig",
    ]:
        if os.path.isfile(candidate):
            kconfig_entry = candidate
            break
    if not kconfig_entry:
        raise FileNotFoundError("Kconfig root file not found in workspace/sdk")

    kconf = kconfiglib.Kconfig(kconfig_entry, warn=False)
    fragments = [
        ("board.defconfig", inp.get("boardDefconfig", "")),
        ("prj.conf", inp.get("prjConf", "")),
        ("extra.conf", inp.get("extraConf", "")),
    ]
    for fname, content in fragments:
        if not content or not content.strip():
            continue
        fpath = os.path.join(workdir, fname)
        with open(fpath, "w", encoding="utf-8") as fp:
            fp.write(content)
        kconf.load_config(fpath, replace=False)

    dot_config_path = os.path.join(workdir, ".config")
    autoconf_path = os.path.join(workdir, "autoconf.h")
    kconf.write_config(dot_config_path)
    kconf.write_autoconf(autoconf_path)

    with open(dot_config_path, "r", encoding="utf-8") as fp:
        dot_config = fp.read()
    with open(autoconf_path, "r", encoding="utf-8") as fp:
        autoconf_h = fp.read()
    return dot_config, autoconf_h


def _run_edtlib(inp, workdir, warnings):
    from devicetree import edtlib

    merged_dts_parts = [inp.get("boardDts", "")]
    overlay = inp.get("appOverlay", "")
    if overlay and overlay.strip():
        merged_dts_parts.append(overlay)
    merged_dts = "\\n\\n".join(p for p in merged_dts_parts if p)

    dts_path = os.path.join(workdir, "zephyr.dts")
    with open(dts_path, "w", encoding="utf-8") as fp:
        fp.write(merged_dts)

    bindings_dirs = [
        d
        for d in [
            "/workspace/dts/bindings",
            "/workspace/mambo/dts/bindings",
            os.path.join(SDK_PYTHON_ROOT, "zephyr", "dts", "bindings"),
            "/workspace/sdk/zephyr/dts/bindings",
        ]
        if os.path.isdir(d)
    ]
    if not bindings_dirs:
        raise FileNotFoundError("Zephyr devicetree YAML bindings directory not found")

    edt = edtlib.EDT(dts_path, bindings_dirs, warn_reg_unit_address_mismatch=False)
    gen_header_path = os.path.join(workdir, "devicetree_generated.h")

    try:
        import gen_defines

        old_argv = sys.argv[:]
        try:
            sys.argv = [
                "gen_defines.py",
                "--dts",
                dts_path,
                "--dtc-flags",
                "",
                "--bindings-dirs",
                *bindings_dirs,
                "--header-out",
                gen_header_path,
                "--dts-out",
                dts_path,
            ]
            gen_defines.main()
        finally:
            sys.argv = old_argv
        with open(dts_path, "r", encoding="utf-8") as fp:
            zephyr_dts = fp.read()
        with open(gen_header_path, "r", encoding="utf-8") as fp:
            dt_gen_h = fp.read()
        return zephyr_dts, dt_gen_h
    except Exception as exc:
        warnings.append(f"gen_defines.py unavailable ({exc}); generated minimal DT header from edtlib.EDT")
        lines = ["/* Generated by Mambo Pyodide edtlib */", "#pragma once"]
        for node in edt.nodes:
            for lbl in getattr(node, "labels", []):
                macro_lbl = lbl.replace("-", "_").replace(",", "_")
                lines.append(f"#define DT_N_NODELABEL_{macro_lbl}_EXISTS 1")
                if getattr(node, "status", "okay") == "okay":
                    lines.append(f"#define DT_N_NODELABEL_{macro_lbl}_STATUS_okay 1")
        return str(edt.dts_source) if hasattr(edt, "dts_source") else merged_dts, "\\n".join(lines) + "\\n"


def main():
    warnings = []
    try:
        _setup_sys_path(SDK_PYTHON_ROOT)
        inp = _load_input()
        with tempfile.TemporaryDirectory(prefix="mambo_cfg_") as workdir:
            dot_config, autoconf_h = _run_kconfiglib(inp, workdir, warnings)
            zephyr_dts, dt_gen_h = _run_edtlib(inp, workdir, warnings)
        _emit({
            "ok": True,
            "engine": "pyodide-real",
            "artifacts": {
                "zephyrDts": zephyr_dts,
                "devicetreeGeneratedH": dt_gen_h,
                "dotConfig": dot_config,
                "autoconfH": autoconf_h,
            },
            "warnings": warnings,
        })
    except Exception as exc:
        _emit({
            "ok": False,
            "engine": "pyodide-real",
            "error": str(exc),
            "traceback": traceback.format_exc(limit=4),
            "warnings": warnings,
        })


if __name__ == "__main__":
    main()
`;
}

// ==================== 增强确定性 Overlay 宏注入 ====================

function toDtIdent(raw: string): string {
  return raw.toLowerCase().replace(/[^a-z0-9_]/g, '_');
}

function collectOverlayMacroDefines(node: DtsNode, defines: Map<string, string>): void {
  const labels = [...node.labels];
  if (node.refTarget && !labels.includes(node.refTarget)) {
    labels.push(node.refTarget);
  }

  for (const label of labels) {
    const dtLabel = toDtIdent(label);
    const prefix = `DT_N_NODELABEL_${dtLabel}`;
    defines.set(`${prefix}_EXISTS`, '1');

    for (const [propName, prop] of node.properties.entries()) {
      const dtProp = toDtIdent(propName);

      if (propName === 'status' && prop.strings.length > 0) {
        const st = prop.strings[0].toLowerCase();
        if (st === 'okay' || st === 'ok') {
          defines.set(`${prefix}_STATUS_okay`, '1');
          defines.delete(`${prefix}_STATUS_disabled`);
        } else {
          defines.set(`${prefix}_STATUS_disabled`, '1');
          defines.delete(`${prefix}_STATUS_okay`);
        }
        continue;
      }

      if (prop.isBoolean) {
        defines.set(`${prefix}_P_${dtProp}`, '1');
        defines.set(`${prefix}_P_${dtProp}_EXISTS`, '1');
        continue;
      }

      if (prop.strings.length > 0) {
        const escaped = prop.strings[0].replace(/\\/g, '\\\\').replace(/"/g, '\\"');
        defines.set(`${prefix}_P_${dtProp}`, `"${escaped}"`);
        defines.set(`${prefix}_P_${dtProp}_EXISTS`, '1');
        continue;
      }

      if (prop.cellGroups.length > 0 && prop.cellGroups[0].length > 0) {
        const first = prop.cellGroups[0][0].trim().replace(/[uUlL]+$/, '');
        if (/^(?:0x[0-9a-fA-F]+|\d+)$/.test(first)) {
          defines.set(`${prefix}_P_${dtProp}`, first);
          defines.set(`${prefix}_P_${dtProp}_EXISTS`, '1');
        } else {
          const freqM = first.match(/^DT_FREQ_M\(\s*(\d+)\s*\)$/);
          const freqK = first.match(/^DT_FREQ_K\(\s*(\d+)\s*\)$/);
          if (freqM) {
            defines.set(`${prefix}_P_${dtProp}`, String(Number.parseInt(freqM[1], 10) * 1_000_000));
            defines.set(`${prefix}_P_${dtProp}_EXISTS`, '1');
          } else if (freqK) {
            defines.set(`${prefix}_P_${dtProp}`, String(Number.parseInt(freqK[1], 10) * 1_000));
            defines.set(`${prefix}_P_${dtProp}_EXISTS`, '1');
          }
        }
      }
    }
  }

  for (const child of node.children) {
    collectOverlayMacroDefines(child, defines);
  }
}

/**
 * 将 `app.overlay` 中新增/修改的节点标签与属性增量注入 `devicetree_generated.h`（原地替换已有宏，新增宏追加于安全保护区块）
 */
export function mergeOverlayMacrosIntoDevicetreeHeader(
  baseHeader: string,
  appOverlay?: string
): { header: string; injectedMacros: string[] } {
  if (!appOverlay || !appOverlay.trim()) {
    return { header: baseHeader, injectedMacros: [] };
  }

  const parsed = parseDeviceTree(appOverlay);
  const macroMap = new Map<string, string>();
  collectOverlayMacroDefines(parsed.root, macroMap);
  if (macroMap.size === 0) {
    return { header: baseHeader, injectedMacros: [] };
  }

  const lines = baseHeader ? baseHeader.replace(/\r\n/g, '\n').split('\n') : [];
  const replaced = new Set<string>();
  const nextLines = lines.map((raw) => {
    const m = raw.match(/^\s*#define\s+(DT_N_NODELABEL_[A-Za-z0-9_]+)\b/);
    if (m && macroMap.has(m[1])) {
      replaced.add(m[1]);
      return `#define ${m[1]} ${macroMap.get(m[1])!}`;
    }
    return raw;
  });

  const extraLines: string[] = [];
  for (const [macroName, macroVal] of macroMap.entries()) {
    if (replaced.has(macroName)) continue;
    extraLines.push(`#ifndef ${macroName}`);
    extraLines.push(`#define ${macroName} ${macroVal}`);
    extraLines.push('#endif');
  }

  if (extraLines.length > 0) {
    while (nextLines.length > 0 && nextLines[nextLines.length - 1] === '') {
      nextLines.pop();
    }
    nextLines.push('', '/* --- Mambo deterministic app.overlay DT macro delta --- */', ...extraLines);
  }

  return {
    header: `${nextLines.join('\n')}\n`,
    injectedMacros: Array.from(macroMap.keys()),
  };
}

// ==================== 浏览器端热重生成 Runner ====================

interface PyodideJsonPayload {
  ok: boolean;
  engine?: string;
  artifacts?: {
    zephyrDts: string;
    devicetreeGeneratedH: string;
    dotConfig: string;
    autoconfH: string;
  };
  error?: string;
  warnings?: string[];
}

function extractPyodideJsonPayload(stdout: string): PyodideJsonPayload | null {
  const startIdx = stdout.indexOf(JSON_MARKER_BEGIN);
  const endIdx = stdout.indexOf(JSON_MARKER_END);
  if (startIdx >= 0 && endIdx > startIdx) {
    const raw = stdout.slice(startIdx + JSON_MARKER_BEGIN.length, endIdx).trim();
    try {
      return JSON.parse(raw) as PyodideJsonPayload;
    } catch {
      return null;
    }
  }
  // 兜底：尝试直接解析整段 stdout 为 JSON
  const trimmed = stdout.trim();
  if (trimmed.startsWith('{') && trimmed.endsWith('}')) {
    try {
      return JSON.parse(trimmed) as PyodideJsonPayload;
    } catch {
      return null;
    }
  }
  return null;
}

function createEmptyBaseline(input: ConfigCodegenInput): ConfigCodegenArtifacts {
  return {
    zephyrDts: input.boardDts || '/dts-v1/;\n/ {};\n',
    devicetreeGeneratedH: '/* Mambo deterministic devicetree_generated.h */\n#pragma once\n',
    dotConfig: '',
    autoconfH: '/* Mambo deterministic autoconf.h */\n',
    kconfigValues: {},
  };
}

/**
 * 封装浏览器端 Pyodide Kconfig/DTS 热重生成执行器，可直接作为
 * `PyodideCodegenSchedulerOptions.runEdtlibAndKconfiglib` 注入调度器。
 *
 * - 当 Pyodide 跑通真实 `kconfiglib`/`edtlib` 时返回 `engine: 'pyodide-real'`；
 * - 当上游 Kconfig/binding 缺失或 Python 运行异常时，自动安全降级为增强确定性合并
 *   （同步更新 `autoconf.h` 并从 `.overlay` 增量注入 `DT_N_NODELABEL_*` 宏到 `devicetree_generated.h`），
 *   并在 `warnings` / `diagnostics` 中透明说明，永不阻塞构建。
 */
export function createBrowserConfigCodegenRunner(
  runPython: PyodidePythonRunner,
  options: BrowserConfigCodegenRunnerOptions = {}
): NonNullable<PyodideCodegenSchedulerOptions['runEdtlibAndKconfiglib']> &
  ((input: ConfigCodegenInput, fingerprint: string) => Promise<BrowserConfigCodegenResult>) {
  return async (input: ConfigCodegenInput, _fingerprint: string): Promise<BrowserConfigCodegenResult> => {
    const warnings: string[] = [];
    const diagnostics: CompilerDiagnostic[] = [];

    const script = buildPyodideConfigCodegenScript({
      sdkPythonRoot: options.sdkPythonRoot,
      input,
    });

    let pyFailureReason = '';
    try {
      const execRes = await runPython(script);
      const payload = extractPyodideJsonPayload(execRes.stdout);

      if (payload?.warnings && Array.isArray(payload.warnings)) {
        warnings.push(...payload.warnings);
      }

      if (execRes.exitCode === 0 && payload?.ok && payload.artifacts) {
        const { zephyrDts, devicetreeGeneratedH, dotConfig, autoconfH } = payload.artifacts;
        if (
          typeof dotConfig === 'string' &&
          typeof autoconfH === 'string' &&
          typeof zephyrDts === 'string' &&
          typeof devicetreeGeneratedH === 'string'
        ) {
          for (const w of warnings) {
            diagnostics.push({
              stage: 'devicetree',
              file: 'zephyr.dts',
              line: 1,
              column: 1,
              severity: 'warning',
              message: w,
            });
          }
          return {
            success: true,
            engine: 'pyodide-real',
            artifacts: {
              zephyrDts,
              devicetreeGeneratedH,
              dotConfig,
              autoconfH,
              kconfigValues: parseDotConfig(dotConfig),
            },
            warnings,
            diagnostics,
          };
        }
        pyFailureReason = 'Pyodide 返回产物字段不完整';
      } else {
        pyFailureReason =
          payload?.error ||
          execRes.stderr?.trim() ||
          `Pyodide 脚本退出码异常 (exitCode=${execRes.exitCode})`;
      }
    } catch (err) {
      pyFailureReason = err instanceof Error ? err.message : String(err);
    }

    // ==================== 安全降级：增强确定性合并 ====================
    const baseline =
      options.getBaseline?.(input.board) ??
      options.baselines?.[input.board] ??
      createEmptyBaseline(input);

    const merged = applyDeterministicConfigMerge(baseline, input);
    const dtMerge = mergeOverlayMacrosIntoDevicetreeHeader(
      merged.devicetreeGeneratedH,
      input.appOverlay
    );
    merged.devicetreeGeneratedH = dtMerge.header;

    const fallbackNotice = `Pyodide 真实 edtlib/kconfiglib 未就绪（${pyFailureReason}），已安全降级为增强确定性合并（已同步更新 .config / autoconf.h${
      dtMerge.injectedMacros.length > 0
        ? ` 及 ${dtMerge.injectedMacros.length} 项 overlay DT_N_NODELABEL_* 宏`
        : ''
    }），构建不阻塞。`;
    warnings.push(fallbackNotice);
    diagnostics.push({
      stage: input.appOverlay?.trim() ? 'devicetree' : 'kconfig',
      file: input.appOverlay?.trim() ? 'app.overlay' : 'prj.conf',
      line: 1,
      column: 1,
      severity: 'warning',
      message: fallbackNotice,
    });

    return {
      success: true,
      engine: 'deterministic-fallback',
      artifacts: merged,
      warnings,
      diagnostics,
    };
  };
}
