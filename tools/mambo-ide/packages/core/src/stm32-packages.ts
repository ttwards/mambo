// SPDX-License-Identifier: Apache-2.0
/**
 * STM32 官方物理封装引脚 / 焊球映射表（源自 ST CubeMX / embassy-rs stm32-data 官方数据）
 *
 * - STM32F407IGH6 / STM32F427IIH6: UFBGA176+25 (15x15 BGA 矩阵，176 信号/供电球 + 25 中央 GND 球 = 201 球，140 GPIO)
 * - STM32H723VGT6: LQFP100 (四边各 25 脚 = 100 脚，82 GPIO)
 */

import type { SupportedBoardId } from './types.ts';

export type PackageKind = 'BGA' | 'LQFP';
export type PackagePinKind = 'gpio' | 'power' | 'control';

export interface PackagePinSpec {
  /** 物理球位（如 A1 / M14）或 LQFP 脚号（如 1..100） */
  readonly pos: string;
  /** 芯片数据手册引脚名（如 PE3 / PH10 / PC2_C / VDD / NRST） */
  readonly name: string;
  /** 若为 GPIO，归一化引脚名（如 PC2_C -> PC2），非 GPIO 为 undefined */
  readonly gpio?: string;
  readonly kind: PackagePinKind;
}

export interface McuPackageSpec {
  readonly id: string;
  readonly displayName: string;
  readonly kind: PackageKind;
  readonly nominalPinCount: number;
  readonly totalPositions: number;
  readonly gpioCount: number;
  readonly rows?: readonly string[];
  readonly cols?: number;
  readonly pinsPerSide?: number;
  readonly pins: readonly PackagePinSpec[];
}

export interface Stm32PackageIndexLayout {
  readonly package: string;
  readonly pins: ReadonlyArray<readonly [string, string]>;
}

export interface Stm32PackageIndex {
  readonly schemaVersion?: number;
  readonly source?: string;
  readonly commit?: string;
  readonly layouts: readonly Stm32PackageIndexLayout[];
  readonly mcus: Record<string, number>;
}

function buildPinList(raw: readonly (readonly [string, string])[]): readonly PackagePinSpec[] {
  return raw.map(([pos, name]) => {
    const m = name.match(/^(P[A-K]\d{1,2})(?:_C|[-/].*)?$/i);
    const gpio = m ? m[1].toUpperCase() : undefined;
    const kind: PackagePinKind = gpio
      ? 'gpio'
      : /^(VDD|VSS|VDDA|VSSA|VREF|VBAT|VCAP|PDR_ON|BYPASS_REG|VDD33USB|VDD50USB|VDDLDO)/.test(name)
        ? 'power'
        : 'control';
    return { pos, name, gpio, kind };
  });
}

const UFBGA176_RAW: readonly (readonly [string, string])[] = [
  ['A1', 'PE3'], ['A2', 'PE2'], ['A3', 'PE1'], ['A4', 'PE0'], ['A5', 'PB8'], ['A6', 'PB5'], ['A7', 'PG14'], ['A8', 'PG13'],
  ['A9', 'PB4'], ['A10', 'PB3'], ['A11', 'PD7'], ['A12', 'PC12'], ['A13', 'PA15'], ['A14', 'PA14'], ['A15', 'PA13'], ['B1', 'PE4'],
  ['B2', 'PE5'], ['B3', 'PE6'], ['B4', 'PB9'], ['B5', 'PB7'], ['B6', 'PB6'], ['B7', 'PG15'], ['B8', 'PG12'], ['B9', 'PG11'],
  ['B10', 'PG10'], ['B11', 'PD6'], ['B12', 'PD0'], ['B13', 'PC11'], ['B14', 'PC10'], ['B15', 'PA12'], ['C1', 'VBAT'], ['C2', 'PI7'],
  ['C3', 'PI6'], ['C4', 'PI5'], ['C5', 'VDD'], ['C6', 'PDR_ON'], ['C7', 'VDD'], ['C8', 'VDD'], ['C9', 'VDD'], ['C10', 'PG9'],
  ['C11', 'PD5'], ['C12', 'PD1'], ['C13', 'PI3'], ['C14', 'PI2'], ['C15', 'PA11'], ['D1', 'PC13'], ['D2', 'PI8'], ['D3', 'PI9'],
  ['D4', 'PI4'], ['D5', 'VSS'], ['D6', 'BOOT0'], ['D7', 'VSS'], ['D8', 'VSS'], ['D9', 'VSS'], ['D10', 'PD4'], ['D11', 'PD3'],
  ['D12', 'PD2'], ['D13', 'PH15'], ['D14', 'PI1'], ['D15', 'PA10'], ['E1', 'PC14'], ['E2', 'PF0'], ['E3', 'PI10'], ['E4', 'PI11'],
  ['E12', 'PH13'], ['E13', 'PH14'], ['E14', 'PI0'], ['E15', 'PA9'], ['F1', 'PC15'], ['F2', 'VSS'], ['F3', 'VDD'], ['F4', 'PH2'],
  ['F6', 'VSS'], ['F7', 'VSS'], ['F8', 'VSS'], ['F9', 'VSS'], ['F10', 'VSS'], ['F12', 'VSS'], ['F13', 'VCAP_2'], ['F14', 'PC9'],
  ['F15', 'PA8'], ['G1', 'PH0'], ['G2', 'VSS'], ['G3', 'VDD'], ['G4', 'PH3'], ['G6', 'VSS'], ['G7', 'VSS'], ['G8', 'VSS'],
  ['G9', 'VSS'], ['G10', 'VSS'], ['G12', 'VSS'], ['G13', 'VDD'], ['G14', 'PC8'], ['G15', 'PC7'], ['H1', 'PH1'], ['H2', 'PF2'],
  ['H3', 'PF1'], ['H4', 'PH4'], ['H6', 'VSS'], ['H7', 'VSS'], ['H8', 'VSS'], ['H9', 'VSS'], ['H10', 'VSS'], ['H12', 'VSS'],
  ['H13', 'VDD'], ['H14', 'PG8'], ['H15', 'PC6'], ['J1', 'NRST'], ['J2', 'PF3'], ['J3', 'PF4'], ['J4', 'PH5'], ['J6', 'VSS'],
  ['J7', 'VSS'], ['J8', 'VSS'], ['J9', 'VSS'], ['J10', 'VSS'], ['J12', 'VDD'], ['J13', 'VDD'], ['J14', 'PG7'], ['J15', 'PG6'],
  ['K1', 'PF7'], ['K2', 'PF6'], ['K3', 'PF5'], ['K4', 'VDD'], ['K6', 'VSS'], ['K7', 'VSS'], ['K8', 'VSS'], ['K9', 'VSS'],
  ['K10', 'VSS'], ['K12', 'PH12'], ['K13', 'PG5'], ['K14', 'PG4'], ['K15', 'PG3'], ['L1', 'PF10'], ['L2', 'PF9'], ['L3', 'PF8'],
  ['L4', 'BYPASS_REG'], ['L12', 'PH11'], ['L13', 'PH10'], ['L14', 'PD15'], ['L15', 'PG2'], ['M1', 'VSSA'], ['M2', 'PC0'], ['M3', 'PC1'],
  ['M4', 'PC2'], ['M5', 'PC3'], ['M6', 'PB2'], ['M7', 'PG1'], ['M8', 'VSS'], ['M9', 'VSS'], ['M10', 'VCAP_1'], ['M11', 'PH6'],
  ['M12', 'PH8'], ['M13', 'PH9'], ['M14', 'PD14'], ['M15', 'PD13'], ['N1', 'VREF-'], ['N2', 'PA1'], ['N3', 'PA0'], ['N4', 'PA4'],
  ['N5', 'PC4'], ['N6', 'PF13'], ['N7', 'PG0'], ['N8', 'VDD'], ['N9', 'VDD'], ['N10', 'VDD'], ['N11', 'PE13'], ['N12', 'PH7'],
  ['N13', 'PD12'], ['N14', 'PD11'], ['N15', 'PD10'], ['P1', 'VREF+'], ['P2', 'PA2'], ['P3', 'PA6'], ['P4', 'PA5'], ['P5', 'PC5'],
  ['P6', 'PF12'], ['P7', 'PF15'], ['P8', 'PE8'], ['P9', 'PE9'], ['P10', 'PE11'], ['P11', 'PE14'], ['P12', 'PB12'], ['P13', 'PB13'],
  ['P14', 'PD9'], ['P15', 'PD8'], ['R1', 'VDDA'], ['R2', 'PA3'], ['R3', 'PA7'], ['R4', 'PB1'], ['R5', 'PB0'], ['R6', 'PF11'],
  ['R7', 'PF14'], ['R8', 'PE7'], ['R9', 'PE10'], ['R10', 'PE12'], ['R11', 'PE15'], ['R12', 'PB10'], ['R13', 'PB11'], ['R14', 'PB14'],
  ['R15', 'PB15'],
];

const LQFP100_RAW: readonly (readonly [string, string])[] = [
  ['1', 'PE2'], ['2', 'PE3'], ['3', 'PE4'], ['4', 'PE5'], ['5', 'PE6'], ['6', 'VBAT'], ['7', 'PC13'], ['8', 'PC14'],
  ['9', 'PC15'], ['10', 'VSS'], ['11', 'VDD'], ['12', 'PH0'], ['13', 'PH1'], ['14', 'NRST'], ['15', 'PC0'], ['16', 'PC1'],
  ['17', 'PC2_C'], ['18', 'PC3_C'], ['19', 'VSSA'], ['20', 'VREF+'], ['21', 'VDDA'], ['22', 'PA0'], ['23', 'PA1'], ['24', 'PA2'],
  ['25', 'PA3'], ['26', 'VSS'], ['27', 'VDD'], ['28', 'PA4'], ['29', 'PA5'], ['30', 'PA6'], ['31', 'PA7'], ['32', 'PC4'],
  ['33', 'PC5'], ['34', 'PB0'], ['35', 'PB1'], ['36', 'PB2'], ['37', 'PE7'], ['38', 'PE8'], ['39', 'PE9'], ['40', 'PE10'],
  ['41', 'PE11'], ['42', 'PE12'], ['43', 'PE13'], ['44', 'PE14'], ['45', 'PE15'], ['46', 'PB10'], ['47', 'PB11'], ['48', 'VCAP'],
  ['49', 'VSS'], ['50', 'VDD'], ['51', 'PB12'], ['52', 'PB13'], ['53', 'PB14'], ['54', 'PB15'], ['55', 'PD8'], ['56', 'PD9'],
  ['57', 'PD10'], ['58', 'PD11'], ['59', 'PD12'], ['60', 'PD13'], ['61', 'PD14'], ['62', 'PD15'], ['63', 'PC6'], ['64', 'PC7'],
  ['65', 'PC8'], ['66', 'PC9'], ['67', 'PA8'], ['68', 'PA9'], ['69', 'PA10'], ['70', 'PA11'], ['71', 'PA12'], ['72', 'PA13'],
  ['73', 'VCAP'], ['74', 'VSS'], ['75', 'VDD'], ['76', 'PA14'], ['77', 'PA15'], ['78', 'PC10'], ['79', 'PC11'], ['80', 'PC12'],
  ['81', 'PD0'], ['82', 'PD1'], ['83', 'PD2'], ['84', 'PD3'], ['85', 'PD4'], ['86', 'PD5'], ['87', 'PD6'], ['88', 'PD7'],
  ['89', 'PB3'], ['90', 'PB4'], ['91', 'PB5'], ['92', 'PB6'], ['93', 'PB7'], ['94', 'BOOT0'], ['95', 'PB8'], ['96', 'PB9'],
  ['97', 'PE0'], ['98', 'PE1'], ['99', 'VSS'], ['100', 'VDD'],
];

export const STM32_UFBGA176_PACKAGE: McuPackageSpec = {
  id: 'UFBGA176',
  displayName: 'UFBGA176+25',
  kind: 'BGA',
  nominalPinCount: 176,
  totalPositions: 201,
  gpioCount: 140,
  rows: ['A', 'B', 'C', 'D', 'E', 'F', 'G', 'H', 'J', 'K', 'L', 'M', 'N', 'P', 'R'],
  cols: 15,
  pins: buildPinList(UFBGA176_RAW),
};

export const STM32_LQFP100_PACKAGE: McuPackageSpec = {
  id: 'LQFP100',
  displayName: 'LQFP100',
  kind: 'LQFP',
  nominalPinCount: 100,
  totalPositions: 100,
  gpioCount: 82,
  pinsPerSide: 25,
  pins: buildPinList(LQFP100_RAW),
};

export const BOARD_MCU_PACKAGES: Record<SupportedBoardId, McuPackageSpec> = {
  robomaster_board_c: STM32_UFBGA176_PACKAGE,
  robomaster_board_a: STM32_UFBGA176_PACKAGE,
  dm_mc02: STM32_LQFP100_PACKAGE,
};

export function resolveMcuPackageForBoard(board: string): McuPackageSpec | undefined {
  return BOARD_MCU_PACKAGES[board as SupportedBoardId];
}

const JEDEC_BGA_ROW_ORDER = [
  'A', 'B', 'C', 'D', 'E', 'F', 'G', 'H', 'J', 'K', 'L', 'M', 'N', 'P', 'R', 'T', 'U', 'V', 'W', 'Y',
  'AA', 'AB', 'AC', 'AD', 'AE', 'AF',
];

function bgaRowRank(row: string): number {
  const idx = JEDEC_BGA_ROW_ORDER.indexOf(row);
  return idx >= 0 ? idx : 1000 + row.charCodeAt(0);
}

/** 将 ST 官方 RefName 模式（如 `STM32F407I(E-G)Hx` / `STM32H743V(G-I)Tx`）编译为匹配正则 */
export function matchStm32RefNamePattern(pattern: string, mcuName: string): boolean {
  const cleanMcu = mcuName.trim().toUpperCase().replace(/[^A-Z0-9]/g, '');
  if (!cleanMcu.startsWith('STM32')) return false;

  let regexStr = '^';
  let i = 0;
  const p = pattern.trim();
  while (i < p.length) {
    const ch = p[i];
    if (ch === '(') {
      const close = p.indexOf(')', i + 1);
      if (close > i) {
        const inner = p.slice(i + 1, close);
        const parts = inner.split('-').map((s) => s.replace(/[.*+?^${}()|[\]\\]/g, '\\$&'));
        regexStr += `(?:${parts.join('|')})`;
        i = close + 1;
        continue;
      }
    }
    if (ch === 'x') {
      regexStr += '[A-Z0-9]?';
    } else {
      regexStr += ch.toUpperCase().replace(/[.*+?^${}()|[\]\\]/g, '\\$&');
    }
    i++;
  }
  regexStr += '$';
  try {
    return new RegExp(regexStr, 'i').test(cleanMcu);
  } catch {
    return false;
  }
}

/** 从 ST 官方去重封装索引动态构造任意 STM32 芯片的 `McuPackageSpec` */
export function buildPackageSpecFromLayout(layout: Stm32PackageIndexLayout): McuPackageSpec | undefined {
  if (!layout || !Array.isArray(layout.pins) || layout.pins.length === 0) return undefined;
  const pkgUpper = layout.package.trim().toUpperCase();
  const isBga = /BGA|WLCSP|CSP/.test(pkgUpper) || layout.pins.some(([pos]) => /^[A-Z]+\d+$/.test(pos));
  const pins = buildPinList(layout.pins);
  const gpioCount = pins.filter((p) => Boolean(p.gpio)).length;
  const pinNumMatch = pkgUpper.match(/(\d+)/);
  const nominalPinCount = pinNumMatch ? Number.parseInt(pinNumMatch[1], 10) : pins.length;

  if (isBga) {
    const rowSet = new Set<string>();
    let maxCol = 0;
    for (const p of pins) {
      const m = p.pos.match(/^([A-Z]+)(\d+)$/i);
      if (!m) continue;
      rowSet.add(m[1].toUpperCase());
      maxCol = Math.max(maxCol, Number.parseInt(m[2], 10));
    }
    const rows = Array.from(rowSet).sort((a, b) => bgaRowRank(a) - bgaRowRank(b));
    const displayName =
      pins.length > nominalPinCount
        ? `${layout.package}+${pins.length - nominalPinCount}`
        : layout.package;
    return {
      id: layout.package,
      displayName,
      kind: 'BGA',
      nominalPinCount,
      totalPositions: pins.length,
      gpioCount,
      rows,
      cols: maxCol || rows.length,
      pins,
    };
  }

  // LQFP / UFQFPN / TSSOP 四边引脚排布（按数字脚号排序）
  const numericSorted = [...pins].sort((a, b) => Number(a.pos) - Number(b.pos));
  const pinsPerSide = Math.max(1, Math.ceil(numericSorted.length / 4));
  return {
    id: layout.package,
    displayName: layout.package,
    kind: 'LQFP',
    nominalPinCount,
    totalPositions: numericSorted.length,
    gpioCount,
    pinsPerSide,
    pins: numericSorted,
  };
}

/** 按 MCU 型号在全系列 ST 官方索引中精确查找封装定义（如 `STM32H743IIT6`, `STM32G474RET6`, `STM32F407IGH6`） */
export function lookupMcuPackageFromIndex(
  mcuName: string | undefined,
  index: Stm32PackageIndex | null | undefined
): McuPackageSpec | undefined {
  if (!mcuName || !index || !Array.isArray(index.layouts) || !index.mcus) return undefined;
  const trimmed = mcuName.trim();
  if (!trimmed) return undefined;

  // 1. 精确键命中
  if (Object.prototype.hasOwnProperty.call(index.mcus, trimmed)) {
    const layout = index.layouts[index.mcus[trimmed]];
    if (layout) return buildPackageSpecFromLayout(layout);
  }

  // 2. ST RefName 通配匹配
  for (const [pattern, layoutIdx] of Object.entries(index.mcus)) {
    if (matchStm32RefNamePattern(pattern, trimmed)) {
      const layout = index.layouts[layoutIdx];
      if (layout) return buildPackageSpecFromLayout(layout);
    }
  }
  return undefined;
}

/** 从 DTS 文本中尝试提取 STM32 型号（例如 `#include <st/f4/stm32f407...>` 或 `compatible = "st,stm32h743..."`） */
export function inferMcuFromDtsText(dtsText: string): string | undefined {
  const fullPart = dtsText.match(/\b(STM32[A-Z]\d[0-9A-Z]{2}[A-Z][0-9A-Z][A-Z][0-9A-Z])\b/i);
  if (fullPart) return fullPart[1].toUpperCase();
  const pinctrlInc = dtsText.match(/stm32([a-z]\d[0-9a-z]{2}[a-z])(?:\([a-z0-9-]+\)|[a-z0-9])([a-z])x-pinctrl\.dtsi/i);
  if (pinctrlInc) {
    return `STM32${pinctrlInc[1].toUpperCase()}G${pinctrlInc[2].toUpperCase()}6`;
  }
  return undefined;
}

/** 统一封装解析入口：优先查全系列官方索引 -> 内置主力板卡兜底 -> undefined（切回端口矩阵） */
export function resolveMcuPackage(
  board: string,
  mcuHint?: string,
  index?: Stm32PackageIndex | null
): McuPackageSpec | undefined {
  const fromIndex = lookupMcuPackageFromIndex(mcuHint, index);
  if (fromIndex) return fromIndex;
  const builtIn = resolveMcuPackageForBoard(board);
  if (builtIn) return builtIn;
  return undefined;
}

export function buildGpioToPackagePosMap(pkg: McuPackageSpec | undefined): Map<string, PackagePinSpec> {
  const map = new Map<string, PackagePinSpec>();
  if (!pkg) return map;
  for (const p of pkg.pins) {
    if (p.gpio) map.set(p.gpio.toUpperCase(), p);
  }
  return map;
}
