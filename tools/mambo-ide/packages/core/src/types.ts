// SPDX-License-Identifier: Apache-2.0
/**
 * @mambo/core 共享类型定义与跨平台工具（SHA-256 / 字节编码 / 板卡规格）
 * 零外部依赖，兼容 Browser WebWorker、VS Code Web Extension 与 Node.js 22+
 */

export type SupportedBoardId = 'robomaster_board_c' | 'dm_mc02' | 'robomaster_board_a';

export interface SramRegion {
  readonly name: string;
  readonly base: number;
  readonly sizeBytes: number;
}

export interface BoardSpec {
  readonly id: SupportedBoardId;
  readonly displayName: string;
  readonly mcu: string;
  readonly arch: 'cortex-m4' | 'cortex-m7';
  readonly family: 'stm32f4' | 'stm32h7';
  readonly targetTriple: string;
  readonly cpuFlags: readonly string[];
  /** DBGMCU_IDCODE 寄存器地址（F4: 0xE0042000，H7: 0x5C001000） */
  readonly dbgmcuIdcodeAddr: number;
  /** DBGMCU_IDCODE 低 12 位期望 DEV_ID */
  readonly expectedDevId: number;
  readonly flashBase: number;
  readonly flashSizeBytes: number;
  readonly sramBase: number;
  readonly sramSizeBytes: number;
  /** 可选 CCM/DTCM RAM 统计区间 */
  readonly ccmRamBase?: number;
  readonly ccmRamSizeBytes?: number;
  /** 允许 SWD 在线读写的合法 SRAM 区间（用于防越界硬拦截） */
  readonly validSramRegions: readonly SramRegion[];
  readonly defaultDtsPath: string;
  readonly defaultDefconfigPath: string;
}

export const BOARD_SPECS: Record<SupportedBoardId, BoardSpec> = {
  robomaster_board_c: {
    id: 'robomaster_board_c',
    displayName: 'DJI RoboMaster 开发板 C 型 (STM32F407IG)',
    mcu: 'STM32F407IGH6',
    arch: 'cortex-m4',
    family: 'stm32f4',
    targetTriple: 'thumbv7em-none-eabihf',
    cpuFlags: ['-mcpu=cortex-m4', '-mthumb', '-mfpu=fpv4-sp-d16', '-mfloat-abi=hard'],
    dbgmcuIdcodeAddr: 0xe0042000,
    expectedDevId: 0x413,
    flashBase: 0x08000000,
    flashSizeBytes: 1024 * 1024,
    sramBase: 0x20000000,
    sramSizeBytes: 128 * 1024,
    ccmRamBase: 0x10000000,
    ccmRamSizeBytes: 64 * 1024,
    validSramRegions: [
      { name: 'SRAM1+SRAM2', base: 0x20000000, sizeBytes: 128 * 1024 },
      { name: 'CCM', base: 0x10000000, sizeBytes: 64 * 1024 },
    ],
    defaultDtsPath: 'mambo/boards/dji/robomaster_board_c/robomaster_board_c.dts',
    defaultDefconfigPath: 'mambo/boards/dji/robomaster_board_c/robomaster_board_c_defconfig',
  },
  robomaster_board_a: {
    id: 'robomaster_board_a',
    displayName: 'DJI RoboMaster 开发板 A 型 (STM32F427II)',
    mcu: 'STM32F427IIH6',
    arch: 'cortex-m4',
    family: 'stm32f4',
    targetTriple: 'thumbv7em-none-eabihf',
    cpuFlags: ['-mcpu=cortex-m4', '-mthumb', '-mfpu=fpv4-sp-d16', '-mfloat-abi=hard'],
    dbgmcuIdcodeAddr: 0xe0042000,
    expectedDevId: 0x419,
    flashBase: 0x08000000,
    flashSizeBytes: 2048 * 1024,
    sramBase: 0x20000000,
    sramSizeBytes: 192 * 1024,
    ccmRamBase: 0x10000000,
    ccmRamSizeBytes: 64 * 1024,
    validSramRegions: [
      { name: 'SRAM1+SRAM2+SRAM3', base: 0x20000000, sizeBytes: 192 * 1024 },
      { name: 'CCM', base: 0x10000000, sizeBytes: 64 * 1024 },
    ],
    defaultDtsPath: 'mambo/boards/dji/robomaster_board_a/robomaster_board_a.dts',
    defaultDefconfigPath: 'mambo/boards/dji/robomaster_board_a/robomaster_board_a_defconfig',
  },
  dm_mc02: {
    id: 'dm_mc02',
    displayName: '达妙 DM-MC02 主控板 (STM32H723VG)',
    mcu: 'STM32H723VGT6',
    arch: 'cortex-m7',
    family: 'stm32h7',
    targetTriple: 'thumbv7em-none-eabihf',
    cpuFlags: ['-mcpu=cortex-m7', '-mthumb', '-mfpu=fpv5-d16', '-mfloat-abi=hard'],
    dbgmcuIdcodeAddr: 0x5c001000,
    expectedDevId: 0x483,
    flashBase: 0x08000000,
    flashSizeBytes: 1024 * 1024,
    sramBase: 0x24000000,
    sramSizeBytes: 320 * 1024,
    ccmRamBase: 0x20000000,
    ccmRamSizeBytes: 128 * 1024,
    validSramRegions: [
      { name: 'DTCM', base: 0x20000000, sizeBytes: 128 * 1024 },
      { name: 'AXISRAM', base: 0x24000000, sizeBytes: 320 * 1024 },
      { name: 'SRAM1+SRAM2', base: 0x30000000, sizeBytes: 32 * 1024 },
      { name: 'SRAM4', base: 0x38000000, sizeBytes: 16 * 1024 },
    ],
    defaultDtsPath: 'mambo/boards/damiao/dm_mc02/dm_mc02.dts',
    defaultDefconfigPath: 'mambo/boards/damiao/dm_mc02/dm_mc02_defconfig',
  },
};

/** 通用 STM32F4/H7 合法 SRAM 区间总表（用于跨板卡兜底校验） */
export const ALL_STM32_SRAM_REGIONS: readonly SramRegion[] = [
  { name: 'STM32F4 CCM', base: 0x10000000, sizeBytes: 64 * 1024 },
  { name: 'STM32F4 SRAM / STM32H7 DTCM', base: 0x20000000, sizeBytes: 192 * 1024 },
  { name: 'STM32H7 AXISRAM', base: 0x24000000, sizeBytes: 320 * 1024 },
  { name: 'STM32H7 SRAM1+SRAM2', base: 0x30000000, sizeBytes: 32 * 1024 },
  { name: 'STM32H7 SRAM4', base: 0x38000000, sizeBytes: 16 * 1024 },
];

export type DiagnosticSeverity = 'error' | 'warning' | 'info';

export interface CompilerDiagnosticNote {
  file: string;
  line: number;
  column: number;
  message: string;
}

export interface CompilerDiagnostic {
  stage: 'devicetree' | 'kconfig' | 'compile' | 'link' | 'verify';
  file: string;
  line: number;
  column: number;
  severity: DiagnosticSeverity;
  message: string;
  optionOrCode?: string;
  notes?: CompilerDiagnosticNote[];
}

export interface MemoryUsageSummary {
  flashUsedBytes: number;
  flashTotalBytes: number;
  flashPercent: number;
  ramUsedBytes: number;
  ramTotalBytes: number;
  ramPercent: number;
  ccmUsedBytes: number;
  ccmTotalBytes: number;
  ccmPercent: number;
}

export interface ElfGlobalSymbol {
  name: string;
  address: number;
  addressHex: string;
  size: number;
  section: string;
}

export interface CompileCommandEntry {
  directory: string;
  file: string;
  arguments: string[];
}

export interface ProbeCheckResult {
  connected: boolean;
  transport: 'webusb-stlink' | 'webhid-cmsis-dap';
  probeName: string;
  idcodeRaw?: number;
  devId?: number;
  matchedBoard?: boolean;
  detectedChipName?: string;
  tvcc?: number;
  message: string;
}

export interface FlashProgressEvent {
  phase:
    | 'connecting'
    | 'checking_id'
    | 'halting'
    | 'erasing'
    | 'programming'
    | 'verifying'
    | 'resetting'
    | 'done';
  percent: number;
  message: string;
}

export type KconfigScalar = string | boolean | number;
export type KconfigMap = Record<string, KconfigScalar>;

/** 虚拟文件系统树（供 WASI 运行时使用） */
export interface VirtualFileTree {
  [name: string]: Uint8Array | string | VirtualFileTree;
}

export const textEncoder = new TextEncoder();
export const textDecoder = new TextDecoder();

export function toBytes(content: string | Uint8Array): Uint8Array {
  return typeof content === 'string' ? textEncoder.encode(content) : content;
}

export function toText(content: string | Uint8Array): string {
  return typeof content === 'string' ? content : textDecoder.decode(content);
}

export function normalizePosixPath(path: string): string {
  return path.replace(/\\/g, '/').replace(/^\/+/, '').replace(/\/+/g, '/');
}

export function chipNameFromDevId(devId: number): string {
  switch (devId) {
    case 0x413:
      return 'STM32F405/407/415/417';
    case 0x419:
      return 'STM32F427/429/437/439';
    case 0x483:
      return 'STM32H723/725/730/733/735';
    case 0x450:
      return 'STM32H74x/75x';
    case 0x410:
      return 'STM32F103';
    case 0x431:
      return 'STM32F411';
    default:
      return `未知 STM32 (DEV_ID=0x${devId.toString(16)})`;
  }
}

/** 校验 [addr, addr + size) 是否完全落在允许的 SRAM 区间内 */
export function isAddressInSram(
  addr: number,
  size: number,
  regions: readonly SramRegion[] = ALL_STM32_SRAM_REGIONS
): boolean {
  const start = addr >>> 0;
  const end = start + (size >>> 0);
  if (size <= 0 || end < start) return false;
  return regions.some((r) => start >= r.base && end <= r.base + r.sizeBytes);
}

const SHA256_K = new Uint32Array([
  0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5,
  0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174,
  0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
  0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967,
  0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
  0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
  0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
  0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2,
]);

function pureJsSha256Hex(data: Uint8Array): string {
  const rotr = (v: number, n: number) => (v >>> n) | (v << (32 - n));
  const paddedLen = Math.ceil((data.byteLength + 9) / 64) * 64;
  const padded = new Uint8Array(paddedLen);
  padded.set(data);
  padded[data.byteLength] = 0x80;
  const dv = new DataView(padded.buffer);
  const bitLen = data.byteLength * 8;
  dv.setUint32(paddedLen - 8, Math.floor(bitLen / 0x100000000), false);
  dv.setUint32(paddedLen - 4, bitLen >>> 0, false);

  let h0 = 0x6a09e667;
  let h1 = 0xbb67ae85;
  let h2 = 0x3c6ef372;
  let h3 = 0xa54ff53a;
  let h4 = 0x510e527f;
  let h5 = 0x9b05688c;
  let h6 = 0x1f83d9ab;
  let h7 = 0x5be0cd19;
  const w = new Uint32Array(64);

  for (let i = 0; i < paddedLen; i += 64) {
    for (let j = 0; j < 16; j++) w[j] = dv.getUint32(i + j * 4, false);
    for (let j = 16; j < 64; j++) {
      const s0 = rotr(w[j - 15], 7) ^ rotr(w[j - 15], 18) ^ (w[j - 15] >>> 3);
      const s1 = rotr(w[j - 2], 17) ^ rotr(w[j - 2], 19) ^ (w[j - 2] >>> 10);
      w[j] = (w[j - 16] + s0 + w[j - 7] + s1) >>> 0;
    }
    let a = h0;
    let b = h1;
    let c = h2;
    let d = h3;
    let e = h4;
    let f = h5;
    let g = h6;
    let h = h7;
    for (let j = 0; j < 64; j++) {
      const s1 = rotr(e, 6) ^ rotr(e, 11) ^ rotr(e, 25);
      const ch = (e & f) ^ (~e & g);
      const t1 = (h + s1 + ch + SHA256_K[j] + w[j]) >>> 0;
      const s0 = rotr(a, 2) ^ rotr(a, 13) ^ rotr(a, 22);
      const maj = (a & b) ^ (a & c) ^ (b & c);
      const t2 = (s0 + maj) >>> 0;
      h = g;
      g = f;
      f = e;
      e = (d + t1) >>> 0;
      d = c;
      c = b;
      b = a;
      a = (t1 + t2) >>> 0;
    }
    h0 = (h0 + a) >>> 0;
    h1 = (h1 + b) >>> 0;
    h2 = (h2 + c) >>> 0;
    h3 = (h3 + d) >>> 0;
    h4 = (h4 + e) >>> 0;
    h5 = (h5 + f) >>> 0;
    h6 = (h6 + g) >>> 0;
    h7 = (h7 + h) >>> 0;
  }

  return [h0, h1, h2, h3, h4, h5, h6, h7].map((v) => v.toString(16).padStart(8, '0')).join('');
}

/**
 * 跨平台 SHA-256（十六进制小写输出），多输入间自动注入 0x00 分隔符防止拼接边界碰撞
 */
export async function sha256Hex(
  inputs: string | Uint8Array | ReadonlyArray<string | Uint8Array>
): Promise<string> {
  const parts = Array.isArray(inputs) ? inputs : [inputs];
  const encodedParts: Uint8Array[] = [];
  let total = 0;
  for (const part of parts) {
    const bytes = toBytes(part);
    encodedParts.push(bytes);
    total += bytes.byteLength + 1;
  }
  const merged = new Uint8Array(total);
  let offset = 0;
  for (const part of encodedParts) {
    merged.set(part, offset);
    offset += part.byteLength;
    merged[offset++] = 0;
  }

  const subtle = globalThis.crypto?.subtle;
  if (subtle) {
    const digest = await subtle.digest('SHA-256', merged);
    return Array.from(new Uint8Array(digest), (b) => b.toString(16).padStart(2, '0')).join('');
  }
  return pureJsSha256Hex(merged);
}

/**
 * 解析 clang / ld.lld 诊断文本为结构化 CompilerDiagnostic[]
 * - 保留紧随其后的 `note:` 作为 `notes`（便于呈现宏展开与候选声明跳转）
 * - 兼容 `ld.lld: error/warning: ...` 及 `>>> referenced by ... (file:line)` 链接错误
 */
export function parseCompilerDiagnostics(
  output: string,
  stage: CompilerDiagnostic['stage']
): CompilerDiagnostic[] {
  const clean = output.replace(/\x1b\[[0-9;]*[A-Za-z]/g, '');
  const diagnostics: CompilerDiagnostic[] = [];
  const lineRe = /^(.+?):(\d+):(?:(\d+):)?\s*(fatal error|error|warning|note):\s*(.+)$/;
  const lldRe = /^(?:[\w./-]*ld\.lld|lld|wasm-ld):\s*(error|warning):\s*(.+)$/i;
  const lldRefRe = /^>>>\s*referenced by\s+(.+?)(?:\s*\((.+?):(\d+)\))?\s*$/;

  let lastLldDiag: CompilerDiagnostic | null = null;

  for (const rawLine of clean.split(/\r?\n/)) {
    const line = rawLine.trim();
    if (!line) continue;

    const match = line.match(lineRe);
    if (match) {
      lastLldDiag = null;
      const [, file, lineNum, colNum, level, msg] = match;
      const normalizedFile = file.replace(/\\/g, '/');
      if (level === 'note') {
        const parent = diagnostics[diagnostics.length - 1];
        if (parent) {
          if (!parent.notes) parent.notes = [];
          parent.notes.push({
            file: normalizedFile,
            line: Number(lineNum),
            column: colNum ? Number(colNum) : 1,
            message: msg,
          });
        }
        continue;
      }
      const severity: DiagnosticSeverity = level === 'warning' ? 'warning' : 'error';
      const flagMatch = msg.match(/\[(-W[^\]]+)\]$/);
      diagnostics.push({
        stage,
        file: normalizedFile,
        line: Number(lineNum),
        column: colNum ? Number(colNum) : 1,
        severity,
        message: msg,
        optionOrCode: flagMatch ? flagMatch[1] : undefined,
      });
      continue;
    }

    const lldMatch = line.match(lldRe);
    if (lldMatch) {
      const [, level, msg] = lldMatch;
      const diag: CompilerDiagnostic = {
        stage: stage === 'compile' ? 'link' : stage,
        file: '',
        line: 1,
        column: 1,
        severity: level.toLowerCase() === 'warning' ? 'warning' : 'error',
        message: msg.trim(),
      };
      diagnostics.push(diag);
      lastLldDiag = diag;
      continue;
    }

    if (lastLldDiag) {
      const refMatch = line.match(lldRefRe);
      if (refMatch) {
        const [, shortRef, fullFile, fullLine] = refMatch;
        let refFile = fullFile ? fullFile.replace(/\\/g, '/') : '';
        let refLine = fullLine ? Number(fullLine) : 1;
        if (!refFile) {
          const shortColon = shortRef.match(/^(.+?):(\d+)$/);
          if (shortColon) {
            refFile = shortColon[1].replace(/\\/g, '/');
            refLine = Number(shortColon[2]);
          }
        }
        if (!lastLldDiag.file && refFile) {
          lastLldDiag.file = refFile;
          lastLldDiag.line = refLine;
        } else if (refFile) {
          if (!lastLldDiag.notes) lastLldDiag.notes = [];
          lastLldDiag.notes.push({
            file: refFile,
            line: refLine,
            column: 1,
            message: `referenced by ${shortRef}`,
          });
        }
      }
    }
  }
  return diagnostics;
}
