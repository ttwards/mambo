// SPDX-License-Identifier: Apache-2.0
/**
 * Mambo Web IDE 固件构建内存与栈使用分析引擎
 *
 * 零外部依赖，纯 TypeScript 实现：
 * 1. 完整 ELF32 解析（Program Headers / Section Headers SHF_ALLOC & SHT_NOBITS / .symtab & .strtab）
 * 2. 链接脚本映射文件 `zephyr.map` 解析（兼容 LLD 表格格式与 GNU ld 格式，反查模块/源目录）
 * 3. 严格按 Mambo 板卡硬件规格划分 Flash / SRAM / CCM / DTCM / AXI_SRAM / SRAM1_2 / ITCM
 * 4. 聚合 Flash / RAM Treemap、Top 符号排行及相对上次构建的字节级增量对比
 * 5. 解析 GCC/Clang `.su` 静态栈帧文件并与运行时 `0xAA` 栈水位联立评估栈溢出风险
 */

import { normalizePosixPath, textDecoder, type SupportedBoardId } from './types.ts';

// ==================== ELF32 常量 ====================

const ELF_MAGIC = 0x464c457f; // "\x7fELF" LE
const ELFCLASS32 = 1;
const ELFDATA2LSB = 1;

const PT_LOAD = 1;

const SHT_PROGBITS = 1;
const SHT_SYMTAB = 2;
const SHT_STRTAB = 3;
const SHT_NOBITS = 8;

const SHF_WRITE = 0x1;
const SHF_ALLOC = 0x2;
const SHF_EXECINSTR = 0x4;

const STT_NOTYPE = 0;
const STT_OBJECT = 1;
const STT_FUNC = 2;
const STT_SECTION = 3;
const STT_FILE = 4;

const SHN_UNDEF = 0;
const SHN_LORESERVE = 0xff00;

// ==================== 公共类型定义 ====================

export type MemoryKind = 'flash' | 'ram';

export interface MemoryRegionSpec {
  readonly name: string;
  readonly base: number;
  readonly sizeBytes: number;
  readonly kind: MemoryKind;
}

/** 严格按 Mambo 实际板卡硬件规格定义的内存区表 */
export const BOARD_MEMORY_REGIONS: Record<SupportedBoardId, readonly MemoryRegionSpec[]> = {
  robomaster_board_c: [
    { name: 'FLASH', base: 0x08000000, sizeBytes: 1024 * 1024, kind: 'flash' },
    { name: 'SRAM', base: 0x20000000, sizeBytes: 128 * 1024, kind: 'ram' },
    { name: 'CCM', base: 0x10000000, sizeBytes: 64 * 1024, kind: 'ram' },
  ],
  robomaster_board_a: [
    { name: 'FLASH', base: 0x08000000, sizeBytes: 2048 * 1024, kind: 'flash' },
    { name: 'SRAM', base: 0x20000000, sizeBytes: 192 * 1024, kind: 'ram' },
    { name: 'CCM', base: 0x10000000, sizeBytes: 64 * 1024, kind: 'ram' },
  ],
  dm_mc02: [
    { name: 'FLASH', base: 0x08000000, sizeBytes: 1024 * 1024, kind: 'flash' },
    { name: 'DTCM', base: 0x20000000, sizeBytes: 128 * 1024, kind: 'ram' },
    { name: 'AXI_SRAM', base: 0x24000000, sizeBytes: 320 * 1024, kind: 'ram' },
    { name: 'SRAM1_2', base: 0x30000000, sizeBytes: 32 * 1024, kind: 'ram' },
    { name: 'ITCM', base: 0x00000000, sizeBytes: 64 * 1024, kind: 'ram' },
  ],
};

export interface Elf32ProgramHeader {
  type: number;
  offset: number;
  vaddr: number;
  paddr: number;
  filesz: number;
  memsz: number;
  flags: number;
  align: number;
}

export interface Elf32SectionHeader {
  index: number;
  name: string;
  type: number;
  flags: number;
  addr: number;
  lma: number;
  offset: number;
  size: number;
  link: number;
  info: number;
  addralign: number;
  entsize: number;
  isAlloc: boolean;
  isNoBits: boolean;
  isWrite: boolean;
  isExec: boolean;
}

export interface Elf32Symbol {
  name: string;
  address: number;
  size: number;
  type: 'function' | 'object' | 'other';
  bind: 'local' | 'global' | 'weak' | 'other';
  sectionIndex: number;
  sectionName: string;
}

export interface ParsedElf32 {
  machine: number;
  entry: number;
  programHeaders: Elf32ProgramHeader[];
  sections: Elf32SectionHeader[];
  symbols: Elf32Symbol[];
}

export interface MapContribution {
  vma: number;
  lma: number;
  size: number;
  outSection: string;
  objectFile: string;
  archiveFile?: string;
  inputSection: string;
  modulePath: string;
}

export interface MapSymbolAttribution {
  name: string;
  vma: number;
  size: number;
  outSection: string;
  objectFile: string;
  archiveFile?: string;
  modulePath: string;
}

export interface ParsedLinkerMap {
  format: 'lld' | 'gnu-ld' | 'unknown';
  contributions: MapContribution[];
  symbolMap: Map<string, MapSymbolAttribution>;
  addressMap: Map<number, MapContribution>;
}

export interface SectionUsageEntry {
  name: string;
  vma: number;
  lma: number;
  vmaHex: string;
  size: number;
  isNoBits: boolean;
  countedAsLmaInit?: boolean;
}

export interface MemoryRegionUsage {
  name: string;
  kind: MemoryKind;
  base: number;
  baseHex: string;
  sizeBytes: number;
  usedBytes: number;
  freeBytes: number;
  percent: number;
  deltaBytes?: number;
  sections: SectionUsageEntry[];
}

export interface TreemapNode {
  name: string;
  path: string;
  bytes: number;
  percent: number;
  deltaBytes?: number;
  children?: TreemapNode[];
}

export interface SymbolSizeEntry {
  name: string;
  address: number;
  addressHex: string;
  size: number;
  section: string;
  region: string;
  memoryKind: MemoryKind;
  type: 'function' | 'object' | 'other';
  modulePath: string;
  objectFile?: string;
  deltaBytes?: number;
}

export type StackUsageQualifier = 'static' | 'dynamic' | 'bounded' | 'dynamic,bounded';

export interface StaticStackFrameEntry {
  file: string;
  line: number;
  column: number;
  functionName: string;
  frameBytes: number;
  qualifier: StackUsageQualifier;
  riskLevel: 'ok' | 'warning' | 'critical';
}

export interface RuntimeStackSample {
  name: string;
  usedBytes: number;
  totalBytes: number;
}

export interface StackRiskEntry {
  name: string;
  source: 'runtime+static' | 'runtime' | 'static';
  runtimeUsedBytes?: number;
  runtimeTotalBytes?: number;
  runtimeFreeBytes?: number;
  runtimePeakPercent?: number;
  staticFrameBytes?: number;
  staticQualifier?: StackUsageQualifier;
  riskLevel: 'ok' | 'warning' | 'critical';
  reason: string;
}

export interface BuildAnalyzerInput {
  board: SupportedBoardId | string;
  customRegions?: readonly MemoryRegionSpec[];
  elfBytes?: Uint8Array;
  mapText?: string;
  stackUsageFiles?: Record<string, string>;
  runtimeStackSamples?: readonly RuntimeStackSample[];
  previousReport?: BuildAnalysisReport;
  topSymbolLimit?: number;
}

export interface BuildMemoryTotals {
  flashUsedBytes: number;
  flashTotalBytes: number;
  flashPercent: number;
  flashDeltaBytes?: number;
  ramUsedBytes: number;
  ramTotalBytes: number;
  ramPercent: number;
  ramDeltaBytes?: number;
}

export interface BuildAnalysisReport {
  board: string;
  regions: MemoryRegionUsage[];
  totals: BuildMemoryTotals;
  flashTreemap: TreemapNode;
  ramTreemap: TreemapNode;
  topSymbols: SymbolSizeEntry[];
  topFlashSymbols: SymbolSizeEntry[];
  topRamSymbols: SymbolSizeEntry[];
  allSymbols: SymbolSizeEntry[];
  staticStackFrames: StaticStackFrameEntry[];
  stackRisks: StackRiskEntry[];
  warnings: string[];
}

// ==================== 辅助工具 ====================

function formatHex32(val: number): string {
  return `0x${(val >>> 0).toString(16).padStart(8, '0')}`;
}

function roundPercent(used: number, total: number): number {
  if (total <= 0) return 0;
  return Number(((used / total) * 100).toFixed(2));
}

function readCString(bytes: Uint8Array, offset: number, limit: number): string {
  if (offset < 0 || offset >= limit) return '';
  let end = offset;
  while (end < limit && bytes[end] !== 0) {
    end++;
  }
  return textDecoder.decode(bytes.subarray(offset, end));
}

function isArmMappingSymbol(name: string): boolean {
  return /^\$[atdx](?:\.|$)/.test(name);
}

/** 获取目标板卡的内存区划分（优先使用自定义区域，否则按 Mambo 板卡规格匹配） */
export function resolveBoardMemoryRegions(
  board: string,
  customRegions?: readonly MemoryRegionSpec[]
): readonly MemoryRegionSpec[] {
  if (customRegions && customRegions.length > 0) {
    return customRegions;
  }
  const exact = BOARD_MEMORY_REGIONS[board as SupportedBoardId];
  if (exact) return exact;
  const lower = board.toLowerCase();
  if (lower.includes('mc02') || lower.includes('h723') || lower.includes('h7')) {
    return BOARD_MEMORY_REGIONS.dm_mc02;
  }
  if (lower.includes('board_a') || lower.includes('f427')) {
    return BOARD_MEMORY_REGIONS.robomaster_board_a;
  }
  return BOARD_MEMORY_REGIONS.robomaster_board_c;
}

function findRegionForAddress(
  addr: number,
  size: number,
  regions: readonly MemoryRegionSpec[]
): MemoryRegionSpec | undefined {
  const start = addr >>> 0;
  const checkLen = Math.max(1, size >>> 0);
  const end = start + checkLen;
  for (const r of regions) {
    const rStart = r.base >>> 0;
    const rEnd = rStart + r.sizeBytes;
    if (start >= rStart && start < rEnd && end <= rEnd + 4) {
      return r;
    }
  }
  // 兜底：仅按起始地址匹配（兼容末尾对齐越过边界 1-3 字节的情况）
  for (const r of regions) {
    const rStart = r.base >>> 0;
    const rEnd = rStart + r.sizeBytes;
    if (start >= rStart && start < rEnd) {
      return r;
    }
  }
  return undefined;
}

// ==================== ELF32 完整解析器 ====================

/**
 * 解析 32 位小端 ARM ELF 文件（Program Headers / Section Headers / .symtab）
 */
export function parseElf32(elfBytes: Uint8Array): ParsedElf32 {
  if (elfBytes.byteLength < 52) {
    throw new Error(`ELF32 文件过短 (${elfBytes.byteLength}B < 52B)`);
  }
  const dv = new DataView(elfBytes.buffer, elfBytes.byteOffset, elfBytes.byteLength);
  if (dv.getUint32(0, true) !== ELF_MAGIC) {
    throw new Error('无效的 ELF 魔数（期望 \\x7fELF）');
  }
  if (elfBytes[4] !== ELFCLASS32 || elfBytes[5] !== ELFDATA2LSB) {
    throw new Error(`仅支持 32 位小端 ELF32（实际 class=${elfBytes[4]}, data=${elfBytes[5]}）`);
  }

  const machine = dv.getUint16(18, true);
  const entry = dv.getUint32(24, true);
  const phoff = dv.getUint32(28, true);
  const shoff = dv.getUint32(32, true);
  const phentsize = dv.getUint16(42, true);
  const phnum = dv.getUint16(44, true);
  const shentsize = dv.getUint16(46, true);
  const shnum = dv.getUint16(48, true);
  const shstrndx = dv.getUint16(50, true);

  // 1. 解析 Program Headers
  const programHeaders: Elf32ProgramHeader[] = [];
  if (phoff > 0 && phentsize >= 32 && phnum > 0) {
    for (let i = 0; i < phnum; i++) {
      const off = phoff + i * phentsize;
      if (off + 32 > elfBytes.byteLength) break;
      programHeaders.push({
        type: dv.getUint32(off + 0, true),
        offset: dv.getUint32(off + 4, true),
        vaddr: dv.getUint32(off + 8, true),
        paddr: dv.getUint32(off + 12, true),
        filesz: dv.getUint32(off + 16, true),
        memsz: dv.getUint32(off + 20, true),
        flags: dv.getUint32(off + 24, true),
        align: dv.getUint32(off + 28, true),
      });
    }
  }

  // 2. 解析 Section Headers
  interface RawSection {
    index: number;
    nameOff: number;
    type: number;
    flags: number;
    addr: number;
    offset: number;
    size: number;
    link: number;
    info: number;
    addralign: number;
    entsize: number;
  }

  const rawSections: RawSection[] = [];
  if (shoff > 0 && shentsize >= 40 && shnum > 0) {
    for (let i = 0; i < shnum; i++) {
      const off = shoff + i * shentsize;
      if (off + 40 > elfBytes.byteLength) break;
      rawSections.push({
        index: i,
        nameOff: dv.getUint32(off + 0, true),
        type: dv.getUint32(off + 4, true),
        flags: dv.getUint32(off + 8, true),
        addr: dv.getUint32(off + 12, true),
        offset: dv.getUint32(off + 16, true),
        size: dv.getUint32(off + 20, true),
        link: dv.getUint32(off + 24, true),
        info: dv.getUint32(off + 28, true),
        addralign: dv.getUint32(off + 32, true),
        entsize: dv.getUint32(off + 36, true),
      });
    }
  }

  const shstr = shstrndx < rawSections.length ? rawSections[shstrndx] : undefined;
  const shstrStart = shstr ? shstr.offset : 0;
  const shstrLimit = shstr ? Math.min(elfBytes.byteLength, shstr.offset + shstr.size) : 0;

  const loadPhdrs = programHeaders.filter((p) => p.type === PT_LOAD && p.memsz > 0);
  const resolveSectionLma = (raw: RawSection): number => {
    if ((raw.flags & SHF_ALLOC) === 0) return raw.addr;
    // 优先通过文件偏移 + VMA 双匹配 PT_LOAD（精准解析 .data 的 Flash LMA）
    for (const ph of loadPhdrs) {
      const vmaMatch = raw.addr >= ph.vaddr && raw.addr < ph.vaddr + ph.memsz;
      const offMatch =
        raw.type === SHT_NOBITS ||
        (ph.filesz > 0 && raw.offset >= ph.offset && raw.offset < ph.offset + ph.filesz);
      if (vmaMatch && offMatch) {
        return (ph.paddr + (raw.addr - ph.vaddr)) >>> 0;
      }
    }
    for (const ph of loadPhdrs) {
      if (raw.addr >= ph.vaddr && raw.addr < ph.vaddr + ph.memsz) {
        return (ph.paddr + (raw.addr - ph.vaddr)) >>> 0;
      }
    }
    return raw.addr;
  };

  const sections: Elf32SectionHeader[] = rawSections.map((raw) => {
    const name = shstr ? readCString(elfBytes, shstrStart + raw.nameOff, shstrLimit) : '';
    return {
      index: raw.index,
      name,
      type: raw.type,
      flags: raw.flags,
      addr: raw.addr,
      lma: resolveSectionLma(raw),
      offset: raw.offset,
      size: raw.size,
      link: raw.link,
      info: raw.info,
      addralign: raw.addralign,
      entsize: raw.entsize,
      isAlloc: (raw.flags & SHF_ALLOC) !== 0,
      isNoBits: raw.type === SHT_NOBITS,
      isWrite: (raw.flags & SHF_WRITE) !== 0,
      isExec: (raw.flags & SHF_EXECINSTR) !== 0,
    };
  });

  // 3. 解析 .symtab + .strtab
  const symbols: Elf32Symbol[] = [];
  for (const sec of sections) {
    if (sec.type !== SHT_SYMTAB) continue;
    const strSec =
      sec.link < sections.length && sections[sec.link].type === SHT_STRTAB
        ? sections[sec.link]
        : sections.find((s) => s.name === '.strtab' && s.type === SHT_STRTAB);
    if (!strSec) continue;

    const strStart = strSec.offset;
    const strLimit = Math.min(elfBytes.byteLength, strSec.offset + strSec.size);
    const entSize = sec.entsize >= 16 ? sec.entsize : 16;
    const count = Math.floor(sec.size / entSize);

    for (let i = 0; i < count; i++) {
      const off = sec.offset + i * entSize;
      if (off + 16 > elfBytes.byteLength) break;
      const stName = dv.getUint32(off + 0, true);
      const stValue = dv.getUint32(off + 4, true);
      const stSize = dv.getUint32(off + 8, true);
      const stInfo = elfBytes[off + 12];
      const stShndx = dv.getUint16(off + 14, true);

      const stBind = (stInfo >> 4) & 0x0f;
      const stType = stInfo & 0x0f;

      if (stType === STT_SECTION || stType === STT_FILE) continue;
      if (stShndx === SHN_UNDEF || stShndx >= SHN_LORESERVE) continue;

      const name = readCString(elfBytes, strStart + stName, strLimit);
      if (!name || isArmMappingSymbol(name)) continue;

      const symSec = stShndx < sections.length ? sections[stShndx] : undefined;
      const type: Elf32Symbol['type'] =
        stType === STT_FUNC ? 'function' : stType === STT_OBJECT ? 'object' : 'other';
      const bind: Elf32Symbol['bind'] =
        stBind === 0 ? 'local' : stBind === 1 ? 'global' : stBind === 2 ? 'weak' : 'other';

      // 对于函数符号，将地址保留规范偶地址（去除 Thumb bit0 便于地址范围匹配）
      const normalizedAddr =
        stType === STT_FUNC || (stType === STT_NOTYPE && symSec?.isExec)
          ? (stValue & ~1) >>> 0
          : stValue >>> 0;

      symbols.push({
        name,
        address: normalizedAddr,
        size: stSize >>> 0,
        type,
        bind,
        sectionIndex: stShndx,
        sectionName: symSec?.name ?? '',
      });
    }
  }

  return {
    machine,
    entry,
    programHeaders,
    sections,
    symbols,
  };
}

/**
 * 从已加载 ELF32 镜像的虚拟地址读取只读指令/数据字节（供反汇编与调用栈校验使用）
 */
export function readElf32VirtualBytes(
  elfBytes: Uint8Array,
  parsed: ParsedElf32,
  vaddr: number,
  length: number
): Uint8Array | null {
  const addr = vaddr >>> 0;
  if (length <= 0) return new Uint8Array(0);

  for (const sec of parsed.sections) {
    if (!sec.isAlloc || sec.isNoBits || sec.type === SHT_NOBITS) continue;
    if (sec.type !== SHT_PROGBITS && sec.size === 0) continue;
    if (addr >= sec.addr && addr + length <= sec.addr + sec.size) {
      const fileOff = sec.offset + (addr - sec.addr);
      if (fileOff + length <= elfBytes.byteLength) {
        return elfBytes.subarray(fileOff, fileOff + length);
      }
    }
  }

  for (const ph of parsed.programHeaders) {
    if (ph.type !== PT_LOAD || ph.filesz === 0) continue;
    if (addr >= ph.vaddr && addr + length <= ph.vaddr + ph.filesz) {
      const fileOff = ph.offset + (addr - ph.vaddr);
      if (fileOff + length <= elfBytes.byteLength) {
        return elfBytes.subarray(fileOff, fileOff + length);
      }
    }
  }

  return null;
}

// ==================== Linker Map 解析器 (LLD & GNU ld) ====================

/** 将目标文件/静态库路径归纳为清晰的源码模块目录路径 */
export function extractModuleFromObjectPath(objectFile: string, archiveFile?: string): string {
  const combined = normalizePosixPath(archiveFile || objectFile);
  const objNorm = normalizePosixPath(objectFile);

  if (objNorm.startsWith('<') || combined.startsWith('<')) {
    return 'linker/internal';
  }

  // 标准库归类
  const lowerCombined = combined.toLowerCase();
  if (
    /(?:^|\/)lib(?:c|m|gcc|nosys|stdc\+\+|picolibc)\.a$/i.test(lowerCombined) ||
    lowerCombined.includes('picolibc') ||
    lowerCombined.includes('newlib')
  ) {
    const libName = lowerCombined.split('/').pop()?.replace(/\.a$/, '') ?? 'libc';
    return `toolchain/${libName}`;
  }

  // 清洗 CMake 构建目录壳层，例如 CMakeFiles/app.dir/src/chassis/chassis.c.obj -> app/src/chassis
  const cmakeDirMatch = objNorm.match(/(?:^|\/)CMakeFiles\/([^/]+)\.dir\/(.+)$/);
  if (cmakeDirMatch) {
    const targetName = cmakeDirMatch[1];
    const relFile = cmakeDirMatch[2];
    const dirParts = relFile.split('/').slice(0, -1).filter(Boolean);
    const cleanedTarget = targetName.replace(/^__/, '').replace(/__/g, '/');
    if (dirParts.length > 0) {
      return `${cleanedTarget}/${dirParts.slice(0, 2).join('/')}`;
    }
    return cleanedTarget;
  }

  // 如果存在静态库路径，如 modules/mambo/drivers/motor/libdrivers__motor.a 或 zephyr/kernel/libkernel.a
  if (archiveFile) {
    const archNorm = normalizePosixPath(archiveFile);
    const archParts = archNorm.split('/').filter(Boolean);
    const libFile = archParts[archParts.length - 1] ?? '';
    const parentParts = archParts.slice(0, -1);

    // 提取典型已知前缀后的模块路径
    const anchorIdx = parentParts.findIndex((p) =>
      ['drivers', 'zephyr', 'app', 'lib', 'subsys', 'soc', 'arch', 'boards', 'hal', 'src'].includes(p)
    );
    if (anchorIdx >= 0) {
      return parentParts.slice(anchorIdx, anchorIdx + 3).join('/');
    }
    if (parentParts.length > 0) {
      return parentParts.slice(-2).join('/');
    }
    // 仅给出库名如 libdrivers_motor.a 或 libdrivers__motor.a
    const strippedLib = libFile.replace(/^lib/, '').replace(/\.a$/i, '');
    if (strippedLib.includes('__')) {
      return strippedLib.replace(/__/g, '/');
    }
    if (strippedLib.startsWith('drivers_')) {
      return `drivers/${strippedLib.slice('drivers_'.length)}`;
    }
    if (strippedLib.startsWith('zephyr_')) {
      return `zephyr/${strippedLib.slice('zephyr_'.length)}`;
    }
    if (strippedLib) {
      return strippedLib;
    }
  }

  // 普通对象文件路径：如 app/src/main.c.obj 或 modules/mambo/drivers/motor/dji_motor.c.obj
  const parts = objNorm.split('/').filter(Boolean);
  const dirParts = parts.length > 1 ? parts.slice(0, -1) : parts;
  const anchorIdx = dirParts.findIndex((p) =>
    ['app', 'drivers', 'zephyr', 'lib', 'subsys', 'soc', 'arch', 'boards', 'src', 'hal'].includes(p)
  );
  if (anchorIdx >= 0) {
    return dirParts.slice(anchorIdx, anchorIdx + 3).join('/');
  }
  if (dirParts.length >= 2) {
    return dirParts.slice(0, 2).join('/');
  }
  return dirParts[0] || 'other';
}

function splitArchiveAndObject(rawSpec: string): { archiveFile?: string; objectFile: string } {
  const trimmed = rawSpec.trim();
  const m = trimmed.match(/^(.+?\.a)\(([^)]+)\)$/);
  if (m) {
    return { archiveFile: m[1].trim(), objectFile: m[2].trim() };
  }
  return { objectFile: trimmed };
}

function parseHexNumber(token: string): number {
  const clean = token.startsWith('0x') || token.startsWith('0X') ? token.slice(2) : token;
  const val = Number.parseInt(clean, 16);
  return Number.isFinite(val) ? val >>> 0 : 0;
}

/**
 * 解析 `zephyr.map`（自动识别 ld.lld 表格格式与 GNU ld 格式）
 */
export function parseLinkerMap(mapText: string): ParsedLinkerMap {
  const contributions: MapContribution[] = [];
  const symbolMap = new Map<string, MapSymbolAttribution>();
  const addressMap = new Map<number, MapContribution>();

  if (!mapText || !mapText.trim()) {
    return { format: 'unknown', contributions, symbolMap, addressMap };
  }

  const lines = mapText.split(/\r?\n/);
  const lldHeaderIdx = lines.findIndex((l) =>
    /^\s*VMA\s+LMA\s+Size\s+Align\s+Out\s+In\s+Symbol\b/.test(l)
  );

  if (lldHeaderIdx >= 0) {
    const headerLine = lines[lldHeaderIdx];
    const outCol = headerLine.indexOf('Out');
    const inCol = headerLine.indexOf('In');
    const symCol = headerLine.indexOf('Symbol');

    let currentOut = '';
    let currentContrib: MapContribution | null = null;
    const rowRe = /^(\s*(?:0x)?([0-9a-fA-F]+)\s+(?:0x)?([0-9a-fA-F]+)\s+(?:0x)?([0-9a-fA-F]+)\s+(\d+)\s+)(.+?)\s*$/;

    for (let i = lldHeaderIdx + 1; i < lines.length; i++) {
      const line = lines[i];
      const m = line.match(rowRe);
      if (!m) continue;

      const vma = parseHexNumber(m[2]);
      const lma = parseHexNumber(m[3]);
      const size = parseHexNumber(m[4]);
      const text = m[6].trim();
      const textStartCol = m[1].length;

      // 判定当前行属于 Out / In / Symbol 三列中的哪一列
      const looksLikeInputObj =
        text.includes(':(') ||
        /^<internal>/.test(text) ||
        /\.(?:o|obj)\b/i.test(text) ||
        /\.a\([^)]+\)/.test(text);

      if (looksLikeInputObj) {
        const colonIdx = text.indexOf(':(');
        const objPart = colonIdx >= 0 ? text.slice(0, colonIdx) : text;
        const inputSec =
          colonIdx >= 0 ? text.slice(colonIdx + 2).replace(/\)$/, '') : '';
        const { archiveFile, objectFile } = splitArchiveAndObject(objPart);
        const modulePath = extractModuleFromObjectPath(objectFile, archiveFile);
        const contrib: MapContribution = {
          vma,
          lma,
          size,
          outSection: currentOut,
          objectFile,
          archiveFile,
          inputSection: inputSec,
          modulePath,
        };
        contributions.push(contrib);
        if (!addressMap.has(vma) || size > 0) {
          addressMap.set(vma, contrib);
        }
        currentContrib = contrib;
      } else if (
        (symCol > 0 && textStartCol >= symCol - 2) ||
        (currentContrib !== null && inCol > 0 && textStartCol > inCol + 2)
      ) {
        // 符号行
        const symName = text.replace(/\s+/g, ' ').trim();
        if (symName && !isArmMappingSymbol(symName) && !symName.startsWith('.')) {
          symbolMap.set(symName, {
            name: symName,
            vma,
            size,
            outSection: currentOut,
            objectFile: currentContrib?.objectFile ?? '',
            archiveFile: currentContrib?.archiveFile,
            modulePath: currentContrib?.modulePath ?? 'other',
          });
        }
      } else if (outCol < 0 || textStartCol <= Math.max(outCol + 3, inCol - 1)) {
        // 输出段行
        currentOut = text;
        currentContrib = null;
      } else {
        // 回退按符号处理
        if (currentContrib && !isArmMappingSymbol(text)) {
          symbolMap.set(text, {
            name: text,
            vma,
            size,
            outSection: currentOut,
            objectFile: currentContrib.objectFile,
            archiveFile: currentContrib.archiveFile,
            modulePath: currentContrib.modulePath,
          });
        }
      }
    }

    return { format: 'lld', contributions, symbolMap, addressMap };
  }

  // GNU ld 格式解析
  let inMemoryMap = !mapText.includes('Linker script and memory map');
  let currentOut = '';
  let pendingInputSec = '';
  let currentContrib: MapContribution | null = null;
  let sawGnuPattern = false;

  const outSecRe = /^(\.[A-Za-z0-9_.-]+|[A-Za-z_][A-Za-z0-9_.-]*)\s+0x([0-9a-fA-F]+)\s+0x([0-9a-fA-F]+)(?:\s+load address\s+0x([0-9a-fA-F]+))?/;
  const inputSecOnlyRe = /^\s+(\.[A-Za-z0-9_.$*-]+)\s*$/;
  const inputSecFullRe = /^\s+(\.[A-Za-z0-9_.$*-]+)?\s+0x([0-9a-fA-F]+)\s+0x([0-9a-fA-F]+)\s+(.+?)\s*$/;
  const gnuSymRe = /^\s+0x([0-9a-fA-F]+)\s+([A-Za-z_.$][A-Za-z0-9_.$@]*)\s*$/;

  for (const rawLine of lines) {
    if (!inMemoryMap) {
      if (rawLine.includes('Linker script and memory map')) {
        inMemoryMap = true;
      }
      continue;
    }

    if (rawLine.startsWith('OUTPUT(')) break;

    // 顶层输出段
    if (rawLine.length > 0 && rawLine[0] !== ' ' && rawLine[0] !== '\t') {
      const om = rawLine.match(outSecRe);
      if (om) {
        sawGnuPattern = true;
        currentOut = om[1];
        pendingInputSec = '';
        currentContrib = null;
      }
      continue;
    }

    // 折行的输入段名
    const secOnly = rawLine.match(inputSecOnlyRe);
    if (secOnly) {
      pendingInputSec = secOnly[1];
      continue;
    }

    // 输入段 + 地址 + 大小 + 对象文件
    const inFull = rawLine.match(inputSecFullRe);
    if (inFull && (inFull[1] || pendingInputSec)) {
      const inputSec = inFull[1] || pendingInputSec;
      pendingInputSec = '';
      const vma = parseHexNumber(inFull[2]);
      const size = parseHexNumber(inFull[3]);
      const objSpec = inFull[4].trim();
      // 跳过 *fill* 或链接脚本赋值行
      if (objSpec.startsWith('*fill*') || objSpec.includes('=')) continue;
      sawGnuPattern = true;
      const { archiveFile, objectFile } = splitArchiveAndObject(objSpec);
      const modulePath = extractModuleFromObjectPath(objectFile, archiveFile);
      const contrib: MapContribution = {
        vma,
        lma: vma,
        size,
        outSection: currentOut,
        objectFile,
        archiveFile,
        inputSection: inputSec,
        modulePath,
      };
      contributions.push(contrib);
      if (!addressMap.has(vma) || size > 0) {
        addressMap.set(vma, contrib);
      }
      currentContrib = contrib;
      continue;
    }

    // GNU ld 符号行
    const sm = rawLine.match(gnuSymRe);
    if (sm && currentContrib) {
      const vma = parseHexNumber(sm[1]);
      const symName = sm[2].trim();
      if (symName && !isArmMappingSymbol(symName)) {
        sawGnuPattern = true;
        symbolMap.set(symName, {
          name: symName,
          vma,
          size: currentContrib.size,
          outSection: currentOut,
          objectFile: currentContrib.objectFile,
          archiveFile: currentContrib.archiveFile,
          modulePath: currentContrib.modulePath,
        });
      }
    }
  }

  return {
    format: sawGnuPattern ? 'gnu-ld' : 'unknown',
    contributions,
    symbolMap,
    addressMap,
  };
}

// ==================== Treemap 构建与 Delta 计算 ====================

interface MutableTreeNode {
  name: string;
  path: string;
  bytes: number;
  children: Map<string, MutableTreeNode>;
}

function insertIntoTree(root: MutableTreeNode, modulePath: string, leafName: string, bytes: number): void {
  if (bytes <= 0) return;
  const segments = normalizePosixPath(modulePath || 'other')
    .split('/')
    .filter(Boolean);
  if (segments.length === 0) segments.push('other');

  root.bytes += bytes;
  let cur = root;
  let accPath = '';
  for (const seg of segments) {
    accPath = accPath ? `${accPath}/${seg}` : seg;
    let child = cur.children.get(seg);
    if (!child) {
      child = { name: seg, path: accPath, bytes: 0, children: new Map() };
      cur.children.set(seg, child);
    }
    child.bytes += bytes;
    cur = child;
  }

  const cleanLeaf = leafName.split('/').pop() || leafName || 'misc';
  const leafPath = `${cur.path}/${cleanLeaf}`;
  let leaf = cur.children.get(cleanLeaf);
  if (!leaf) {
    leaf = { name: cleanLeaf, path: leafPath, bytes: 0, children: new Map() };
    cur.children.set(cleanLeaf, leaf);
  }
  leaf.bytes += bytes;
}

function indexTreemapByPath(node: TreemapNode | undefined, out = new Map<string, number>()): Map<string, number> {
  if (!node) return out;
  out.set(node.path, node.bytes);
  if (node.children) {
    for (const child of node.children) {
      indexTreemapByPath(child, out);
    }
  }
  return out;
}

function finalizeTree(
  node: MutableTreeNode,
  totalBytes: number,
  prevByPath?: Map<string, number>
): TreemapNode {
  const children = Array.from(node.children.values())
    .sort((a, b) => b.bytes - a.bytes || a.name.localeCompare(b.name))
    .map((c) => finalizeTree(c, totalBytes, prevByPath));

  const out: TreemapNode = {
    name: node.name,
    path: node.path,
    bytes: node.bytes,
    percent: roundPercent(node.bytes, totalBytes),
  };
  if (prevByPath) {
    const prevBytes = prevByPath.get(node.path) ?? 0;
    out.deltaBytes = node.bytes - prevBytes;
  }
  if (children.length > 0) {
    out.children = children;
  }
  return out;
}

// ==================== `.su` 静态栈帧分析与栈水位联立评估 ====================

const SU_LINE_RE = /^(.+?):(\d+):(\d+):(.+?)\s+(\d+)\s+(static|dynamic,bounded|dynamic|bounded)\s*$/;

/** 解析 GCC/Clang `-fstack-usage` `.su` 文本 */
export function parseStackUsageFiles(
  stackUsageFiles?: Record<string, string>
): StaticStackFrameEntry[] {
  if (!stackUsageFiles) return [];
  const entries: StaticStackFrameEntry[] = [];

  for (const [sourceFile, content] of Object.entries(stackUsageFiles)) {
    if (!content) continue;
    for (const rawLine of content.split(/\r?\n/)) {
      const line = rawLine.trim();
      if (!line) continue;
      const m = line.match(SU_LINE_RE);
      if (!m) continue;

      const file = normalizePosixPath(m[1] || sourceFile);
      const lineNum = Number.parseInt(m[2], 10);
      const colNum = Number.parseInt(m[3], 10);
      const functionName = m[4].trim();
      const frameBytes = Number.parseInt(m[5], 10);
      const qualifier = m[6] as StackUsageQualifier;

      let riskLevel: StaticStackFrameEntry['riskLevel'] = 'ok';
      if (frameBytes >= 1024 || (qualifier === 'dynamic' && frameBytes >= 512)) {
        riskLevel = 'critical';
      } else if (frameBytes >= 512 || qualifier.includes('dynamic')) {
        riskLevel = 'warning';
      }

      entries.push({
        file,
        line: Number.isFinite(lineNum) ? lineNum : 1,
        column: Number.isFinite(colNum) ? colNum : 1,
        functionName,
        frameBytes: Number.isFinite(frameBytes) ? frameBytes : 0,
        qualifier,
        riskLevel,
      });
    }
  }

  entries.sort((a, b) => b.frameBytes - a.frameBytes || a.functionName.localeCompare(b.functionName));
  return entries;
}

function buildStackRiskTable(
  staticFrames: readonly StaticStackFrameEntry[],
  runtimeSamples?: readonly RuntimeStackSample[]
): StackRiskEntry[] {
  const risks: StackRiskEntry[] = [];
  const maxStaticBytes = staticFrames.length > 0 ? staticFrames[0].frameBytes : 0;
  const staticByLower = new Map<string, StaticStackFrameEntry>();
  for (const sf of staticFrames) {
    const key = sf.functionName.toLowerCase();
    if (!staticByLower.has(key)) {
      staticByLower.set(key, sf);
    }
  }

  const matchedStaticNames = new Set<string>();

  for (const sample of runtimeSamples ?? []) {
    const total = Math.max(0, sample.totalBytes);
    const used = Math.max(0, sample.usedBytes);
    const free = Math.max(0, total - used);
    const peakPct = roundPercent(used, total);

    // 尝试匹配同名或包含线程名关键字的静态栈帧入口函数
    const normThread = sample.name.toLowerCase().replace(/[^a-z0-9_]/g, '');
    let matchedStatic = staticByLower.get(sample.name.toLowerCase());
    if (!matchedStatic && normThread.length >= 3) {
      matchedStatic = staticFrames.find((sf) =>
        sf.functionName.toLowerCase().replace(/[^a-z0-9_]/g, '').includes(normThread)
      );
    }
    if (matchedStatic) {
      matchedStaticNames.add(matchedStatic.functionName);
    }

    const refFrameBytes = matchedStatic?.frameBytes ?? maxStaticBytes;
    const isDynamic = matchedStatic?.qualifier.includes('dynamic') ?? false;

    let riskLevel: StackRiskEntry['riskLevel'] = 'ok';
    const reasons: string[] = [];

    if (total > 0 && used >= total) {
      riskLevel = 'critical';
      reasons.push(`运行时 0xAA 栈水位已达 100%（${used}/${total}B），极可能已发生栈溢出`);
    } else if (peakPct >= 85) {
      riskLevel = 'critical';
      reasons.push(`运行时 0xAA 栈峰值占用 ${peakPct}%（剩余 ${free}B），已进入高危水位`);
    } else if (refFrameBytes > 0 && free < refFrameBytes) {
      riskLevel = 'critical';
      reasons.push(
        `剩余栈空间 (${free}B) 小于${matchedStatic ? `关联函数 ${matchedStatic.functionName}` : '全局最大'}静态栈帧 (${refFrameBytes}B)，深层调用存在溢出风险`
      );
    } else if (peakPct >= 70) {
      riskLevel = 'warning';
      reasons.push(`运行时栈峰值占用 ${peakPct}%（剩余 ${free}B），建议预留至少 30% 余量`);
    }

    if (isDynamic && matchedStatic) {
      if (riskLevel === 'ok') riskLevel = 'warning';
      reasons.push(`关联函数 ${matchedStatic.functionName} 含动态栈分配 (${matchedStatic.qualifier} / VLA 或 alloca)`);
    }

    if (reasons.length === 0) {
      reasons.push(`栈水位健康（${used}/${total}B，${peakPct}%，剩余 ${free}B）`);
    }

    risks.push({
      name: sample.name,
      source: matchedStatic ? 'runtime+static' : 'runtime',
      runtimeUsedBytes: used,
      runtimeTotalBytes: total,
      runtimeFreeBytes: free,
      runtimePeakPercent: peakPct,
      staticFrameBytes: matchedStatic?.frameBytes,
      staticQualifier: matchedStatic?.qualifier,
      riskLevel,
      reason: reasons.join('；'),
    });
  }

  // 补充高风险的未关联静态栈帧函数（warning / critical）
  for (const sf of staticFrames) {
    if (matchedStaticNames.has(sf.functionName)) continue;
    if (sf.riskLevel === 'ok' && (runtimeSamples?.length ?? 0) > 0) continue;

    const reasons: string[] = [];
    if (sf.frameBytes >= 1024) {
      reasons.push(`单函数静态栈帧过大 (${sf.frameBytes}B >= 1024B)，建议将大数组改为 static 或移至堆/全局区`);
    } else if (sf.frameBytes >= 512) {
      reasons.push(`单函数静态栈帧偏大 (${sf.frameBytes}B >= 512B)，请关注线程栈余量`);
    }
    if (sf.qualifier.includes('dynamic')) {
      reasons.push(`包含动态栈帧 (${sf.qualifier})，真实峰值无法静态上界保证`);
    }
    if (reasons.length === 0) {
      reasons.push(`静态栈帧 ${sf.frameBytes}B (${sf.qualifier})`);
    }

    risks.push({
      name: sf.functionName,
      source: 'static',
      staticFrameBytes: sf.frameBytes,
      staticQualifier: sf.qualifier,
      riskLevel: sf.riskLevel,
      reason: reasons.join('；'),
    });
  }

  const severityOrder: Record<StackRiskEntry['riskLevel'], number> = {
    critical: 0,
    warning: 1,
    ok: 2,
  };
  risks.sort((a, b) => {
    const diff = severityOrder[a.riskLevel] - severityOrder[b.riskLevel];
    if (diff !== 0) return diff;
    return (b.runtimePeakPercent ?? 0) - (a.runtimePeakPercent ?? 0) ||
      (b.staticFrameBytes ?? 0) - (a.staticFrameBytes ?? 0);
  });

  return risks;
}

// ==================== 主入口：analyzeFirmwareBuild ====================

function inferModuleFromSectionName(sectionName: string): string {
  const clean = sectionName.replace(/^\.+/, '');
  if (!clean) return 'other';
  if (clean.startsWith('text') || clean.startsWith('rodata')) return 'firmware/code';
  if (clean.startsWith('data') || clean.startsWith('bss') || clean.startsWith('noinit')) return 'firmware/data';
  return `section/${clean}`;
}

/**
 * 综合分析固件 ELF32、链接映射文件 `zephyr.map`、`.su` 静态栈帧及运行时栈水位，
 * 生成内存区使用、Flash/RAM Treemap、Top 符号增量对比与栈风险报告。
 */
export function analyzeFirmwareBuild(input: BuildAnalyzerInput): BuildAnalysisReport {
  const warnings: string[] = [];
  const regionSpecs = resolveBoardMemoryRegions(input.board, input.customRegions);

  let parsedElf: ParsedElf32 | null = null;
  if (input.elfBytes && input.elfBytes.byteLength > 0) {
    try {
      parsedElf = parseElf32(input.elfBytes);
    } catch (err) {
      warnings.push(`ELF32 解析失败：${err instanceof Error ? err.message : String(err)}`);
    }
  }

  const parsedMap = input.mapText ? parseLinkerMap(input.mapText) : null;
  if (input.mapText && parsedMap?.format === 'unknown') {
    warnings.push('无法识别 zephyr.map 格式（未匹配 LLD 表格或 GNU ld 内存映射段）');
  }

  // 初始化每个内存区的统计桶
  const regionBuckets = new Map<string, MemoryRegionUsage>();
  for (const spec of regionSpecs) {
    regionBuckets.set(spec.name, {
      name: spec.name,
      kind: spec.kind,
      base: spec.base >>> 0,
      baseHex: formatHex32(spec.base),
      sizeBytes: spec.sizeBytes,
      usedBytes: 0,
      freeBytes: spec.sizeBytes,
      percent: 0,
      sections: [],
    });
  }

  // 1. 计算各内存区占用（优先基于 ELF32 Section Headers；无 ELF 时回退到 Map 输入段贡献）
  if (parsedElf) {
    for (const sec of parsedElf.sections) {
      if (!sec.isAlloc || sec.size === 0) continue;

      const vmaRegion = findRegionForAddress(sec.addr, sec.size, regionSpecs);
      if (vmaRegion) {
        const bucket = regionBuckets.get(vmaRegion.name)!;
        bucket.usedBytes += sec.size;
        bucket.sections.push({
          name: sec.name,
          vma: sec.addr,
          lma: sec.lma,
          vmaHex: formatHex32(sec.addr),
          size: sec.size,
          isNoBits: sec.isNoBits,
        });
      }

      // 初始化数据段（例如 .data / datas：VMA 在 SRAM，LMA 在 FLASH 且非 SHT_NOBITS）同时占用 Flash！
      if (!sec.isNoBits && sec.lma !== sec.addr) {
        const lmaRegion = findRegionForAddress(sec.lma, sec.size, regionSpecs);
        if (lmaRegion && lmaRegion.kind === 'flash' && lmaRegion.name !== vmaRegion?.name) {
          const flashBucket = regionBuckets.get(lmaRegion.name)!;
          flashBucket.usedBytes += sec.size;
          flashBucket.sections.push({
            name: `${sec.name} (LMA init)`,
            vma: sec.addr,
            lma: sec.lma,
            vmaHex: formatHex32(sec.lma),
            size: sec.size,
            isNoBits: false,
            countedAsLmaInit: true,
          });
        }
      }
    }
  } else if (parsedMap && parsedMap.contributions.length > 0) {
    const outSectionAcc = new Map<string, { vma: number; lma: number; size: number; name: string }>();
    for (const c of parsedMap.contributions) {
      if (c.size === 0) continue;
      const key = `${c.outSection}@${findRegionForAddress(c.vma, c.size, regionSpecs)?.name ?? 'other'}`;
      const existing = outSectionAcc.get(key);
      if (existing) {
        existing.size += c.size;
      } else {
        outSectionAcc.set(key, {
          name: c.outSection || c.inputSection || 'unnamed',
          vma: c.vma,
          lma: c.lma,
          size: c.size,
        });
      }
    }
    for (const sec of outSectionAcc.values()) {
      const vmaRegion = findRegionForAddress(sec.vma, sec.size, regionSpecs);
      if (vmaRegion) {
        const bucket = regionBuckets.get(vmaRegion.name)!;
        const isNoBits = /(?:bss|noinit)/i.test(sec.name);
        bucket.usedBytes += sec.size;
        bucket.sections.push({
          name: sec.name,
          vma: sec.vma,
          lma: sec.lma,
          vmaHex: formatHex32(sec.vma),
          size: sec.size,
          isNoBits,
        });
        if (!isNoBits && sec.lma !== sec.vma) {
          const lmaRegion = findRegionForAddress(sec.lma, sec.size, regionSpecs);
          if (lmaRegion && lmaRegion.kind === 'flash' && lmaRegion.name !== vmaRegion.name) {
            const flashBucket = regionBuckets.get(lmaRegion.name)!;
            flashBucket.usedBytes += sec.size;
            flashBucket.sections.push({
              name: `${sec.name} (LMA init)`,
              vma: sec.vma,
              lma: sec.lma,
              vmaHex: formatHex32(sec.lma),
              size: sec.size,
              isNoBits: false,
              countedAsLmaInit: true,
            });
          }
        }
      }
    }
  }

  // 计算区域百分比、剩余字节与相对 previousReport 的 deltaBytes
  const prevRegionMap = new Map<string, MemoryRegionUsage>();
  if (input.previousReport) {
    for (const r of input.previousReport.regions) {
      prevRegionMap.set(r.name, r);
    }
  }

  const regions: MemoryRegionUsage[] = [];
  let flashUsedBytes = 0;
  let flashTotalBytes = 0;
  let ramUsedBytes = 0;
  let ramTotalBytes = 0;

  for (const spec of regionSpecs) {
    const bucket = regionBuckets.get(spec.name)!;
    bucket.freeBytes = Math.max(0, bucket.sizeBytes - bucket.usedBytes);
    bucket.percent = roundPercent(bucket.usedBytes, bucket.sizeBytes);
    bucket.sections.sort((a, b) => b.size - a.size || a.vma - b.vma);
    if (input.previousReport) {
      const prev = prevRegionMap.get(spec.name);
      bucket.deltaBytes = bucket.usedBytes - (prev?.usedBytes ?? 0);
    }
    regions.push(bucket);

    if (spec.kind === 'flash') {
      flashUsedBytes += bucket.usedBytes;
      flashTotalBytes += bucket.sizeBytes;
    } else {
      ramUsedBytes += bucket.usedBytes;
      ramTotalBytes += bucket.sizeBytes;
    }
  }

  const totals: BuildMemoryTotals = {
    flashUsedBytes,
    flashTotalBytes,
    flashPercent: roundPercent(flashUsedBytes, flashTotalBytes),
    ramUsedBytes,
    ramTotalBytes,
    ramPercent: roundPercent(ramUsedBytes, ramTotalBytes),
  };
  if (input.previousReport) {
    totals.flashDeltaBytes = flashUsedBytes - input.previousReport.totals.flashUsedBytes;
    totals.ramDeltaBytes = ramUsedBytes - input.previousReport.totals.ramUsedBytes;
  }

  // 2. 构建符号排行（融合 ELF 符号与 Map 归属模块）
  const prevSymbolMap = new Map<string, number>();
  if (input.previousReport) {
    for (const sym of input.previousReport.allSymbols) {
      prevSymbolMap.set(sym.name, sym.size);
    }
  }

  // 为 Map 地址归属建立范围查找列表
  const sortedContribs = (parsedMap?.contributions ?? [])
    .filter((c) => c.size > 0)
    .slice()
    .sort((a, b) => a.vma - b.vma);

  const findContribByAddr = (addr: number): MapContribution | undefined => {
    const exact = parsedMap?.addressMap.get(addr >>> 0);
    if (exact) return exact;
    let lo = 0;
    let hi = sortedContribs.length - 1;
    while (lo <= hi) {
      const mid = (lo + hi) >>> 1;
      const c = sortedContribs[mid];
      if (addr < c.vma) {
        hi = mid - 1;
      } else if (addr >= c.vma + c.size) {
        lo = mid + 1;
      } else {
        return c;
      }
    }
    return undefined;
  };

  const allSymbols: SymbolSizeEntry[] = [];
  if (parsedElf && parsedElf.symbols.length > 0) {
    for (const sym of parsedElf.symbols) {
      if (sym.size <= 0) continue;
      const reg = findRegionForAddress(sym.address, sym.size, regionSpecs);
      if (!reg) continue;

      const byNameAttr = parsedMap?.symbolMap.get(sym.name);
      const byAddrAttr = byNameAttr ? undefined : findContribByAddr(sym.address);
      const modulePath =
        byNameAttr?.modulePath ??
        byAddrAttr?.modulePath ??
        inferModuleFromSectionName(sym.sectionName);
      const objectFile = byNameAttr?.objectFile || byAddrAttr?.objectFile;

      const entry: SymbolSizeEntry = {
        name: sym.name,
        address: sym.address,
        addressHex: formatHex32(sym.address),
        size: sym.size,
        section: sym.sectionName || byNameAttr?.outSection || '',
        region: reg.name,
        memoryKind: reg.kind,
        type: sym.type,
        modulePath,
        objectFile: objectFile || undefined,
      };
      if (input.previousReport) {
        entry.deltaBytes = sym.size - (prevSymbolMap.get(sym.name) ?? 0);
      }
      allSymbols.push(entry);
    }
  } else if (parsedMap && parsedMap.symbolMap.size > 0) {
    for (const attr of parsedMap.symbolMap.values()) {
      if (attr.size <= 0) continue;
      const reg = findRegionForAddress(attr.vma, attr.size, regionSpecs);
      if (!reg) continue;
      const entry: SymbolSizeEntry = {
        name: attr.name,
        address: attr.vma,
        addressHex: formatHex32(attr.vma),
        size: attr.size,
        section: attr.outSection,
        region: reg.name,
        memoryKind: reg.kind,
        type: reg.kind === 'flash' && attr.outSection.includes('text') ? 'function' : 'object',
        modulePath: attr.modulePath,
        objectFile: attr.objectFile || undefined,
      };
      if (input.previousReport) {
        entry.deltaBytes = attr.size - (prevSymbolMap.get(attr.name) ?? 0);
      }
      allSymbols.push(entry);
    }
  }

  allSymbols.sort((a, b) => b.size - a.size || a.name.localeCompare(b.name));
  const limit = Math.max(1, input.topSymbolLimit ?? 50);
  const topSymbols = allSymbols.slice(0, limit);
  const topFlashSymbols = allSymbols.filter((s) => s.memoryKind === 'flash').slice(0, limit);
  const topRamSymbols = allSymbols.filter((s) => s.memoryKind === 'ram').slice(0, limit);

  // 3. 构建 Flash Treemap 与 RAM Treemap
  const flashRoot: MutableTreeNode = { name: 'FLASH', path: 'FLASH', bytes: 0, children: new Map() };
  const ramRoot: MutableTreeNode = { name: 'RAM', path: 'RAM', bytes: 0, children: new Map() };

  if (parsedMap && parsedMap.contributions.length > 0) {
    for (const c of parsedMap.contributions) {
      if (c.size <= 0) continue;
      const vmaRegion = findRegionForAddress(c.vma, c.size, regionSpecs);
      const leafLabel = c.objectFile.split('/').pop() || c.inputSection || 'object';
      if (vmaRegion?.kind === 'flash') {
        insertIntoTree(flashRoot, c.modulePath, leafLabel, c.size);
      } else if (vmaRegion?.kind === 'ram') {
        insertIntoTree(ramRoot, c.modulePath, leafLabel, c.size);
        // .data 初始化镜像同样计入 Flash Treemap
        const isNoBits = /(?:bss|noinit)/i.test(c.outSection || c.inputSection);
        if (!isNoBits && c.lma !== c.vma) {
          const lmaRegion = findRegionForAddress(c.lma, c.size, regionSpecs);
          if (lmaRegion?.kind === 'flash') {
            insertIntoTree(flashRoot, c.modulePath, `${leafLabel} (init)`, c.size);
          }
        }
      }
    }
  } else {
    // 无 map 文件时，按 ELF 符号聚合 + 补齐段内匿名余量
    let flashSymSum = 0;
    let ramSymSum = 0;
    for (const sym of allSymbols) {
      if (sym.memoryKind === 'flash') {
        insertIntoTree(flashRoot, sym.modulePath, sym.name, sym.size);
        flashSymSum += sym.size;
      } else {
        insertIntoTree(ramRoot, sym.modulePath, sym.name, sym.size);
        ramSymSum += sym.size;
      }
    }
    if (flashUsedBytes > flashSymSum) {
      insertIntoTree(flashRoot, 'unattributed', 'sections-remainder', flashUsedBytes - flashSymSum);
    }
    if (ramUsedBytes > ramSymSum) {
      insertIntoTree(ramRoot, 'unattributed', 'sections-remainder', ramUsedBytes - ramSymSum);
    }
  }

  const prevFlashTreeIdx = input.previousReport
    ? indexTreemapByPath(input.previousReport.flashTreemap)
    : undefined;
  const prevRamTreeIdx = input.previousReport
    ? indexTreemapByPath(input.previousReport.ramTreemap)
    : undefined;

  const flashTreemap = finalizeTree(flashRoot, Math.max(flashRoot.bytes, flashUsedBytes, 1), prevFlashTreeIdx);
  const ramTreemap = finalizeTree(ramRoot, Math.max(ramRoot.bytes, ramUsedBytes, 1), prevRamTreeIdx);

  // 4. `.su` 静态栈帧分析与运行时栈水位联合评估
  const staticStackFrames = parseStackUsageFiles(input.stackUsageFiles);
  const stackRisks = buildStackRiskTable(staticStackFrames, input.runtimeStackSamples);

  return {
    board: input.board,
    regions,
    totals,
    flashTreemap,
    ramTreemap,
    topSymbols,
    topFlashSymbols,
    topRamSymbols,
    allSymbols,
    staticStackFrames,
    stackRisks,
    warnings,
  };
}
