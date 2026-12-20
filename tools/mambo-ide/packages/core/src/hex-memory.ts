// SPDX-License-Identifier: Apache-2.0
/**
 * 原生十六进制内存查看器引擎
 *
 * 特性：
 * - 强制按 4 字节对齐地址与长度读取（保护 Cortex-M AHB-AP），单页上限 4096B 防止阻塞探针
 * - 逐字节 Diff 计算（changedOffsets）与 16B/行 + ASCII 格式化视图
 * - 选中偏移实时多类型解码（u8/i8/u16/i16/u32/i32/f32/ascii/hex/bin）
 * - 安全写保护：默认仅允许写合法 SRAM；显式允许外设写时仍硬拒绝 STM32 FLASH_OPTCR 与 GPIOA SWD 引脚危险区
 * - 内置 robomaster_board_c / robomaster_board_a / dm_mc02 官方地址段快捷预设
 */

import type { SwdTraceTransport } from './swd-profiler.ts';
import {
  ALL_STM32_SRAM_REGIONS,
  BOARD_SPECS,
  isAddressInSram,
  type SramRegion,
  type SupportedBoardId,
} from './types.ts';

export const MAX_HEX_MEMORY_PAGE_BYTES = 4096;
export const HEX_MEMORY_ROW_WIDTH = 16;
const SWD_CHUNK_BYTES = 1024;

export interface HexMemoryRow {
  address: number;
  addressHex: string;
  bytes: number[];
  hexCells: string[];
  ascii: string;
  changedColumns: number[];
}

export interface HexMemoryPage {
  requestedAddress: number;
  requestedLength: number;
  baseAddress: number;
  length: number;
  bytes: Uint8Array;
  changedOffsets: number[];
  rows: HexMemoryRow[];
  timestampMs: number;
}

export interface HexSelectionDecode {
  offset: number;
  availableBytes: number;
  u8: number | null;
  i8: number | null;
  u16: number | null;
  i16: number | null;
  u32: number | null;
  i32: number | null;
  f32: number | null;
  ascii: string;
  hex: string;
  bin: string;
}

export interface WriteMemoryOptions {
  /** 默认 false（仅允许写入合法 SRAM）；显式设为 true 时允许写入非危险外设寄存器 */
  allowPeripheralWrite?: boolean;
  /** 目标板卡 ID，用于精确界定 SRAM 区间 */
  board?: SupportedBoardId | string;
  /** 自定义合法 SRAM 区间（覆盖板卡默认表） */
  sramRegions?: readonly SramRegion[];
  /** 是否在写后回读校验，默认 false */
  verify?: boolean;
}

export interface WriteMemoryResult {
  address: number;
  alignedAddress: number;
  alignedLength: number;
  writtenBytes: number;
}

export interface MemoryPreset {
  id: string;
  label: string;
  category: 'ram' | 'flash' | 'peripheral';
  address: number;
  addressHex: string;
  sizeBytes: number;
  description: string;
}

interface AddressGuardRange {
  readonly name: string;
  readonly start: number;
  readonly end: number; // exclusive
  readonly reason: string;
}

/**
 * 硬拒绝写入危险区（即使 allowPeripheralWrite=true 也绝对禁止修改）：
 * 1. Flash 控制器与选项字节（FLASH_OPTCR 等）—— 误写可触发 RDP Level 2 导致芯片永久锁死
 * 2. GPIOA（PA13=SWDIO / PA14=SWCLK）—— 误改模式寄存器会立刻切断 ST-Link SWD 通信
 * 3. Flash 主程序区 —— 不可直接内存覆盖，必须走标准擦除编程器流程
 */
const HARD_FORBIDDEN_WRITE_RANGES: readonly AddressGuardRange[] = [
  {
    name: 'STM32_FLASH_MAIN',
    start: 0x08000000,
    end: 0x09000000,
    reason: 'Flash 主存储区禁止直接内存写入，请使用固件烧录器流程',
  },
  {
    name: 'STM32F4_OPTION_BYTES',
    start: 0x1fffc000,
    end: 0x1fffc010,
    reason: 'STM32F4 Option Bytes 危险区禁止直接写入',
  },
  {
    name: 'STM32F4_OPTION_BYTES_BANK2',
    start: 0x1ffec000,
    end: 0x1ffec010,
    reason: 'STM32F4 Bank2 Option Bytes 危险区禁止直接写入',
  },
  {
    name: 'STM32F4_GPIOA_SWD',
    start: 0x40020000,
    end: 0x40020400,
    reason: 'STM32F4 GPIOA 包含 PA13(SWDIO)/PA14(SWCLK) 引脚，禁止直接写入以保护 ST-Link 连接',
  },
  {
    name: 'STM32F4_FLASH_CTRL_OPTCR',
    start: 0x40023c00,
    end: 0x40024000,
    reason: 'STM32F4 FLASH 控制器（含 FLASH_OPTCR）为高危锁片区，禁止直接写入',
  },
  {
    name: 'STM32H7_FLASH_CTRL_OPTCR',
    start: 0x52002000,
    end: 0x52003000,
    reason: 'STM32H7 FLASH 控制器（含 FLASH_OPTCR / OPTSR）为高危锁片区，禁止直接写入',
  },
  {
    name: 'STM32H7_GPIOA_SWD',
    start: 0x58020000,
    end: 0x58020400,
    reason: 'STM32H7 GPIOA 包含 PA13(SWDIO)/PA14(SWCLK) 引脚，禁止直接写入以保护 ST-Link 连接',
  },
];

/** STM32F4 / H7 常规片上外设地址总区间 */
const STM32_PERIPHERAL_START = 0x40000000;
const STM32_PERIPHERAL_END = 0x60000000;

function formatHex32(addr: number): string {
  return `0x${(addr >>> 0).toString(16).padStart(8, '0')}`;
}

function rangesOverlap(aStart: number, aEnd: number, bStart: number, bEnd: number): boolean {
  return aStart < bEnd && bStart < aEnd;
}

function resolveSramRegionsForBoard(
  board?: SupportedBoardId | string,
  override?: readonly SramRegion[]
): readonly SramRegion[] {
  if (override && override.length > 0) return override;
  if (board) {
    const spec = BOARD_SPECS[board as SupportedBoardId];
    if (spec) return spec.validSramRegions;
    const lower = board.toLowerCase();
    if (lower.includes('mc02') || lower.includes('h7')) {
      return BOARD_SPECS.dm_mc02.validSramRegions;
    }
    if (lower.includes('board_a') || lower.includes('f427')) {
      return BOARD_SPECS.robomaster_board_a.validSramRegions;
    }
    if (lower.includes('board_c') || lower.includes('f407')) {
      return BOARD_SPECS.robomaster_board_c.validSramRegions;
    }
  }
  return ALL_STM32_SRAM_REGIONS;
}

async function readAlignedMemoryChunked(
  transport: SwdTraceTransport,
  alignedBase: number,
  alignedLength: number
): Promise<Uint8Array> {
  if (alignedLength <= SWD_CHUNK_BYTES && (alignedBase & 0x3ff) + alignedLength <= 0x400) {
    const buf = await transport.readMemory(alignedBase, alignedLength);
    if (buf.byteLength < alignedLength) {
      throw new Error(
        `读取内存 @ ${formatHex32(alignedBase)} 返回字节不足: 期望 ${alignedLength}B，实际 ${buf.byteLength}B`
      );
    }
    return buf.byteLength === alignedLength ? buf : buf.subarray(0, alignedLength);
  }

  const out = new Uint8Array(alignedLength);
  let offset = 0;
  while (offset < alignedLength) {
    const curAddr = (alignedBase + offset) >>> 0;
    // 遵循 ARM AHB-AP TAR 1KB 自动递增边界，避免跨页回绕
    const tarPageRemain = 0x400 - (curAddr & 0x3ff);
    const partLen = Math.min(SWD_CHUNK_BYTES, tarPageRemain, alignedLength - offset);
    const chunk = await transport.readMemory(curAddr, partLen);
    if (chunk.byteLength < partLen) {
      throw new Error(
        `读取内存 @ ${formatHex32(curAddr)} 返回字节不足: 期望 ${partLen}B，实际 ${chunk.byteLength}B`
      );
    }
    out.set(chunk.subarray(0, partLen), offset);
    offset += partLen;
  }
  return out;
}

/**
 * 读取对齐后的十六进制内存页（强制 4 字节对齐、最大 4096 字节），计算逐字节 Diff 与 16B/行视图
 */
export async function readMemoryPage(
  transport: SwdTraceTransport,
  baseAddress: number,
  length: number,
  previousBytes?: Uint8Array
): Promise<HexMemoryPage> {
  if (!Number.isFinite(baseAddress) || baseAddress < 0) {
    throw new Error(`无效内存基地址: ${String(baseAddress)}`);
  }
  if (!Number.isFinite(length) || length <= 0) {
    throw new Error(`内存读取长度必须为正数: ${String(length)}`);
  }

  const reqAddr = baseAddress >>> 0;
  const reqLen = Math.floor(length);
  const alignedBase = (reqAddr & ~3) >>> 0;
  const leadPad = reqAddr - alignedBase;
  const alignedRawLen = ((leadPad + reqLen + 3) & ~3) >>> 0;
  const clampedLen = Math.min(MAX_HEX_MEMORY_PAGE_BYTES, Math.max(4, alignedRawLen)) & ~3;

  const bytes = await readAlignedMemoryChunked(transport, alignedBase, clampedLen);

  const changedOffsets: number[] = [];
  const changedSet = new Set<number>();
  if (previousBytes && previousBytes.byteLength > 0) {
    const cmpLen = Math.min(bytes.byteLength, previousBytes.byteLength);
    for (let i = 0; i < cmpLen; i++) {
      if (bytes[i] !== previousBytes[i]) {
        changedOffsets.push(i);
        changedSet.add(i);
      }
    }
  }

  const rows: HexMemoryRow[] = [];
  for (let rowOff = 0; rowOff < bytes.byteLength; rowOff += HEX_MEMORY_ROW_WIDTH) {
    const rowEnd = Math.min(rowOff + HEX_MEMORY_ROW_WIDTH, bytes.byteLength);
    const rowBytes: number[] = [];
    const hexCells: string[] = [];
    const changedColumns: number[] = [];
    let ascii = '';

    for (let idx = rowOff; idx < rowEnd; idx++) {
      const b = bytes[idx];
      const col = idx - rowOff;
      rowBytes.push(b);
      hexCells.push(b.toString(16).toUpperCase().padStart(2, '0'));
      ascii += b >= 0x20 && b <= 0x7e ? String.fromCharCode(b) : '.';
      if (changedSet.has(idx)) {
        changedColumns.push(col);
      }
    }

    const rowAddr = (alignedBase + rowOff) >>> 0;
    rows.push({
      address: rowAddr,
      addressHex: formatHex32(rowAddr),
      bytes: rowBytes,
      hexCells,
      ascii,
      changedColumns,
    });
  }

  return {
    requestedAddress: reqAddr,
    requestedLength: reqLen,
    baseAddress: alignedBase,
    length: bytes.byteLength,
    bytes,
    changedOffsets,
    rows,
    timestampMs: Date.now(),
  };
}

/**
 * 从字节缓冲区的指定偏移实时解码小端多类型标量与文本表示
 */
export function decodeSelectionAt(bytes: Uint8Array, offset: number): HexSelectionDecode {
  const idx = Math.floor(offset);
  if (idx < 0 || idx >= bytes.byteLength) {
    return {
      offset: idx,
      availableBytes: 0,
      u8: null,
      i8: null,
      u16: null,
      i16: null,
      u32: null,
      i32: null,
      f32: null,
      ascii: '',
      hex: '',
      bin: '',
    };
  }

  const availableBytes = bytes.byteLength - idx;
  const dv = new DataView(bytes.buffer, bytes.byteOffset + idx, availableBytes);
  const u8 = dv.getUint8(0);
  const i8 = dv.getInt8(0);
  const u16 = availableBytes >= 2 ? dv.getUint16(0, true) : null;
  const i16 = availableBytes >= 2 ? dv.getInt16(0, true) : null;
  const u32 = availableBytes >= 4 ? dv.getUint32(0, true) : null;
  const i32 = availableBytes >= 4 ? dv.getInt32(0, true) : null;
  const f32 = availableBytes >= 4 ? dv.getFloat32(0, true) : null;
  const ascii = u8 >= 0x20 && u8 <= 0x7e ? String.fromCharCode(u8) : '.';
  const hex = `0x${u8.toString(16).toUpperCase().padStart(2, '0')}`;
  const bin = `0b${u8.toString(2).padStart(8, '0')}`;

  return {
    offset: idx,
    availableBytes,
    u8,
    i8,
    u16,
    i16,
    u32,
    i32,
    f32,
    ascii,
    hex,
    bin,
  };
}

function assertWriteAddressAllowed(
  rawAddr: number,
  rawLen: number,
  alignedStart: number,
  alignedLen: number,
  options?: WriteMemoryOptions
): void {
  const rawEnd = rawAddr + rawLen;
  const alignedEnd = alignedStart + alignedLen;
  if (rawEnd < rawAddr || alignedEnd < alignedStart) {
    throw new Error(`内存写入地址溢出: ${formatHex32(rawAddr)} + ${rawLen}`);
  }

  // 1. 任何模式均先检查硬拒绝危险区（FLASH_OPTCR / GPIOA SWD / Flash 主存）
  for (const guard of HARD_FORBIDDEN_WRITE_RANGES) {
    if (
      rangesOverlap(rawAddr, rawEnd, guard.start, guard.end) ||
      rangesOverlap(alignedStart, alignedEnd, guard.start, guard.end)
    ) {
      throw new Error(
        `危险地址写入硬拦截 [${guard.name}] @ ${formatHex32(rawAddr)} (len=${rawLen}B)：${guard.reason}`
      );
    }
  }

  const sramRegions = resolveSramRegionsForBoard(options?.board, options?.sramRegions);
  const inSram =
    isAddressInSram(rawAddr, rawLen, sramRegions) &&
    isAddressInSram(alignedStart, alignedLen, sramRegions);

  if (inSram) return;

  if (!options?.allowPeripheralWrite) {
    throw new Error(
      `内存写入越界拦截：${formatHex32(rawAddr)} (len=${rawLen}B) 不在合法 SRAM 区间；若需写入外设寄存器请显式开启 allowPeripheralWrite`
    );
  }

  // 2. 允许外设写入时，仍限定在片上外设地址段（0x40000000..0x5FFFFFFF）
  if (
    alignedStart < STM32_PERIPHERAL_START ||
    alignedEnd > STM32_PERIPHERAL_END
  ) {
    throw new Error(
      `外设写入越界拦截：${formatHex32(rawAddr)} (len=${rawLen}B) 未落在 STM32 合法外设地址段 (0x40000000-0x5FFFFFFF)`
    );
  }
}

/**
 * 安全写入目标内存字节（默认仅允许 SRAM；外设需显式授权且硬拒绝 FLASH_OPTCR 与 GPIOA SWD 引脚），
 * 内部采用 4 字节对齐 RMW（读-改-写）保护 AHB-AP。
 */
export async function writeMemoryBytes(
  transport: SwdTraceTransport,
  address: number,
  data: Uint8Array,
  options?: WriteMemoryOptions
): Promise<WriteMemoryResult> {
  if (!Number.isFinite(address) || address < 0) {
    throw new Error(`无效内存写入地址: ${String(address)}`);
  }
  if (data.byteLength === 0) {
    throw new Error('待写入字节数据不能为空');
  }
  if (data.byteLength > MAX_HEX_MEMORY_PAGE_BYTES) {
    throw new Error(
      `单次写入字节数 (${data.byteLength}B) 超过安全上限 (${MAX_HEX_MEMORY_PAGE_BYTES}B)`
    );
  }
  if (typeof transport.writeMem32 !== 'function') {
    throw new Error(`当前 SWD 探针 (${transport.probeName}) 不支持内存写入`);
  }

  const rawAddr = address >>> 0;
  const alignedStart = (rawAddr & ~3) >>> 0;
  const alignedEnd = ((rawAddr + data.byteLength + 3) & ~3) >>> 0;
  const alignedLen = alignedEnd - alignedStart;

  assertWriteAddressAllowed(rawAddr, data.byteLength, alignedStart, alignedLen, options);

  const relOffset = (rawAddr - alignedStart) >>> 0;
  const writeBuf = new Uint8Array(alignedLen);
  const needLeadRmw = relOffset !== 0;
  const needTailRmw = relOffset + data.byteLength !== alignedLen;

  if (needLeadRmw) {
    const headWord = (await transport.readMem32(alignedStart)) >>> 0;
    new DataView(writeBuf.buffer, 0, 4).setUint32(0, headWord, true);
  }
  if (needTailRmw && (alignedLen > 4 || !needLeadRmw)) {
    const tailAddr = (alignedEnd - 4) >>> 0;
    const tailWord = (await transport.readMem32(tailAddr)) >>> 0;
    new DataView(writeBuf.buffer, alignedLen - 4, 4).setUint32(0, tailWord, true);
  }

  writeBuf.set(data, relOffset);

  const dv = new DataView(writeBuf.buffer, writeBuf.byteOffset, writeBuf.byteLength);
  for (let off = 0; off < alignedLen; off += 4) {
    const word = dv.getUint32(off, true);
    await transport.writeMem32((alignedStart + off) >>> 0, word);
  }

  if (options?.verify) {
    const verifyBuf = await readAlignedMemoryChunked(transport, alignedStart, alignedLen);
    for (let i = 0; i < data.byteLength; i++) {
      const actual = verifyBuf[relOffset + i];
      if (actual !== data[i]) {
        throw new Error(
          `写入回读校验失败 @ ${formatHex32(rawAddr + i)}: 期望 0x${data[i]
            .toString(16)
            .padStart(2, '0')}，实际 0x${actual.toString(16).padStart(2, '0')}`
        );
      }
    }
  }

  return {
    address: rawAddr,
    alignedAddress: alignedStart,
    alignedLength: alignedLen,
    writtenBytes: data.byteLength,
  };
}

function makePreset(
  id: string,
  label: string,
  category: MemoryPreset['category'],
  address: number,
  sizeBytes: number,
  description: string
): MemoryPreset {
  return {
    id,
    label,
    category,
    address: address >>> 0,
    addressHex: formatHex32(address),
    sizeBytes,
    description,
  };
}

/**
 * 返回目标开发板常用内存与片上外设快捷跳转预设段（依据 RM0090 / RM0468）
 */
export function getBoardMemoryPresets(board: SupportedBoardId | string): MemoryPreset[] {
  const lower = String(board || '').toLowerCase();

  if (lower === 'dm_mc02' || lower.includes('mc02') || lower.includes('h7')) {
    return [
      makePreset('sram', 'SRAM (AXI SRAM)', 'ram', 0x24000000, 320 * 1024, 'STM32H723 主 AXI SRAM (320KB)'),
      makePreset('dtcm', 'DTCM', 'ram', 0x20000000, 128 * 1024, 'STM32H723 零等待数据紧耦合内存 (128KB)'),
      makePreset('flash', 'FLASH', 'flash', 0x08000000, 1024 * 1024, 'STM32H723 片上主 Flash (1MB)'),
      makePreset('rcc', 'RCC', 'peripheral', 0x58024400, 0x400, '复位与时钟控制器 (D3 AHB4)'),
      makePreset('can1', 'CAN1 (FDCAN1)', 'peripheral', 0x4000a000, 0x400, 'FDCAN1 控制器寄存器 (APB1H)'),
      makePreset('tim1', 'TIM1', 'peripheral', 0x40010000, 0x400, '高级控制定时器 TIM1 (APB2)'),
      makePreset('spi1', 'SPI1', 'peripheral', 0x40013000, 0x400, '高速 SPI1 控制器（IMU 常用，APB2）'),
    ];
  }

  if (lower === 'robomaster_board_a' || lower.includes('board_a') || lower.includes('f427')) {
    return [
      makePreset('sram', 'SRAM', 'ram', 0x20000000, 192 * 1024, 'STM32F427 主 SRAM1+2+3 (192KB)'),
      makePreset('ccm', 'CCM', 'ram', 0x10000000, 64 * 1024, 'STM32F427 内核耦合内存 CCM RAM (64KB)'),
      makePreset('flash', 'FLASH', 'flash', 0x08000000, 2048 * 1024, 'STM32F427 片上双 Bank Flash (2MB)'),
      makePreset('rcc', 'RCC', 'peripheral', 0x40023800, 0x400, '复位与时钟控制器 (AHB1)'),
      makePreset('can1', 'CAN1', 'peripheral', 0x40006400, 0x400, 'bxCAN1 控制器寄存器 (APB1)'),
      makePreset('tim1', 'TIM1', 'peripheral', 0x40010000, 0x400, '高级控制定时器 TIM1 (APB2)'),
      makePreset('spi1', 'SPI1', 'peripheral', 0x40013000, 0x400, '高速 SPI1 控制器 (APB2)'),
    ];
  }

  // 默认：robomaster_board_c (STM32F407IG)
  return [
    makePreset('sram', 'SRAM', 'ram', 0x20000000, 128 * 1024, 'STM32F407 主 SRAM1+2 (128KB)'),
    makePreset('ccm', 'CCM', 'ram', 0x10000000, 64 * 1024, 'STM32F407 内核耦合内存 CCM RAM (64KB)'),
    makePreset('flash', 'FLASH', 'flash', 0x08000000, 1024 * 1024, 'STM32F407 片上主 Flash (1MB)'),
    makePreset('rcc', 'RCC', 'peripheral', 0x40023800, 0x400, '复位与时钟控制器 (AHB1)'),
    makePreset('can1', 'CAN1', 'peripheral', 0x40006400, 0x400, 'bxCAN1 控制器寄存器 (APB1)'),
    makePreset('tim1', 'TIM1', 'peripheral', 0x40010000, 0x400, '高级控制定时器 TIM1 (APB2)'),
    makePreset('spi1', 'SPI1', 'peripheral', 0x40013000, 0x400, '高速 SPI1 控制器（BMI088 常用，APB2）'),
  ];
}
