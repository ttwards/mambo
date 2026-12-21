// SPDX-License-Identifier: Apache-2.0
import assert from 'node:assert/strict';
import test from 'node:test';

import {
  BOARD_MEMORY_REGIONS,
  analyzeFirmwareBuild,
  extractModuleFromObjectPath,
  parseElf32,
  parseLinkerMap,
  parseStackUsageFiles,
} from '../src/build-analyzer.ts';
import {
  CORTEX_M_CRASH_REGS,
  inspectCortexMCrash,
  inspectCortexMCrashOffline,
} from '../src/crash-inspector.ts';
import {
  analyzeDeviceTreePinout,
  parseDeviceTree,
  parsePinFromPinctrlRef,
} from '../src/dts-pinout-analyzer.ts';
import {
  lookupMcuPackageFromIndex,
  matchStm32RefNamePattern,
  type Stm32PackageIndex,
} from '../src/stm32-packages.ts';
import { WebUsbStLinkDriver, type UsbDeviceLike } from '../src/webusb-stlink.ts';
import { WebHidCmsisDapDriver, type HidDeviceLike } from '../src/webhid-cmsis-dap.ts';
import {
  applyKconfigEditsToPrjConf,
  buildPyodideConfigCodegenScript,
  createBrowserConfigCodegenRunner,
  parseKconfigCatalog,
} from '../src/kconfig-dts-browser.ts';
import { PyodideConfigScheduler } from '../src/pyodide-kconfig-dts.ts';
import type { SwdTraceTransport } from '../src/swd-profiler.ts';

// ==================== 合法 ARM ELF32 二进制测试夹具构造器 ====================

interface FixtureSectionSpec {
  name: string;
  type: number; // 1=PROGBITS, 8=NOBITS
  flags: number; // 0x2=ALLOC, 0x1=WRITE, 0x4=EXEC
  vaddr: number;
  lma?: number;
  size: number;
  data?: Uint8Array;
}

interface FixtureSymbolSpec {
  name: string;
  value: number;
  size: number;
  type: number; // 1=OBJECT, 2=FUNC
  bind?: number; // 1=GLOBAL
  sectionName: string;
}

function buildValidArmElf32Fixture(
  sectionsSpec: readonly FixtureSectionSpec[],
  symbolsSpec: readonly FixtureSymbolSpec[]
): Uint8Array {
  const enc = new TextEncoder();

  // 1. 构造 .shstrtab 与 .strtab
  const shstrChunks: number[] = [0];
  const shstrOffsets = new Map<string, number>();
  const addShStr = (s: string): number => {
    const existing = shstrOffsets.get(s);
    if (existing !== undefined) return existing;
    const off = shstrChunks.length;
    shstrOffsets.set(s, off);
    for (const b of enc.encode(s)) shstrChunks.push(b);
    shstrChunks.push(0);
    return off;
  };
  for (const s of sectionsSpec) addShStr(s.name);
  addShStr('.symtab');
  addShStr('.strtab');
  addShStr('.shstrtab');
  const shstrBytes = new Uint8Array(shstrChunks);

  const strtabChunks: number[] = [0];
  const strOffsets = new Map<string, number>();
  const addStr = (s: string): number => {
    const existing = strOffsets.get(s);
    if (existing !== undefined) return existing;
    const off = strtabChunks.length;
    strOffsets.set(s, off);
    for (const b of enc.encode(s)) strtabChunks.push(b);
    strtabChunks.push(0);
    return off;
  };
  for (const sym of symbolsSpec) addStr(sym.name);
  const strtabBytes = new Uint8Array(strtabChunks);

  // 2. 索引每个自定义段（section 0 为 SHT_NULL）
  const secIndexByName = new Map<string, number>();
  sectionsSpec.forEach((s, idx) => secIndexByName.set(s.name, idx + 1));

  // 3. 构造 .symtab（首项为全零 STN_UNDEF）
  const symtabBytes = new Uint8Array((symbolsSpec.length + 1) * 16);
  const symDv = new DataView(symtabBytes.buffer);
  symbolsSpec.forEach((sym, idx) => {
    const off = (idx + 1) * 16;
    const shndx = secIndexByName.get(sym.sectionName) ?? 1;
    const bind = sym.bind ?? 1;
    symDv.setUint32(off + 0, addStr(sym.name), true);
    symDv.setUint32(off + 4, sym.value >>> 0, true);
    symDv.setUint32(off + 8, sym.size >>> 0, true);
    symtabBytes[off + 12] = ((bind & 0xf) << 4) | (sym.type & 0xf);
    symtabBytes[off + 13] = 0;
    symDv.setUint16(off + 14, shndx, true);
  });

  // 4. 规划文件偏移：ELF Header (52B) + Program Headers (N * 32B) + Section Payloads + Section Headers
  const phnum = sectionsSpec.length;
  const phoff = 52;
  let cursor = phoff + phnum * 32;
  const align4 = (v: number) => (v + 3) & ~3;

  const sectionFileOffsets: number[] = [];
  const sectionPayloads: Uint8Array[] = [];
  for (const s of sectionsSpec) {
    cursor = align4(cursor);
    sectionFileOffsets.push(cursor);
    if (s.type === 8) {
      // SHT_NOBITS 不占文件空间
      sectionPayloads.push(new Uint8Array(0));
    } else {
      const payload = new Uint8Array(s.size);
      if (s.data) payload.set(s.data.subarray(0, s.size), 0);
      sectionPayloads.push(payload);
      cursor += payload.byteLength;
    }
  }

  cursor = align4(cursor);
  const symtabOff = cursor;
  cursor += symtabBytes.byteLength;

  cursor = align4(cursor);
  const strtabOff = cursor;
  cursor += strtabBytes.byteLength;

  cursor = align4(cursor);
  const shstrOff = cursor;
  cursor += shstrBytes.byteLength;

  cursor = align4(cursor);
  const shoff = cursor;
  const shnum = 1 + sectionsSpec.length + 3; // NULL + user + .symtab + .strtab + .shstrtab
  const symtabSecIdx = 1 + sectionsSpec.length;
  const strtabSecIdx = symtabSecIdx + 1;
  const shstrSecIdx = strtabSecIdx + 1;

  const totalSize = shoff + shnum * 40;
  const out = new Uint8Array(totalSize);
  const dv = new DataView(out.buffer);

  // ELF32 Header
  dv.setUint32(0, 0x464c457f, true);
  out[4] = 1; // ELFCLASS32
  out[5] = 1; // ELFDATA2LSB
  out[6] = 1; // EV_CURRENT
  dv.setUint16(16, 2, true); // ET_EXEC
  dv.setUint16(18, 40, true); // EM_ARM
  dv.setUint32(20, 1, true); // EV_CURRENT
  dv.setUint32(24, 0x08000101, true); // e_entry
  dv.setUint32(28, phoff, true);
  dv.setUint32(32, shoff, true);
  dv.setUint16(40, 52, true); // e_ehsize
  dv.setUint16(42, 32, true); // e_phentsize
  dv.setUint16(44, phnum, true);
  dv.setUint16(46, 40, true); // e_shentsize
  dv.setUint16(48, shnum, true);
  dv.setUint16(50, shstrSecIdx, true);

  // Program Headers (每个段一个 PT_LOAD，精准携带 p_vaddr 与 p_paddr LMA)
  sectionsSpec.forEach((s, idx) => {
    const off = phoff + idx * 32;
    const filesz = s.type === 8 ? 0 : s.size;
    dv.setUint32(off + 0, 1, true); // PT_LOAD
    dv.setUint32(off + 4, sectionFileOffsets[idx], true);
    dv.setUint32(off + 8, s.vaddr >>> 0, true);
    dv.setUint32(off + 12, (s.lma ?? s.vaddr) >>> 0, true);
    dv.setUint32(off + 16, filesz >>> 0, true);
    dv.setUint32(off + 20, s.size >>> 0, true);
    dv.setUint32(off + 24, 7, true);
    dv.setUint32(off + 28, 4, true);
  });

  // 写入段数据
  sectionsSpec.forEach((_, idx) => {
    if (sectionPayloads[idx].byteLength > 0) {
      out.set(sectionPayloads[idx], sectionFileOffsets[idx]);
    }
  });
  out.set(symtabBytes, symtabOff);
  out.set(strtabBytes, strtabOff);
  out.set(shstrBytes, shstrOff);

  // 写入 Section Headers
  const writeShdr = (
    idx: number,
    name: string,
    type: number,
    flags: number,
    addr: number,
    offset: number,
    size: number,
    link = 0,
    info = 0,
    entsize = 0
  ) => {
    const off = shoff + idx * 40;
    dv.setUint32(off + 0, name ? addShStr(name) : 0, true);
    dv.setUint32(off + 4, type >>> 0, true);
    dv.setUint32(off + 8, flags >>> 0, true);
    dv.setUint32(off + 12, addr >>> 0, true);
    dv.setUint32(off + 16, offset >>> 0, true);
    dv.setUint32(off + 20, size >>> 0, true);
    dv.setUint32(off + 24, link >>> 0, true);
    dv.setUint32(off + 28, info >>> 0, true);
    dv.setUint32(off + 32, 4, true);
    dv.setUint32(off + 36, entsize >>> 0, true);
  };

  sectionsSpec.forEach((s, idx) => {
    writeShdr(idx + 1, s.name, s.type, s.flags, s.vaddr, sectionFileOffsets[idx], s.size);
  });
  writeShdr(symtabSecIdx, '.symtab', 2, 0, 0, symtabOff, symtabBytes.byteLength, strtabSecIdx, 1, 16);
  writeShdr(strtabSecIdx, '.strtab', 3, 0, 0, strtabOff, strtabBytes.byteLength);
  writeShdr(shstrSecIdx, '.shstrtab', 3, 0, 0, shstrOff, shstrBytes.byteLength);

  return out;
}

// ==================== 测试 1-4：build-analyzer ====================

test('1. build-analyzer: 完整 ELF32 + LLD zephyr.map 解析、LMA 归属、Treemap 与 Top 符号', () => {
  const elf = buildValidArmElf32Fixture(
    [
      { name: '.text', type: 1, flags: 0x6, vaddr: 0x08000000, size: 0x1000 },
      { name: '.rodata', type: 1, flags: 0x2, vaddr: 0x08001000, size: 0x400 },
      // .data VMA 在 SRAM，LMA 在 FLASH -> 同时计入 SRAM 与 FLASH
      { name: '.data', type: 1, flags: 0x3, vaddr: 0x20000000, lma: 0x08001400, size: 0x200 },
      { name: '.bss', type: 8, flags: 0x3, vaddr: 0x20000200, size: 0x600 },
      { name: '.ccm_data', type: 8, flags: 0x3, vaddr: 0x10000000, size: 0x100 },
    ],
    [
      { name: 'main', value: 0x08000001, size: 0x600, type: 2, sectionName: '.text' },
      { name: 'dji_motor_ctrl', value: 0x08000601, size: 0x700, type: 2, sectionName: '.text' },
      { name: 'z_sched_next', value: 0x08000d01, size: 0x300, type: 2, sectionName: '.text' },
      { name: 'k_pid_lut', value: 0x08001000, size: 0x400, type: 1, sectionName: '.rodata' },
      { name: 'g_chassis_state', value: 0x20000200, size: 0x500, type: 1, sectionName: '.bss' },
      { name: 'g_fast_ekf', value: 0x10000000, size: 0x100, type: 1, sectionName: '.ccm_data' },
    ]
  );

  const lldMap = `
     VMA      LMA     Size Align Out     In      Symbol
 8000000  8000000     1000     4 .text
 8000000  8000000      600     4         app/src/main.c.obj:(.text.main)
 8000000  8000000      600     4                 main
 8000600  8000600      700     4         modules/mambo/drivers/motor/libdrivers__motor.a(dji_motor.c.obj):(.text.dji_motor_ctrl)
 8000600  8000600      700     4                 dji_motor_ctrl
 8000d00  8000d00      300     4         zephyr/kernel/libkernel.a(sched.c.obj):(.text.z_sched_next)
 8000d00  8000d00      300     4                 z_sched_next
 8001000  8001000      400     4 .rodata
 8001000  8001000      400     4         app/src/pid_lut.c.obj:(.rodata.k_pid_lut)
 8001000  8001000      400     4                 k_pid_lut
20000000  8001400      200     4 .data
20000000  8001400      200     4         app/src/chassis.c.obj:(.data.cfg)
20000200 20000200      600     4 .bss
20000200 20000200      600     4         app/src/chassis.c.obj:(.bss.g_chassis_state)
20000200 20000200      500     4                 g_chassis_state
10000000 10000000      100     4 .ccm_data
10000000 10000000      100     4         modules/mambo/drivers/imu/ekf.c.obj:(.ccm_data.g_fast_ekf)
10000000 10000000      100     4                 g_fast_ekf
`;

  const parsedElf = parseElf32(elf);
  assert.equal(parsedElf.symbols.length, 6);

  const report = analyzeFirmwareBuild({
    board: 'robomaster_board_c',
    elfBytes: elf,
    mapText: lldMap,
  });

  assert.equal(report.warnings.length, 0);
  const flashReg = report.regions.find((r) => r.name === 'FLASH')!;
  const sramReg = report.regions.find((r) => r.name === 'SRAM')!;
  const ccmReg = report.regions.find((r) => r.name === 'CCM')!;

  // FLASH = .text(0x1000) + .rodata(0x400) + .data LMA(0x200) = 0x1600 (5632B)
  assert.equal(flashReg.usedBytes, 0x1600);
  assert.equal(flashReg.sizeBytes, 1024 * 1024);
  // SRAM = .data(0x200) + .bss(0x600) = 0x800 (2048B)
  assert.equal(sramReg.usedBytes, 0x800);
  assert.equal(sramReg.sizeBytes, 128 * 1024);
  // CCM = 0x100 (256B)
  assert.equal(ccmReg.usedBytes, 0x100);
  assert.equal(ccmReg.sizeBytes, 64 * 1024);

  assert.equal(report.totals.flashUsedBytes, 0x1600);
  assert.equal(report.totals.ramUsedBytes, 0x900);

  // Top 符号首位是 dji_motor_ctrl (0x700)，归属模块 drivers/motor
  assert.equal(report.topSymbols[0].name, 'dji_motor_ctrl');
  assert.equal(report.topSymbols[0].modulePath, 'drivers/motor');
  assert.equal(report.topSymbols[0].size, 0x700);

  // Flash Treemap 包含 app、drivers、zephyr 子树
  const flashChildNames = (report.flashTreemap.children ?? []).map((c) => c.name);
  assert.ok(flashChildNames.includes('app'));
  assert.ok(flashChildNames.includes('drivers'));
  assert.ok(flashChildNames.includes('zephyr'));
  assert.equal(report.flashTreemap.bytes, 0x1600);
  assert.equal(report.ramTreemap.bytes, 0x900);
});

test('2. build-analyzer: GNU ld map 解析与 dm_mc02 / robomaster_board_a 硬件内存区规格', () => {
  // 校验板卡硬件规格表
  assert.deepEqual(
    BOARD_MEMORY_REGIONS.dm_mc02.map((r) => [r.name, r.base, r.sizeBytes]),
    [
      ['FLASH', 0x08000000, 1024 * 1024],
      ['DTCM', 0x20000000, 128 * 1024],
      ['AXI_SRAM', 0x24000000, 320 * 1024],
      ['SRAM1_2', 0x30000000, 32 * 1024],
      ['ITCM', 0x00000000, 64 * 1024],
    ]
  );
  assert.deepEqual(
    BOARD_MEMORY_REGIONS.robomaster_board_a.map((r) => [r.name, r.sizeBytes]),
    [
      ['FLASH', 2048 * 1024],
      ['SRAM', 192 * 1024],
      ['CCM', 64 * 1024],
    ]
  );

  const gnuMap = `
Linker script and memory map

.text           0x08000000     0x1200
 .text.dm_motor_send
                0x08000000      0x800 drivers/motor/libdrivers_motor.a(dm_motor.c.obj)
                0x08000000                dm_motor_send
 .text.fast_isr 0x00000000      0x180 app/src/fast_isr.c.obj
                0x00000000                fast_isr

.dtcm_bss       0x20000000      0x400
 .dtcm_bss.buf  0x20000000      0x400 app/src/imu_task.c.obj
                0x20000000                g_dtcm_imu

.axi_bss        0x24000000     0x1000
 .axi_bss.dma   0x24000000     0x1000 drivers/can/fdcan_stm32.c.obj
                0x24000000                g_fdcan_rx_ring

.sram1_dma      0x30000000      0x200
 .sram1_dma.tx  0x30000000      0x200 drivers/spi/spi_dma.c.obj
                0x30000000                g_spi_dma_buf
OUTPUT(zephyr.elf elf32-littlearm)
`;

  const parsedMap = parseLinkerMap(gnuMap);
  assert.equal(parsedMap.format, 'gnu-ld');
  assert.equal(extractModuleFromObjectPath('CMakeFiles/app.dir/src/gimbal/ctrl.c.obj'), 'app/src/gimbal');

  const report = analyzeFirmwareBuild({
    board: 'dm_mc02',
    mapText: gnuMap,
  });

  assert.equal(report.regions.find((r) => r.name === 'FLASH')!.usedBytes, 0x800);
  assert.equal(report.regions.find((r) => r.name === 'ITCM')!.usedBytes, 0x180);
  assert.equal(report.regions.find((r) => r.name === 'DTCM')!.usedBytes, 0x400);
  assert.equal(report.regions.find((r) => r.name === 'AXI_SRAM')!.usedBytes, 0x1000);
  assert.equal(report.regions.find((r) => r.name === 'SRAM1_2')!.usedBytes, 0x200);
  assert.equal(report.topSymbols.find((s) => s.name === 'g_fdcan_rx_ring')?.region, 'AXI_SRAM');
});

test('3. build-analyzer: previousReport 构建前后增量 deltaBytes 对比', () => {
  const elf1 = buildValidArmElf32Fixture(
    [
      { name: '.text', type: 1, flags: 0x6, vaddr: 0x08000000, size: 0x400 },
      { name: '.bss', type: 8, flags: 0x3, vaddr: 0x20000000, size: 0x200 },
    ],
    [
      { name: 'chassis_loop', value: 0x08000001, size: 0x300, type: 2, sectionName: '.text' },
      { name: 'g_buf', value: 0x20000000, size: 0x200, type: 1, sectionName: '.bss' },
    ]
  );
  const elf2 = buildValidArmElf32Fixture(
    [
      { name: '.text', type: 1, flags: 0x6, vaddr: 0x08000000, size: 0x680 },
      { name: '.bss', type: 8, flags: 0x3, vaddr: 0x20000000, size: 0x180 },
    ],
    [
      { name: 'chassis_loop', value: 0x08000001, size: 0x480, type: 2, sectionName: '.text' },
      { name: 'new_filter', value: 0x08000481, size: 0x200, type: 2, sectionName: '.text' },
      { name: 'g_buf', value: 0x20000000, size: 0x180, type: 1, sectionName: '.bss' },
    ]
  );

  const prev = analyzeFirmwareBuild({ board: 'robomaster_board_c', elfBytes: elf1 });
  const curr = analyzeFirmwareBuild({
    board: 'robomaster_board_c',
    elfBytes: elf2,
    previousReport: prev,
  });

  assert.equal(curr.totals.flashDeltaBytes, 0x280);
  assert.equal(curr.totals.ramDeltaBytes, -0x80);
  assert.equal(curr.regions.find((r) => r.name === 'FLASH')!.deltaBytes, 0x280);
  assert.equal(curr.regions.find((r) => r.name === 'SRAM')!.deltaBytes, -0x80);

  const loopSym = curr.allSymbols.find((s) => s.name === 'chassis_loop')!;
  const newSym = curr.allSymbols.find((s) => s.name === 'new_filter')!;
  const bufSym = curr.allSymbols.find((s) => s.name === 'g_buf')!;
  assert.equal(loopSym.deltaBytes, 0x180);
  assert.equal(newSym.deltaBytes, 0x200);
  assert.equal(bufSym.deltaBytes, -0x80);
  assert.equal(curr.flashTreemap.deltaBytes, 0x280);
});

test('4. build-analyzer: .su 静态栈帧分析与运行时 0xAA 栈水位联合风险评估', () => {
  const suFiles = {
    'app/src/ekf.c.su': [
      'app/src/ekf.c:42:6:ekf_thread_entry\t640\tstatic',
      'app/src/ekf.c:120:6:matrix_invert_vla\t320\tdynamic',
      'app/src/chassis.c:18:6:chassis_task\t128\tstatic',
      'app/src/heavy.c:9:6:huge_local_buf_fn\t1280\tstatic',
    ].join('\n'),
  };

  const frames = parseStackUsageFiles(suFiles);
  assert.equal(frames.length, 4);
  assert.equal(frames[0].functionName, 'huge_local_buf_fn');
  assert.equal(frames[0].riskLevel, 'critical');

  const report = analyzeFirmwareBuild({
    board: 'robomaster_board_c',
    stackUsageFiles: suFiles,
    runtimeStackSamples: [
      { name: 'ekf_thread', usedBytes: 1850, totalBytes: 2048 }, // 90.3% critical
      { name: 'chassis_task', usedBytes: 800, totalBytes: 2048 }, // 39% ok
      { name: 'can_rx', usedBytes: 800, totalBytes: 1024 }, // 78.1% + free(224) < maxStatic(1280) -> critical
    ],
  });

  const ekfRisk = report.stackRisks.find((r) => r.name === 'ekf_thread')!;
  assert.equal(ekfRisk.riskLevel, 'critical');
  assert.equal(ekfRisk.source, 'runtime+static');
  assert.equal(ekfRisk.staticFrameBytes, 640);

  const vlaRisk = report.stackRisks.find((r) => r.name === 'matrix_invert_vla')!;
  assert.equal(vlaRisk.riskLevel, 'warning');
  assert.match(vlaRisk.reason, /动态栈帧/);

  const chassisRisk = report.stackRisks.find((r) => r.name === 'chassis_task')!;
  assert.equal(chassisRisk.riskLevel, 'ok');
});

// ==================== 测试 5-7：dts-pinout-analyzer ====================

const ROBOMASTER_C_FLATTENED_DTS = `/dts-v1/;

/ {
	model = "DJI Robomaster Development Board C";
	compatible = "dji,robomaster-board-c";

	soc {
		pinctrl: pin-controller@40020000 {
			compatible = "st,stm32-pinctrl";
			spi1_mosi_pa7: spi1_mosi_pa7 { pinmux = <0x00e5>; };
			spi1_miso_pb4: spi1_miso_pb4 { pinmux = <0x0285>; };
			spi1_sck_pb3: spi1_sck_pb3 { pinmux = <0x0265>; };
			usart1_tx_pa9: usart1_tx_pa9 { pinmux = <0x0127>; };
			usart1_rx_pb7: usart1_rx_pb7 { pinmux = <0x02e7>; };
			can1_rx_pd0: can1_rx_pd0 { pinmux = <0x0609>; };
			can1_tx_pd1: can1_tx_pd1 { pinmux = <0x0629>; };
			i2c3_sda_pc9: i2c3_sda_pc9 { pinmux = <0x0524>; };
			i2c3_scl_pa8: i2c3_scl_pa8 { pinmux = <0x0104>; };
			usb_otg_fs_dm_pa11: usb_otg_fs_dm_pa11 { pinmux = <0x016a>; };
			usb_otg_fs_dp_pa12: usb_otg_fs_dp_pa12 { pinmux = <0x018a>; };
		};

		spi1: spi@40013000 {
			compatible = "st,stm32-spi";
			status = "okay";
			cs-gpios = <&gpioa 4 1>, <&gpiob 0 1>;
			pinctrl-0 = <&spi1_mosi_pa7 &spi1_miso_pb4 &spi1_sck_pb3>;
			pinctrl-names = "default";

			bmi08x_accel: bmi08x_accel@0 {
				compatible = "bosch,bmi08x-accel";
				status = "okay";
				reg = <0>;
				spi-max-frequency = <8000000>;
				int-gpios = <&gpioc 4 0>;
			};

			bmi08x_gyro: bmi08x_gyro@1 {
				compatible = "bosch,bmi08x-gyro";
				status = "okay";
				reg = <1>;
				spi-max-frequency = <8000000>;
				int-gpios = <&gpioc 5 0>;
			};
		};

		usart1: serial@40011000 {
			compatible = "st,stm32-usart";
			status = "okay";
			current-speed = <115200>;
			pinctrl-0 = <&usart1_tx_pa9 &usart1_rx_pb7>;
			dmas = <&dma2 7 4 0x20440 0x03>, <&dma2 5 4 0x20480 0x03>;
			dma-names = "tx", "rx";
		};

		can1: can@40006400 {
			compatible = "st,stm32-bxcan";
			status = "okay";
			bitrate = <1000000>;
			pinctrl-0 = <&can1_rx_pd0 &can1_tx_pd1>;
		};

		i2c3: i2c@40005c00 {
			compatible = "st,stm32-i2c-v1";
			status = "okay";
			clock-frequency = <400000>;
			pinctrl-0 = <&i2c3_sda_pc9 &i2c3_scl_pa8>;
			ist8310: ist8310@e {
				compatible = "isentek,ist8310";
				reg = <0xe>;
				supply-gpios = <&gpiog 6 1>;
			};
		};

		zephyr_udc0: usbotg_fs: otgfs@50000000 {
			compatible = "st,stm32-otgfs";
			status = "okay";
			pinctrl-0 = <&usb_otg_fs_dm_pa11 &usb_otg_fs_dp_pa12>;
			cdc_acm_uart0: cdc_acm_uart {
				compatible = "zephyr,cdc-acm-uart";
			};
		};

		spi3: spi@40003c00 {
			compatible = "st,stm32-spi";
			status = "disabled";
			pinctrl-0 = <&spi1_sck_pb3>;
		};
	};
};
`;

test('5. dts-pinout-analyzer: 解析大疆 C 板展平 zephyr.dts 外设清单、摘要与精确行号', () => {
  const tree = parseDeviceTree(ROBOMASTER_C_FLATTENED_DTS);
  assert.ok(tree.labelToNode.has('spi1'));
  assert.ok(tree.labelToNode.has('bmi08x_accel'));

  const report = analyzeDeviceTreePinout(ROBOMASTER_C_FLATTENED_DTS, 'robomaster_board_c');
  assert.equal(report.conflicts.length, 0);
  assert.equal(report.healthScore, 100);
  assert.equal(report.healthGrade, 'excellent');

  // disabled 的 spi3 不得出现
  assert.equal(report.peripherals.find((p) => p.label === 'spi3'), undefined);

  const spi1 = report.peripherals.find((p) => p.label === 'spi1')!;
  assert.equal(spi1.category, 'SPI');
  assert.equal(spi1.children.length, 2);
  assert.match(spi1.summary, /SPI1 -> bmi08x_accel \/ bmi08x_gyro/);
  assert.match(spi1.summary, /8 MHz/);
  assert.match(spi1.summary, /No DMA/);
  assert.match(spi1.summary, /PC4 EXTI4/);

  const can1 = report.peripherals.find((p) => p.label === 'can1')!;
  assert.equal(can1.category, 'CAN');
  assert.match(can1.summary, /1 Mbps/);

  const usart1 = report.peripherals.find((p) => p.label === 'usart1')!;
  assert.equal(usart1.category, 'UART');
  assert.match(usart1.summary, /DMA2 Stream7\/5/);

  // 验证物理引脚反推与精确行号（PC4 来自 bmi08x_accel 的 int-gpios）
  const pc4 = report.pins.find((p) => p.pin === 'PC4')!;
  assert.equal(pc4.peripheral, 'bmi08x_accel');
  assert.match(pc4.signal, /EXTI4/);
  const lines = ROBOMASTER_C_FLATTENED_DTS.split('\n');
  assert.match(lines[pc4.line - 1], /int-gpios = <&gpioc 4/);

  const pa7 = report.pins.find((p) => p.pin === 'PA7')!;
  assert.equal(pa7.peripheral, 'SPI1');
  assert.equal(pa7.signal, 'MOSI');
  assert.match(lines[pa7.line - 1], /spi1_mosi_pa7/);
});

test('6. dts-pinout-analyzer: 自动检出物理引脚冲突 (pin-conflict) 与 DMA Stream 冲突 (dma-conflict)', () => {
  const conflictDts = `/dts-v1/;
/ {
	soc {
		usart3: serial@40004800 {
			compatible = "st,stm32-usart";
			status = "okay";
			current-speed = <100000>;
			pinctrl-0 = <&usart3_tx_pc10 &usart3_rx_pc11>;
			dmas = <&dma1 1 4 0x20480 0>, <&dma1 3 4 0x20440 0>;
			dma-names = "rx", "tx";
		};

		spi2: spi@40003800 {
			compatible = "st,stm32-spi";
			status = "okay";
			pinctrl-0 = <&spi2_sck_pb13 &spi2_mosi_pc10>;
			dmas = <&dma1 3 0 0x20480 0>, <&dma1 4 0 0x20440 0>;
			dma-names = "rx", "tx";
		};

		timers5: timers@40000c00 {
			compatible = "st,stm32-timers";
			status = "okay";
			pwm5: pwm {
				compatible = "st,stm32-pwm";
				status = "okay";
				pinctrl-0 = <&tim5_ch1_ph10>;
			};
		};

		leds {
			compatible = "gpio-leds";
			status = "okay";
			led_0_b: led_0_b {
				gpios = <&gpioh 10 0>;
			};
		};
	};
};
`;

  const report = analyzeDeviceTreePinout(conflictDts, 'robomaster_board_c');
  const pinConflicts = report.conflicts.filter((c) => c.kind === 'pin-conflict');
  const dmaConflicts = report.conflicts.filter((c) => c.kind === 'dma-conflict');

  assert.equal(pinConflicts.length, 2);
  assert.ok(pinConflicts.some((c) => c.resource === 'PC10'));
  assert.ok(pinConflicts.some((c) => c.resource === 'PH10'));

  assert.equal(dmaConflicts.length, 1);
  assert.equal(dmaConflicts[0].resource, 'DMA1 Stream3');
  assert.equal(dmaConflicts[0].participants.length, 2);

  // 100 - 2*25 - 1*20 = 30 -> critical
  assert.equal(report.healthScore, 30);
  assert.equal(report.healthGrade, 'critical');
  assert.equal(report.boardSummary.pinConflictCount, 2);
  assert.equal(report.boardSummary.dmaConflictCount, 1);
});

test('7. dts-pinout-analyzer: STM32H7 dm_mc02 DMAMUX 通道冲突与特殊引脚后缀 (_pc2_c) 解析', () => {
  const p = parsePinFromPinctrlRef('spi2_miso_pc2_c');
  assert.deepEqual(p, { pin: 'PC2', port: 'C', pinNumber: 2, signal: 'MISO' });

  const h7Dts = `/dts-v1/;
&spi2 {
	status = "okay";
	pinctrl-0 = <&spi2_sck_pb13 &spi2_miso_pc2_c &spi2_mosi_pc1>;
	dmas = <&dmamux1 2 40 0>, <&dmamux1 1 39 0>;
	dma-names = "tx", "rx";
};
&usart10 {
	status = "okay";
	pinctrl-0 = <&usart10_tx_pe3 &usart10_rx_pe2>;
	dmas = <&dmamux1 2 118 0>;
	dma-names = "tx";
};
`;
  const report = analyzeDeviceTreePinout(h7Dts, 'dm_mc02');
  assert.ok(report.pins.some((pin) => pin.pin === 'PC2' && pin.peripheral === 'SPI2'));
  assert.equal(report.conflicts.length, 1);
  assert.equal(report.conflicts[0].kind, 'dma-conflict');
  assert.equal(report.conflicts[0].resource, 'DMAMUX1 Stream2');
});

test('7b. dts-pinout-analyzer & stm32-packages: UFBGA176/LQFP100 真实封装、数字括号解析修复、okay 冲突与全系列索引通配', () => {
  const boardCDts = `/dts-v1/;
/ {
	leds: leds {
		compatible = "gpio-leds";
		led_0_b: led_0_b {
			gpios = <&gpioh 10 GPIO_ACTIVE_HIGH>;
		};
	};
	buttons {
		compatible = "gpio-keys";
		user_button: button_0 {
			gpios = <&gpioa 0 (GPIO_PULL_UP | GPIO_ACTIVE_LOW)>;
		};
	};
};
&timers5 {
	status = "okay";
	pwm5: pwm {
		status = "okay";
		pinctrl-0 = <&tim5_ch1_ph10>;
	};
};
&usart2 {
	status = "disabled";
	pinctrl-0 = <&usart2_tx_pa0>;
};
`;
  const reportC = analyzeDeviceTreePinout(boardCDts, 'robomaster_board_c');
  assert.equal(reportC.boardSummary.mcu, 'STM32F407IGH6');
  assert.equal(reportC.boardSummary.packageType, 'UFBGA176+25');
  assert.equal(reportC.boardSummary.packageKind, 'BGA');
  assert.equal(reportC.packageSpec?.totalPositions, 201);
  assert.equal(reportC.packageSpec?.gpioCount, 140);
  // 数字 0 后跟空格+括号表达式绝不能被误拼为函数调用，PA0 必须正确解析
  const pa0 = reportC.pins.find((p) => p.pin === 'PA0');
  assert.ok(pa0, '应正确解析 user_button 的 PA0 引脚');
  assert.equal(pa0?.packagePosition, 'N3');
  // disabled 的 usart2 不得与 PA0 产生冲突；但 okay 的 pwm5 与隐式 okay 的 led_0_b 抢 PH10 必须报冲突
  assert.equal(reportC.conflicts.length, 1);
  assert.equal(reportC.conflicts[0].resource, 'PH10');
  assert.match(reportC.conflicts[0].message, /L13/);
  assert.match(reportC.conflicts[0].message, /status="okay"/);

  // 通过 overlay 将 leds 改为 status = "disabled" 后，PH10 冲突必须清零
  const resolvedDts = `${boardCDts}\n&leds { status = "disabled"; };\n`;
  const resolvedReport = analyzeDeviceTreePinout(resolvedDts, 'robomaster_board_c');
  assert.equal(resolvedReport.conflicts.length, 0);

  // dm_mc02 必须解析为真 LQFP100 封装
  const mc02Report = analyzeDeviceTreePinout(`/dts-v1/; &usart2 { status = "okay"; pinctrl-0 = <&usart3_de_pb14>; };`, 'dm_mc02');
  assert.equal(mc02Report.boardSummary.packageType, 'LQFP100');
  assert.equal(mc02Report.boardSummary.packageKind, 'LQFP');
  assert.equal(mc02Report.packageSpec?.totalPositions, 100);
  assert.equal(mc02Report.pins.find((p) => p.pin === 'PB14')?.packagePosition, '53');

  // 通用全系列 ST 官方索引通配查询（支持任意新 STM32 型号）
  assert.equal(matchStm32RefNamePattern('STM32F407I(E-G)Hx', 'STM32F407IGH6'), true);
  assert.equal(matchStm32RefNamePattern('STM32H743V(G-I)Tx', 'STM32H743VIT6'), true);
  assert.equal(matchStm32RefNamePattern('STM32H743V(G-I)Tx', 'STM32H743VIH6'), false);
  const mockIndex: Stm32PackageIndex = {
    schemaVersion: 1,
    layouts: [
      {
        package: 'LQFP64',
        pins: [
          ['1', 'VBAT'],
          ['3', 'PC14-OSC32_IN'],
          ['4', 'PC15-OSC32_OUT'],
          ['5', 'PH0-OSC_IN'],
          ['6', 'PH1-OSC_OUT'],
          ['14', 'PA0-WKUP'],
          ['15', 'PA1'],
          ['16', 'PC2_C'],
          ['64', 'VDD'],
        ],
      },
    ],
    mcus: { 'STM32G474R(B-C-E)Tx': 0 },
  };
  const g474Pkg = lookupMcuPackageFromIndex('STM32G474RET6', mockIndex);
  assert.equal(g474Pkg?.displayName, 'LQFP64');
  assert.equal(g474Pkg?.kind, 'LQFP');
  assert.equal(g474Pkg?.gpioCount, 7);
  assert.equal(g474Pkg?.pins.find((p) => p.pos === '3')?.gpio, 'PC14');
  assert.equal(g474Pkg?.pins.find((p) => p.pos === '5')?.gpio, 'PH0');
  assert.equal(g474Pkg?.pins.find((p) => p.pos === '14')?.gpio, 'PA0');
  assert.equal(g474Pkg?.pins.find((p) => p.pos === '16')?.gpio, 'PC2');
});

test('7c. webusb-stlink & webhid-cmsis-dap: open() 握手失败自动回滚 releaseInterface + close()，绝不泄漏句柄', async () => {
  let usbReleased = 0;
  let usbClosed = 0;
  const failingUsbDevice: UsbDeviceLike = {
    vendorId: 0x0483,
    productId: 0x3748,
    productName: 'Mock ST-Link',
    opened: false,
    configuration: {
      configurationValue: 1,
      interfaces: [
        {
          interfaceNumber: 0,
          alternate: {
            alternateSetting: 0,
            endpoints: [
              { endpointNumber: 1, direction: 'in', type: 'bulk' },
              { endpointNumber: 2, direction: 'out', type: 'bulk' },
            ],
          },
        },
      ],
    },
    configurations: [],
    async open() {
      this.opened = true;
    },
    async close() {
      usbClosed += 1;
      this.opened = false;
    },
    async selectConfiguration() {},
    async claimInterface() {},
    async releaseInterface() {
      usbReleased += 1;
    },
    async transferOut() {
      throw new Error('simulated USB stall during handshake');
    },
    async transferIn() {
      return { status: 'ok' };
    },
  };
  const stDriver = new WebUsbStLinkDriver(failingUsbDevice);
  await assert.rejects(() => stDriver.open(), /simulated USB stall/);
  assert.equal(usbReleased, 1, 'open() 失败时必须释放已 claim 的 USB 接口');
  assert.equal(usbClosed, 1, 'open() 失败时必须关闭 USB 设备句柄');
  assert.equal(failingUsbDevice.opened, false);

  let hidClosed = 0;
  const failingHidDevice: HidDeviceLike = {
    vendorId: 0x0d28,
    productId: 0x0204,
    productName: 'Mock CMSIS-DAP',
    opened: false,
    async open() {
      this.opened = true;
    },
    async close() {
      hidClosed += 1;
      this.opened = false;
    },
    async sendReport() {},
    addEventListener() {
      throw new Error('simulated HID listener attach failure');
    },
    removeEventListener() {},
  };
  const dapDriver = new WebHidCmsisDapDriver(failingHidDevice);
  await assert.rejects(() => dapDriver.open(), /simulated HID listener/);
  assert.equal(hidClosed, 1, 'CMSIS-DAP open() 失败时必须关闭 HID 设备句柄');
  assert.equal(failingHidDevice.opened, false);
});

// ==================== 测试 8-10：crash-inspector ====================

test('8. crash-inspector: 在线 SWD + FPU 扩展压栈帧 + 8B 对齐 + ELF Thumb BL/BLX 多帧调用栈反解与空指针诊断', async () => {
  // 构造包含 3 个函数的真实 Thumb 机器码段：
  // 0x08000100: chassis_main (size 0x40)，在 0x08000110 放 32-bit Thumb-2 BL 指令 (0xF000, 0xF810)，返回地址 0x08000115
  // 0x08000200: motor_update (size 0x40)，在 0x08000214 放 16-bit Thumb BLX r3 (0x4798)，返回地址 0x08000217
  // 0x08000300: pid_compute  (size 0x40)，在 0x08000310 崩溃（空指针解引用）
  const textBytes = new Uint8Array(0x400);
  const textDv = new DataView(textBytes.buffer);
  // BL @ 0x08000110 -> offset 0x110 (rel to 0x08000000)
  textDv.setUint16(0x110, 0xf000, true);
  textDv.setUint16(0x112, 0xf810, true);
  // BLX r3 @ 0x08000214 -> 0100 0111 1 0011 000 = 0x4798
  textDv.setUint16(0x214, 0x4798, true);
  // 噪声位置 0x08000130 放 NOP (0xBF00)，用来验证不会误把非 BL 返回地址收进调用栈
  textDv.setUint16(0x12c, 0xbf00, true);
  textDv.setUint16(0x12e, 0xbf00, true);

  const elf = buildValidArmElf32Fixture(
    [{ name: '.text', type: 1, flags: 0x6, vaddr: 0x08000000, size: textBytes.byteLength, data: textBytes }],
    [
      { name: 'chassis_main', value: 0x08000101, size: 0x40, type: 2, sectionName: '.text' },
      { name: 'motor_update', value: 0x08000201, size: 0x40, type: 2, sectionName: '.text' },
      { name: 'pid_compute', value: 0x08000301, size: 0x40, type: 2, sectionName: '.text' },
    ]
  );

  // 构造模拟 PSP 异常压栈内存（@ 0x20001000）：
  // EXC_RETURN = 0xFFFFFFED (Thread mode, PSP, bit4=0 含 18 字 FPU 扩展帧)
  // xPSR = 0x01000200 (bit9=1 -> 有 4 字节 8B 对齐填充)，总压栈 = 104 + 4 = 108B -> callerSp = 0x2000106C
  const pspBase = 0x20001000;
  const sramBuf = new Uint8Array(256);
  const sramDv = new DataView(sramBuf.buffer);
  sramDv.setUint32(0, 0x00000000, true); // R0 = NULL
  sramDv.setUint32(4, 0x11111111, true); // R1
  sramDv.setUint32(8, 0x22222222, true); // R2
  sramDv.setUint32(12, 0x33333333, true); // R3
  sramDv.setUint32(16, 0x12121212, true); // R12
  sramDv.setUint32(20, 0x08000217, true); // LR -> motor_update+0x14 (BLX r3 返回点)
  sramDv.setUint32(24, 0x08000310, true); // PC -> pid_compute+0x10
  sramDv.setUint32(28, 0x01000200, true); // xPSR (Thumb=1, bit9=1 align pad)
  // FPU FPSCR @ offset 32 + 64 = 96
  sramDv.setUint32(96, 0x03000000, true);
  // callerSp 偏移 = 108 (0x6C) 之后放置噪声地址与真实 BL 返回地址
  sramDv.setUint32(108, 0x08000131, true); // 噪声：前一条是 NOP，应被 BL/BLX 校验过滤
  sramDv.setUint32(116, 0x08000115, true); // 真返回地址：前 4 字节是 BL @ 0x08000110 (chassis_main+0x10)

  const regValues = new Map<number, number>([
    [CORTEX_M_CRASH_REGS.CFSR, (1 << 1) | (1 << 7)], // MMFSR.DACCVIOL | MMARVALID
    [CORTEX_M_CRASH_REGS.HFSR, 1 << 30], // FORCED
    [CORTEX_M_CRASH_REGS.DFSR, 1 << 0], // HALTED
    [CORTEX_M_CRASH_REGS.MMFAR, 0x00000018], // 空指针结构体偏移 +0x18
    [CORTEX_M_CRASH_REGS.BFAR, 0],
    [CORTEX_M_CRASH_REGS.AFSR, 0],
    [CORTEX_M_CRASH_REGS.SHCSR, (1 << 16) | (1 << 17) | (1 << 18)],
    [CORTEX_M_CRASH_REGS.ICSR, 3], // HardFault
  ]);

  const mockTransport: SwdTraceTransport = {
    probeName: 'Mock-STLink',
    async readMem32(addr: number): Promise<number> {
      return regValues.get(addr >>> 0) ?? 0;
    },
    async readMemory(addr: number, length: number): Promise<Uint8Array> {
      const out = new Uint8Array(length);
      if (addr >= pspBase && addr < pspBase + sramBuf.byteLength) {
        const off = addr - pspBase;
        out.set(sramBuf.subarray(off, Math.min(sramBuf.byteLength, off + length)), 0);
      }
      return out;
    },
    async close(): Promise<void> {},
  };

  const coreRegMap = new Map<number, number>([
    [13, 0x2001fe00], // SP (MSP in HardFault)
    [14, 0xffffffed], // EXC_RETURN: Thread + PSP + FPU
    [15, 0x08000080], // HardFault_Handler
    [17, 0x2001fe00], // MSP
    [18, pspBase], // PSP
  ]);

  const report = await inspectCortexMCrash({
    board: 'robomaster_board_c',
    transport: mockTransport,
    readCoreReg: async (idx) => coreRegMap.get(idx) ?? 0,
    elfBytes: elf,
  });

  assert.equal(report.mode, 'live-swd');
  assert.equal(report.hasFault, true);
  assert.equal(report.icsr.activeExceptionName, 'HardFault');

  // 校验 FPU + 8B 对齐硬件压栈帧精确解码
  assert.ok(report.exceptionFrame);
  assert.equal(report.exceptionFrame.stackType, 'PSP');
  assert.equal(report.exceptionFrame.returnMode, 'Thread');
  assert.equal(report.exceptionFrame.hasFpuFrame, true);
  assert.equal(report.exceptionFrame.stackAligned8Byte, true);
  assert.equal(report.exceptionFrame.frameTotalBytes, 108);
  assert.equal(report.exceptionFrame.callerSp, pspBase + 108);
  assert.equal(report.exceptionFrame.pc, 0x08000310);
  assert.equal(report.exceptionFrame.fpuRegs?.fpscr, 0x03000000);

  // 校验 3 帧精确调用栈，且噪声 NOP 返回地址已被过滤
  assert.equal(report.backtrace.length, 3);
  assert.equal(report.backtrace[0].symbol, 'pid_compute');
  assert.equal(report.backtrace[0].offset, 0x10);
  assert.equal(report.backtrace[1].symbol, 'motor_update');
  assert.equal(report.backtrace[1].offset, 0x14);
  assert.equal(report.backtrace[2].symbol, 'chassis_main');
  assert.equal(report.backtrace[2].offset, 0x10);
  assert.equal(report.backtrace[2].confidence, 'stack-bl-verified');

  // 校验中文空指针根因诊断
  assert.ok(report.diagnoses.some((d) => d.code === 'NULL_POINTER_MMFAR'));
  assert.ok(report.diagnoses.some((d) => d.code === 'DACCVIOL'));
  assert.ok(report.diagnoses.some((d) => d.code === 'FORCED'));
});

test('9. crash-inspector: 离线快照模式完整覆盖全部 CFSR/HFSR 18 项异常标志中文诊断', () => {
  const allFlagsCfsr =
    (1 << 0) | // IACCVIOL
    (1 << 1) | // DACCVIOL
    (1 << 3) | // MUNSTKERR
    (1 << 4) | // MSTKERR
    (1 << 5) | // MLSPERR
    (1 << 7) | // MMARVALID
    (1 << 8) | // IBUSERR
    (1 << 9) | // PRECISERR
    (1 << 10) | // IMPRECISERR
    (1 << 11) | // UNSTKERR
    (1 << 12) | // STKERR
    (1 << 15) | // BFARVALID
    (1 << 16) | // UNDEFINSTR
    (1 << 17) | // INVSTATE
    (1 << 18) | // INVPC
    (1 << 19) | // NOCP
    (1 << 24) | // UNALIGNED
    (1 << 25); // DIVBYZERO

  const report = inspectCortexMCrashOffline({
    board: 'robomaster_board_c',
    snapshot: {
      cfsr: allFlagsCfsr,
      hfsr: (1 << 1) | (1 << 30), // VECTTBL | FORCED
      mmfar: 0x20000100,
      bfar: 0x00000004,
      icsr: 3,
    },
  });

  const codes = new Set(report.diagnoses.map((d) => d.code));
  for (const requiredCode of [
    'IACCVIOL',
    'DACCVIOL',
    'MUNSTKERR',
    'MSTKERR',
    'MLSPERR',
    'IBUSERR',
    'PRECISERR',
    'IMPRECISERR',
    'UNSTKERR',
    'STKERR',
    'UNDEFINSTR',
    'INVSTATE',
    'INVPC',
    'NOCP',
    'UNALIGNED',
    'DIVBYZERO',
    'FORCED',
    'VECTTBL',
    'NULL_POINTER_BFAR',
  ]) {
    assert.ok(codes.has(requiredCode), `缺少异常诊断项: ${requiredCode}`);
  }
});

test('10. crash-inspector: 栈溢出越界与中断优先级误配置专项中文诊断 + reproSnapshot 导出', async () => {
  // 场景 A：SP 越出 SRAM 区间
  const stackOverflowReport = await inspectCortexMCrash({
    board: 'robomaster_board_c',
    snapshot: {
      cfsr: 1 << 12, // STKERR
      hfsr: 1 << 30,
      coreRegs: {
        sp: 0x1ffffff0, // 跌破 SRAM 基址 0x20000000
        pc: 0x08002010,
      },
    },
  });
  assert.ok(stackOverflowReport.diagnoses.some((d) => d.code === 'STACK_OVERFLOW'));
  assert.equal(stackOverflowReport.reproSnapshot.board, 'robomaster_board_c');

  // 场景 B：PRIMASK=1 / FORCED 且 CFSR=0（高优先级中断或关中断触发 SVC）
  const irqReport = await inspectCortexMCrash({
    board: 'dm_mc02',
    snapshot: {
      cfsr: 0,
      hfsr: 1 << 30,
      icsr: 16 + 21, // External IRQ#21
      coreRegs: {
        primask: 1,
        basepri: 0x20,
        pc: 0x08004020,
      },
    },
  });
  assert.ok(irqReport.diagnoses.some((d) => d.code === 'IRQ_PRIORITY_MISCONFIG'));
  assert.equal(irqReport.icsr.activeExceptionName, 'External IRQ#21');
});

// ==================== 测试 11-14：kconfig-dts-browser ====================

test('11. kconfig-dts-browser: parseKconfigCatalog 多源文件解析、分组与 App prj.conf 覆写标注', () => {
  const kconfigSources = {
    'drivers/motor/Kconfig': `
menu "Mambo Motor & CAN Drivers"

config ARES_CHASSIS_CTRL
\tbool "Enable ARES chassis controller"
\tdefault y
\tdepends on CAN && MOTOR_DJI
\tselect LOG
\thelp
\t  Enable Mambo ARES omnidirectional chassis kinematics
\t  and power limit controller.

config CAN_MAX_FILTER
\tint "Maximum CAN hardware filters"
\tdefault 8
\trange 1 28
\thelp
\t  Number of STM32 bxCAN / FDCAN filter slots.

endmenu
`,
    'kernel/Kconfig': `
config MAIN_STACK_SIZE
\tint "Main thread stack size"
\tdefault 1024

config HEAP_MEM_POOL_SIZE
\thex "Heap memory pool size"
\tdefault 0x1000
`,
  };

  const dotConfigText = `
CONFIG_ARES_CHASSIS_CTRL=y
CONFIG_CAN_MAX_FILTER=16
CONFIG_MAIN_STACK_SIZE=4096
CONFIG_HEAP_MEM_POOL_SIZE=0x2000
CONFIG_LOG=y
CONFIG_USB_DEVICE_STACK=y
# CONFIG_SHELL is not set
`;

  const autoconfH = `
#define CONFIG_ARES_CHASSIS_CTRL 1
#define CONFIG_CAN_MAX_FILTER 16
#define CONFIG_MAIN_STACK_SIZE 4096
#define CONFIG_LOG 1
`;

  const appPrjConf = `
# 应用层覆写
CONFIG_MAIN_STACK_SIZE=4096
CONFIG_CAN_MAX_FILTER=16
`;

  const catalog = parseKconfigCatalog({
    dotConfigText,
    autoconfH,
    kconfigSources,
    appPrjConf,
  });

  assert.equal(catalog.stats.overriddenCount, 2);
  assert.ok(catalog.stats.documentedCount >= 2);

  const chassis = catalog.byKey['CONFIG_ARES_CHASSIS_CTRL'];
  assert.equal(chassis.category, 'ARES / Mambo');
  assert.equal(chassis.type, 'bool');
  assert.equal(chassis.currentValue, true);
  assert.equal(chassis.overriddenByApp, false);
  assert.deepEqual(chassis.dependsOn, ['CAN && MOTOR_DJI']);
  assert.deepEqual(chassis.selects, ['CONFIG_LOG']);
  assert.match(chassis.help, /omnidirectional chassis kinematics/);
  assert.equal(chassis.inAutoconfH, true);

  const mainStack = catalog.byKey['CONFIG_MAIN_STACK_SIZE'];
  assert.equal(mainStack.category, 'Zephyr Kernel');
  assert.equal(mainStack.overriddenByApp, true);
  assert.equal(mainStack.currentValue, 4096);
  assert.equal(mainStack.baselineValue, 1024);

  const heapSize = catalog.byKey['CONFIG_HEAP_MEM_POOL_SIZE'];
  assert.equal(heapSize.type, 'hex');
  assert.equal(heapSize.currentValue, '0x2000');

  assert.equal(catalog.byKey['CONFIG_LOG'].category, 'Tracing & Logging');
  assert.equal(catalog.byKey['CONFIG_USB_DEVICE_STACK'].category, 'Networking & USB');
  assert.equal(catalog.byKey['CONFIG_CAN_MAX_FILTER'].category, 'Drivers / CAN & Motor');
});

test('12. kconfig-dts-browser: applyKconfigEditsToPrjConf 保留注释、原地更新与 LF 规范', () => {
  const original = [
    '# Mambo Chassis Demo prj.conf\r',
    'CONFIG_MAIN_STACK_SIZE=2048\r',
    '# 调试日志开关\r',
    '# CONFIG_LOG is not set\r',
    'CONFIG_USB_DEVICE_PRODUCT="OldName"\r',
    'CONFIG_OLD_FEATURE=y\r',
  ].join('\n');

  const updated = applyKconfigEditsToPrjConf(original, {
    CONFIG_MAIN_STACK_SIZE: 4096,
    LOG: true, // 支持不带 CONFIG_ 前缀
    CONFIG_USB_DEVICE_PRODUCT: 'MamboBot',
    CONFIG_OLD_FEATURE: null, // 注释掉
    CONFIG_NEW_HEX_OPT: '0x100',
    CONFIG_DISABLE_ME: false,
  });

  // 不含 \r
  assert.equal(updated.includes('\r'), false);
  assert.ok(updated.endsWith('\n'));
  // 保留原注释
  assert.match(updated, /# Mambo Chassis Demo prj\.conf/);
  assert.match(updated, /# 调试日志开关/);
  // 原地替换校验
  assert.match(updated, /CONFIG_MAIN_STACK_SIZE=4096/);
  assert.match(updated, /^CONFIG_LOG=y$/m);
  assert.match(updated, /CONFIG_USB_DEVICE_PRODUCT="MamboBot"/);
  assert.match(updated, /^# CONFIG_OLD_FEATURE is not set$/m);
  // 追加的新项校验
  assert.match(updated, /^CONFIG_NEW_HEX_OPT=0x100$/m);
  assert.match(updated, /^CONFIG_DISABLE_ME=n$/m);
});

test('13. kconfig-dts-browser: buildPyodideConfigCodegenScript 与真实 Pyodide 调度成功路径 (pyodide-real)', async () => {
  const pyScript = buildPyodideConfigCodegenScript();
  assert.match(pyScript, /\/workspace\/sdk\/python/);
  assert.match(pyScript, /import kconfiglib/);
  assert.match(pyScript, /from devicetree import edtlib/);
  assert.match(pyScript, /gen_defines/);
  assert.match(pyScript, /__MAMBO_CODEGEN_JSON_BEGIN__/);

  const runner = createBrowserConfigCodegenRunner(async (code) => {
    assert.match(code, /CONFIG_LOG=y/);
    return {
      exitCode: 0,
      stderr: '',
      stdout: [
        'pyodide log: loading kconfiglib...',
        '__MAMBO_CODEGEN_JSON_BEGIN__',
        JSON.stringify({
          ok: true,
          engine: 'pyodide-real',
          artifacts: {
            zephyrDts: '/dts-v1/;\n/ { model = "PyodideReal"; };\n',
            devicetreeGeneratedH: '#define DT_N_NODELABEL_spi1_EXISTS 1\n',
            dotConfig: 'CONFIG_LOG=y\nCONFIG_MAIN_STACK_SIZE=4096\n',
            autoconfH: '#define CONFIG_LOG 1\n#define CONFIG_MAIN_STACK_SIZE 4096\n',
          },
          warnings: [],
        }),
        '__MAMBO_CODEGEN_JSON_END__',
      ].join('\n'),
    };
  });

  const direct = await runner(
    {
      board: 'robomaster_board_c',
      boardDts: '/dts-v1/;\n/ {};\n',
      boardDefconfig: 'CONFIG_MAIN_STACK_SIZE=2048\n',
      prjConf: 'CONFIG_LOG=y\nCONFIG_MAIN_STACK_SIZE=4096\n',
    },
    'fp-1'
  );
  assert.equal(direct.success, true);
  assert.equal(direct.engine, 'pyodide-real');
  assert.equal(direct.artifacts?.kconfigValues['CONFIG_MAIN_STACK_SIZE'], 4096);

  // 验证无缝接入 PyodideConfigScheduler
  const scheduler = new PyodideConfigScheduler({ runEdtlibAndKconfiglib: runner });
  const schedRes = await scheduler.generate({
    board: 'robomaster_board_c',
    boardDts: '/dts-v1/;\n/ {};\n',
    boardDefconfig: 'CONFIG_MAIN_STACK_SIZE=2048\n',
    prjConf: 'CONFIG_LOG=y\nCONFIG_MAIN_STACK_SIZE=4096\n',
  });
  assert.equal(schedRes.success, true);
  assert.equal(schedRes.usedPyodide, true);
  assert.match(schedRes.zephyrDts, /PyodideReal/);
});

test('14. kconfig-dts-browser: Pyodide 缺失上游文件时安全降级为增强确定性合并并增量注入 DT_N_NODELABEL_* 宏', async () => {
  const runner = createBrowserConfigCodegenRunner(
    async () => ({
      exitCode: 1,
      stdout: '',
      stderr: 'FileNotFoundError: Kconfig root file not found in workspace/sdk',
    }),
    {
      baselines: {
        robomaster_board_c: {
          zephyrDts: '/dts-v1/;\n/ { model = "C-Board"; };\n',
          devicetreeGeneratedH:
            '#pragma once\n#define DT_N_NODELABEL_spi1_P_clock_frequency 8000000\n',
          dotConfig: 'CONFIG_MAIN_STACK_SIZE=2048\n# CONFIG_LOG is not set\n',
          autoconfH: '#define CONFIG_MAIN_STACK_SIZE 2048\n/* #undef CONFIG_LOG */\n',
          kconfigValues: { CONFIG_MAIN_STACK_SIZE: 2048, CONFIG_LOG: false },
        },
      },
    }
  );

  const res = await runner(
    {
      board: 'robomaster_board_c',
      boardDts: '/dts-v1/;\n/ {};\n',
      appOverlay: `
&spi1 {
	status = "okay";
	clock-frequency = <16000000>;
	custom_imu: bmi088@0 {
		status = "okay";
		spi-max-frequency = <DT_FREQ_M(10)>;
		label = "BMI088_CUSTOM";
	};
};
`,
      boardDefconfig: 'CONFIG_MAIN_STACK_SIZE=2048\n',
      prjConf: 'CONFIG_MAIN_STACK_SIZE=4096\nCONFIG_LOG=y\n',
    },
    'fp-fallback'
  );

  assert.equal(res.success, true);
  assert.equal(res.engine, 'deterministic-fallback');
  assert.ok(res.warnings.length >= 1);
  assert.match(res.warnings[0], /安全降级为增强确定性合并/);

  // autoconf.h 已增量同步
  assert.match(res.artifacts!.autoconfH, /#define CONFIG_MAIN_STACK_SIZE 4096/);
  assert.match(res.artifacts!.autoconfH, /#define CONFIG_LOG 1/);
  assert.equal(res.artifacts!.kconfigValues['CONFIG_LOG'], true);

  // devicetree_generated.h 已原地替换 spi1 频率并注入新节点 custom_imu 的 DT_N_NODELABEL_* 宏
  const dtH = res.artifacts!.devicetreeGeneratedH;
  assert.match(dtH, /#define DT_N_NODELABEL_spi1_P_clock_frequency 16000000/);
  assert.match(dtH, /#define DT_N_NODELABEL_spi1_STATUS_okay 1/);
  assert.match(dtH, /#define DT_N_NODELABEL_custom_imu_EXISTS 1/);
  assert.match(dtH, /#define DT_N_NODELABEL_custom_imu_P_spi_max_frequency 10000000/);
  assert.match(dtH, /#define DT_N_NODELABEL_custom_imu_P_label "BMI088_CUSTOM"/);
});
