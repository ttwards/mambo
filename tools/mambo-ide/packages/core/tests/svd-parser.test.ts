// SPDX-License-Identifier: Apache-2.0
import assert from 'node:assert/strict';
import fs from 'node:fs';
import path from 'node:path';
import { performance } from 'node:perf_hooks';
import test from 'node:test';
import { fileURLToPath } from 'node:url';

import {
  applyFieldValue,
  extractFieldValue,
  findEnumeratedValue,
  formatBitRange,
  formatFieldValue,
  formatRegisterValue,
  parseSvd,
  parseSvdNumber,
  type SvdField,
  type SvdPeripheral,
} from '../src/svd-parser.ts';

const __filename = fileURLToPath(import.meta.url);
const __dirname = path.dirname(__filename);
// tools/mambo-ide/packages/core/tests -> 仓库根目录 Mambo
const REPO_ROOT = path.resolve(__dirname, '../../../../..');

function readBoardSvd(relPath: string): string {
  const fullPath = path.join(REPO_ROOT, relPath);
  return fs.readFileSync(fullPath, 'utf8');
}

function requirePeripheral(peripherals: SvdPeripheral[], name: string): SvdPeripheral {
  const found = peripherals.find((p) => p.name === name);
  assert.ok(found, `未找到外设 ${name}`);
  return found;
}

// ==================== 1. 真实 3 块板卡 SVD 端到端测试 ====================

test('真实 SVD: robomaster_board_c (stm32f407.svd) 完整解析与继承/Cluster/Dim/Enum 校验', () => {
  const xml = readBoardSvd('boards/dji/robomaster_board_c/support/stm32f407.svd');
  const t0 = performance.now();
  const device = parseSvd(xml);
  const elapsedMs = performance.now() - t0;

  assert.equal(device.name, 'STM32F407');
  assert.equal(device.cpuName, 'CM4');
  assert.ok(device.peripherals.length > 50, `预期外设数 > 50，实际 ${device.peripherals.length}`);
  assert.ok(elapsedMs < 600, `STM32F407 解析耗时过长: ${elapsedMs.toFixed(1)}ms`);

  // SPI1 @ 0x40013000 (CR1 / SR / DR 及 BR / SPE / MSTR 位域)
  const spi1 = requirePeripheral(device.peripherals, 'SPI1');
  assert.equal(spi1.baseAddress, 0x40013000);
  const cr1 = spi1.registers.find((r) => r.name === 'CR1');
  const sr = spi1.registers.find((r) => r.name === 'SR');
  const dr = spi1.registers.find((r) => r.name === 'DR');
  assert.ok(cr1 && sr && dr, 'SPI1 必须包含 CR1/SR/DR 寄存器');
  assert.equal(cr1.address, 0x40013000);
  assert.equal(sr.address, 0x40013008);
  assert.equal(dr.address, 0x4001300c);

  const br = cr1.fields.find((f) => f.name === 'BR');
  const spe = cr1.fields.find((f) => f.name === 'SPE');
  const mstr = cr1.fields.find((f) => f.name === 'MSTR');
  assert.ok(br && spe && mstr, 'SPI1.CR1 必须包含 BR/SPE/MSTR 位域');
  assert.deepEqual({ o: br.bitOffset, w: br.bitWidth }, { o: 3, w: 3 });
  assert.deepEqual({ o: spe.bitOffset, w: spe.bitWidth }, { o: 6, w: 1 });
  assert.deepEqual({ o: mstr.bitOffset, w: mstr.bitWidth }, { o: 2, w: 1 });
  assert.ok((br.enumeratedValues?.length ?? 0) >= 8, 'SPI1.CR1.BR 应包含 8 档分频枚举');

  // 核心外设地址校验
  assert.equal(requirePeripheral(device.peripherals, 'GPIOA').baseAddress, 0x40020000);
  assert.equal(requirePeripheral(device.peripherals, 'GPIOB').baseAddress, 0x40020400);
  assert.equal(requirePeripheral(device.peripherals, 'PWR').baseAddress, 0x40007000);
  assert.equal(requirePeripheral(device.peripherals, 'RCC').baseAddress, 0x40023800);
  assert.equal(requirePeripheral(device.peripherals, 'CAN1').baseAddress, 0x40006400);
  assert.equal(requirePeripheral(device.peripherals, 'TIM1').baseAddress, 0x40010000);

  // derivedFrom 继承与重算地址校验：GPIOC/GPIOD(大写 0X) 继承自 GPIOI，SPI2 继承自 SPI1，CAN2 继承自 CAN1
  const gpioI = requirePeripheral(device.peripherals, 'GPIOI');
  const gpioC = requirePeripheral(device.peripherals, 'GPIOC');
  const gpioD = requirePeripheral(device.peripherals, 'GPIOD');
  const gpioB = requirePeripheral(device.peripherals, 'GPIOB');
  assert.equal(gpioC.baseAddress, 0x40020800);
  assert.equal(gpioD.baseAddress, 0x40020c00);
  assert.equal(gpioC.registers.length, gpioI.registers.length);
  assert.ok(gpioB.registers.length > 0);
  const gpioCMod = gpioC.registers.find((r) => r.name === 'MODER');
  const gpioDOdr = gpioD.registers.find((r) => r.name === 'ODR');
  assert.ok(gpioCMod && gpioDOdr);
  assert.equal(gpioCMod.address, 0x40020800 + gpioCMod.addressOffset);
  assert.equal(gpioDOdr.address, 0x40020c00 + gpioDOdr.addressOffset);

  const spi2 = requirePeripheral(device.peripherals, 'SPI2');
  assert.equal(spi2.baseAddress, 0x40003800);
  assert.equal(spi2.registers.length, spi1.registers.length);
  assert.equal(spi2.registers.find((r) => r.name === 'SR')?.address, 0x40003808);
  assert.equal(spi1.registers.find((r) => r.name === 'SR')?.address, 0x40013008);

  // Cluster + dim 展开与 derivedFrom 联动（DMA1 derivedFrom DMA2，含 ST0..ST7 cluster）
  const dma1 = requirePeripheral(device.peripherals, 'DMA1');
  const st0Cr = dma1.registers.find((r) => r.name === 'ST0_CR');
  const st1Cr = dma1.registers.find((r) => r.name === 'ST1_CR');
  const st7Fcr = dma1.registers.find((r) => r.name === 'ST7_FCR');
  assert.ok(st0Cr && st1Cr && st7Fcr, 'DMA1 应继承并展开 ST0..ST7 寄存器簇');
  assert.equal(st0Cr.address, 0x40026000 + 0x10);
  assert.equal(st1Cr.address, 0x40026000 + 0x10 + 0x18);
  assert.equal(st7Fcr.address, 0x40026000 + 0x10 + 7 * 0x18 + 0x14);

  // 验证自闭合 <enumeratedValues derivedFrom="..."/> 解析（如 DMA1.ST0_CR.MBURST -> derivedFrom="PBURST"）
  const mburst = st0Cr.fields.find((f) => f.name === 'MBURST');
  assert.ok((mburst?.enumeratedValues?.length ?? 0) >= 4, 'DMA ST0_CR.MBURST 应正确继承 PBURST 枚举');

  // 验证寄存器 dim 展开（RTC BKP0R..BKP19R）
  const rtc = requirePeripheral(device.peripherals, 'RTC');
  const bkp0 = rtc.registers.find((r) => r.name === 'BKP0R');
  const bkp19 = rtc.registers.find((r) => r.name === 'BKP19R');
  assert.ok(bkp0 && bkp19, 'RTC 应展开 BKP0R..BKP19R 数组寄存器');
  assert.equal(bkp19.addressOffset - bkp0.addressOffset, 19 * 4);
});

test('真实 SVD: robomaster_board_a (STM32F427.svd) 成功解析且外设数 > 40', () => {
  const xml = readBoardSvd('boards/dji/robomaster_board_a/support/STM32F427.svd');
  const t0 = performance.now();
  const device = parseSvd(xml);
  const elapsedMs = performance.now() - t0;

  assert.ok(device.peripherals.length > 40, `预期外设数 > 40，实际 ${device.peripherals.length}`);
  assert.ok(elapsedMs < 600, `STM32F427 解析耗时过长: ${elapsedMs.toFixed(1)}ms`);

  const spi1 = requirePeripheral(device.peripherals, 'SPI1');
  assert.equal(spi1.baseAddress, 0x40013000);
  assert.ok(spi1.registers.some((r) => r.name === 'CR1'));

  const gpioA = requirePeripheral(device.peripherals, 'GPIOA');
  assert.equal(gpioA.baseAddress, 0x40020000);
  const gpioB = requirePeripheral(device.peripherals, 'GPIOB');
  assert.equal(gpioB.baseAddress, 0x40020400);
  assert.ok(gpioB.registers.length > 0);
});

test('真实 SVD: dm_mc02 (STM32H723.svd) 关键外设完整且解析耗时 < 1000ms', () => {
  const xml = readBoardSvd('boards/damiao/dm_mc02/support/STM32H723.svd');
  const t0 = performance.now();
  const device = parseSvd(xml);
  const elapsedMs = performance.now() - t0;

  assert.ok(elapsedMs < 1000, `STM32H723 解析超时: ${elapsedMs.toFixed(1)}ms`);
  assert.ok(device.peripherals.length > 80, `预期 H723 外设数 > 80，实际 ${device.peripherals.length}`);

  const spi1 = requirePeripheral(device.peripherals, 'SPI1');
  const fdcan1 = requirePeripheral(device.peripherals, 'FDCAN1');
  const gpioA = requirePeripheral(device.peripherals, 'GPIOA');
  const rcc = requirePeripheral(device.peripherals, 'RCC');

  assert.equal(spi1.baseAddress, 0x40013000);
  assert.equal(fdcan1.baseAddress, 0x4000a000);
  assert.equal(gpioA.baseAddress, 0x58020000);
  assert.equal(rcc.baseAddress, 0x58024400);
  assert.ok(fdcan1.registers.length > 10);
  assert.ok(rcc.registers.length > 20);

  // 验证 H723 派生外设地址重算
  const adc2 = requirePeripheral(device.peripherals, 'ADC2');
  assert.ok(adc2.registers.length > 0);
  for (const reg of adc2.registers) {
    assert.equal(reg.address, adc2.baseAddress + reg.addressOffset);
  }
});

// ==================== 2. CMSIS-SVD 1.1 规范全特性合成测试 ====================

test('CMSIS-SVD 1.1 规范：三种位域定位写法、嵌套 Cluster、dimIndex 范围、二进制枚举与链式 derivedFrom', () => {
  const syntheticSvd = `<?xml version="1.0" encoding="utf-8"?>
  <!-- Synthetic CMSIS-SVD 1.1 conformance test -->
  <device schemaVersion="1.1">
    <name>TEST_MCU</name>
    <description>Synthetic &amp; Test &#956;C</description>
    <cpu><name>CM7</name></cpu>
    <size>32</size>
    <access>read-write</access>
    <resetValue>0x00000000</resetValue>
    <peripherals>
      <peripheral derivedFrom="DEMO1">
        <name>DEMO2</name>
        <baseAddress>0x50001000</baseAddress>
      </peripheral>
      <peripheral>
        <name>DEMO1</name>
        <groupName>DEMO</groupName>
        <description><![CDATA[Primary <demo> peripheral]]></description>
        <baseAddress>0x50000000</baseAddress>
        <registers>
          <register>
            <name>CTRL</name>
            <addressOffset>0x00</addressOffset>
            <resetValue>0x00000005</resetValue>
            <fields>
              <field>
                <name>EN</name>
                <description>Enable via bitOffset/bitWidth</description>
                <bitOffset>0</bitOffset>
                <bitWidth>1</bitWidth>
                <enumeratedValues>
                  <name>EN_ENUM</name>
                  <enumeratedValue><name>OFF</name><value>#0</value></enumeratedValue>
                  <enumeratedValue><name>ON</name><value>#1</value></enumeratedValue>
                </enumeratedValues>
              </field>
              <field>
                <name>MODE</name>
                <description>Mode via lsb/msb</description>
                <lsb>4</lsb>
                <msb>7</msb>
                <enumeratedValues>
                  <enumeratedValue><name>IDLE</name><value>0x0</value></enumeratedValue>
                  <enumeratedValue><name>SYNC</name><value>#0101</value><description>Binary hash 5</description></enumeratedValue>
                  <enumeratedValue><name>FAST</name><value>0b1010</value></enumeratedValue>
                  <enumeratedValue><name>MAX</name><value>15</value></enumeratedValue>
                </enumeratedValues>
              </field>
              <field>
                <name>DIV</name>
                <description>Divider via bitRange</description>
                <bitRange>[15:12]</bitRange>
                <access>read-only</access>
              </field>
            </fields>
          </register>
          <register>
            <dim>3</dim>
            <dimIncrement>0x4</dimIncrement>
            <dimIndex>A-C</dimIndex>
            <name>CH_%s</name>
            <description>Channel register</description>
            <addressOffset>0x10</addressOffset>
            <access>write-only</access>
          </register>
          <cluster>
            <dim>2</dim>
            <dimIncrement>0x20</dimIncrement>
            <dimIndex>0-1</dimIndex>
            <name>BANK%s</name>
            <addressOffset>0x100</addressOffset>
            <cluster>
              <name>SUB</name>
              <addressOffset>0x08</addressOffset>
              <register>
                <name>VAL</name>
                <addressOffset>0x04</addressOffset>
              </register>
            </cluster>
          </cluster>
        </registers>
      </peripheral>
    </peripherals>
  </device>`;

  const dev = parseSvd(syntheticSvd);
  assert.equal(dev.name, 'TEST_MCU');
  assert.equal(dev.description, 'Synthetic & Test μC');
  assert.equal(dev.cpuName, 'CM7');

  const demo1 = requirePeripheral(dev.peripherals, 'DEMO1');
  const demo2 = requirePeripheral(dev.peripherals, 'DEMO2');
  assert.equal(demo1.description, 'Primary <demo> peripheral');
  assert.equal(demo2.groupName, 'DEMO');

  const ctrl = demo1.registers.find((r) => r.name === 'CTRL')!;
  assert.equal(ctrl.resetValue, 5);
  const en = ctrl.fields.find((f) => f.name === 'EN')!;
  const mode = ctrl.fields.find((f) => f.name === 'MODE')!;
  const div = ctrl.fields.find((f) => f.name === 'DIV')!;

  assert.deepEqual({ o: en.bitOffset, w: en.bitWidth }, { o: 0, w: 1 });
  assert.deepEqual({ o: mode.bitOffset, w: mode.bitWidth }, { o: 4, w: 4 });
  assert.deepEqual({ o: div.bitOffset, w: div.bitWidth }, { o: 12, w: 4 });
  assert.equal(div.access, 'read-only');

  // 枚举解码（#0101 / 0b1010 / 0x0 / 15）
  assert.equal(findEnumeratedValue(5, mode)?.name, 'SYNC');
  assert.equal(findEnumeratedValue(10, mode)?.name, 'FAST');
  assert.equal(findEnumeratedValue(15, mode)?.name, 'MAX');

  // dimIndex A-C
  assert.equal(demo1.registers.find((r) => r.name === 'CH_A')?.address, 0x50000010);
  assert.equal(demo1.registers.find((r) => r.name === 'CH_B')?.address, 0x50000014);
  assert.equal(demo1.registers.find((r) => r.name === 'CH_C')?.address, 0x50000018);

  // 嵌套 cluster 展开及乱序 derivedFrom 继承重算
  assert.equal(demo1.registers.find((r) => r.name === 'BANK0_SUB_VAL')?.address, 0x5000010c);
  assert.equal(demo1.registers.find((r) => r.name === 'BANK1_SUB_VAL')?.address, 0x5000012c);
  assert.equal(demo2.registers.find((r) => r.name === 'BANK0_SUB_VAL')?.address, 0x5000110c);
  assert.equal(demo2.registers.find((r) => r.name === 'BANK1_SUB_VAL')?.address, 0x5000112c);
});

// ==================== 3. 位域运算与格式化辅助函数单测 ====================

test('数值解析、位域提取、按位写回合并与 hex/bin/dec/枚举格式化', () => {
  // parseSvdNumber
  assert.equal(parseSvdNumber('0x40013000'), 0x40013000);
  assert.equal(parseSvdNumber('0X40020C00'), 0x40020c00);
  assert.equal(parseSvdNumber('0xFFFFFFFF'), 0xffffffff);
  assert.equal(parseSvdNumber('0b10110'), 22);
  assert.equal(parseSvdNumber('#0101'), 5);
  assert.equal(parseSvdNumber('42'), 42);
  assert.ok(Number.isNaN(parseSvdNumber('#1x0')));
  assert.ok(Number.isNaN(parseSvdNumber('not-a-num')));

  // 位域提取与写回（SPI1.CR1: SPE=[6:6], BR=[5:3], MSTR=[2:2]）
  const brField: SvdField = {
    name: 'BR',
    description: 'Baud rate control',
    bitOffset: 3,
    bitWidth: 3,
    enumeratedValues: [
      { name: 'fPCLK/2', value: 0 },
      { name: 'fPCLK/4', value: 1 },
      { name: 'fPCLK/8', value: 2 },
      { name: 'fPCLK/16', value: 3 },
      { name: 'fPCLK/32', value: 4 },
    ],
  };
  const speField: SvdField = {
    name: 'SPE',
    description: 'SPI enable',
    bitOffset: 6,
    bitWidth: 1,
  };
  const msbField: SvdField = {
    name: 'TOP',
    description: 'Bit 31',
    bitOffset: 31,
    bitWidth: 1,
  };
  const full32Field: SvdField = {
    name: 'ALL',
    description: 'All 32 bits',
    bitOffset: 0,
    bitWidth: 32,
  };

  // 0x0000035C = 0b0011_0101_1100 => SPE(bit6)=1, BR(bits[5:3])=0b011=3, MSTR(bit2)=1
  const regVal = 0x0000035c;
  assert.equal(extractFieldValue(regVal, speField), 1);
  assert.equal(extractFieldValue(regVal, brField), 3);
  assert.equal(extractFieldValue(0x80000000, msbField), 1);
  assert.equal(extractFieldValue(0xdeadbeef, full32Field), 0xdeadbeef);

  // applyFieldValue: 将 BR 从 0b011(3) 改为 0b100(4)，其他位不变
  const updated = applyFieldValue(regVal, brField, 4);
  assert.equal(updated, 0x00000364);
  assert.equal(extractFieldValue(updated, brField), 4);
  assert.equal(extractFieldValue(updated, speField), 1);

  // bit 31 与 32-bit 满宽写回不溢出为负数
  assert.equal(applyFieldValue(0x00000001, msbField, 1), 0x80000001);
  assert.equal(applyFieldValue(0x80000001, msbField, 0), 0x00000001);
  assert.equal(applyFieldValue(0x12345678, full32Field, 0xfedcba98), 0xfedcba98);

  // 格式化
  assert.equal(formatBitRange(brField), '[5:3]');
  assert.equal(formatBitRange(speField), '[6:6]');

  assert.equal(formatRegisterValue(0x35c, 32, 'hex'), '0x0000035C');
  assert.equal(formatRegisterValue(0x35c, 16, 'hex'), '0x035C');
  assert.equal(formatRegisterValue(0x5a, 8, 'bin'), '0b01011010');
  assert.equal(formatRegisterValue(0x35c, 32, 'dec'), '860');

  assert.equal(formatFieldValue(1, speField, 'hex'), '1');
  assert.equal(formatFieldValue(1, speField, 'bin'), '0b1');
  assert.equal(formatFieldValue(3, brField, 'bin'), '0b011 (fPCLK/16)');
  assert.equal(formatFieldValue(3, brField, 'hex'), '0x3 (fPCLK/16)');
  assert.equal(formatFieldValue(3, brField, 'dec'), '3 (fPCLK/16)');
  assert.equal(formatFieldValue(7, brField, 'hex'), '0x7');
});
