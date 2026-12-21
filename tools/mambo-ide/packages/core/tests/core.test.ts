// SPDX-License-Identifier: Apache-2.0
import assert from 'node:assert/strict';
import test from 'node:test';

import {
  BOARD_SPECS,
  BUILD_OUTPUT_PATHS,
  MamboCompilerPipeline,
  ObjectCache,
  PyodideConfigScheduler,
  WebUsbStLinkDriver,
  assertMagicBytes,
  checkBranchName,
  checkCommitTitle,
  classifyStLinkError,
  clearPersistentAssetCache,
  computeConfigFingerprint,
  decodeCortexMFaults,
  decodeGzipAndValidate,
  encodePrewarmedBundle,
  fetchGzipAndValidate,
  isValidArmElfObject,
  parseCMakeLists,
  parseCompilerDiagnostics,
  parseLlvmSizeOutput,
  preprocessLinkerScript,
  rewriteArgsForStdoutCapture,
  runPrecommitChecks,
  stlinkKhzToSwdDivisor,
  validateFirmwareImage,
  type UsbDeviceLike,
} from '../src/index.ts';

async function gzipCompress(input: Uint8Array): Promise<Uint8Array> {
  const copy = new Uint8Array(input.byteLength);
  copy.set(input);
  const stream = new Blob([copy]).stream().pipeThrough(new CompressionStream('gzip'));
  return new Uint8Array(await new Response(stream).arrayBuffer());
}

function makeMinimalArmElf32(): Uint8Array {
  const buf = new Uint8Array(52 + 32);
  const dv = new DataView(buf.buffer);
  dv.setUint32(0, 0x464c457f, true); // \x7fELF
  buf[4] = 1; // ELFCLASS32
  buf[5] = 1; // ELFDATA2LSB
  dv.setUint16(18, 40, true); // EM_ARM
  dv.setUint32(28, 52, true); // e_phoff
  dv.setUint16(42, 32, true); // e_phentsize
  dv.setUint16(44, 1, true); // e_phnum
  dv.setUint32(52, 1, true); // PT_LOAD
  return buf;
}

function makeValidCortexMBin(msp = 0x20020000, reset = 0x08000101): Uint8Array {
  const buf = new Uint8Array(256);
  const dv = new DataView(buf.buffer);
  dv.setUint32(0, msp, true);
  dv.setUint32(4, reset, true);
  return buf;
}

function makeMinimalRelocatableArmObj(truncatedSection = false): Uint8Array {
  const buf = new Uint8Array(52 + 40);
  const dv = new DataView(buf.buffer);
  dv.setUint32(0, 0x464c457f, true); // \x7fELF
  buf[4] = 1; // ELFCLASS32
  buf[5] = 1; // ELFDATA2LSB
  buf[6] = 1; // EI_VERSION
  dv.setUint16(16, 1, true); // ET_REL
  dv.setUint16(18, 40, true); // EM_ARM
  dv.setUint32(32, 52, true); // e_shoff
  dv.setUint16(46, 40, true); // e_shentsize
  dv.setUint16(48, 1, true); // e_shnum
  if (truncatedSection) {
    dv.setUint32(52 + 4, 1, true); // SHT_PROGBITS
    dv.setUint32(52 + 16, 92, true); // sh_offset
    dv.setUint32(52 + 20, 64, true); // sh_size (exceeds 92B buffer)
  }
  return buf;
}

// ==================== 1. gzip-loader ====================
test('gzip-loader: 魔数硬校验与流式解压', async () => {
  const wasmBytes = new Uint8Array([0x00, 0x61, 0x73, 0x6d, 0x01, 0x00, 0x00, 0x00]);
  const elfBytes = makeMinimalArmElf32();
  const jsonBytes = new TextEncoder().encode('  \n {"ok": true}');
  const htmlBytes = new TextEncoder().encode('<!doctype html><html><body>fallback</body></html>');

  assert.doesNotThrow(() => assertMagicBytes(wasmBytes, 'wasm', 'llvm.wasm'));
  assert.doesNotThrow(() => assertMagicBytes(elfBytes, 'elf', 'zephyr.elf'));
  assert.doesNotThrow(() => assertMagicBytes(jsonBytes, 'json', 'manifest.json'));

  const gzWasm = await gzipCompress(wasmBytes);
  const decodedWasm = await decodeGzipAndValidate(gzWasm, 'wasm', 'llvm.wasm.gz');
  assert.deepEqual(decodedWasm, wasmBytes);

  const gzJson = await gzipCompress(jsonBytes);
  const decodedJson = await decodeGzipAndValidate(gzJson, 'json', 'manifest.json.gz');
  assert.equal(JSON.parse(new TextDecoder().decode(decodedJson)).ok, true);

  assert.throws(
    () => assertMagicBytes(htmlBytes, 'wasm', 'llvm.wasm'),
    /HTML 回退页面/
  );
  assert.throws(
    () => assertMagicBytes(htmlBytes, 'json', 'manifest.json'),
    /HTML 回退页面/
  );
  assert.throws(
    () => assertMagicBytes(new Uint8Array([0xde, 0xad, 0xbe, 0xef]), 'elf', 'bad.elf'),
    /ELF 魔数校验失败/
  );
  assert.throws(
    () => assertMagicBytes(new TextEncoder().encode('not-json'), 'json', 'bad.json'),
    /JSON 魔数校验失败/
  );
});

// ==================== 2. cmake-parser ====================
test('cmake-parser: 解析 set / GLOB / target_sources / zephyr_library_sources_ifdef', () => {
  const cmake = `
# 示例 Mambo CMakeLists.txt
set(EXTRA_INC include/extra)
file(GLOB APP_SRCS CONFIGURE_DEPENDS "src/*.c")
target_sources(app PRIVATE \${APP_SRCS} src/app_init.c)
target_include_directories(app PRIVATE \${CMAKE_CURRENT_SOURCE_DIR}/include \${EXTRA_INC})
zephyr_library_sources(drivers/common.c)
zephyr_library_sources_ifdef(CONFIG_MAMBO_MOTOR drivers/motor.c)
zephyr_library_sources_ifdef(CONFIG_MAMBO_UNUSED drivers/unused.c)
zephyr_include_directories(drivers/include)
`;

  const result = parseCMakeLists(cmake, {
    baseDir: 'app',
    availableFiles: ['app/src/main.c', 'app/src/control.c', 'app/src/readme.md'],
    kconfig: {
      CONFIG_MAMBO_MOTOR: true,
      CONFIG_MAMBO_UNUSED: false,
    },
  });

  assert.deepEqual(result.sources, [
    'app/src/control.c',
    'app/src/main.c',
    'app/src/app_init.c',
    'app/drivers/common.c',
    'app/drivers/motor.c',
  ]);
  assert.deepEqual(result.includeDirs, [
    'app/include',
    'app/include/extra',
    'app/drivers/include',
  ]);
  assert.equal(result.conditionalSources.length, 2);
  assert.equal(result.conditionalSources[0].enabled, true);
  assert.equal(result.conditionalSources[1].enabled, false);
});

// ==================== 3. precommit-checker ====================
test('precommit-checker: LF / 行尾空格 / EOF / 大文件 / build/ / 冲突 / YAML / Commit / 分支 / clangFormat', async () => {
  const cleanRes = await runPrecommitChecks(
    {
      'src/main.c': 'int main(void) { return 0; }\n',
      'app.yaml': 'name: mambo\ninclude: !include base.yaml\n',
    },
    {
      commitTitle: 'feat(core): add pipeline validator',
      branchName: 'feat/v4-core',
      clangFormat: (code) => code,
    }
  );
  assert.equal(cleanRes.passed, true);
  assert.equal(cleanRes.issues.length, 0);

  const badRes = await runPrecommitChecks(
    {
      'build/zephyr/zephyr.bin': new Uint8Array([1, 2, 3]),
      'src/bad.c': 'int x = 1;  \r\n<<<<<<< HEAD\nint y=2;',
      'src/Bad.c': 'int ok = 1;\n',
      'assets/huge.txt': new Uint8Array(1024 * 1024 + 10),
      'cfg/bad.yaml': '\tbad_indent: "unclosed\n',
    },
    {
      commitTitle: 'bad commit message',
      branchName: 'MyBranch',
      clangFormat: (code) => code.replace('=', ' = '),
    }
  );
  assert.equal(badRes.passed, false);
  const rules = new Set(badRes.issues.map((i) => i.rule));
  assert.ok(rules.has('build-artifact'));
  assert.ok(rules.has('trailing-whitespace'));
  assert.ok(rules.has('mixed-line-ending'));
  assert.ok(rules.has('end-of-file-fixer'));
  assert.ok(rules.has('check-merge-conflict'));
  assert.ok(rules.has('check-case-conflict'));
  assert.ok(rules.has('check-added-large-files'));
  assert.ok(rules.has('check-yaml'));
  assert.ok(rules.has('conventional-commit'));
  assert.ok(rules.has('branch-name'));
  assert.ok(rules.has('clang-format'));

  assert.equal(checkCommitTitle('fix: resolve linker issue'), null);
  assert.equal(checkBranchName('fix/stlink-handshake'), null);
});

// ==================== 4. validateFirmwareImage ====================
test('validateFirmwareImage: 合法与非法 ELF/BIN 向量表静态校验', () => {
  const board = BOARD_SPECS.robomaster_board_c;
  const good = validateFirmwareImage(makeValidCortexMBin(0x20020000, 0x08000101), makeMinimalArmElf32(), board);
  assert.equal(good.valid, true);
  assert.equal(good.errors.length, 0);

  // 缺 Thumb 位
  const noThumb = validateFirmwareImage(makeValidCortexMBin(0x20020000, 0x08000100), makeMinimalArmElf32(), board);
  assert.equal(noThumb.valid, false);
  assert.ok(noThumb.errors.some((e) => e.includes('Thumb')));

  // Initial MSP 越出 SRAM
  const badMsp = validateFirmwareImage(makeValidCortexMBin(0x40000000, 0x08000101), makeMinimalArmElf32(), board);
  assert.equal(badMsp.valid, false);
  assert.ok(badMsp.errors.some((e) => e.includes('Initial MSP')));

  // ELF 魔数无效
  const badElf = validateFirmwareImage(makeValidCortexMBin(), new Uint8Array([1, 2, 3, 4]), board);
  assert.equal(badElf.valid, false);
});

// ==================== 5. object-cache ====================
test('object-cache: 读写统计与 gzip 预热包批量导入', async () => {
  const cache = new ObjectCache({ forceMemory: true });
  assert.equal(await cache.get('missing'), null);
  await cache.set('a', new Uint8Array([1, 2, 3]));
  assert.deepEqual(await cache.get('a'), new Uint8Array([1, 2, 3]));

  const bundle = encodePrewarmedBundle([
    { key: 'b', bytes: new Uint8Array([4, 5]) },
    { key: 'c', bytes: new Uint8Array([6, 7, 8, 9]) },
  ]);
  const gzBundle = await gzipCompress(bundle);
  const imported = await cache.importPrewarmedBundle(gzBundle);
  assert.equal(imported, 2);
  assert.deepEqual(await cache.get('c'), new Uint8Array([6, 7, 8, 9]));

  const stats = await cache.getStats();
  assert.equal(stats.backend, 'memory');
  assert.equal(stats.hits, 2);
  assert.equal(stats.misses, 1);
  assert.equal(stats.entries, 3);
  assert.equal(stats.totalBytes, 9);

  // clearIncremental 必须保留 prewarm:* 前缀条目，仅清除增量条目
  const validPrewarm = makeMinimalRelocatableArmObj();
  await cache.set('prewarm:arch/reset.S', validPrewarm);
  await cache.clearIncremental();
  assert.equal(await cache.has('a'), false);
  assert.equal(await cache.has('b'), false);
  assert.equal(await cache.has('prewarm:arch/reset.S'), true);

  // ELF32 节表完整性硬校验：拦截 >=52B 但节区截断的 .o
  assert.equal(isValidArmElfObject(validPrewarm), true);
  assert.equal(isValidArmElfObject(makeMinimalRelocatableArmObj(true)), false);
  assert.equal(isValidArmElfObject(new Uint8Array(52)), false);
});

// ==================== 6. wasi-llvm-app stdout '-' 劫持 ====================
test('wasi-llvm-app: clang -cc1 -emit-obj 与 llvm-objcopy 重定向 stdout', () => {
  const clangPlan = rewriteArgsForStdoutCapture(['clang', '-cc1', '-emit-obj', '-o', 'build/main.o', 'main.c']);
  assert.equal(clangPlan.capturePath, 'build/main.o');
  assert.deepEqual(clangPlan.effectiveArgs, ['clang', '-cc1', '-emit-obj', '-o', '-', 'main.c']);

  const objcopyPlan = rewriteArgsForStdoutCapture(['llvm-objcopy', '-O', 'binary', 'zephyr.elf', 'zephyr.bin']);
  assert.equal(objcopyPlan.capturePath, 'zephyr.bin');
  assert.deepEqual(objcopyPlan.effectiveArgs, ['llvm-objcopy', '-O', 'binary', 'zephyr.elf', '-']);
});

// ==================== 7. pyodide-kconfig-dts 快慢路径 ====================
test('pyodide-kconfig-dts: 指纹命中快路径与变更触发重生成', async () => {
  let pyodideCalls = 0;
  const scheduler = new PyodideConfigScheduler({
    runEdtlibAndKconfiglib: async () => {
      pyodideCalls++;
      return {
        success: true,
        artifacts: {
          zephyrDts: '/ { };',
          devicetreeGeneratedH: '#define DT_OK 1\n',
          dotConfig: 'CONFIG_MAIN_STACK_SIZE=2048\n',
          autoconfH: '#define CONFIG_MAIN_STACK_SIZE 2048\n',
          kconfigValues: { CONFIG_MAIN_STACK_SIZE: 2048 },
        },
      };
    },
  });

  const input = {
    board: 'robomaster_board_c' as const,
    boardDts: '/ { };',
    boardDefconfig: 'CONFIG_ARM=y\n',
    prjConf: 'CONFIG_MAIN_STACK_SIZE=1024\n',
  };
  const fp = await computeConfigFingerprint(input);
  scheduler.seedBaseline(fp, {
    zephyrDts: '/ { };',
    devicetreeGeneratedH: '#define DT_OK 1\n',
    dotConfig: 'CONFIG_MAIN_STACK_SIZE=1024\n',
    autoconfH: '#define CONFIG_MAIN_STACK_SIZE 1024\n',
    kconfigValues: { CONFIG_MAIN_STACK_SIZE: 1024 },
  });

  const fast = await scheduler.generate(input);
  assert.equal(fast.fastPathHit, true);
  assert.equal(fast.usedPyodide, false);
  assert.equal(pyodideCalls, 0);

  const slow = await scheduler.generate({ ...input, prjConf: 'CONFIG_MAIN_STACK_SIZE=2048\n' });
  assert.equal(slow.fastPathHit, false);
  assert.equal(slow.usedPyodide, true);
  assert.equal(pyodideCalls, 1);
});

// ==================== 8. compiler-pipeline ====================
test('compiler-pipeline: linker.cmd 预处理 / llvm-size / SAB 降级 / buildOutputs / 增量缓存', async () => {
  const cleaned = preprocessLinkerScript('GROUP(picolibc/libc.a libgcc.a)\n.data : ALIGN_WITH_INPUT { *(.data*) }');
  assert.ok(!cleaned.includes('ALIGN_WITH_INPUT'));
  assert.ok(cleaned.includes('picolibc/libc.a'));

  const mem = parseLlvmSizeOutput(
    '.text   4096   0x08000000\n.data   256   0x20000000\n.ccm_buf   1024   0x10000000\n',
    BOARD_SPECS.robomaster_board_c
  );
  assert.equal(mem.flashUsedBytes, 4096);
  assert.equal(mem.ramUsedBytes, 256);
  assert.equal(mem.ccmUsedBytes, 1024);

  const elf = makeMinimalArmElf32();
  const bin = makeValidCortexMBin();
  let capturedLldArgs: string[] = [];

  const mockToolchain = {
    maxWorkers: 8,
    async runClang(args: string[]) {
      const oIdx = args.indexOf('-o');
      const obj = makeMinimalRelocatableArmObj();
      return { exitCode: 0, stdout: '', stderr: '', files: { [args[oIdx + 1]]: obj } };
    },
    async runLld(args: string[], files: Record<string, Uint8Array>) {
      capturedLldArgs = args;
      assert.ok(files['build/zephyr/linker.cleaned.cmd']);
      return {
        exitCode: 0,
        stdout: '',
        stderr: '',
        files: {
          [BUILD_OUTPUT_PATHS.zephyrElf]: elf,
          [BUILD_OUTPUT_PATHS.zephyrMap]: new TextEncoder().encode('Memory Configuration\n'),
        },
      };
    },
    async runObjcopy() {
      return { exitCode: 0, stdout: '', stderr: '', files: { [BUILD_OUTPUT_PATHS.zephyrBin]: bin } };
    },
    async runSize() {
      return {
        exitCode: 0,
        stdout: '.text 2048 0x08000000\n.bss 512 0x20000000\n.ccm 128 0x10000000\n',
        stderr: '',
        files: {},
      };
    },
  };

  const scheduler = new PyodideConfigScheduler();
  const baseInput = {
    board: 'robomaster_board_c' as const,
    boardDts: '/ {};',
    boardDefconfig: 'CONFIG_ARM=y\n',
    prjConf: '',
  };
  const fp = await computeConfigFingerprint(baseInput);
  scheduler.seedBaseline(fp, {
    zephyrDts: '/ {};',
    devicetreeGeneratedH: '#define DT_READY 1\n',
    dotConfig: 'CONFIG_ARM=y\n',
    autoconfH: '#define CONFIG_ARM 1\n',
    kconfigValues: { CONFIG_ARM: true },
  });

  const pipeline = new MamboCompilerPipeline({
    toolchain: mockToolchain,
    codegen: scheduler,
    objectCache: new ObjectCache({ forceMemory: true }),
    manifests: {
      robomaster_board_c: {
        board: 'robomaster_board_c',
        tier1Archives: ['libs/picolibc/libc.a', 'libs/libm.a', 'libs/libgcc.a'],
        commonFlags: ['-O2'],
        commonDefines: ['__ZEPHYR__'],
        includeDirs: ['include'],
        linkerScriptPath: 'build/zephyr/linker.cmd',
        sources: [{ path: 'kernel/init.c', whenAll: ['CONFIG_ARM'] }],
      },
      robomaster_board_a: {
        board: 'robomaster_board_a',
        tier1Archives: [],
        commonFlags: [],
        commonDefines: [],
        includeDirs: [],
        linkerScriptPath: 'linker.cmd',
        sources: [],
      },
      dm_mc02: {
        board: 'dm_mc02',
        tier1Archives: [],
        commonFlags: [],
        commonDefines: [],
        includeDirs: [],
        linkerScriptPath: 'linker.cmd',
        sources: [],
      },
    },
  });

  const project = {
    board: 'robomaster_board_c' as const,
    sdkFiles: {
      'mambo/boards/dji/robomaster_board_c/robomaster_board_c.dts': '/ {};',
      'mambo/boards/dji/robomaster_board_c/robomaster_board_c_defconfig': 'CONFIG_ARM=y\n',
      'kernel/init.c': 'void kinit(void) {}\n',
      'build/zephyr/linker.cmd': 'GROUP(picolibc/libc.a)\nSECTIONS { .data : ALIGN_WITH_INPUT { *(.data*) } }',
    },
    appFiles: {
      'src/main.c': 'int main(void) { return 0; }\n',
    },
    sharedArrayBufferAvailable: false,
  };

  const first = await pipeline.build(project);
  assert.equal(first.success, true);
  assert.equal(first.degradedSingleWorker, true);
  assert.equal(first.effectiveConcurrency, 1);
  assert.equal(first.compiledCount, 2);
  assert.equal(first.cachedCount, 0);
  assert.ok(capturedLldArgs.includes('libs/picolibc/libc.a'));
  for (const key of Object.values(BUILD_OUTPUT_PATHS)) {
    assert.ok(first.buildOutputs[key], `缺少产物: ${key}`);
  }

  // 二次构建应 100% 命中对象缓存
  const second = await pipeline.build({ ...project, sharedArrayBufferAvailable: true });
  assert.equal(second.success, true);
  assert.equal(second.effectiveConcurrency, 8);
  assert.equal(second.compiledCount, 0);
  assert.equal(second.cachedCount, 2);

  // pristine 模式：清空用户增量缓存并重编用户代码，同时保留 prewarm:* SDK 基线对象
  const validObj = makeMinimalRelocatableArmObj();
  await pipeline.getObjectCache().set('prewarm:kernel/init.c', validObj);
  const third = await pipeline.build({ ...project, pristine: true, sharedArrayBufferAvailable: true });
  assert.equal(third.success, true);
  assert.equal(third.compiledCount, 1); // 仅重编 src/main.c
  assert.equal(third.cachedCount, 1); // kernel/init.c 命中 prewarm:*
  assert.equal(await pipeline.getObjectCache().has('prewarm:kernel/init.c'), true);
});

// ==================== 9. webusb-stlink 安全铁律 & Mock ====================
test('webusb-stlink: 握手无盲读 0x81 / 无 clearHalt / SRAM 越界拦截 / 异常解码', async () => {
  const sentCmds: number[][] = [];
  let inCallsWithoutOut = 0;
  let lastWasOut = false;
  let clearHaltCalled = false;

  const mockDevice: UsbDeviceLike & { clearHalt?: () => Promise<void> } = {
    vendorId: 0x0483,
    productId: 0x3748,
    productName: 'Mock ST-LINK/V2',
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
              { endpointNumber: 3, direction: 'in', type: 'bulk' }, // SWO 不应被选中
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
      this.opened = false;
    },
    async selectConfiguration() {},
    async claimInterface() {},
    async releaseInterface() {},
    async clearHalt() {
      clearHaltCalled = true;
    },
    async transferOut(_ep, data) {
      const bytes =
        data instanceof ArrayBuffer
          ? new Uint8Array(data)
          : new Uint8Array(data.buffer, data.byteOffset, data.byteLength);
      sentCmds.push(Array.from(bytes.subarray(0, 4)));
      lastWasOut = true;
      return { status: 'ok', bytesWritten: bytes.byteLength };
    },
    async transferIn(ep) {
      assert.equal(ep, 1, '必须使用 Bulk IN 端点 1 (0x81)，禁止误选 SWO');
      if (!lastWasOut) inCallsWithoutOut++;
      lastWasOut = false;

      const last = sentCmds[sentCmds.length - 1];
      const out = new Uint8Array(64);
      const dv = new DataView(out.buffer);
      if (last[0] === 0xf5) {
        // 首次模拟处于 DFU 模式 (0x00)，验证自动发 0xF3 0x07
        out[0] = sentCmds.filter((c) => c[0] === 0xf5).length === 1 ? 0x00 : 0x01;
      } else if (last[0] === 0xf1) {
        // V2 J24
        out[0] = (2 << 4) | (24 >> 2);
        out[1] = (24 & 3) << 6;
      } else if (last[0] === 0xf7) {
        // TVCC = 3.3V
        dv.setUint32(0, 1000, true);
        dv.setUint32(4, 1375, true);
      } else if (last[0] === 0xf2 && last[1] === 0x30) {
        out[0] = 0x80; // OK
      } else if (last[0] === 0xf2 && last[1] === 0x07) {
        // DBGMCU_IDCODE = 0x10076413 (STM32F407)
        dv.setUint32(0, 0x10076413, true);
      } else if (last[0] === 0xf2 && last[1] === 0x3e) {
        out[0] = 0x80; // RW OK
      } else if (last[0] === 0xf2 && last[1] === 0x43) {
        out[0] = 0x80; // SWD 4MHz OK
      }
      return { status: 'ok', data: new DataView(out.buffer) };
    },
  };

  const driver = new WebUsbStLinkDriver(mockDevice);
  const probe = await driver.probeIdentify(BOARD_SPECS.robomaster_board_c);
  assert.equal(probe.matchedBoard, true);
  assert.equal(inCallsWithoutOut, 0, '严禁未发命令前盲读 0x81 端点');
  assert.equal(clearHaltCalled, false, '严禁无条件调用 clearHalt');

  // 验证握手序列含 0xF5 -> 0xF3 0x07 -> 0xF2 0x30 0xA3 -> 0xF2 0x21
  assert.equal(sentCmds[0][0], 0xf5);
  assert.deepEqual(sentCmds[1].slice(0, 2), [0xf3, 0x07]);
  assert.ok(sentCmds.some((c) => c[0] === 0xf2 && c[1] === 0x30 && c[2] === 0xa3));
  assert.ok(sentCmds.some((c) => c[0] === 0xf2 && c[1] === 0x21));

  // 验证 SRAM 地址越界必拦截
  await assert.rejects(
    () => driver.readWriteMemorySymbol(0x08000000, 'u32'),
    /SRAM 地址越界拦截/
  );
  await assert.rejects(
    () => driver.readWriteMemorySymbol(0x40023c00, 'u32', 0),
    /SRAM 地址越界拦截/
  );
  await assert.rejects(
    () => driver.readRttSnapshot(0x08001000, 10),
    /SRAM 地址越界拦截/
  );

  // 异常解码与错误分类
  const fault = decodeCortexMFaults((1 << 9) | (1 << 15) | (1 << 25), 1 << 30, 0, 0xdeadbeef);
  assert.equal(fault.hasFault, true);
  assert.ok(fault.summary.includes('HFSR.FORCED'));
  assert.ok(fault.summary.includes('deadbeef'));
  assert.equal(classifyStLinkError(new Error('SecurityError: Access denied')).category, 'device_busy');
  assert.equal(classifyStLinkError(new Error('WinUSB driver missing')).category, 'driver_missing');
});

test('parseCompilerDiagnostics: 保留 Clang 宏展开 note 链并解析 ld.lld 链接错误与引用位置', () => {
  const clangErr = [
    '/workspace/mambo/template/src/main.c:42:13: error: use of undeclared identifier \'foo\'',
    '   42 |   return foo();',
    '      |          ^',
    '/workspace/mambo/include/ares/trace/mambo_trace.h:120:9: note: expanded from macro \'MAMBO_TRACE_SCOPE\'',
    '/workspace/mambo/template/src/main.c:55:2: warning: unused variable \'x\' [-Wunused-variable]',
  ].join('\n');

  const cDiags = parseCompilerDiagnostics(clangErr, 'compile');
  assert.equal(cDiags.length, 2);
  assert.equal(cDiags[0].severity, 'error');
  assert.equal(cDiags[0].line, 42);
  assert.equal(cDiags[0].column, 13);
  assert.equal(cDiags[0].notes?.length, 1);
  assert.equal(cDiags[0].notes?.[0].line, 120);
  assert.ok(cDiags[0].notes?.[0].message.includes('MAMBO_TRACE_SCOPE'));
  assert.equal(cDiags[1].severity, 'warning');
  assert.equal(cDiags[1].optionOrCode, '-Wunused-variable');

  const lldErr = [
    'ld.lld: error: undefined symbol: missing_motor_init',
    '>>> referenced by main.c:88 (/workspace/mambo/template/src/main.c:88)',
    '>>>               build/obj/main.c.o:(main)',
    '>>> referenced by helper.c:12 (/workspace/mambo/template/src/helper.c:12)',
    'ld.lld: error: section \'.text\' will not fit in region \'FLASH\'',
  ].join('\n');

  const lDiags = parseCompilerDiagnostics(lldErr, 'link');
  assert.equal(lDiags.length, 2);
  assert.equal(lDiags[0].severity, 'error');
  assert.ok(lDiags[0].message.includes('missing_motor_init'));
  assert.equal(lDiags[0].file, '/workspace/mambo/template/src/main.c');
  assert.equal(lDiags[0].line, 88);
  assert.equal(lDiags[0].notes?.length, 1);
  assert.equal(lDiags[0].notes?.[0].file, '/workspace/mambo/template/src/helper.c');
  assert.equal(lDiags[0].notes?.[0].line, 12);
  assert.ok(lDiags[1].message.includes('FLASH'));
});

test('fetchGzipAndValidate: 按内容 SHA-256 命中持久化本地缓存并随哈希变更自动失效旧条目', async () => {
  const payloadV1 = await gzipCompress(new Uint8Array([0x00, 0x61, 0x73, 0x6d, 0x01, 0x00, 0x00, 0x00]));
  const payloadV2 = await gzipCompress(new Uint8Array([0x00, 0x61, 0x73, 0x6d, 0x01, 0x00, 0x00, 0x02]));
  const store = new Map<string, Uint8Array>();
  let fetchCalls = 0;
  let activePayload = payloadV1;

  const mockCache = {
    async get(key: string): Promise<Uint8Array | null> {
      return store.get(key) ?? null;
    },
    async put(key: string, bytes: Uint8Array, baseUrl: string): Promise<void> {
      for (const existing of Array.from(store.keys())) {
        if (existing !== key && existing.startsWith(baseUrl)) {
          store.delete(existing);
        }
      }
      store.set(key, new Uint8Array(bytes));
    },
  };

  const mockFetch = (async () => {
    fetchCalls++;
    return new Response(new Uint8Array(activePayload), {
      status: 200,
      headers: { 'Content-Type': 'application/octet-stream' },
    });
  }) as unknown as typeof fetch;

  const url = 'https://captainkaz.github.io/mambo/assets/toolchain/llvm-arm.wasm.gz';
  let cacheHits = 0;

  // 第 1 次：缓存未命中，回源拉取并写入持久化缓存
  const b1 = await fetchGzipAndValidate(url, {
    expected: 'wasm',
    fetchImpl: mockFetch,
    contentHash: 'sha256-v1',
    persistentCache: mockCache,
    onCacheHit: () => cacheHits++,
  });
  assert.equal(fetchCalls, 1);
  assert.equal(cacheHits, 0);
  assert.equal(b1[7], 0x00);

  // 第 2 次：同哈希零网络秒命中
  const b2 = await fetchGzipAndValidate(url, {
    expected: 'wasm',
    fetchImpl: mockFetch,
    contentHash: 'sha256-v1',
    persistentCache: mockCache,
    onCacheHit: () => cacheHits++,
  });
  assert.equal(fetchCalls, 1, '同哈希命中缓存后不应再发起网络请求');
  assert.equal(cacheHits, 1);
  assert.equal(b2[7], 0x00);

  // 第 3 次：上游升级新哈希，自动回源拉新版并淘汰旧条目
  activePayload = payloadV2;
  const b3 = await fetchGzipAndValidate(url, {
    expected: 'wasm',
    fetchImpl: mockFetch,
    contentHash: 'sha256-v2',
    persistentCache: mockCache,
    onCacheHit: () => cacheHits++,
  });
  assert.equal(fetchCalls, 2);
  assert.equal(b3[7], 0x02);
  assert.equal(store.size, 1, '新版本写入后应自动淘汰旧哈希缓存');
});

test('stlinkKhzToSwdDivisor: 全档位 OpenOCD 分频表映射', () => {
  assert.equal(stlinkKhzToSwdDivisor(undefined), 1);
  assert.equal(stlinkKhzToSwdDivisor(0), 1);
  assert.equal(stlinkKhzToSwdDivisor(-100), 1);
  assert.equal(stlinkKhzToSwdDivisor(4000), 0);
  assert.equal(stlinkKhzToSwdDivisor(8000), 0);
  assert.equal(stlinkKhzToSwdDivisor(1800), 1);
  assert.equal(stlinkKhzToSwdDivisor(2400), 1);
  assert.equal(stlinkKhzToSwdDivisor(950), 3);
  assert.equal(stlinkKhzToSwdDivisor(1000), 3);
  assert.equal(stlinkKhzToSwdDivisor(480), 7);
  assert.equal(stlinkKhzToSwdDivisor(240), 15);
  assert.equal(stlinkKhzToSwdDivisor(125), 31);
  assert.equal(stlinkKhzToSwdDivisor(100), 63);
  assert.equal(stlinkKhzToSwdDivisor(50), 63);
});

test('WebUsbStLinkDriver.flashBinary: 自定义 SWD 频率 (V2/V3)、--no-verify 与 --no-reset 真实生效', async () => {
  const createFlashMock = (apiV3: boolean) => {
    const sentPackets: Uint8Array[] = [];
    const readAddrs: number[] = [];
    const writeAddrs: number[] = [];

    const dev: UsbDeviceLike = {
      vendorId: 0x0483,
      productId: apiV3 ? 0x374e : 0x3748,
      productName: apiV3 ? 'Mock ST-LINK/V3' : 'Mock ST-LINK/V2',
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
      async open() { this.opened = true; },
      async close() { this.opened = false; },
      async selectConfiguration() {},
      async claimInterface() {},
      async releaseInterface() {},
      async transferOut(_ep, data) {
        const bytes =
          data instanceof ArrayBuffer
            ? new Uint8Array(data).slice()
            : new Uint8Array(data.buffer, data.byteOffset, data.byteLength).slice();
        if (bytes.byteLength === 16) {
          sentPackets.push(bytes);
          if (bytes[0] === 0xf2 && bytes[1] === 0x07) {
            const addr = new DataView(bytes.buffer).getUint32(2, true);
            readAddrs.push(addr);
          } else if (bytes[0] === 0xf2 && bytes[1] === 0x08) {
            const addr = new DataView(bytes.buffer).getUint32(2, true);
            writeAddrs.push(addr);
          }
        }
        return { status: 'ok', bytesWritten: bytes.byteLength };
      },
      async transferIn(_ep, length) {
        const last = sentPackets[sentPackets.length - 1];
        const out = new Uint8Array(Math.max(64, length));
        const dv = new DataView(out.buffer);
        if (last[0] === 0xf5) {
          out[0] = 0x01; // mass/idle
        } else if (last[0] === 0xf1) {
          const stVer = apiV3 ? 3 : 2;
          out[0] = (stVer << 4) | (24 >> 2);
          out[1] = (24 & 3) << 6;
        } else if (last[0] === 0xfb) {
          out[0] = 3;
          out[1] = 0;
          out[2] = 10;
        } else if (last[0] === 0xf7) {
          dv.setUint32(0, 1000, true);
          dv.setUint32(4, 1375, true);
        } else if (last[0] === 0xf2 && (last[1] === 0x30 || last[1] === 0x3e || last[1] === 0x43 || last[1] === 0x62)) {
          out[0] = 0x80;
        } else if (last[0] === 0xf2 && last[1] === 0x07) {
          const addr = new DataView(last.buffer).getUint32(2, true);
          if (addr === BOARD_SPECS.robomaster_board_c.dbgmcuIdcodeAddr) {
            dv.setUint32(0, 0x10076413, true); // STM32F407
          } else if (addr === 0xe000edf0) {
            dv.setUint32(0, 1 << 17, true); // DHCSR.S_HALT = 1
          } else if (addr === 0x40023c10) {
            dv.setUint32(0, 0, true); // FLASH_CR unlocked
          } else if (addr === 0x40023c0c) {
            dv.setUint32(0, 0, true); // FLASH_SR ready
          }
        }
        return { status: 'ok', data: new DataView(out.buffer) };
      },
    };
    return { dev, sentPackets, readAddrs, writeAddrs };
  };

  // V2: 950 kHz -> divisor=3，verify=false 跳过 0x08000000 回读，reset=false 不写 AIRCR (0xE000ED0C)
  const v2 = createFlashMock(false);
  const progressV2: string[] = [];
  const driverV2 = new WebUsbStLinkDriver(v2.dev);
  await driverV2.flashBinary(
    BOARD_SPECS.robomaster_board_c,
    makeValidCortexMBin(),
    (ev) => progressV2.push(ev.message),
    { swdSpeedKhz: 950, verify: false, reset: false }
  );

  assert.ok(
    v2.sentPackets.some((p) => p[0] === 0xf2 && p[1] === 0x43 && p[2] === 3 && p[3] === 0),
    'ST-Link V2 应下发 divisor=3 (950 kHz)'
  );
  assert.ok(progressV2.some((m) => m.includes('950 kHz')), '进度消息应包含所选 SWD 频率');
  assert.ok(progressV2.some((m) => m.includes('--no-verify')), '跳过校验时应上报 --no-verify');
  assert.ok(progressV2.some((m) => m.includes('--no-reset')), '跳过复位时应上报 --no-reset');
  assert.equal(v2.readAddrs.includes(0x08000000), false, 'verify: false 时绝不应回读 Flash 校验');
  assert.equal(v2.writeAddrs.includes(0xe000ed0c), false, 'reset: false 时绝不应写 AIRCR 软复位');

  // V3: 4000 kHz -> 发送 SET_COM_FREQ [0xF2, 0x62, 0x01, 0x00, 0xA0, 0x0F, 0x00, 0x00]
  const v3 = createFlashMock(true);
  const driverV3 = new WebUsbStLinkDriver(v3.dev);
  await driverV3.flashBinary(
    BOARD_SPECS.robomaster_board_c,
    makeValidCortexMBin(),
    undefined,
    { swdSpeedKhz: 4000, verify: false, reset: true }
  );
  assert.ok(
    v3.sentPackets.some(
      (p) =>
        p[0] === 0xf2 &&
        p[1] === 0x62 &&
        p[2] === 0x01 &&
        p[3] === 0x00 &&
        new DataView(p.buffer).getUint32(4, true) === 4000
    ),
    'ST-Link V3 应发送 SET_COM_FREQ (4000 kHz)'
  );
  assert.equal(v3.writeAddrs.includes(0xe000ed0c), true, 'reset: true 时应写 AIRCR 触发软复位');
});

test('compiler-pipeline: optLevel 覆盖、缓存隔离与 optAll 全源码重编缓存复用', async () => {
  const elf = makeMinimalArmElf32();
  const bin = makeValidCortexMBin();
  const clangCalls: Array<{ src: string; args: string[] }> = [];

  const mockToolchain = {
    maxWorkers: 4,
    async runClang(args: string[]) {
      const cIdx = args.indexOf('-c');
      const oIdx = args.indexOf('-o');
      clangCalls.push({ src: args[cIdx + 1], args: [...args] });
      return { exitCode: 0, stdout: '', stderr: '', files: { [args[oIdx + 1]]: makeMinimalRelocatableArmObj() } };
    },
    async runLld() {
      return {
        exitCode: 0,
        stdout: '',
        stderr: '',
        files: {
          [BUILD_OUTPUT_PATHS.zephyrElf]: elf,
          [BUILD_OUTPUT_PATHS.zephyrMap]: new TextEncoder().encode('map'),
        },
      };
    },
    async runObjcopy() {
      return { exitCode: 0, stdout: '', stderr: '', files: { [BUILD_OUTPUT_PATHS.zephyrBin]: bin } };
    },
    async runSize() {
      return { exitCode: 0, stdout: '.text 1024 0x08000000\n', stderr: '', files: {} };
    },
  };

  const scheduler = new PyodideConfigScheduler();
  const fp = await computeConfigFingerprint({
    board: 'robomaster_board_c',
    boardDts: '/ {};',
    boardDefconfig: 'CONFIG_ARM=y\n',
    prjConf: '',
  });
  scheduler.seedBaseline(fp, {
    zephyrDts: '/ {};',
    devicetreeGeneratedH: '#define DT_OK 1\n',
    dotConfig: 'CONFIG_ARM=y\n',
    autoconfH: '#define CONFIG_ARM 1\n',
    kconfigValues: { CONFIG_ARM: true },
  });

  const objCache = new ObjectCache({ forceMemory: true });
  await objCache.set('prewarm:kernel/init.c', makeMinimalRelocatableArmObj());

  const pipeline = new MamboCompilerPipeline({
    toolchain: mockToolchain,
    codegen: scheduler,
    objectCache: objCache,
    manifests: {
      robomaster_board_c: {
        board: 'robomaster_board_c',
        tier1Archives: ['libs/libc.a'],
        commonFlags: ['-O2'],
        commonDefines: [],
        includeDirs: [],
        linkerScriptPath: 'build/zephyr/linker.cmd',
        sources: [{ path: 'kernel/init.c', whenAll: ['CONFIG_ARM'] }],
      },
      robomaster_board_a: {
        board: 'robomaster_board_a',
        tier1Archives: [],
        commonFlags: [],
        commonDefines: [],
        includeDirs: [],
        linkerScriptPath: 'linker.cmd',
        sources: [],
      },
      dm_mc02: {
        board: 'dm_mc02',
        tier1Archives: [],
        commonFlags: [],
        commonDefines: [],
        includeDirs: [],
        linkerScriptPath: 'linker.cmd',
        sources: [],
      },
    },
  });

  const baseProject = {
    board: 'robomaster_board_c' as const,
    sdkFiles: {
      'mambo/boards/dji/robomaster_board_c/robomaster_board_c.dts': '/ {};',
      'mambo/boards/dji/robomaster_board_c/robomaster_board_c_defconfig': 'CONFIG_ARM=y\n',
      'kernel/init.c': 'void kinit(void) {}\n',
      'build/zephyr/linker.cmd': 'SECTIONS {}',
    },
    appFiles: { 'src/main.c': 'int main(void) { return 0; }\n' },
  };

  // 1. 默认构建：user 用 -O2，SDK 命中 prewarm
  const rDefault = await pipeline.build(baseProject);
  assert.equal(rDefault.compiledCount, 1);
  assert.equal(rDefault.cachedCount, 1);
  assert.ok(clangCalls[0].args.includes('-O2'));

  // 2. 切换 optLevel: 'O0'（不开 optAll）：不命中 -O2 缓存，仅重编 user 且替换 -O2 -> -O0
  clangCalls.length = 0;
  const rO0 = await pipeline.build({ ...baseProject, optLevel: 'O0' });
  assert.equal(rO0.compiledCount, 1, '不同 optLevel 不可误命中旧 .o 缓存');
  assert.equal(rO0.cachedCount, 1, '未开启 optAll 时 tier2-sdk 仍命中 prewarm');
  assert.ok(clangCalls[0].args.includes('-O0'));
  assert.equal(clangCalls[0].args.includes('-O2'), false);

  // 3. 开启 optAll: true + optLevel: 'Os'：跳过 prewarm，SDK 与用户代码一并按 -Os 编译并写入 ObjectCache
  clangCalls.length = 0;
  const rOptAll1 = await pipeline.build({ ...baseProject, optLevel: 'Os', optAll: true });
  assert.equal(rOptAll1.compiledCount, 2, 'optAll 首次应连同底层 SDK 一起重编');
  assert.equal(rOptAll1.cachedCount, 0);
  assert.ok(rOptAll1.logs.some((l) => l.includes('[opt-all]')));
  for (const call of clangCalls) {
    assert.ok(call.args.includes('-Os'), `${call.src} 应替换为 -Os`);
    assert.equal(call.args.includes('-O2'), false);
  }

  // 4. 改 main.c 后再构 optAll: true + optLevel: 'Os'：底层 SDK 命中本地 SHA-256 缓存，仅编译 main.c！
  clangCalls.length = 0;
  const rOptAll2 = await pipeline.build({
    ...baseProject,
    appFiles: { 'src/main.c': 'int main(void) { return 1; }\n' },
    optLevel: 'Os',
    optAll: true,
  });
  assert.equal(rOptAll2.compiledCount, 1, '二次 optAll 仅编译改动的 main.c');
  assert.equal(rOptAll2.cachedCount, 1, '底层 SDK 应命中本地 ObjectCache 秒编');
  assert.equal(clangCalls[0].src, 'src/main.c');
});

test('parseCompilerDiagnostics: 自动剥离 -fdiagnostics-color=always ANSI 颜色码并保留精确行列号', () => {
  const ansiClangErr = [
    '\x1b[1m/workspace/mambo/template/src/main.c:42:13: \x1b[0m\x1b[0;1;31merror: \x1b[0m\x1b[1mexpected \';\' after expression\x1b[0m',
    '   42 |   return foo()',
    '      |             \x1b[0;1;32m^\x1b[0m',
    '\x1b[1m/workspace/mambo/include/ares/trace/mambo_trace.h:88:5: \x1b[0m\x1b[0;1;30mnote: \x1b[0mexpanded from macro',
  ].join('\n');

  const diags = parseCompilerDiagnostics(ansiClangErr, 'compile');
  assert.equal(diags.length, 1);
  assert.equal(diags[0].file, '/workspace/mambo/template/src/main.c');
  assert.equal(diags[0].line, 42);
  assert.equal(diags[0].column, 13);
  assert.equal(diags[0].severity, 'error');
  assert.equal(diags[0].message, "expected ';' after expression");
  assert.equal(diags[0].notes?.length, 1);
  assert.equal(diags[0].notes?.[0].line, 88);
  assert.equal(diags[0].notes?.[0].column, 5);
});

test('clearPersistentAssetCache: 安全清理 Cache API 与 IndexedDB', async () => {
  const deletedCaches: string[] = [];
  const deletedDbs: string[] = [];
  const g = globalThis as Record<string, unknown>;
  const origCaches = g.caches;
  const origIdb = g.indexedDB;
  try {
    g.caches = {
      async delete(name: string) {
        deletedCaches.push(name);
        return true;
      },
    };
    g.indexedDB = {
      deleteDatabase(name: string) {
        deletedDbs.push(name);
        const req: Record<string, unknown> = {};
        setTimeout(() => {
          (req.onsuccess as (() => void) | undefined)?.();
        }, 0);
        return req;
      },
    };
    const res = await clearPersistentAssetCache();
    assert.deepEqual(res, { cacheDeleted: true, idbDeleted: true });
    assert.deepEqual(deletedCaches, ['mambo-assets-v1']);
    assert.deepEqual(deletedDbs, ['mambo-assets-cache-v1']);
  } finally {
    g.caches = origCaches;
    g.indexedDB = origIdb;
  }
});
