// SPDX-License-Identifier: Apache-2.0
/**
 * PR #5 核心模块单元测试：
 * - `ZephyrTreeOverlay`（两级只读懒加载文件树、IndexedDB 缓存、离线降级、SDK Override 与 unified diff 导出）
 * - `CAstLspEngine`（Tree-sitter 注入/内置回退、compile_commands 感知、7 大 VS Code 标准语言服务、条件编译）
 * - `ClangFormatEngine`（WASI Preview 1 `clang-format-cli.wasm` 契约 + 确定性 C 排版兜底引擎）
 */

import assert from 'node:assert/strict';
import test from 'node:test';

import {
  CAstLspEngine,
  type TreeSitterNodeLike,
  type TreeSitterRuntimeLike,
} from '../src/c-ast-lsp.ts';
import {
  ClangFormatEngine,
  formatCWithFallback,
  parseClangFormatStyle,
} from '../src/clang-format-wasm.ts';
import { textEncoder, toText, type VirtualFileTree } from '../src/types.ts';
import { WasiExitError, type WasiApplication, type WasiRunOptions } from '../src/wasi-llvm-app.ts';
import {
  normalizeSdkOverlayPath,
  ZephyrTreeOverlay,
  type UpstreamTreeBlobEntry,
  type ZephyrTreeIdbCacheLike,
} from '../src/zephyr-tree-overlay.ts';

function createMemoryIdbCache(): {
  cache: ZephyrTreeIdbCacheLike;
  trees: Map<string, UpstreamTreeBlobEntry[]>;
  files: Map<string, Uint8Array>;
} {
  const trees = new Map<string, UpstreamTreeBlobEntry[]>();
  const files = new Map<string, Uint8Array>();
  const cache: ZephyrTreeIdbCacheLike = {
    async getTree(commit) {
      return trees.get(commit);
    },
    async putTree(commit, entries) {
      trees.set(commit, entries);
    },
    async getFile(commit, subPath) {
      return files.get(`${commit}:${subPath}`);
    },
    async putFile(commit, subPath, bytes) {
      files.set(`${commit}:${subPath}`, new Uint8Array(bytes));
    },
  };
  return { cache, trees, files };
}

// ==================== 1. ZephyrTreeOverlay 测试 ====================

test('1. ZephyrTreeOverlay 一级路径归一化、目录列举与 SDK 角标', async () => {
  const overlay = new ZephyrTreeOverlay();
  overlay.mountSdkSources(
    'robomaster_board_c',
    {
      'zephyr/kernel/sched.c': 'void z_reschedule(void) {}\n',
      '/sdk/modules/hal/stm32/stm32cube/stm32f4xx/drivers/src/stm32f4xx_hal_can.c':
        'int HAL_CAN_Start(void) { return 0; }\n',
      '/sdk/build/zephyr/include/generated/zephyr/autoconf.h': '#define CONFIG_CAN 1\n',
      'zephyr.dts': '/ { aliases { led0 = &green_led; }; };\n',
      '.config': 'CONFIG_CAN=y\n',
    },
    'abc123def456'
  );

  assert.equal(normalizeSdkOverlayPath('/sdk/build/zephyr/include/generated/zephyr/autoconf.h'), 'sdk/generated/zephyr/autoconf.h');
  assert.equal(normalizeSdkOverlayPath('zephyr.dts'), 'sdk/generated/zephyr.dts');
  assert.equal(normalizeSdkOverlayPath('.config'), 'sdk/generated/.config');

  assert.equal(overlay.isOverlayPath('zephyr/kernel/sched.c'), true);
  assert.equal(overlay.isOverlayPath('modules/hal/stm32/stm32cube/stm32f4xx/drivers/src/stm32f4xx_hal_can.c'), true);
  assert.equal(overlay.isOverlayPath('sdk/generated/zephyr/autoconf.h'), true);
  assert.equal(overlay.isOverlayPath('src/main.c'), false);

  assert.equal(overlay.getDecoration('zephyr/kernel/sched.c'), 'SDK');
  assert.equal(overlay.getDecoration('sdk/generated/zephyr.dts'), 'SDK');
  assert.equal(overlay.getDecoration('sdk/generated/.config'), 'SDK');

  const rootEntries = overlay.readDirectory('');
  assert.deepEqual(
    rootEntries.map((e) => `${e.name}:${e.type}`),
    ['modules:directory', 'sdk:directory', 'zephyr:directory']
  );

  const genEntries = overlay.readDirectory('sdk/generated');
  assert.deepEqual(
    genEntries.map((e) => `${e.name}:${e.type}:${e.decoration ?? ''}`),
    ['zephyr:directory:', '.config:file:SDK', 'zephyr.dts:file:SDK']
  );

  const schedStat = overlay.stat('zephyr/kernel/sched.c');
  assert.equal(schedStat?.type, 'file');
  assert.equal(schedStat?.readonly, true);
  assert.equal(schedStat?.tier, 'sdk');

  const dtsText = await overlay.readText('sdk/generated/zephyr.dts');
  assert.ok(dtsText?.includes('green_led'));
  assert.equal(overlay.listAllLoadedPaths().length, 5);
});

test('2. ZephyrTreeOverlay 二级上游懒加载、IDB 缓存命中、raw 懒拉取与离线降级', async () => {
  const { cache, trees, files } = createMemoryIdbCache();
  const overlay = new ZephyrTreeOverlay(cache);
  overlay.mountSdkSources(
    'robomaster_board_c',
    {
      'zephyr/kernel/sched.c': '/* tier2 sdk sched */\n',
    },
    'v3.7.0-deadbeef'
  );

  const fetchedUrls: string[] = [];
  const mockFetch = (async (input: string | URL | Request) => {
    const url = typeof input === 'string' ? input : input instanceof URL ? input.href : input.url;
    fetchedUrls.push(url);
    if (url.includes('/git/trees/')) {
      return new Response(
        JSON.stringify({
          tree: [
            { path: 'kernel/sched.c', type: 'blob', size: 999 },
            { path: 'kernel/thread.c', type: 'blob', size: 1234 },
            { path: 'include/zephyr/kernel.h', type: 'blob', size: 456 },
            { path: 'kernel', type: 'tree' },
          ],
        }),
        { status: 200, headers: { 'Content-Type': 'application/json' } }
      );
    }
    if (url.includes('raw.githubusercontent.com') && url.endsWith('/kernel/thread.c')) {
      return new Response('void k_thread_create(void) {}\n', { status: 200 });
    }
    return new Response('not found', { status: 404 });
  }) as typeof fetch;

  // 首次走网络拉取并缓存至 IDB
  const res1 = await overlay.ensureUpstreamTreeLoaded({ fetchImpl: mockFetch, idbCache: cache });
  assert.equal(res1.loaded, true);
  assert.equal(res1.source, 'network');
  assert.equal(res1.addedCount, 2); // sched.c 已在 Tier-2，不重复覆盖
  assert.equal(trees.get('v3.7.0-deadbeef')?.length, 3);

  // 一级仍保持 SDK，二级文件标记 RO
  assert.equal(overlay.getDecoration('zephyr/kernel/sched.c'), 'SDK');
  assert.equal(overlay.getDecoration('zephyr/kernel/thread.c'), 'RO');
  assert.equal(overlay.getDecoration('zephyr/include/zephyr/kernel.h'), 'RO');

  // 懒拉取上游 raw 文件并写入 IDB 缓存
  const threadText1 = await overlay.readText('zephyr/kernel/thread.c', { fetchImpl: mockFetch, idbCache: cache });
  assert.equal(threadText1, 'void k_thread_create(void) {}\n');
  assert.equal(files.has('v3.7.0-deadbeef:kernel/thread.c'), true);

  // 第二次读取应直接命中缓存，不再请求网络
  const callCountBefore = fetchedUrls.length;
  const threadText2 = await overlay.readText('zephyr/kernel/thread.c', { fetchImpl: mockFetch, idbCache: cache });
  assert.equal(threadText2, 'void k_thread_create(void) {}\n');
  assert.equal(fetchedUrls.length, callCountBefore);

  // 新实例应直接命中 IDB 缓存，不发网络请求
  const overlayFromIdb = new ZephyrTreeOverlay(cache);
  overlayFromIdb.mountSdkSources('robomaster_board_c', { 'zephyr/kernel/sched.c': '/* sdk */\n' }, 'v3.7.0-deadbeef');
  const resIdb = await overlayFromIdb.ensureUpstreamTreeLoaded({
    fetchImpl: (async () => {
      throw new Error('offline');
    }) as unknown as typeof fetch,
    idbCache: cache,
  });
  assert.equal(resIdb.loaded, true);
  assert.equal(resIdb.source, 'idb');
  assert.equal(overlayFromIdb.getDecoration('zephyr/kernel/thread.c'), 'RO');

  // 离线无缓存时静默降级，不抛异常
  const offlineOverlay = new ZephyrTreeOverlay();
  offlineOverlay.mountSdkSources('dm_mc02', { 'zephyr/kernel/sched.c': '/* offline */\n' }, 'offline-sha');
  const offlineRes = await offlineOverlay.ensureUpstreamTreeLoaded({
    fetchImpl: (async () => {
      throw new Error('ENETUNREACH');
    }) as unknown as typeof fetch,
  });
  assert.equal(offlineRes.loaded, false);
  assert.equal(offlineRes.source, 'offline-degraded');
  assert.equal(offlineOverlay.getDecoration('zephyr/kernel/sched.c'), 'SDK');
});

test('3. ZephyrTreeOverlay SDK Override 只读门禁、双键输出、unified diff 与还原闭环', async () => {
  const overlay = new ZephyrTreeOverlay();
  overlay.mountSdkSources('robomaster_board_c', {
    'zephyr/kernel/sched.c': 'int sched_tick(void)\n{\n\treturn 0;\n}\n',
    '/sdk/build/zephyr/include/generated/zephyr/autoconf.h': '#define CONFIG_TICK 1000\n',
  });

  // 未解锁禁止写入
  assert.equal(overlay.isOverrideUnlocked('zephyr/kernel/sched.c'), false);
  assert.throws(() => overlay.writeOverride('zephyr/kernel/sched.c', 'hack'), /read-only/i);

  // 解锁并修改
  overlay.unlockOverride('zephyr/kernel/sched.c');
  assert.equal(overlay.isOverrideUnlocked('zephyr/kernel/sched.c'), true);
  assert.equal(overlay.getDecoration('zephyr/kernel/sched.c'), 'OVR');

  const modifiedCode = 'int sched_tick(void)\n{\n\t/* custom override */\n\treturn 1;\n}\n';
  overlay.writeOverride('zephyr/kernel/sched.c', modifiedCode);

  const readBack = await overlay.readText('zephyr/kernel/sched.c');
  assert.equal(readBack, modifiedCode);
  assert.equal(overlay.stat('zephyr/kernel/sched.c')?.readonly, false);
  assert.equal(overlay.stat('zephyr/kernel/sched.c')?.overridden, true);

  // 双键映射兼容 compiler-pipeline.ts（同时包含无前缀与 sdk/ 前缀）
  const overridesMap = overlay.getSdkOverridesMap();
  assert.equal(toText(overridesMap['zephyr/kernel/sched.c']), modifiedCode);
  assert.equal(toText(overridesMap['sdk/zephyr/kernel/sched.c']), modifiedCode);

  // 导出标准 unified diff .patch
  const patch = overlay.exportOverridesPatch();
  assert.ok(patch.includes('diff --git a/zephyr/kernel/sched.c b/zephyr/kernel/sched.c'));
  assert.ok(patch.includes('--- a/zephyr/kernel/sched.c'));
  assert.ok(patch.includes('+++ b/zephyr/kernel/sched.c'));
  assert.ok(patch.includes('@@ -1,4 +1,5 @@'));
  assert.ok(patch.includes('-\treturn 0;'));
  assert.ok(patch.includes('+\t/* custom override */'));
  assert.ok(patch.includes('+\treturn 1;'));

  assert.equal(overlay.listOverrides().length, 1);
  assert.equal(overlay.listOverrides()[0].modified, true);

  // 还原后恢复只读 SDK 内容与角标
  assert.equal(overlay.revertOverride('zephyr/kernel/sched.c'), true);
  assert.equal(overlay.isOverrideUnlocked('zephyr/kernel/sched.c'), false);
  assert.equal(overlay.getDecoration('zephyr/kernel/sched.c'), 'SDK');
  assert.equal(await overlay.readText('zephyr/kernel/sched.c'), 'int sched_tick(void)\n{\n\treturn 0;\n}\n');
  assert.equal(overlay.exportOverridesPatch(), '');
});

// ==================== 2. CAstLspEngine 测试 ====================

test('4. CAstLspEngine #include 按 compile_commands.json 真实 -I/-isystem 顺序解析不跨架构跳错', () => {
  const lsp = new CAstLspEngine();
  lsp.indexFile('modules/hal/stm32/f4/include/stm32_clock.h', '#define STM32_FAMILY 4\n', 'hal');
  lsp.indexFile('modules/hal/stm32/h7/include/stm32_clock.h', '#define STM32_FAMILY 7\n', 'hal');
  lsp.indexFile('apps/chassis/local_cfg.h', '#define LOCAL_CFG 1\n', 'mambo');

  const ccJson = JSON.stringify([
    {
      directory: '/workspace',
      file: 'apps/chassis/main_f4.c',
      arguments: [
        'clang',
        '-I',
        'modules/hal/stm32/f4/include',
        '-isystem',
        'modules/hal/stm32/h7/include',
        '-c',
        'apps/chassis/main_f4.c',
      ],
    },
    {
      directory: '/workspace',
      file: 'apps/chassis/main_h7.c',
      arguments: [
        'clang',
        '-Imodules/hal/stm32/h7/include',
        '-isystemmodules/hal/stm32/f4/include',
        '-c',
        'apps/chassis/main_h7.c',
      ],
    },
  ]);
  lsp.loadCompileCommands(ccJson);

  const src = '#include <stm32_clock.h>\n#include "local_cfg.h"\n';

  const f4Def = lsp.getDefinitions('apps/chassis/main_f4.c', 0, 14, src);
  assert.equal(f4Def.length, 1);
  assert.equal(f4Def[0].path, 'modules/hal/stm32/f4/include/stm32_clock.h');

  const h7Def = lsp.getDefinitions('apps/chassis/main_h7.c', 0, 14, src);
  assert.equal(h7Def.length, 1);
  assert.equal(h7Def[0].path, 'modules/hal/stm32/h7/include/stm32_clock.h');

  const localDef = lsp.getDefinitions('apps/chassis/main_f4.c', 1, 14, src);
  assert.equal(localDef.length, 1);
  assert.equal(localDef[0].path, 'apps/chassis/local_cfg.h');
});

test('5. CAstLspEngine CONFIG_* 与 DT_NODELABEL / DT_ALIAS 精准跳转及 Hover 展示', () => {
  const lsp = new CAstLspEngine();
  const autoconfH = [
    '/* Generated */',
    '#define CONFIG_CAN 1',
    '#define CONFIG_MAMBO_PID_HZ 1000',
  ].join('\n');
  const dotConfig = [
    '# Board Kconfig',
    'CONFIG_CAN=y',
    'CONFIG_MAMBO_PID_HZ=1000',
    '# CONFIG_DEBUG_THREAD_INFO is not set',
  ].join('\n');
  const zephyrDts = [
    '/dts-v1/;',
    '/ {',
    '  aliases {',
    '    led0 = &green_led;',
    '  };',
    '  leds {',
    '    green_led: led_0 {',
    '      compatible = "gpio-leds";',
    '      status = "okay";',
    '    };',
    '  };',
    '  can1: can@40006400 {',
    '    compatible = "st,stm32-bxcan";',
    '    status = "okay";',
    '  };',
    '};',
  ].join('\n');

  lsp.loadGeneratedConfig(autoconfH, dotConfig, zephyrDts);

  const src = [
    'int hz = CONFIG_MAMBO_PID_HZ;',
    'int dbg = CONFIG_DEBUG_THREAD_INFO;',
    'const struct device *can = DEVICE_DT_GET(DT_NODELABEL(can1));',
    'const struct gpio_dt_spec led = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);',
  ].join('\n');

  // CONFIG_MAMBO_PID_HZ -> 同时返回 .config 与 autoconf.h 精确行号
  const cfgDefs = lsp.getDefinitions('src/main.c', 0, 12, src);
  assert.equal(cfgDefs.length, 2);
  assert.equal(cfgDefs[0].path, 'build/zephyr/.config');
  assert.equal(cfgDefs[0].line, 2);
  assert.equal(cfgDefs[1].path, 'build/zephyr/include/generated/zephyr/autoconf.h');
  assert.equal(cfgDefs[1].line, 2);

  // CONFIG_DEBUG_THREAD_INFO Hover 显示未启用
  const disabledHover = lsp.getHover('src/main.c', 1, 14, src);
  assert.ok(disabledHover);
  assert.equal(disabledHover.layerLabel, '[Board SDK 生成]');
  assert.ok(disabledHover.markdown.includes('未启用'));

  // DT_NODELABEL(can1) -> 跳 zephyr.dts 第 11 行 (0-based)
  const canDefs = lsp.getDefinitions('src/main.c', 2, 54, src);
  assert.equal(canDefs.length, 1);
  assert.equal(canDefs[0].path, 'build/zephyr/zephyr.dts');
  assert.equal(canDefs[0].line, 11);

  const canHover = lsp.getHover('src/main.c', 2, 54, src);
  assert.ok(canHover?.markdown.includes('st,stm32-bxcan'));
  assert.equal(canHover?.layerLabel, '[Board SDK 生成]');

  // DT_ALIAS(led0) -> 首项直跳 green_led 节点行（第 6 行），次项为 aliases 定义行（第 3 行）
  const aliasDefs = lsp.getDefinitions('src/main.c', 3, 59, src);
  assert.equal(aliasDefs.length, 2);
  assert.equal(aliasDefs[0].path, 'build/zephyr/zephyr.dts');
  assert.equal(aliasDefs[0].line, 6);
  assert.equal(aliasDefs[1].line, 3);
});

test('6. CAstLspEngine 常规符号 Definition/Declaration/Implementation 按参编集合优先排序', () => {
  const lsp = new CAstLspEngine();
  lsp.indexFile('include/motor.h', 'int motor_enable(int id);\n', 'mambo');
  lsp.indexFile('drivers/motor/motor_h7.c', 'int motor_enable(int id) {\n  return 7;\n}\n', 'mambo');
  lsp.indexFile('drivers/motor/motor_f4.c', 'int motor_enable(int id) {\n  return 4;\n}\n', 'mambo');

  lsp.loadSdkFallbackFlags(['include'], ['CONFIG_SOC_STM32F407XX=1'], ['drivers/motor/motor_f4.c']);

  const caller = 'void run(void) { motor_enable(1); }\n';
  const defs = lsp.getDefinitions('src/app.c', 0, 20, caller);
  assert.equal(defs[0].path, 'drivers/motor/motor_f4.c');
  assert.equal(defs[0].isCompiled, true);

  const decls = lsp.getDeclarations('src/app.c', 0, 20, caller);
  assert.equal(decls[0].path, 'include/motor.h');

  const impls = lsp.getImplementations('src/app.c', 0, 20, caller);
  assert.equal(impls[0].path, 'drivers/motor/motor_f4.c');
  assert.equal(impls[0].isDefinition, true);
});

test('7. CAstLspEngine 富文本 Hover（多行签名 + Doxygen 清洗 + 四层来源角标）', () => {
  const lsp = new CAstLspEngine();
  lsp.indexFile(
    'zephyr/include/zephyr/kernel.h',
    [
      '/**',
      ' * @brief Sleep the current thread for a given timeout.',
      ' * @param timeout Duration to sleep.',
      ' * @return Remaining milliseconds if woken early.',
      ' */',
      'int32_t',
      'k_sleep(k_timeout_t timeout);',
    ].join('\n'),
    'zephyr'
  );
  lsp.indexFile(
    'zephyr/kernel/sched.c',
    'int32_t k_sleep(k_timeout_t timeout) {\n  return 0;\n}\n',
    'zephyr'
  );
  lsp.indexFile('modules/hal/stm32/hal_gpio.h', 'void HAL_GPIO_TogglePin(int pin);\n', 'hal');
  lsp.indexFile('lib/pid.h', 'float pid_update(float err);\n', 'mambo');

  const src = [
    'void test(void) {',
    '  k_sleep(K_MSEC(10));',
    '  HAL_GPIO_TogglePin(3);',
    '  pid_update(0.5f);',
    '}',
  ].join('\n');

  const hZephyr = lsp.getHover('src/main.c', 1, 4, src);
  assert.ok(hZephyr);
  assert.equal(hZephyr.layerLabel, '[Zephyr 内核]');
  assert.ok(hZephyr.markdown.includes('```c'));
  assert.ok(hZephyr.markdown.includes('Sleep the current thread'));
  assert.ok(hZephyr.markdown.includes('**@param** `timeout`'));
  assert.ok(hZephyr.markdown.includes('**@return**'));

  const hHal = lsp.getHover('src/main.c', 2, 6, src);
  assert.equal(hHal?.layerLabel, '[STM32 HAL]');

  const hMambo = lsp.getHover('src/main.c', 3, 4, src);
  assert.equal(hMambo?.layerLabel, '[Mambo]');
});

test('8. CAstLspEngine Completion（#include、CONFIG_、DT_、嵌套 . / -> 结构体成员与全局前缀）', () => {
  const lsp = new CAstLspEngine();
  lsp.loadSdkFallbackFlags(['zephyr/include', 'include'], []);
  lsp.loadGeneratedConfig('#define CONFIG_MAMBO_CAN 1\n', 'CONFIG_MAMBO_CAN=y\n', 'can1: can@40006400 { status = "okay"; };\n');

  lsp.indexFile('zephyr/include/zephyr/kernel.h', 'void k_yield(void);\n', 'zephyr');
  lsp.indexFile(
    'include/chassis.h',
    [
      'typedef struct {',
      '  float kp;',
      '  float ki;',
      '  float kd;',
      '} pid_cfg_t;',
      '',
      'struct motor_ctrl {',
      '  int id;',
      '  pid_cfg_t *pid;',
      '  float target_rpm;',
      '};',
      '',
      'typedef struct motor_ctrl motor_ctrl_t;',
      '',
      'struct chassis_ctx {',
      '  motor_ctrl_t *fl_motor;',
      '  float vx;',
      '};',
    ].join('\n'),
    'mambo'
  );

  // 1) #include 路径补全
  const incItems = lsp.getCompletions('src/main.c', 0, 17, '#include <zephyr/');
  assert.ok(incItems.some((i) => i.label === 'zephyr/kernel.h' && i.kind === 'header'));

  // 2) CONFIG_ 补全
  const cfgItems = lsp.getCompletions('src/main.c', 0, 12, 'int x = CONF');
  assert.ok(cfgItems.length === 0 || cfgItems.some((i) => i.label.startsWith('CONF')));
  const cfgItems2 = lsp.getCompletions('src/main.c', 0, 18, 'int x = CONFIG_MAM');
  assert.ok(cfgItems2.some((i) => i.label === 'CONFIG_MAMBO_CAN'));

  // 3) DT_NODELABEL( 内部标签补全
  const dtItems = lsp.getCompletions('src/main.c', 0, 14, 'DT_NODELABEL(c');
  assert.ok(dtItems.some((i) => i.label === 'can1' && i.kind === 'dts_label'));

  // 4) 递归嵌套结构体成员补全（函数形参 + 局部变量 + `chassis.fl_motor->pid->`）
  const code = [
    'void step(struct chassis_ctx *ctx) {',
    '  struct chassis_ctx local_ch;',
    '  ctx->',
    '  local_ch.fl_motor->pid->k',
    '}',
  ].join('\n');

  const ctxMembers = lsp.getCompletions('src/main.c', 2, 7, code);
  assert.deepEqual(
    ctxMembers.map((m) => m.label).sort(),
    ['fl_motor', 'vx']
  );

  const nestedMembers = lsp.getCompletions('src/main.c', 3, 27, code);
  assert.deepEqual(
    nestedMembers.map((m) => m.label).sort(),
    ['kd', 'ki', 'kp']
  );

  // 5) 全局符号前缀补全
  const globalItems = lsp.getCompletions('src/main.c', 0, 4, 'k_yi');
  assert.equal(globalItems[0]?.label, 'k_yield');
});

test('9. CAstLspEngine Signature Help 嵌套调用括号隔离与 activeParameter 计数', () => {
  const lsp = new CAstLspEngine();
  lsp.indexFile(
    'include/pid.h',
    [
      '/**',
      ' * @brief Compute PID output torque.',
      ' */',
      'float pid_compute(struct pid_state *st, float setpoint, float feedback, float dt_sec);',
    ].join('\n'),
    'mambo'
  );

  const src = 'void loop(void) { pid_compute(&st, clamp(target, -10.0f, 10.0f), fb, ';
  const sig = lsp.getSignatureHelp('src/main.c', 0, src.length, src);
  assert.ok(sig);
  assert.equal(sig.activeSignature, 0);
  assert.equal(sig.activeParameter, 3);
  assert.equal(sig.signatures[0].parameters.length, 4);
  assert.equal(sig.signatures[0].parameters[3].label, 'float dt_sec');
  assert.ok(sig.signatures[0].documentation?.includes('Compute PID output torque'));
});

test('10. CAstLspEngine Document Symbols 嵌套大纲与 Workspace Symbols 跨层模糊搜索', () => {
  const lsp = new CAstLspEngine();
  const sampleFile = [
    '#define MAX_MOTORS 4',
    'enum motor_mode {',
    '  MODE_IDLE = 0,',
    '  MODE_TORQUE = 1,',
    '};',
    'struct motor_frame {',
    '  uint16_t angle;',
    '  int16_t rpm;',
    '};',
    'static int motor_parse_frame(struct motor_frame *out) {',
    '  return 0;',
    '}',
  ].join('\n');

  lsp.indexFile('drivers/motor/dji_m3508.c', sampleFile, 'mambo');
  lsp.indexFile('zephyr/kernel/thread.c', 'void k_thread_name_set(void) {}\n', 'zephyr');
  lsp.indexFile('modules/hal/stm32/hal_can.c', 'void HAL_CAN_ActivateNotification(void) {}\n', 'hal');

  const docSyms = lsp.getDocumentSymbols('drivers/motor/dji_m3508.c', sampleFile);
  assert.equal(docSyms.length, 4);

  const enumSym = docSyms.find((s) => s.name === 'motor_mode');
  assert.equal(enumSym?.kind, 'enum');
  assert.deepEqual(
    enumSym?.children?.map((c) => c.name),
    ['MODE_IDLE', 'MODE_TORQUE']
  );

  const structSym = docSyms.find((s) => s.name === 'motor_frame');
  assert.equal(structSym?.kind, 'struct');
  assert.deepEqual(
    structSym?.children?.map((c) => c.name),
    ['angle', 'rpm']
  );

  const fnSym = docSyms.find((s) => s.name === 'motor_parse_frame');
  assert.equal(fnSym?.line, 9);
  assert.equal(fnSym?.endLine, 11);

  // 跨层工作区模糊搜索
  const ws1 = lsp.searchWorkspaceSymbols('mpf');
  assert.ok(ws1.some((s) => s.name === 'motor_parse_frame' && s.layer === 'mambo'));

  const ws2 = lsp.searchWorkspaceSymbols('HAL_CAN');
  assert.ok(ws2.some((s) => s.name === 'HAL_CAN_ActivateNotification' && s.layer === 'hal'));

  const ws3 = lsp.searchWorkspaceSymbols('k_thread');
  assert.ok(ws3.some((s) => s.name === 'k_thread_name_set' && s.layer === 'zephyr'));
});

test('11. CAstLspEngine Find References 精确跨文件定位且跳过注释与字符串字面量', () => {
  const lsp = new CAstLspEngine();
  const header = 'int gyro_calibrate(void);\n';
  const impl = [
    '/* gyro_calibrate comment must be ignored */',
    'int gyro_calibrate(void) {',
    '  const char *tag = "gyro_calibrate";',
    '  // gyro_calibrate inline comment',
    '  int gyro_calibrate_v2 = 0;',
    '  return gyro_calibrate_v2;',
    '}',
  ].join('\n');
  const caller = 'void init(void) {\n  gyro_calibrate();\n}\n';

  lsp.indexFile('include/imu.h', header, 'mambo');
  lsp.indexFile('drivers/imu/bmi088.c', impl, 'mambo');
  lsp.indexFile('src/main.c', caller, 'mambo');

  const refs = lsp.findReferences('src/main.c', 1, 5, caller);
  assert.equal(refs.length, 3);
  assert.deepEqual(
    refs.map((r) => `${r.path}:${r.line}`),
    ['drivers/imu/bmi088.c:1', 'include/imu.h:0', 'src/main.c:1']
  );
});

test('12. CAstLspEngine 条件编译感知 evaluateActiveMacros（-D/-U、autoconf.h、非激活区间）', () => {
  const lsp = new CAstLspEngine();
  lsp.loadGeneratedConfig('#define CONFIG_CAN 1\n#define CONFIG_BOARD_REV 2\n');
  lsp.loadCompileCommands(
    JSON.stringify([
      {
        directory: '/workspace',
        file: 'src/chassis.c',
        arguments: ['clang', '-DUSE_FOC=1', '-DLEGACY_MODE=1', '-ULEGACY_MODE', '-c', 'src/chassis.c'],
      },
    ])
  );

  const src = [
    '#ifdef CONFIG_CAN',
    'int active_can = 1;',
    '#else',
    'int inactive_can = 0;',
    '#endif',
    '#if defined(LEGACY_MODE)',
    'int dead_legacy = 1;',
    '#elif IS_ENABLED(CONFIG_CAN) && (CONFIG_BOARD_REV == 2)',
    'int active_rev2 = 2;',
    '#else',
    'int dead_fallback = 3;',
    '#endif',
  ].join('\n');

  const snap = lsp.evaluateActiveMacros('src/chassis.c');
  assert.equal(snap.isDefined('CONFIG_CAN'), true);
  assert.equal(snap.isDefined('USE_FOC'), true);
  assert.equal(snap.isDefined('LEGACY_MODE'), false);
  assert.equal(snap.evaluateCondition('IS_ENABLED(CONFIG_CAN) && (USE_FOC == 1) && !defined(LEGACY_MODE)'), true);
  assert.equal(snap.evaluateCondition('CONFIG_BOARD_REV > 5'), false);

  const inactive = snap.analyzeInactiveRanges(src);
  assert.deepEqual(
    inactive.map((r) => [r.startLine, r.endLine]),
    [
      [3, 3],
      [6, 6],
      [10, 10],
    ]
  );
});

test('13. CAstLspEngine 可选 TreeSitterRuntimeLike 注入模式协同工作', () => {
  const mockRuntime: TreeSitterRuntimeLike = {
    parseC(source: string) {
      const fnIdx = source.indexOf('ts_motor_tick');
      const idNode: TreeSitterNodeLike = {
        type: 'identifier',
        text: 'ts_motor_tick',
        startPosition: { row: 1, column: 4 },
        endPosition: { row: 1, column: 17 },
      };
      const paramNode: TreeSitterNodeLike = {
        type: 'parameter_list',
        text: '(int dt_ms)',
        startPosition: { row: 1, column: 17 },
        endPosition: { row: 1, column: 28 },
      };
      const declNode: TreeSitterNodeLike = {
        type: 'function_declarator',
        text: 'ts_motor_tick(int dt_ms)',
        startPosition: { row: 1, column: 4 },
        endPosition: { row: 1, column: 28 },
        namedChildren: [idNode, paramNode],
      };
      const fnNode: TreeSitterNodeLike = {
        type: 'function_definition',
        text: fnIdx >= 0 ? source.slice(source.indexOf('int')) : '',
        startPosition: { row: 1, column: 0 },
        endPosition: { row: 3, column: 1 },
        namedChildren: [declNode],
        childForFieldName(name: string) {
          if (name === 'declarator') return declNode;
          if (name === 'type') {
            return {
              type: 'primitive_type',
              text: 'int',
              startPosition: { row: 1, column: 0 },
              endPosition: { row: 1, column: 3 },
            };
          }
          return null;
        },
      };
      return {
        rootNode: {
          type: 'translation_unit',
          text: source,
          startPosition: { row: 0, column: 0 },
          endPosition: { row: 3, column: 1 },
          namedChildren: fnIdx >= 0 ? [fnNode] : [],
        },
      };
    },
  };

  const lsp = new CAstLspEngine({ treeSitter: mockRuntime });
  assert.equal(lsp.isUsingTreeSitter(), true);

  const src = [
    '/** @brief Tree-sitter parsed motor tick */',
    'int ts_motor_tick(int dt_ms) {',
    '  return dt_ms;',
    '}',
  ].join('\n');
  lsp.indexFile('src/ts_demo.c', src, 'mambo');

  const hover = lsp.getHover('src/caller.c', 0, 2, 'ts_motor_tick(5);');
  assert.ok(hover);
  assert.ok(hover.markdown.includes('Tree-sitter parsed motor tick'));
});

// ==================== 3. ClangFormatEngine 测试 ====================

test('14. ClangFormatEngine WASI Preview 1 主路径契约（挂载 .clang-format、捕获 stdout）及失败回退', async () => {
  let capturedArgs: string[] = [];
  let capturedTree: VirtualFileTree | undefined;

  const mockWasiApp: WasiApplication = {
    async run(args: string[] | null, files?: VirtualFileTree, options?: WasiRunOptions) {
      capturedArgs = args ?? [];
      capturedTree = files;
      options?.stdout?.(textEncoder.encode('int main(void)\n{\n\treturn 0;\n}\n'));
      options?.stdout?.(null);
      return {};
    },
  };

  const engine = new ClangFormatEngine({
    wasmApp: mockWasiApp,
    defaultClangFormatConfig: 'UseTab: ForContinuationAndIndentation\nBreakBeforeBraces: Linux\n',
  });
  assert.equal(engine.isWasmReady(), true);

  const res = await engine.format('int main(void){return 0;}\n', { filename: 'src/main.c' });
  assert.equal(res.engine, 'clang-format-wasm');
  assert.equal(res.changed, true);
  assert.equal(res.formatted, 'int main(void)\n{\n\treturn 0;\n}\n');
  assert.deepEqual(capturedArgs, [
    'clang-format',
    '-style=file',
    '-assume-filename=/workspace/src/main.c',
    '/workspace/src/main.c',
  ]);
  const wsDir = capturedTree?.workspace as VirtualFileTree | undefined;
  assert.ok(wsDir && '.clang-format' in wsDir);

  // 当 WASI 进程异常退出时诚实回退到 fallback 引擎并产出警告
  const failingWasiApp: WasiApplication = {
    async run(_args, _files, options) {
      options?.stderr?.(textEncoder.encode('YAML:1:1: error: invalid style\n'));
      throw new WasiExitError(1);
    },
  };
  engine.setWasmApp(failingWasiApp);
  const fallbackRes = await engine.format('int foo(void) {\r\n  return 1;   \r\n}\r\n', {
    filename: 'src/foo.c',
  });
  assert.equal(fallbackRes.engine, 'fallback');
  assert.equal(fallbackRes.changed, true);
  assert.ok(fallbackRes.warnings.some((w) => w.includes('exited with code 1')));
  assert.equal(fallbackRes.formatted, 'int foo(void)\n{\n\treturn 1;\n}\n');
});

test('15. ClangFormatEngine 确定性兜底引擎尊重 Zephyr/Mambo .clang-format 且保护字符串与注释', async () => {
  const mamboStyle = [
    '---',
    'BasedOnStyle: LLVM',
    'BreakBeforeBraces: Linux',
    'IndentCaseLabels: false',
    'IndentWidth: 8',
    'UseTab: ForContinuationAndIndentation',
  ].join('\n');

  const parsed = parseClangFormatStyle(mamboStyle);
  assert.equal(parsed.useTab, 'ForContinuationAndIndentation');
  assert.equal(parsed.indentWidth, 8);
  assert.equal(parsed.breakBeforeBraces, 'Linux');

  const messy = [
    '  #include <zephyr/kernel.h>   ',
    'int motor_run(int mode) {   ',
    '    const char *msg = "keep { braces } and   spaces";  ',
    '    /* block comment with { brace }',
    '     * second line',
    '     */',
    '    if (mode > 0)',
    '    {',
    '        switch (mode) {',
    '            case 1:',
    '            return 1;',
    '            default:',
    '            return 0;',
    '        }',
    '    }',
    '    return -1;  ',
    '}',
  ].join('\r\n');

  const engine = new ClangFormatEngine({ defaultClangFormatConfig: mamboStyle });
  assert.equal(engine.isWasmReady(), false);

  const res = await engine.format(messy, { filename: 'drivers/motor.c' });
  assert.equal(res.engine, 'fallback');
  assert.equal(res.changed, true);
  assert.equal(res.formatted.includes('\r'), false);
  // 校验字符串字面量内容原样保护
  assert.ok(res.formatted.includes('const char *msg = "keep { braces } and   spaces";'));
  // 校验 Linux 风格：函数 `{` 另起一行，控制语句 `if (mode > 0) {` 合并同行
  assert.ok(res.formatted.includes('int motor_run(int mode)\n{\n'));
  assert.ok(res.formatted.includes('\tif (mode > 0) {\n'));
  // 校验 Tab 缩进与无行尾空白
  for (const line of res.formatted.split('\n')) {
    assert.equal(/[ \t]+$/.test(line), false, `Trailing whitespace found on line: ${JSON.stringify(line)}`);
  }
  // 校验幂等性
  const second = await engine.format(res.formatted, { filename: 'drivers/motor.c' });
  assert.equal(second.changed, false);
  assert.equal(second.formatted, res.formatted);
});

test('16. ClangFormatEngine 空格缩进 + Allman + IndentCaseLabels: true 风格切换', () => {
  const spaceStyle = [
    'UseTab: Never',
    'IndentWidth: 2',
    'BreakBeforeBraces: Allman',
    'IndentCaseLabels: true',
  ].join('\n');

  const src = [
    'int f(int x) {',
    'if (x) {',
    'switch (x) {',
    'case 1:',
    'return 1;',
    '}',
    '}',
    'return 0;',
    '}',
  ].join('\n');

  const formatted = formatCWithFallback(src, spaceStyle);
  const expected = [
    'int f(int x)',
    '{',
    '  if (x)',
    '  {',
    '    switch (x)',
    '    {',
    '      case 1:',
    '      return 1;',
    '    }',
    '  }',
    '  return 0;',
    '}',
    '',
  ].join('\n');

  assert.equal(formatted, expected);
});

test('17. ZephyrTreeOverlay 剥离 /workspace/ 容器前缀并杜绝 workspace/ 幻影顶层目录', () => {
  assert.equal(normalizeSdkOverlayPath('/workspace/zephyr/include/zephyr/kernel.h'), 'zephyr/include/zephyr/kernel.h');
  assert.equal(normalizeSdkOverlayPath('/workspace/modules/hal/stm32/stm32cube/stm32f4xx/drivers/src/stm32f4xx_hal_spi.c'), 'modules/hal/stm32/stm32cube/stm32f4xx/drivers/src/stm32f4xx_hal_spi.c');
  assert.equal(normalizeSdkOverlayPath('/sdk/build/zephyr/include/generated/zephyr/autoconf.h'), 'sdk/generated/zephyr/autoconf.h');

  const overlay = new ZephyrTreeOverlay();
  overlay.mountSdkSources('robomaster_board_c', {
    '/workspace/zephyr/include/zephyr/kernel.h': '/* kernel */',
    '/workspace/modules/hal/stm32/hal.h': '/* hal */',
    '/workspace/mambo/drivers/motor/dji/motor_dji.c': '/* workspace own file, must not leak into overlay */',
    '/sdk/python/west/main.py': '# python internal, must not leak into overlay',
    '/sdk/build/zephyr/zephyr.dts': '/ {};',
  });

  const rootNames = overlay.readDirectory('').map((e) => e.name).sort();
  assert.deepEqual(rootNames, ['modules', 'sdk', 'zephyr']);
  assert.equal(overlay.stat('workspace'), null);
  assert.equal(overlay.stat('zephyr/include/zephyr/kernel.h')?.type, 'file');
  assert.equal(overlay.stat('modules/hal/stm32/hal.h')?.type, 'file');
  assert.equal(overlay.stat('sdk/generated/zephyr.dts')?.type, 'file');
});
