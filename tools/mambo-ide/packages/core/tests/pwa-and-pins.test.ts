// SPDX-License-Identifier: Apache-2.0
import assert from 'node:assert/strict';
import { execFileSync } from 'node:child_process';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import test from 'node:test';
import { fileURLToPath, pathToFileURL } from 'node:url';
import zlib from 'node:zlib';

const __filename = fileURLToPath(import.meta.url);
const __dirname = path.dirname(__filename);
const IDE_ROOT = path.resolve(__dirname, '..', '..', '..');
const REPO_ROOT = path.resolve(IDE_ROOT, '..', '..');
const PINS_PATH = path.join(IDE_ROOT, 'upstream-pins.json');
const SCRIPTS_DIR = path.join(IDE_ROOT, 'scripts');

const SHA256_RE = /^[0-9a-f]{64}$/;
const COMMIT40_RE = /^[0-9a-f]{40}$/;

type ReleasePin = {
  repo: string;
  version: string;
  asset: string;
  url: string;
  sha256: string;
};

type UpstreamPins = {
  schemaVersion: number;
  llvmArm: {
    package: string;
    version: string;
    upstream: string;
    files: Record<string, { sha256: string }>;
  };
  gdbWasm: {
    package: string;
    version: string;
    upstream: string;
    files: Record<string, { sha256: string }>;
  };
  vscodeWeb: {
    channel: string;
    version: string;
    commit: string;
    sha256: string;
  };
  plotter: {
    repo: string;
    branch: string;
    commit: string;
  };
  perfettoUi: ReleasePin;
  webTreeSitter: ReleasePin;
  treeSitterC: ReleasePin;
  clangFormatWasm: ReleasePin;
};

test('upstream-pins.json: 完整 schema、64 位 SHA-256 与 40 位 commit 校验', () => {
  const pins = JSON.parse(fs.readFileSync(PINS_PATH, 'utf8')) as UpstreamPins;
  assert.equal(pins.schemaVersion, 1);

  for (const key of ['llvmArm', 'gdbWasm'] as const) {
    const entry = pins[key];
    assert.ok(entry.package && entry.version && entry.upstream, `${key} 缺少元信息`);
    const fileEntries = Object.entries(entry.files);
    assert.ok(fileEntries.length > 0, `${key}.files 不能为空`);
    for (const [relFile, meta] of fileEntries) {
      assert.match(meta.sha256, SHA256_RE, `${key}.files[${relFile}] 必须是 64 位小写 hex SHA-256`);
    }
  }

  assert.match(pins.vscodeWeb.commit, COMMIT40_RE, 'vscodeWeb.commit 必须是 40 位 commit SHA');
  assert.match(pins.vscodeWeb.sha256, SHA256_RE, 'vscodeWeb.sha256 必须是 64 位 SHA-256');
  assert.match(pins.plotter.commit, COMMIT40_RE, 'plotter.commit 必须是 40 位 commit SHA');

  for (const key of ['perfettoUi', 'webTreeSitter', 'treeSitterC', 'clangFormatWasm'] as const) {
    const entry = pins[key];
    assert.ok(entry, `缺少 ${key} 锁定项`);
    assert.match(entry.repo, /^[^/\s]+\/[^/\s]+$/, `${key}.repo 格式非法`);
    assert.ok(entry.version.length > 0, `${key}.version 不能为空`);
    assert.ok(entry.asset.length > 0, `${key}.asset 不能为空`);
    assert.ok(
      entry.url.startsWith(`https://github.com/${entry.repo}/releases/download/`),
      `${key}.url 必须指向官方 GitHub Release 下载地址`,
    );
    assert.match(entry.sha256, SHA256_RE, `${key}.sha256 必须是 64 位 SHA-256`);
  }

  // 核对新增 3 项已验证的官方 Release 锁清单
  assert.equal(pins.webTreeSitter.version, 'v0.27.3');
  assert.equal(
    pins.webTreeSitter.sha256,
    'd243969e5b80ac43f98b73a755dc89fe16398b71d3528fd5b2f77e4051b5184c',
  );
  assert.equal(pins.treeSitterC.version, 'v0.24.2');
  assert.equal(
    pins.treeSitterC.sha256,
    '83e8d7902b9d7f8c7c5cd4bd9acb5c7eb5faf42c09f85546b183964d3b5f48f9',
  );
  assert.equal(pins.clangFormatWasm.version, 'v23.1.7');
  assert.equal(pins.clangFormatWasm.asset, 'clang-format.wasm');
  assert.equal(
    pins.clangFormatWasm.sha256,
    'aa52737876be0e76c2820c2b4365c4738287481add8fefada362cb84ece5bb3f',
  );
  assert.equal(pins.stm32OpenPinData.repo, 'STMicroelectronics/STM32_open_pin_data');
  assert.equal(pins.stm32OpenPinData.license, 'BSD-3-Clause');
  assert.match(pins.stm32OpenPinData.commit, /^[0-9a-f]{40}$/i);
});

test('verify_clean_provenance.mjs: 当前仓库供应链干净且 0 违规', () => {
  const verifyScript = path.join(SCRIPTS_DIR, 'verify_clean_provenance.mjs');

  const outWithRepo = execFileSync(process.execPath, [verifyScript, '--repo', REPO_ROOT], {
    encoding: 'utf8',
  });
  assert.match(outWithRepo, /\[verify_clean_provenance\] PASSED/);

  // 从 tools/mambo-ide 目录直接执行且不传 --repo 也应自动定位仓库并通过
  const outFromIdeDir = execFileSync(process.execPath, [verifyScript], {
    cwd: IDE_ROOT,
    encoding: 'utf8',
  });
  assert.match(outFromIdeDir, /\[verify_clean_provenance\] PASSED/);
});

test('PWA 离线壳 (sw-offline.js / manifest.webmanifest / HTML): 绝不注入 COOP/COEP 且保留旧 COI SW 清理', async () => {
  const pagesMod = await import(pathToFileURL(path.join(SCRIPTS_DIR, 'build_gh_pages.mjs')).href);

  // 1. manifest.webmanifest 模板校验
  const manifest = pagesMod.buildPwaManifest(null);
  assert.equal(manifest.name, 'Mambo Web IDE');
  assert.equal(manifest.short_name, 'Mambo IDE');
  assert.equal(manifest.display, 'standalone');
  assert.equal(manifest.start_url, './');
  assert.equal(manifest.theme_color, '#1e1e1e');
  assert.equal(manifest.background_color, '#1e1e1e');
  assert.ok(Array.isArray(manifest.icons) && manifest.icons.length >= 1);
  assert.ok(
    manifest.icons.some((icon: { src: string }) => icon.src.includes('assets/icon.svg')),
    'manifest.webmanifest 应引用 assets/icon.svg 图标',
  );

  // 2. sw-offline.js 模板校验（最高铁律：绝不含 COOP/COEP 响应头）
  const swCode: string = pagesMod.renderOfflineServiceWorkerJs('abc123456789-test');
  assert.doesNotMatch(swCode, /Cross-Origin-Opener-Policy/i, 'sw-offline.js 严禁注入 COOP 响应头');
  assert.doesNotMatch(swCode, /Cross-Origin-Embedder-Policy/i, 'sw-offline.js 严禁注入 COEP 响应头');
  assert.doesNotMatch(swCode, /require-corp/i, 'sw-offline.js 严禁注入 require-corp');
  assert.match(swCode, /mambo-ide-offline-/);
  assert.match(swCode, /addEventListener\("install"/);
  assert.match(swCode, /addEventListener\("activate"/);
  assert.match(swCode, /caches\.delete\(/);
  assert.match(swCode, /mambo\.pwa\.precacheAll/);
  assert.match(swCode, /mambo\.pwa\.precacheProgress/);
  // 验证生成的 SW 语法合法
  assert.doesNotThrow(() => new Function(swCode));

  // 3. renderStandaloneIndexHtml & renderIndexHtml 校验
  const standaloneHtml: string = pagesMod.renderStandaloneIndexHtml({
    mamboId: 'ttwards.mambo-vscode',
    plotterId: 'captainkaz.serial-plotter-vscode',
    vscodeVersion: '1.151.1',
  });
  const fallbackHtml: string = pagesMod.renderIndexHtml(
    '<!DOCTYPE html><html><head><link rel="manifest" href="./manifest.json" /></head><body></body></html>',
    {
      mamboId: 'ttwards.mambo-vscode',
      plotterId: 'captainkaz.serial-plotter-vscode',
    },
  );

  for (const [label, html] of [
    ['renderStandaloneIndexHtml', standaloneHtml],
    ['renderIndexHtml', fallbackHtml],
  ] as const) {
    assert.match(html, /<link\s+rel="manifest"\s+href="\.\/manifest\.webmanifest"/i, `${label} 缺少 manifest.webmanifest 链接`);
    assert.match(html, /\/coi-serviceworker\.js/, `${label} 必须保留清理历史 coi-serviceworker.js 的逻辑`);
    assert.match(html, /reg\.unregister\(\)/, `${label} 必须注销历史 COI service worker`);
    assert.match(html, /serviceWorker\.register\('\.\/sw-offline\.js'/, `${label} 必须注册 ./sw-offline.js`);
    // 验证清理历史 COI SW 的代码出现在注册 sw-offline.js 之前
    assert.ok(
      html.indexOf('/coi-serviceworker.js') < html.indexOf("serviceWorker.register('./sw-offline.js'"),
      `${label} 必须先清理历史 coi-serviceworker.js 再注册 ./sw-offline.js`,
    );
    // 验证绝不注入 COOP/COEP 头
    assert.doesNotMatch(html, /Cross-Origin-Opener-Policy/i);
    assert.doesNotMatch(html, /Cross-Origin-Embedder-Policy/i);
  }
});

test('mambo-hw-bridge.js: 多探针列表/选择器、URL 透传与 PWA 桥接能力完整', async () => {
  const pagesMod = await import(pathToFileURL(path.join(SCRIPTS_DIR, 'build_gh_pages.mjs')).href);
  const bridgeJs: string = pagesMod.MAMBO_HW_BRIDGE_JS;

  assert.doesNotThrow(() => new Function(bridgeJs), 'mambo-hw-bridge.js 必须通过 JS 语法校验');

  for (const requiredToken of [
    'usb.list',
    'usb.listed',
    'hid.list',
    'hid.listed',
    'hid.open',
    'forceChooser',
    'preferredIndex',
    'preferredProductName',
    'host.getUrlSearch',
    'host.urlSearch',
    'window.location.search',
    'offlineReady',
    'host.pwaStatus',
    'host.pwaStatusResult',
    'host.pwaPrecache',
    'host.pwaPrecacheProgress',
    'host.pwaPrecacheResult',
    'mambo.pwa.precacheAll',
  ]) {
    assert.ok(bridgeJs.includes(requiredToken), `mambo-hw-bridge.js 缺少关键桥接协议字段: ${requiredToken}`);
  }
});

test('writeAssetsManifest: 按存在性收录 web-tree-sitter.js 与 LSP/formatter Wasm 资产', async () => {
  const pagesMod = await import(pathToFileURL(path.join(SCRIPTS_DIR, 'build_gh_pages.mjs')).href);
  const tmpDir = fs.mkdtempSync(path.join(os.tmpdir(), 'mambo-manifest-test-'));

  try {
    const outDir = path.join(tmpDir, 'dist');
    const outAssetsDir = path.join(outDir, 'assets');
    const tcDir = path.join(outAssetsDir, 'toolchain');
    fs.mkdirSync(tcDir, { recursive: true });

    const baseMeta = {
      seedMeta: { commit: '0123456789abcdef0123456789abcdef01234567' },
      gdbMeta: { available: false, gdbWasm: null, gdbJs: null, gdbLicenses: null, gdbManifest: null },
      svdResult: { svdPaths: {}, svdMeta: {} },
      perfettoMeta: { available: false, path: null },
    };

    // 1. 不存在新 Wasm 资产时不写出 lsp/formatter 字段
    pagesMod.writeAssetsManifest(outDir, outAssetsDir, baseMeta);
    const rootEmpty = JSON.parse(fs.readFileSync(path.join(outDir, 'assets-manifest.json'), 'utf8'));
    const assetsEmpty = JSON.parse(fs.readFileSync(path.join(outAssetsDir, 'assets-manifest.json'), 'utf8'));
    assert.equal(rootEmpty.lsp, undefined);
    assert.equal(rootEmpty.formatter, undefined);
    assert.equal(assetsEmpty.lsp, undefined);
    assert.equal(assetsEmpty.formatter, undefined);

    // 2. 放入新 Wasm/JS 资产后，自动收录进 fileHashes 与 lsp/formatter 字段
    const minimalWasm = Buffer.from([0x00, 0x61, 0x73, 0x6d, 0x01, 0x00, 0x00, 0x00]);
    const gzWasm = zlib.gzipSync(minimalWasm, { level: 9, mtime: 0 });
    fs.writeFileSync(path.join(tcDir, 'web-tree-sitter.js'), 'export const Parser = {};\n', 'utf8');
    fs.writeFileSync(path.join(tcDir, 'tree-sitter.wasm.gz'), gzWasm);
    fs.writeFileSync(path.join(tcDir, 'tree-sitter-c.wasm.gz'), gzWasm);
    fs.writeFileSync(path.join(tcDir, 'clang-format.wasm.gz'), gzWasm);

    pagesMod.writeAssetsManifest(outDir, outAssetsDir, baseMeta);
    const rootFull = JSON.parse(fs.readFileSync(path.join(outDir, 'assets-manifest.json'), 'utf8'));
    const assetsFull = JSON.parse(fs.readFileSync(path.join(outAssetsDir, 'assets-manifest.json'), 'utf8'));

    assert.deepEqual(rootFull.lsp, {
      webTreeSitterJs: 'assets/toolchain/web-tree-sitter.js',
      treeSitterWasmGz: 'assets/toolchain/tree-sitter.wasm.gz',
      treeSitterCWasmGz: 'assets/toolchain/tree-sitter-c.wasm.gz',
    });
    assert.deepEqual(rootFull.formatter, {
      clangFormatWasmGz: 'assets/toolchain/clang-format.wasm.gz',
    });
    assert.deepEqual(assetsFull.lsp, {
      webTreeSitterJs: 'toolchain/web-tree-sitter.js',
      treeSitterWasmGz: 'toolchain/tree-sitter.wasm.gz',
      treeSitterCWasmGz: 'toolchain/tree-sitter-c.wasm.gz',
    });
    assert.deepEqual(assetsFull.formatter, {
      clangFormatWasmGz: 'toolchain/clang-format.wasm.gz',
    });

    for (const rel of [
      'toolchain/web-tree-sitter.js',
      'toolchain/tree-sitter.wasm.gz',
      'toolchain/tree-sitter-c.wasm.gz',
      'toolchain/clang-format.wasm.gz',
    ]) {
      assert.match(assetsFull.fileHashes[rel]?.sha256 || '', SHA256_RE, `fileHashes 缺少 ${rel}`);
    }
  } finally {
    fs.rmSync(tmpDir, { recursive: true, force: true });
  }
});

test('所有供应链与导出脚本通过 node --check 语法检查且包含关键扩展点', () => {
  for (const scriptName of [
    'fetch_upstream_toolchains.mjs',
    'check_upstream_updates.mjs',
    'verify_clean_provenance.mjs',
    'export_board_sdk.mjs',
    'build_gh_pages.mjs',
  ]) {
    const scriptPath = path.join(SCRIPTS_DIR, scriptName);
    assert.doesNotThrow(
      () => execFileSync(process.execPath, ['--check', scriptPath], { stdio: 'pipe' }),
      `${scriptName} 存在语法错误`,
    );
  }

  const exportSdkSrc = fs.readFileSync(path.join(SCRIPTS_DIR, 'export_board_sdk.mjs'), 'utf8');
  assert.ok(exportSdkSrc.includes('detectKconfiglibPythonDir'));
  assert.ok(exportSdkSrc.includes('/sdk/python/kconfiglib'));
  for (const bindingDir of ['gpio', 'spi', 'i2c', 'can', 'serial', 'pwm', 'adc', 'clock', 'pinctrl', 'dma', 'arm', 'st']) {
    assert.ok(exportSdkSrc.includes(`'${bindingDir}'`), `export_board_sdk.mjs 缺少核心 DTS binding 目录: ${bindingDir}`);
  }
});
