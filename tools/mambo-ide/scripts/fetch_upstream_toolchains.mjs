#!/usr/bin/env node
// SPDX-License-Identifier: Apache-2.0
/**
 * Fetch and verify pinned upstream prebuilt Wasm toolchains and static UI bundles:
 *  - microbit-clang-wasm -> llvm-arm.wasm.gz (WASI preview1 core) + clang-res-bundle.json.gz
 *  - arm-none-eabi-gdb-wasm -> gdb.wasm.gz + gdb.js + gdb-licenses.tar.gz + gdb-manifest.json
 *  - google/perfetto (perfetto-ui.zip, optional via --perfetto-out-dir / --perfetto-only) -> static Perfetto UI
 *  - tree-sitter/tree-sitter (web-tree-sitter.tar.gz) -> web-tree-sitter.js + tree-sitter.wasm.gz
 *  - tree-sitter/tree-sitter-c (tree-sitter-c.wasm) -> tree-sitter-c.wasm.gz
 *  - wasm-fmt/clang-format (clang-format.wasm) -> clang-format.wasm.gz
 *  - STMicroelectronics/STM32_open_pin_data -> stm32-packages.json.gz (deduplicated official MCU pinout index)
 *
 * Every upstream binary is strictly verified against SHA-256 hashes in upstream-pins.json.
 * Optional `--release-cache-dir <dir>` reuses verified mirror assets from GitHub Releases
 * when decompressed/raw SHA-256 hashes match upstream-pins.json, falling back to upstream
 * npm/GitHub downloads whenever an asset is missing or pinned hashes changed.
 * Optional `--smoke-test` compiles Cortex-M4F + Cortex-M7DP code, links with ld.lld, runs
 * llvm-objcopy + llvm-size via our WASI host, verifies Wasm magic headers & WebAssembly.validate()
 * for GDB / Tree-sitter / clang-format Wasm modules, and validates Perfetto UI artifacts when enabled.
 */

import { execFileSync } from 'node:child_process';
import crypto from 'node:crypto';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { fileURLToPath, pathToFileURL } from 'node:url';
import zlib from 'node:zlib';

const __filename = fileURLToPath(import.meta.url);
const __dirname = path.dirname(__filename);
const DEFAULT_PINS_PATH = path.resolve(__dirname, '..', 'upstream-pins.json');
const MAX_STATIC_FILE_BYTES = 25 * 1024 * 1024;

function parseArgs(argv) {
  const args = {};
  for (let i = 2; i < argv.length; i++) {
    const token = argv[i];
    if (!token.startsWith('--')) continue;
    const eq = token.indexOf('=');
    if (eq !== -1) {
      args[token.slice(2, eq)] = token.slice(eq + 1);
    } else if (i + 1 < argv.length && !argv[i + 1].startsWith('--')) {
      args[token.slice(2)] = argv[++i];
    } else {
      args[token.slice(2)] = 'true';
    }
  }
  return args;
}

function sha256File(filePath) {
  const hash = crypto.createHash('sha256');
  hash.update(fs.readFileSync(filePath));
  return hash.digest('hex');
}

function sha256Buffer(buf) {
  return crypto.createHash('sha256').update(buf).digest('hex');
}

function sameSha256(a, b) {
  return Boolean(a && b) && String(a).toLowerCase() === String(b).toLowerCase();
}

function readJsonIfExists(filePath) {
  if (!filePath || !fs.existsSync(filePath)) return null;
  try {
    return JSON.parse(fs.readFileSync(filePath, 'utf8'));
  } catch {
    return null;
  }
}

function tryReuseLlvmFromReleaseCache({ releaseCacheDir, llvmPin, outDir, keepUncompressed }) {
  if (!releaseCacheDir || !fs.existsSync(releaseCacheDir)) return null;

  const cachedWasmGzPath = path.join(releaseCacheDir, 'llvm-arm.wasm.gz');
  const cachedResGzPath = path.join(releaseCacheDir, 'clang-res-bundle.json.gz');
  if (!fs.existsSync(cachedWasmGzPath) || !fs.existsSync(cachedResGzPath)) {
    return null;
  }

  const expectedCoreSha = llvmPin.files['gen/llvm.core.wasm']?.sha256;
  const expectedResTarSha = llvmPin.files['gen/llvm-resources.tar']?.sha256;
  const llvmSpec = `${llvmPin.package}@${llvmPin.version}`;

  let wasmGz;
  let wasmRaw;
  let resGz;
  let resBundle;
  try {
    wasmGz = fs.readFileSync(cachedWasmGzPath);
    wasmRaw = zlib.gunzipSync(wasmGz);
    resGz = fs.readFileSync(cachedResGzPath);
    resBundle = JSON.parse(zlib.gunzipSync(resGz).toString('utf8'));
  } catch (err) {
    console.warn(
      `[fetch_upstream_toolchains] Release cache LLVM archive unreadable (${err instanceof Error ? err.message : err}); falling back to npm.`
    );
    return null;
  }

  const actualCoreSha = sha256Buffer(wasmRaw);
  if (!sameSha256(actualCoreSha, expectedCoreSha)) {
    console.log(
      `[fetch_upstream_toolchains] Release cache llvm-arm.wasm.gz mismatch (got ${actualCoreSha.slice(0, 12)}, expected ${String(expectedCoreSha).slice(0, 12)}); falling back to npm.`
    );
    return null;
  }

  if (resBundle?.source !== `npm:${llvmSpec}`) {
    console.log(
      `[fetch_upstream_toolchains] Release cache clang-res-bundle.json.gz source mismatch (got ${resBundle?.source || 'unknown'}, expected npm:${llvmSpec}); falling back to npm.`
    );
    return null;
  }
  if (!resBundle.resourceDir || !resBundle.files || Object.keys(resBundle.files).length < 50) {
    console.log('[fetch_upstream_toolchains] Release cache clang-res-bundle.json.gz incomplete; falling back to npm.');
    return null;
  }
  if (resBundle.resourcesTarSha256 && !sameSha256(resBundle.resourcesTarSha256, expectedResTarSha)) {
    console.log(
      '[fetch_upstream_toolchains] Release cache clang-res-bundle.json.gz resourcesTarSha256 mismatch; falling back to npm.'
    );
    return null;
  }

  const cachedManifest = readJsonIfExists(path.join(releaseCacheDir, 'toolchain-manifest.json'));
  const cachedLlvmMeta = cachedManifest?.llvmArm;
  if (cachedLlvmMeta?.upstreamFiles?.['gen/llvm-resources.tar']) {
    if (!sameSha256(cachedLlvmMeta.upstreamFiles['gen/llvm-resources.tar'], expectedResTarSha)) {
      console.log(
        '[fetch_upstream_toolchains] Release cache toolchain-manifest.json llvm-resources.tar SHA-256 mismatch; falling back to npm.'
      );
      return null;
    }
  }
  if (cachedLlvmMeta?.outputs?.['clang-res-bundle.json.gz']) {
    if (!sameSha256(sha256Buffer(resGz), cachedLlvmMeta.outputs['clang-res-bundle.json.gz'])) {
      console.log(
        '[fetch_upstream_toolchains] Release cache clang-res-bundle.json.gz failed manifest integrity check; falling back to npm.'
      );
      return null;
    }
  }

  if (wasmGz.byteLength >= MAX_STATIC_FILE_BYTES) {
    throw new Error(
      `Cached llvm-arm.wasm.gz exceeds 25 MB static limit (${(wasmGz.byteLength / 1024 / 1024).toFixed(2)} MB)`
    );
  }

  if (keepUncompressed) {
    fs.writeFileSync(path.join(outDir, 'llvm-arm.wasm'), wasmRaw);
  }
  fs.writeFileSync(path.join(outDir, 'llvm-arm.wasm.gz'), wasmGz);
  fs.writeFileSync(path.join(outDir, 'clang-res-bundle.json.gz'), resGz);

  const cachedLic = path.join(releaseCacheDir, 'llvm-LICENSES.txt');
  if (fs.existsSync(cachedLic)) {
    fs.copyFileSync(cachedLic, path.join(outDir, 'llvm-LICENSES.txt'));
  }

  const wasmGzSha = sha256Buffer(wasmGz);
  const resGzSha = sha256Buffer(resGz);
  console.log(
    `[fetch_upstream_toolchains] Reused verified release cache for ${llvmSpec} (skipped npm pack): llvm-arm.wasm.gz=${(wasmGz.byteLength / 1024 / 1024).toFixed(2)} MB, clang-res-bundle.json.gz=${(resGz.byteLength / 1024).toFixed(1)} KB (${resBundle.fileCount || Object.keys(resBundle.files).length} headers, clang ${resBundle.resourceVersion || 'unknown'})`
  );

  return {
    source: 'release-cache',
    wasmGzSha,
    resGzSha,
  };
}

function tryReuseGdbFromReleaseCache({ releaseCacheDir, gdbPin, outDir }) {
  if (!releaseCacheDir || !fs.existsSync(releaseCacheDir)) return null;

  const cachedWasmGzPath = path.join(releaseCacheDir, 'gdb.wasm.gz');
  const cachedJsPath = path.join(releaseCacheDir, 'gdb.js');
  if (!fs.existsSync(cachedWasmGzPath) || !fs.existsSync(cachedJsPath)) {
    return null;
  }

  const expectedWasmSha = gdbPin.files['dist/gdb.wasm']?.sha256;
  const expectedJsSha = gdbPin.files['dist/gdb.js']?.sha256;
  const gdbSpec = `${gdbPin.package}@${gdbPin.version}`;

  let gdbWasmGz;
  let gdbWasmRaw;
  let gdbJsBuf;
  try {
    gdbWasmGz = fs.readFileSync(cachedWasmGzPath);
    gdbWasmRaw = zlib.gunzipSync(gdbWasmGz);
    gdbJsBuf = fs.readFileSync(cachedJsPath);
  } catch (err) {
    console.warn(
      `[fetch_upstream_toolchains] Release cache GDB archive unreadable (${err instanceof Error ? err.message : err}); falling back to npm.`
    );
    return null;
  }

  const actualWasmSha = sha256Buffer(gdbWasmRaw);
  const actualJsSha = sha256Buffer(gdbJsBuf);
  if (!sameSha256(actualWasmSha, expectedWasmSha) || !sameSha256(actualJsSha, expectedJsSha)) {
    console.log(
      `[fetch_upstream_toolchains] Release cache GDB SHA-256 mismatch (wasm=${actualWasmSha.slice(0, 12)}, js=${actualJsSha.slice(0, 12)}); falling back to npm.`
    );
    return null;
  }

  fs.writeFileSync(path.join(outDir, 'gdb.wasm.gz'), gdbWasmGz);
  fs.writeFileSync(path.join(outDir, 'gdb.js'), gdbJsBuf);

  const gdbWasmGzSha = sha256Buffer(gdbWasmGz);
  const gdbFilesMeta = {
    'gdb.wasm.gz': { size: gdbWasmGz.byteLength, sha256: gdbWasmGzSha },
    'gdb.js': { size: gdbJsBuf.byteLength, sha256: actualJsSha },
  };

  const cachedLicTar = path.join(releaseCacheDir, 'gdb-licenses.tar.gz');
  if (fs.existsSync(cachedLicTar)) {
    const outLicTar = path.join(outDir, 'gdb-licenses.tar.gz');
    fs.copyFileSync(cachedLicTar, outLicTar);
    gdbFilesMeta['gdb-licenses.tar.gz'] = {
      size: fs.statSync(outLicTar).size,
      sha256: sha256File(outLicTar),
    };
  }

  const gdbManifest = {
    schemaVersion: 1,
    source: `npm:${gdbSpec}`,
    upstream: gdbPin.upstream,
    files: gdbFilesMeta,
  };
  fs.writeFileSync(path.join(outDir, 'gdb-manifest.json'), JSON.stringify(gdbManifest, null, 2) + '\n', 'utf8');

  console.log(
    `[fetch_upstream_toolchains] Reused verified release cache for ${gdbSpec} (skipped npm pack): gdb.wasm.gz=${(gdbWasmGz.byteLength / 1024 / 1024).toFixed(2)} MB, gdb.js=${(gdbJsBuf.byteLength / 1024).toFixed(1)} KB`
  );

  return {
    source: 'release-cache',
    gdbWasmGzSha,
    gdbJsSha: actualJsSha,
  };
}

function verifyFileSha256(filePath, expectedSha256, label) {
  if (!fs.existsSync(filePath)) {
    throw new Error(`Missing expected upstream file (${label}): ${filePath}`);
  }
  const actual = sha256File(filePath);
  if (actual.toLowerCase() !== expectedSha256.toLowerCase()) {
    throw new Error(
      `SHA-256 mismatch for ${label}: expected ${expectedSha256}, got ${actual}`
    );
  }
}

function assertWasmMagic(buf, label) {
  if (!buf || buf.length < 4 || buf[0] !== 0x00 || buf[1] !== 0x61 || buf[2] !== 0x73 || buf[3] !== 0x6d) {
    throw new Error(`Invalid Wasm magic header for ${label}`);
  }
}

function findFileByPreferredNames(rootDir, preferredNames) {
  const found = new Map();
  function walk(dir) {
    for (const ent of fs.readdirSync(dir, { withFileTypes: true })) {
      const full = path.join(dir, ent.name);
      if (ent.isDirectory()) {
        walk(full);
      } else if (ent.isFile() && preferredNames.includes(ent.name)) {
        const rel = path.relative(rootDir, full).split(path.sep).join('/');
        const prev = found.get(ent.name);
        if (!prev || rel.localeCompare(prev.rel) < 0) {
          found.set(ent.name, { full, rel });
        }
      }
    }
  }
  walk(rootDir);
  for (const name of preferredNames) {
    if (found.has(name)) {
      return found.get(name).full;
    }
  }
  return null;
}

function fetchAndVerifyWebTreeSitter({ pin, outDir, releaseCacheDir, keepUncompressed, tmpRoot }) {
  if (!pin?.url || !pin?.sha256) {
    throw new Error('upstream-pins.json webTreeSitter entry must specify url and sha256');
  }
  const assetName = pin.asset || 'web-tree-sitter.tar.gz';
  const label = `webTreeSitter/${pin.version || 'pinned'}/${assetName}`;

  // 1. Fast path: reuse already-unpacked outputs in releaseCacheDir when toolchain-manifest.json
  //    proves they came from the exact same upstream tarball SHA-256.
  if (releaseCacheDir && fs.existsSync(releaseCacheDir)) {
    const cachedJsPath = path.join(releaseCacheDir, 'web-tree-sitter.js');
    const cachedWasmGzPath = path.join(releaseCacheDir, 'tree-sitter.wasm.gz');
    const cachedManifest = readJsonIfExists(path.join(releaseCacheDir, 'toolchain-manifest.json'));
    const cachedMeta = cachedManifest?.webTreeSitter;
    if (
      fs.existsSync(cachedJsPath) &&
      fs.existsSync(cachedWasmGzPath) &&
      sameSha256(cachedMeta?.sha256, pin.sha256)
    ) {
      try {
        const jsBuf = fs.readFileSync(cachedJsPath);
        const wasmGz = fs.readFileSync(cachedWasmGzPath);
        const jsSha = sha256Buffer(jsBuf);
        const wasmGzSha = sha256Buffer(wasmGz);
        if (
          sameSha256(jsSha, cachedMeta?.outputs?.['web-tree-sitter.js']) &&
          sameSha256(wasmGzSha, cachedMeta?.outputs?.['tree-sitter.wasm.gz'])
        ) {
          const wasmRaw = zlib.gunzipSync(wasmGz);
          assertWasmMagic(wasmRaw, 'cached tree-sitter.wasm.gz');
          if (wasmGz.byteLength >= MAX_STATIC_FILE_BYTES) {
            throw new Error(
              `Cached tree-sitter.wasm.gz exceeds 25 MB static limit (${(wasmGz.byteLength / 1024 / 1024).toFixed(2)} MB)`
            );
          }
          fs.writeFileSync(path.join(outDir, 'web-tree-sitter.js'), jsBuf);
          fs.writeFileSync(path.join(outDir, 'tree-sitter.wasm.gz'), wasmGz);
          if (keepUncompressed) {
            fs.writeFileSync(path.join(outDir, 'tree-sitter.wasm'), wasmRaw);
          }
          console.log(
            `[fetch_upstream_toolchains] Reused verified release cache for web-tree-sitter ${pin.version || ''}: web-tree-sitter.js=${(jsBuf.byteLength / 1024).toFixed(1)} KB, tree-sitter.wasm.gz=${(wasmGz.byteLength / 1024).toFixed(1)} KB`
          );
          return { source: 'release-cache', assetName, jsSha, wasmGzSha };
        }
      } catch (err) {
        console.warn(
          `[fetch_upstream_toolchains] Release cache web-tree-sitter unreadable (${err instanceof Error ? err.message : err}); falling back to upstream.`
        );
      }
    }
  }

  // 2. Check for cached raw tarball in releaseCacheDir, otherwise download from official GitHub Release.
  let tarballPath = null;
  let source = 'upstream';
  if (releaseCacheDir) {
    const cachedTarball = path.join(releaseCacheDir, assetName);
    if (fs.existsSync(cachedTarball) && sameSha256(sha256File(cachedTarball), pin.sha256)) {
      tarballPath = cachedTarball;
      source = 'release-cache';
      console.log(
        `[fetch_upstream_toolchains] Reused verified release cache tarball for web-tree-sitter ${pin.version || ''}`
      );
    }
  }

  const workDir = path.join(tmpRoot, 'web-tree-sitter');
  fs.mkdirSync(workDir, { recursive: true });
  if (!tarballPath) {
    tarballPath = path.join(workDir, assetName);
    console.log(`[fetch_upstream_toolchains] Fetching web-tree-sitter ${pin.version || ''} from ${pin.url}...`);
    execFileSync('curl', ['-fsSL', '--retry', '3', '-o', tarballPath, pin.url]);
  }

  verifyFileSha256(tarballPath, pin.sha256, label);

  const extractDir = path.join(workDir, 'extract');
  fs.mkdirSync(extractDir, { recursive: true });
  execFileSync('tar', ['-xzf', tarballPath, '-C', extractDir]);

  const jsSrc = findFileByPreferredNames(extractDir, [
    'web-tree-sitter.js',
    'tree-sitter.js',
    'web-tree-sitter.cjs',
  ]);
  const wasmSrc = findFileByPreferredNames(extractDir, ['tree-sitter.wasm', 'web-tree-sitter.wasm']);
  if (!jsSrc) {
    throw new Error(`Extracted ${label} missing web-tree-sitter.js`);
  }
  if (!wasmSrc) {
    throw new Error(`Extracted ${label} missing tree-sitter.wasm`);
  }

  const jsBuf = fs.readFileSync(jsSrc);
  const wasmRaw = fs.readFileSync(wasmSrc);
  assertWasmMagic(wasmRaw, `${label} -> ${path.basename(wasmSrc)}`);
  const wasmGz = zlib.gzipSync(wasmRaw, { level: 9, mtime: 0 });
  if (wasmGz.byteLength >= MAX_STATIC_FILE_BYTES) {
    throw new Error(
      `Compressed tree-sitter.wasm.gz exceeds 25 MB static limit (${(wasmGz.byteLength / 1024 / 1024).toFixed(2)} MB)`
    );
  }

  fs.writeFileSync(path.join(outDir, 'web-tree-sitter.js'), jsBuf);
  fs.writeFileSync(path.join(outDir, 'tree-sitter.wasm.gz'), wasmGz);
  if (keepUncompressed) {
    fs.writeFileSync(path.join(outDir, 'tree-sitter.wasm'), wasmRaw);
  }

  const jsSha = sha256Buffer(jsBuf);
  const wasmGzSha = sha256Buffer(wasmGz);
  console.log(
    `[fetch_upstream_toolchains] Verified web-tree-sitter ${pin.version || ''} (source=${source}): web-tree-sitter.js=${(jsBuf.byteLength / 1024).toFixed(1)} KB, tree-sitter.wasm.gz=${(wasmGz.byteLength / 1024).toFixed(1)} KB`
  );
  return { source, assetName, jsSha, wasmGzSha };
}

function fetchAndVerifyPinnedWasmAsset({
  pin,
  outGzName,
  outRawName,
  outDir,
  releaseCacheDir,
  keepUncompressed,
  tmpRoot,
  labelPrefix,
}) {
  if (!pin?.url || !pin?.sha256) {
    throw new Error(`upstream-pins.json ${labelPrefix} entry must specify url and sha256`);
  }
  const assetName = pin.asset || outRawName;
  const label = `${labelPrefix}/${pin.version || 'pinned'}/${assetName}`;

  if (releaseCacheDir && fs.existsSync(releaseCacheDir)) {
    const cachedGzPath = path.join(releaseCacheDir, outGzName);
    if (fs.existsSync(cachedGzPath)) {
      try {
        const wasmGz = fs.readFileSync(cachedGzPath);
        const wasmRaw = zlib.gunzipSync(wasmGz);
        if (sameSha256(sha256Buffer(wasmRaw), pin.sha256)) {
          assertWasmMagic(wasmRaw, `cached ${outGzName}`);
          if (wasmGz.byteLength >= MAX_STATIC_FILE_BYTES) {
            throw new Error(
              `Cached ${outGzName} exceeds 25 MB static limit (${(wasmGz.byteLength / 1024 / 1024).toFixed(2)} MB)`
            );
          }
          fs.writeFileSync(path.join(outDir, outGzName), wasmGz);
          if (keepUncompressed) {
            fs.writeFileSync(path.join(outDir, outRawName), wasmRaw);
          }
          const wasmGzSha = sha256Buffer(wasmGz);
          console.log(
            `[fetch_upstream_toolchains] Reused verified release cache for ${labelPrefix} ${pin.version || ''}: ${outGzName}=${(wasmGz.byteLength / 1024).toFixed(1)} KB`
          );
          return { source: 'release-cache', assetName, wasmGzSha };
        }
      } catch (err) {
        console.warn(
          `[fetch_upstream_toolchains] Release cache ${outGzName} unreadable (${err instanceof Error ? err.message : err}); falling back to upstream.`
        );
      }
    }

    const cachedRawPath = path.join(releaseCacheDir, assetName);
    if (fs.existsSync(cachedRawPath) && sameSha256(sha256File(cachedRawPath), pin.sha256)) {
      const wasmRaw = fs.readFileSync(cachedRawPath);
      assertWasmMagic(wasmRaw, `cached ${assetName}`);
      const wasmGz = zlib.gzipSync(wasmRaw, { level: 9, mtime: 0 });
      if (wasmGz.byteLength >= MAX_STATIC_FILE_BYTES) {
        throw new Error(
          `Compressed ${outGzName} exceeds 25 MB static limit (${(wasmGz.byteLength / 1024 / 1024).toFixed(2)} MB)`
        );
      }
      fs.writeFileSync(path.join(outDir, outGzName), wasmGz);
      if (keepUncompressed) {
        fs.writeFileSync(path.join(outDir, outRawName), wasmRaw);
      }
      const wasmGzSha = sha256Buffer(wasmGz);
      console.log(
        `[fetch_upstream_toolchains] Reused verified release cache raw Wasm for ${labelPrefix} ${pin.version || ''}: ${outGzName}=${(wasmGz.byteLength / 1024).toFixed(1)} KB`
      );
      return { source: 'release-cache', assetName, wasmGzSha };
    }
  }

  const workDir = path.join(tmpRoot, labelPrefix);
  fs.mkdirSync(workDir, { recursive: true });
  const rawPath = path.join(workDir, assetName);
  console.log(`[fetch_upstream_toolchains] Fetching ${labelPrefix} ${pin.version || ''} from ${pin.url}...`);
  execFileSync('curl', ['-fsSL', '--retry', '3', '-o', rawPath, pin.url]);

  verifyFileSha256(rawPath, pin.sha256, label);
  const wasmRaw = fs.readFileSync(rawPath);
  assertWasmMagic(wasmRaw, label);

  const wasmGz = zlib.gzipSync(wasmRaw, { level: 9, mtime: 0 });
  if (wasmGz.byteLength >= MAX_STATIC_FILE_BYTES) {
    throw new Error(
      `Compressed ${outGzName} exceeds 25 MB static limit (${(wasmGz.byteLength / 1024 / 1024).toFixed(2)} MB)`
    );
  }
  fs.writeFileSync(path.join(outDir, outGzName), wasmGz);
  if (keepUncompressed) {
    fs.writeFileSync(path.join(outDir, outRawName), wasmRaw);
  }
  const wasmGzSha = sha256Buffer(wasmGz);
  console.log(
    `[fetch_upstream_toolchains] Verified ${labelPrefix} ${pin.version || ''}: ${outGzName}=${(wasmGz.byteLength / 1024).toFixed(1)} KB (raw ${(wasmRaw.byteLength / 1024).toFixed(1)} KB)`
  );
  return { source: 'upstream', assetName, wasmGzSha };
}

function smokeTestAuxiliaryWasmAssets({ outDir, hasWebTreeSitter, hasTreeSitterC, hasClangFormat }) {
  const checked = [];
  const checkGzipWasm = (gzName) => {
    const gzPath = path.join(outDir, gzName);
    if (!fs.existsSync(gzPath)) {
      throw new Error(`Smoke test failed: missing ${gzName} at ${gzPath}`);
    }
    const raw = zlib.gunzipSync(fs.readFileSync(gzPath));
    assertWasmMagic(raw, gzName);
    if (!WebAssembly.validate(raw)) {
      throw new Error(`Smoke test failed: WebAssembly.validate() rejected ${gzName}`);
    }
    checked.push(`${gzName}=${(raw.byteLength / 1024).toFixed(1)}KB`);
  };

  if (hasWebTreeSitter) {
    const jsPath = path.join(outDir, 'web-tree-sitter.js');
    if (!fs.existsSync(jsPath) || fs.statSync(jsPath).size === 0) {
      throw new Error(`Smoke test failed: missing or empty web-tree-sitter.js at ${jsPath}`);
    }
    checkGzipWasm('tree-sitter.wasm.gz');
  }
  if (hasTreeSitterC) {
    checkGzipWasm('tree-sitter-c.wasm.gz');
  }
  if (hasClangFormat) {
    checkGzipWasm('clang-format.wasm.gz');
  }

  if (checked.length > 0) {
    console.log(`[fetch_upstream_toolchains] Auxiliary Wasm smoke test PASSED: ${checked.join(', ')}`);
  }
}

function npmPackAndExtract(pkgSpec, workDir) {
  fs.mkdirSync(workDir, { recursive: true });
  const tgzName = execFileSync('npm', ['pack', '--silent', pkgSpec], {
    cwd: workDir,
    encoding: 'utf8',
  })
    .trim()
    .split(/\r?\n/)
    .filter(Boolean)
    .pop();
  if (!tgzName) {
    throw new Error(`npm pack failed to produce tarball for ${pkgSpec}`);
  }
  execFileSync('tar', ['-xzf', tgzName], { cwd: workDir });
  const pkgRoot = path.join(workDir, 'package');
  if (!fs.existsSync(pkgRoot)) {
    throw new Error(`Extracted tarball for ${pkgSpec} missing package/ directory`);
  }
  return pkgRoot;
}

function extractZipArchive(zipPath, destDir) {
  fs.mkdirSync(destDir, { recursive: true });
  const extractors = [
    ['unzip', ['-q', '-o', zipPath, '-d', destDir]],
    ['python3', ['-m', 'zipfile', '-e', zipPath, destDir]],
    ['tar', ['-xf', zipPath, '-C', destDir]],
  ];
  let lastErr = null;
  for (const [cmd, cmdArgs] of extractors) {
    try {
      execFileSync(cmd, cmdArgs);
      return;
    } catch (err) {
      lastErr = err;
    }
  }
  throw new Error(
    `Failed to extract zip archive ${zipPath}: ${lastErr instanceof Error ? lastErr.message : String(lastErr)}`
  );
}

function resolvePerfettoExtractRoot(extractDir) {
  if (fs.existsSync(path.join(extractDir, 'index.html'))) {
    return extractDir;
  }
  const entries = fs
    .readdirSync(extractDir, { withFileTypes: true })
    .filter((ent) => ent.name !== '__MACOSX' && !ent.name.startsWith('.'));
  if (entries.length === 1 && entries[0].isDirectory()) {
    const nested = path.join(extractDir, entries[0].name);
    if (fs.existsSync(path.join(nested, 'index.html'))) {
      return nested;
    }
  }
  return extractDir;
}

function verifyPerfettoUiDir(perfettoOutDir) {
  const indexPath = path.join(perfettoOutDir, 'index.html');
  if (!fs.existsSync(indexPath) || fs.statSync(indexPath).size === 0) {
    throw new Error(`Perfetto UI validation failed: missing index.html at ${indexPath}`);
  }

  let fileCount = 0;
  let totalBytes = 0;
  let maxFileBytes = 0;
  let maxFilePath = '';
  const traceProcessorWasms = [];

  function walk(dir) {
    for (const ent of fs.readdirSync(dir, { withFileTypes: true })) {
      const full = path.join(dir, ent.name);
      if (ent.isDirectory()) {
        walk(full);
      } else if (ent.isFile()) {
        const stat = fs.statSync(full);
        const rel = path.relative(perfettoOutDir, full).split(path.sep).join('/');
        if (stat.size >= MAX_STATIC_FILE_BYTES) {
          throw new Error(
            `Perfetto UI file exceeds 25 MB static limit: ${rel} (${(stat.size / 1024 / 1024).toFixed(2)} MB)`
          );
        }
        fileCount++;
        totalBytes += stat.size;
        if (stat.size > maxFileBytes) {
          maxFileBytes = stat.size;
          maxFilePath = rel;
        }
        if (/(?:^|\/)trace_processor[^/]*\.wasm$/i.test(rel)) {
          const magic = Buffer.alloc(4);
          const fd = fs.openSync(full, 'r');
          try {
            fs.readSync(fd, magic, 0, 4, 0);
          } finally {
            fs.closeSync(fd);
          }
          if (magic[0] !== 0x00 || magic[1] !== 0x61 || magic[2] !== 0x73 || magic[3] !== 0x6d) {
            throw new Error(`Perfetto UI validation failed: ${rel} has invalid Wasm magic header`);
          }
          traceProcessorWasms.push(rel);
        }
      }
    }
  }

  walk(perfettoOutDir);

  if (traceProcessorWasms.length === 0) {
    throw new Error(`Perfetto UI validation failed: no trace_processor*.wasm found in ${perfettoOutDir}`);
  }

  return {
    fileCount,
    totalBytes,
    maxFileBytes,
    maxFilePath,
    traceProcessorWasms: traceProcessorWasms.sort(),
  };
}

function fetchAndVerifyPerfettoUi({
  perfettoPin,
  perfettoOutDir,
  perfettoCachePath,
  releaseCacheDir,
  mirrorArchiveOutPath,
  tmpRoot,
}) {
  if (!perfettoPin?.url || !perfettoPin?.sha256) {
    throw new Error('upstream-pins.json perfettoUi entry must specify url and sha256');
  }
  const assetName = perfettoPin.asset || 'perfetto-ui.zip';
  const label = `perfettoUi/${perfettoPin.version || 'pinned'}/${assetName}`;

  let zipPath = null;
  let source = 'upstream';

  if (perfettoCachePath && fs.existsSync(perfettoCachePath)) {
    zipPath = perfettoCachePath;
    source = 'perfetto-cache';
    console.log(`[fetch_upstream_toolchains] Reusing cached Perfetto UI archive: ${zipPath}`);
  } else if (releaseCacheDir) {
    const releaseArchive = path.join(releaseCacheDir, assetName);
    if (fs.existsSync(releaseArchive)) {
      const cachedSha = sha256File(releaseArchive);
      if (sameSha256(cachedSha, perfettoPin.sha256)) {
        zipPath = releaseArchive;
        source = 'release-cache';
        console.log(
          `[fetch_upstream_toolchains] Reused verified release cache for Perfetto UI ${perfettoPin.version || ''} (${releaseArchive})`
        );
      } else {
        console.log(
          `[fetch_upstream_toolchains] Release cache ${assetName} SHA-256 mismatch (got ${cachedSha.slice(0, 12)}, expected ${perfettoPin.sha256.slice(0, 12)}); falling back to upstream download.`
        );
      }
    }
  }

  if (!zipPath) {
    zipPath = path.join(tmpRoot, assetName);
    console.log(
      `[fetch_upstream_toolchains] Fetching Perfetto UI ${perfettoPin.version || ''} from ${perfettoPin.url}...`
    );
    execFileSync('curl', ['-fsSL', '--retry', '3', '-o', zipPath, perfettoPin.url]);
  }

  verifyFileSha256(zipPath, perfettoPin.sha256, label);

  if (mirrorArchiveOutPath && path.resolve(zipPath) !== path.resolve(mirrorArchiveOutPath)) {
    fs.mkdirSync(path.dirname(mirrorArchiveOutPath), { recursive: true });
    fs.copyFileSync(zipPath, mirrorArchiveOutPath);
  }

  const extractDir = path.join(tmpRoot, 'perfetto-extract');
  extractZipArchive(zipPath, extractDir);
  const sourceRoot = resolvePerfettoExtractRoot(extractDir);

  fs.rmSync(perfettoOutDir, { recursive: true, force: true });
  fs.mkdirSync(perfettoOutDir, { recursive: true });
  fs.cpSync(sourceRoot, perfettoOutDir, { recursive: true });

  const summary = verifyPerfettoUiDir(perfettoOutDir);
  console.log(
    `[fetch_upstream_toolchains] Verified Perfetto UI ${perfettoPin.version || ''} (source=${source}): ${summary.fileCount} files (${(summary.totalBytes / 1024 / 1024).toFixed(2)} MB), maxFile=${summary.maxFilePath} (${(summary.maxFileBytes / 1024 / 1024).toFixed(2)} MB), traceProcessorWasm=${summary.traceProcessorWasms.length}`
  );
  return { ...summary, source, assetName };
}

/**
 * Minimal pure-Node POSIX/ustar tar extractor for `lib/clang/<ver>/include/**` entries.
 * Avoids platform-specific `tar --wildcards` differences across GNU/BSD/Windows.
 */
function extractClangHeadersFromTar(tarPath) {
  const buf = fs.readFileSync(tarPath);
  const files = {};
  let resourceVersion = null;
  let offset = 0;
  let paxPath = null;
  let gnuLongName = null;

  const readString = (start, len) => {
    let end = start;
    const limit = Math.min(start + len, buf.length);
    while (end < limit && buf[end] !== 0) end++;
    return buf.subarray(start, end).toString('utf8');
  };

  while (offset + 512 <= buf.length) {
    let allZero = true;
    for (let i = 0; i < 512; i++) {
      if (buf[offset + i] !== 0) {
        allZero = false;
        break;
      }
    }
    if (allZero) break;

    const namePart = readString(offset, 100);
    const sizeOct = readString(offset + 124, 12).trim();
    const typeFlag = String.fromCharCode(buf[offset + 156]);
    const prefixPart = readString(offset + 345, 155);
    const size = sizeOct ? parseInt(sizeOct, 8) : 0;
    const dataStart = offset + 512;
    const dataEnd = dataStart + size;
    const nextOffset = dataStart + Math.ceil(size / 512) * 512;

    if (typeFlag === 'L') {
      gnuLongName = buf.subarray(dataStart, dataEnd).toString('utf8').replace(/\0+$/, '');
      offset = nextOffset;
      continue;
    }
    if (typeFlag === 'x') {
      const paxText = buf.subarray(dataStart, dataEnd).toString('utf8');
      const m = paxText.match(/ path=([^\n]+)\n/);
      if (m) paxPath = m[1];
      offset = nextOffset;
      continue;
    }

    const fullName = (paxPath ?? gnuLongName ?? (prefixPart ? `${prefixPart}/${namePart}` : namePart))
      .replace(/^\.\//, '')
      .replace(/^\/+/, '');
    paxPath = null;
    gnuLongName = null;

    const isRegularFile = typeFlag === '0' || typeFlag === '\0';
    if (isRegularFile && size > 0) {
      const match = fullName.match(/(?:^|\/)lib\/clang\/([^/]+)\/(include\/.+)$/);
      if (match) {
        resourceVersion = resourceVersion ?? match[1];
        files[match[2]] = buf.subarray(dataStart, dataEnd).toString('utf8');
      }
    }

    offset = nextOffset;
  }

  if (!resourceVersion || Object.keys(files).length === 0) {
    throw new Error(`No lib/clang/<ver>/include/* headers found in ${tarPath}`);
  }
  return { resourceVersion, files };
}

function fetchAndBuildStm32Packages({ pin, outDir, releaseCacheDir, tmpRoot }) {
  if (!pin?.repo || !pin?.commit) {
    throw new Error('stm32OpenPinData pin missing repo or commit');
  }
  const outGzPath = path.join(outDir, 'stm32-packages.json.gz');

  // 1. Try verified release cache reuse (commit match)
  if (releaseCacheDir && fs.existsSync(releaseCacheDir)) {
    const cachedGzPath = path.join(releaseCacheDir, 'stm32-packages.json.gz');
    if (fs.existsSync(cachedGzPath)) {
      try {
        const cachedGz = fs.readFileSync(cachedGzPath);
        const parsed = JSON.parse(zlib.gunzipSync(cachedGz).toString('utf8'));
        if (
          parsed?.schemaVersion === 1 &&
          parsed?.commit === pin.commit &&
          Array.isArray(parsed?.layouts) &&
          parsed.layouts.length >= 20 &&
          parsed?.mcus &&
          Object.keys(parsed.mcus).length >= 200
        ) {
          fs.writeFileSync(outGzPath, cachedGz);
          const gzSha = sha256Buffer(cachedGz);
          console.log(
            `[fetch_upstream_toolchains] Reused verified release cache for STM32_open_pin_data@${pin.commit.slice(0, 10)}: stm32-packages.json.gz=${(cachedGz.byteLength / 1024).toFixed(1)} KB (${parsed.layouts.length} unique layouts, ${Object.keys(parsed.mcus).length} MCU families)`
          );
          return {
            source: 'release-cache',
            gzSha,
            layoutCount: parsed.layouts.length,
            mcuCount: Object.keys(parsed.mcus).length,
          };
        }
      } catch {
        // Fallback to upstream fetch
      }
    }
  }

  // 2. Download official STMicroelectronics/STM32_open_pin_data tarball for pinned commit
  const workDir = path.join(tmpRoot, 'stm32-open-pin-data');
  fs.mkdirSync(workDir, { recursive: true });
  const tarPath = path.join(workDir, 'stm32-open-pin-data.tar.gz');
  const tarUrl = `https://github.com/${pin.repo}/archive/${pin.commit}.tar.gz`;
  console.log(`[fetch_upstream_toolchains] Fetching ${pin.repo}@${pin.commit.slice(0, 10)}...`);
  execFileSync('curl', [
    '-fsSL',
    '--retry',
    '3',
    '-H',
    'User-Agent: mambo-ide-fetch',
    '-o',
    tarPath,
    tarUrl,
  ]);

  const extractDir = path.join(workDir, 'extracted');
  fs.mkdirSync(extractDir, { recursive: true });
  execFileSync('tar', ['-xzf', tarPath, '-C', extractDir]);

  const topEntries = fs.readdirSync(extractDir, { withFileTypes: true }).filter((e) => e.isDirectory());
  if (topEntries.length === 0) {
    throw new Error('Extracted STM32_open_pin_data archive has no root directory');
  }
  const mcuDir = path.join(extractDir, topEntries[0].name, 'mcu');
  if (!fs.existsSync(mcuDir)) {
    throw new Error(`STM32_open_pin_data archive missing mcu/ directory at ${mcuDir}`);
  }

  const xmlFiles = fs
    .readdirSync(mcuDir)
    .filter((f) => f.endsWith('.xml') && /^STM32/i.test(f))
    .sort();

  const layouts = [];
  const layoutKeyToIdx = new Map();
  const mcus = {};

  for (const xmlName of xmlFiles) {
    const xml = fs.readFileSync(path.join(mcuDir, xmlName), 'utf8');
    const mcuTag = xml.match(/<Mcu\b([^>]*)>/);
    if (!mcuTag) continue;
    const attrs = mcuTag[1];
    const pkgMatch = attrs.match(/\bPackage="([^"]+)"/);
    const refMatch = attrs.match(/\bRefName="([^"]+)"/);
    if (!pkgMatch || !refMatch) continue;
    const pkgName = pkgMatch[1].trim();
    const refName = refMatch[1].trim();

    const pinMap = new Map();
    const pinRe = /<Pin\b([^>]*)>/g;
    let pm;
    while ((pm = pinRe.exec(xml)) !== null) {
      const pAttrs = pm[1];
      const nameM = pAttrs.match(/\bName="([^"]+)"/);
      const posM = pAttrs.match(/\bPosition="([^"]+)"/);
      if (!nameM || !posM) continue;
      const pos = posM[1].trim();
      const rawName = nameM[1].trim();
      // ST XML sometimes appends alternate descriptions separated by '/' or space; keep primary pin name clean
      const name = rawName.split(/\s+/)[0];
      if (!pos || !name) continue;
      if (!pinMap.has(pos)) {
        pinMap.set(pos, name);
      } else {
        const existing = pinMap.get(pos);
        if (!existing.split('/').includes(name)) {
          pinMap.set(pos, `${existing}/${name}`);
        }
      }
    }

    if (pinMap.size < 8) continue;
    const pins = Array.from(pinMap.entries()).sort((a, b) => a[0].localeCompare(b[0], 'en', { numeric: true }));
    const layoutKey = `${pkgName}::${JSON.stringify(pins)}`;
    let idx = layoutKeyToIdx.get(layoutKey);
    if (idx === undefined) {
      idx = layouts.length;
      layoutKeyToIdx.set(layoutKey, idx);
      layouts.push({ package: pkgName, pins });
    }
    mcus[refName] = idx;
  }

  if (layouts.length < 20 || Object.keys(mcus).length < 200) {
    throw new Error(
      `STM32_open_pin_data extraction yielded too few entries (layouts=${layouts.length}, mcus=${Object.keys(mcus).length})`
    );
  }

  const indexPayload = {
    schemaVersion: 1,
    source: pin.repo,
    license: pin.license || 'BSD-3-Clause',
    commit: pin.commit,
    layouts,
    mcus,
  };
  const gzBuf = zlib.gzipSync(Buffer.from(JSON.stringify(indexPayload), 'utf8'), { level: 9, mtime: 0 });
  if (gzBuf.byteLength >= MAX_STATIC_FILE_BYTES) {
    throw new Error(`stm32-packages.json.gz exceeds 25 MB limit (${gzBuf.byteLength} B)`);
  }
  fs.writeFileSync(outGzPath, gzBuf);
  const gzSha = sha256Buffer(gzBuf);
  console.log(
    `[fetch_upstream_toolchains] Built STM32 package index from ${pin.repo}@${pin.commit.slice(0, 10)}: stm32-packages.json.gz=${(gzBuf.byteLength / 1024).toFixed(1)} KB (${layouts.length} unique layouts, ${Object.keys(mcus).length} MCU families)`
  );
  return {
    source: 'upstream-github',
    gzSha,
    layoutCount: layouts.length,
    mcuCount: Object.keys(mcus).length,
  };
}

async function runSmokeTest({ outDir, coreDistPath, hasGdb }) {
  const llvmGz = fs.readFileSync(path.join(outDir, 'llvm-arm.wasm.gz'));
  const llvmWasm = zlib.gunzipSync(llvmGz);
  if (llvmWasm[0] !== 0x00 || llvmWasm[1] !== 0x61 || llvmWasm[2] !== 0x73 || llvmWasm[3] !== 0x6d) {
    throw new Error('Smoke test failed: llvm-arm.wasm.gz does not decompress to a valid Wasm module');
  }

  if (hasGdb) {
    const gdbGz = fs.readFileSync(path.join(outDir, 'gdb.wasm.gz'));
    const gdbWasm = zlib.gunzipSync(gdbGz);
    if (gdbWasm[0] !== 0x00 || gdbWasm[1] !== 0x61 || gdbWasm[2] !== 0x73 || gdbWasm[3] !== 0x6d) {
      throw new Error('Smoke test failed: gdb.wasm.gz does not decompress to a valid Wasm module');
    }
  }

  const resBundle = JSON.parse(
    zlib.gunzipSync(fs.readFileSync(path.join(outDir, 'clang-res-bundle.json.gz'))).toString('utf8')
  );
  if (!resBundle.resourceDir || !resBundle.files || Object.keys(resBundle.files).length < 50) {
    throw new Error('Smoke test failed: clang-res-bundle.json.gz missing expected Clang headers');
  }

  if (!fs.existsSync(coreDistPath)) {
    throw new Error(
      `Smoke test requires built @mambo/core bundle at ${coreDistPath}; run 'npm run build' first.`
    );
  }
  const coreMod = await import(pathToFileURL(coreDistPath).href);
  const { createWasiLlvmApplication, flatMapToFileTree } = coreMod;

  const wasmModule = await WebAssembly.compile(llvmWasm);
  const cleanPrefix = resBundle.resourceDir.replace(/^\/+/, '');
  const flatRes = {};
  for (const [rel, text] of Object.entries(resBundle.files)) {
    flatRes[`${cleanPrefix}/${rel}`] = text;
  }
  const baseFilesystem = flatMapToFileTree(flatRes);
  const app = createWasiLlvmApplication({ wasmModule, baseFilesystem });

  const testC = new TextEncoder().encode(
    '#include <stdint.h>\nvolatile float g_val = 0.0f;\nfloat mul_add(float a, float b) { return a * b + 1.0f; }\nvoid Reset_Handler(void) { g_val = mul_add(2.0f, 3.0f); while (1) {} }\n'
  );
  const ldScript = new TextEncoder().encode(
    'MEMORY { FLASH (rx) : ORIGIN = 0x08000000, LENGTH = 1024K  RAM (rwx) : ORIGIN = 0x20000000, LENGTH = 128K }\n' +
      'SECTIONS { .text : { *(.text*) } > FLASH  .data : { *(.data*) } > RAM AT > FLASH  .bss : { *(.bss*) } > RAM }\n'
  );

  const dec = new TextDecoder();
  let errLog = '';
  const m4Out = await app.run(
    [
      'clang',
      '-resource-dir',
      resBundle.resourceDir,
      '-isystem',
      `${resBundle.resourceDir}/include`,
      '-target',
      'thumbv7em-none-eabihf',
      '-mcpu=cortex-m4',
      '-mfpu=fpv4-sp-d16',
      '-mfloat-abi=hard',
      '-Og',
      '-g',
      '-c',
      'main.c',
      '-o',
      'main_m4.o',
    ],
    { 'main.c': testC },
    { stderr: (b) => { if (b) errLog += dec.decode(b); } }
  );
  if (!m4Out['main_m4.o']?.byteLength) {
    throw new Error(`Smoke test M4 compile failed: ${errLog}`);
  }

  const m7Out = await app.run(
    [
      'clang',
      '-resource-dir',
      resBundle.resourceDir,
      '-isystem',
      `${resBundle.resourceDir}/include`,
      '-target',
      'thumbv7em-none-eabihf',
      '-mcpu=cortex-m7',
      '-mfpu=fpv5-d16',
      '-mfloat-abi=hard',
      '-Og',
      '-g',
      '-c',
      'main.c',
      '-o',
      'main_m7.o',
    ],
    { 'main.c': testC }
  );
  if (!m7Out['main_m7.o']?.byteLength) {
    throw new Error('Smoke test M7 compile failed');
  }

  const linkOut = await app.run(
    ['ld.lld', '-T', 'link.ld', '-e', 'Reset_Handler', 'main_m4.o', '-o', 'app.elf'],
    { 'main_m4.o': m4Out['main_m4.o'], 'link.ld': ldScript }
  );
  if (!linkOut['app.elf']?.byteLength) {
    throw new Error('Smoke test ld.lld link failed');
  }

  const binOut = await app.run(
    ['llvm-objcopy', '-O', 'binary', 'app.elf', 'app.bin'],
    { 'app.elf': linkOut['app.elf'] }
  );
  if (!binOut['app.bin']?.byteLength) {
    throw new Error('Smoke test llvm-objcopy failed');
  }

  let sizeText = '';
  await app.run(
    ['llvm-size', 'app.elf'],
    { 'app.elf': linkOut['app.elf'] },
    { stdout: (b) => { if (b) sizeText += dec.decode(b); } }
  );
  if (!sizeText.includes('app.elf')) {
    throw new Error(`Smoke test llvm-size unexpected output: ${sizeText}`);
  }

  console.log(
    `[fetch_upstream_toolchains] Smoke test PASSED: M4=${m4Out['main_m4.o'].byteLength}B, M7=${m7Out['main_m7.o'].byteLength}B, ELF=${linkOut['app.elf'].byteLength}B, BIN=${binOut['app.bin'].byteLength}B`
  );
}

async function main() {
  const args = parseArgs(process.argv);
  const pinsPath = path.resolve(args.pins || DEFAULT_PINS_PATH);
  const outDir = path.resolve(args['out-dir'] || args.out || path.join(os.tmpdir(), 'mambo-toolchain'));
  const wantSmoke = args['smoke-test'] === 'true';
  const keepUncompressed = args['keep-uncompressed'] === 'true';
  const only = new Set();
  if (args.only) {
    for (const item of String(args.only).split(',')) {
      const normalized = item.trim().toLowerCase();
      if (normalized) only.add(normalized);
    }
  }
  if (args['only-llvm'] === 'true') only.add('llvm');
  if (args['only-gdb'] === 'true') only.add('gdb');
  const hasOnlyFilter = only.size > 0;
  const wantTool = (aliases) => !hasOnlyFilter || aliases.some((a) => only.has(a));

  const perfettoOnly = args['perfetto-only'] === 'true';
  const perfettoOutDir = args['perfetto-out-dir'] ? path.resolve(args['perfetto-out-dir']) : null;
  const perfettoCachePath = args['perfetto-cache'] ? path.resolve(args['perfetto-cache']) : null;
  const releaseCacheDir = args['release-cache-dir'] ? path.resolve(args['release-cache-dir']) : null;
  const mirrorPerfettoArchive = args['mirror-perfetto-archive'] === 'true';

  if (perfettoOnly && !perfettoOutDir) {
    throw new Error('--perfetto-only requires --perfetto-out-dir <dir>');
  }

  const pins = JSON.parse(fs.readFileSync(pinsPath, 'utf8'));
  const wantLlvm = !perfettoOnly && wantTool(['llvm', 'llvm-arm', 'llvmarm']);
  const wantGdb = !perfettoOnly && Boolean(pins.gdbWasm && wantTool(['gdb', 'gdb-wasm', 'gdbwasm']));
  const wantPerfetto = Boolean(perfettoOutDir && (perfettoOnly || wantTool(['perfetto', 'perfetto-ui', 'perfettoui'])));
  const wantWebTreeSitter =
    !perfettoOnly &&
    Boolean(pins.webTreeSitter && wantTool(['web-tree-sitter', 'webtreesitter', 'tree-sitter', 'treesitter']));
  const wantTreeSitterC =
    !perfettoOnly &&
    Boolean(pins.treeSitterC && wantTool(['tree-sitter-c', 'treesitterc', 'tree-sitter', 'treesitter']));
  const wantClangFormat =
    !perfettoOnly &&
    Boolean(pins.clangFormatWasm && wantTool(['clang-format', 'clang-format-wasm', 'clangformatwasm', 'clangformat']));
  const wantStm32Packages =
    !perfettoOnly &&
    Boolean(
      pins.stm32OpenPinData &&
        wantTool(['stm32-packages', 'stm32packages', 'stm32-pin-data', 'pinout', 'packages'])
    );

  if (perfettoOnly && !pins.perfettoUi) {
    throw new Error(`--perfetto-only requested but ${pinsPath} has no perfettoUi entry`);
  }

  const writeToolchainOutputs =
    wantLlvm ||
    wantGdb ||
    wantWebTreeSitter ||
    wantTreeSitterC ||
    wantClangFormat ||
    wantStm32Packages ||
    mirrorPerfettoArchive;
  if (writeToolchainOutputs) {
    fs.mkdirSync(outDir, { recursive: true });
  }
  const tmpRoot = fs.mkdtempSync(path.join(os.tmpdir(), 'mambo-upstream-tc-'));

  try {
    const checksumLines = [];
    const toolchainManifest = {
      schemaVersion: 1,
    };

    // 1. Upstream ARM LLVM/Clang/LLD/binutils WASI binary + Clang builtin headers
    if (wantLlvm) {
      const llvmSpec = `${pins.llvmArm.package}@${pins.llvmArm.version}`;
      const cachedLlvm = tryReuseLlvmFromReleaseCache({
        releaseCacheDir,
        llvmPin: pins.llvmArm,
        outDir,
        keepUncompressed,
      });

      if (cachedLlvm) {
        checksumLines.push(`${cachedLlvm.wasmGzSha}  llvm-arm.wasm.gz`);
        checksumLines.push(`${cachedLlvm.resGzSha}  clang-res-bundle.json.gz`);
        toolchainManifest.llvmArm = {
          package: pins.llvmArm.package,
          version: pins.llvmArm.version,
          source: cachedLlvm.source,
          upstreamFiles: {
            'gen/llvm.core.wasm': pins.llvmArm.files['gen/llvm.core.wasm'].sha256,
            'gen/llvm-resources.tar': pins.llvmArm.files['gen/llvm-resources.tar'].sha256,
          },
          outputs: {
            'llvm-arm.wasm.gz': cachedLlvm.wasmGzSha,
            'clang-res-bundle.json.gz': cachedLlvm.resGzSha,
          },
        };
      } else {
        console.log(`[fetch_upstream_toolchains] Fetching ${llvmSpec}...`);
        const pkgDir = npmPackAndExtract(llvmSpec, path.join(tmpRoot, 'llvm'));

        const coreWasmPath = path.join(pkgDir, 'gen', 'llvm.core.wasm');
        const resTarPath = path.join(pkgDir, 'gen', 'llvm-resources.tar');
        verifyFileSha256(coreWasmPath, pins.llvmArm.files['gen/llvm.core.wasm'].sha256, 'gen/llvm.core.wasm');
        verifyFileSha256(
          resTarPath,
          pins.llvmArm.files['gen/llvm-resources.tar'].sha256,
          'gen/llvm-resources.tar'
        );

        const wasmRaw = fs.readFileSync(coreWasmPath);
        if (keepUncompressed) {
          fs.writeFileSync(path.join(outDir, 'llvm-arm.wasm'), wasmRaw);
        }
        const wasmGz = zlib.gzipSync(wasmRaw, { level: 9, mtime: 0 });
        if (wasmGz.byteLength >= MAX_STATIC_FILE_BYTES) {
          throw new Error(
            `Compressed llvm-arm.wasm.gz exceeds 25 MB static limit (${(wasmGz.byteLength / 1024 / 1024).toFixed(2)} MB)`
          );
        }
        fs.writeFileSync(path.join(outDir, 'llvm-arm.wasm.gz'), wasmGz);
        const wasmGzSha = sha256Buffer(wasmGz);
        checksumLines.push(`${wasmGzSha}  llvm-arm.wasm.gz`);

        const { resourceVersion, files } = extractClangHeadersFromTar(resTarPath);
        const sortedFiles = {};
        for (const k of Object.keys(files).sort()) {
          sortedFiles[k] = files[k];
        }
        const resBundle = {
          schemaVersion: 1,
          source: `npm:${llvmSpec}`,
          upstream: pins.llvmArm.upstream,
          resourcesTarSha256: pins.llvmArm.files['gen/llvm-resources.tar'].sha256,
          resourceVersion,
          resourceDir: `/clang/${resourceVersion}`,
          fileCount: Object.keys(sortedFiles).length,
          files: sortedFiles,
        };
        const resGz = zlib.gzipSync(Buffer.from(JSON.stringify(resBundle), 'utf8'), { level: 9, mtime: 0 });
        fs.writeFileSync(path.join(outDir, 'clang-res-bundle.json.gz'), resGz);
        const resGzSha = sha256Buffer(resGz);
        checksumLines.push(`${resGzSha}  clang-res-bundle.json.gz`);

        const licPath = path.join(pkgDir, 'LICENSES');
        if (fs.existsSync(licPath)) {
          fs.copyFileSync(licPath, path.join(outDir, 'llvm-LICENSES.txt'));
        }
        toolchainManifest.llvmArm = {
          package: pins.llvmArm.package,
          version: pins.llvmArm.version,
          source: 'npm',
          upstreamFiles: {
            'gen/llvm.core.wasm': pins.llvmArm.files['gen/llvm.core.wasm'].sha256,
            'gen/llvm-resources.tar': pins.llvmArm.files['gen/llvm-resources.tar'].sha256,
          },
          outputs: {
            'llvm-arm.wasm.gz': wasmGzSha,
            'clang-res-bundle.json.gz': resGzSha,
          },
        };
        console.log(
          `[fetch_upstream_toolchains] Verified ${llvmSpec}: llvm-arm.wasm.gz=${(wasmGz.byteLength / 1024 / 1024).toFixed(2)} MB, clang-res-bundle.json.gz=${(resGz.byteLength / 1024).toFixed(1)} KB (${resBundle.fileCount} headers, clang ${resourceVersion})`
        );
      }
    }

    // 2. Optional upstream arm-none-eabi-gdb-wasm (JSPI) when pinned
    const hasGdb = wantGdb;
    if (hasGdb) {
      const gdbSpec = `${pins.gdbWasm.package}@${pins.gdbWasm.version}`;
      const cachedGdb = tryReuseGdbFromReleaseCache({
        releaseCacheDir,
        gdbPin: pins.gdbWasm,
        outDir,
      });

      if (cachedGdb) {
        checksumLines.push(`${cachedGdb.gdbWasmGzSha}  gdb.wasm.gz`);
        checksumLines.push(`${cachedGdb.gdbJsSha}  gdb.js`);
        toolchainManifest.gdbWasm = {
          package: pins.gdbWasm.package,
          version: pins.gdbWasm.version,
          source: cachedGdb.source,
          upstreamFiles: {
            'dist/gdb.wasm': pins.gdbWasm.files['dist/gdb.wasm'].sha256,
            'dist/gdb.js': pins.gdbWasm.files['dist/gdb.js'].sha256,
          },
          outputs: {
            'gdb.wasm.gz': cachedGdb.gdbWasmGzSha,
            'gdb.js': cachedGdb.gdbJsSha,
          },
        };
      } else {
        console.log(`[fetch_upstream_toolchains] Fetching ${gdbSpec}...`);
        const pkgDir = npmPackAndExtract(gdbSpec, path.join(tmpRoot, 'gdb'));

        const gdbWasmPath = path.join(pkgDir, 'dist', 'gdb.wasm');
        const gdbJsPath = path.join(pkgDir, 'dist', 'gdb.js');
        verifyFileSha256(gdbWasmPath, pins.gdbWasm.files['dist/gdb.wasm'].sha256, 'dist/gdb.wasm');
        verifyFileSha256(gdbJsPath, pins.gdbWasm.files['dist/gdb.js'].sha256, 'dist/gdb.js');

        const gdbWasmGz = zlib.gzipSync(fs.readFileSync(gdbWasmPath), { level: 9, mtime: 0 });
        fs.writeFileSync(path.join(outDir, 'gdb.wasm.gz'), gdbWasmGz);
        fs.copyFileSync(gdbJsPath, path.join(outDir, 'gdb.js'));

        const gdbFilesMeta = {
          'gdb.wasm.gz': { size: gdbWasmGz.byteLength, sha256: sha256Buffer(gdbWasmGz) },
          'gdb.js': { size: fs.statSync(gdbJsPath).size, sha256: sha256File(gdbJsPath) },
        };
        const licensesDir = path.join(pkgDir, 'dist', 'licenses');
        if (fs.existsSync(licensesDir)) {
          const licTar = path.join(outDir, 'gdb-licenses.tar.gz');
          execFileSync('tar', ['-czf', licTar, '-C', path.join(pkgDir, 'dist'), 'licenses']);
          gdbFilesMeta['gdb-licenses.tar.gz'] = {
            size: fs.statSync(licTar).size,
            sha256: sha256File(licTar),
          };
        }
        const gdbManifest = {
          schemaVersion: 1,
          source: `npm:${gdbSpec}`,
          upstream: pins.gdbWasm.upstream,
          files: gdbFilesMeta,
        };
        fs.writeFileSync(path.join(outDir, 'gdb-manifest.json'), JSON.stringify(gdbManifest, null, 2) + '\n', 'utf8');
        checksumLines.push(`${gdbFilesMeta['gdb.wasm.gz'].sha256}  gdb.wasm.gz`);
        checksumLines.push(`${gdbFilesMeta['gdb.js'].sha256}  gdb.js`);
        toolchainManifest.gdbWasm = {
          package: pins.gdbWasm.package,
          version: pins.gdbWasm.version,
          source: 'npm',
          upstreamFiles: {
            'dist/gdb.wasm': pins.gdbWasm.files['dist/gdb.wasm'].sha256,
            'dist/gdb.js': pins.gdbWasm.files['dist/gdb.js'].sha256,
          },
          outputs: {
            'gdb.wasm.gz': gdbFilesMeta['gdb.wasm.gz'].sha256,
            'gdb.js': gdbFilesMeta['gdb.js'].sha256,
          },
        };
        console.log(
          `[fetch_upstream_toolchains] Verified ${gdbSpec}: gdb.wasm.gz=${(gdbWasmGz.byteLength / 1024 / 1024).toFixed(2)} MB, gdb.js=${(gdbFilesMeta['gdb.js'].size / 1024).toFixed(1)} KB`
        );
      }
    }

    // 3. Optional upstream Perfetto UI static release bundle (same-origin /perfetto/)
    let perfettoSummary = null;
    if (wantPerfetto && pins.perfettoUi) {
      const mirrorArchiveOutPath = mirrorPerfettoArchive
        ? path.join(outDir, pins.perfettoUi.asset || 'perfetto-ui.zip')
        : null;
      perfettoSummary = fetchAndVerifyPerfettoUi({
        perfettoPin: pins.perfettoUi,
        perfettoOutDir,
        perfettoCachePath,
        releaseCacheDir,
        mirrorArchiveOutPath,
        tmpRoot,
      });
      if (mirrorArchiveOutPath) {
        checksumLines.push(`${pins.perfettoUi.sha256}  ${perfettoSummary.assetName}`);
        toolchainManifest.perfettoUi = {
          repo: pins.perfettoUi.repo,
          version: pins.perfettoUi.version,
          asset: perfettoSummary.assetName,
          source: perfettoSummary.source,
          sha256: pins.perfettoUi.sha256,
        };
      }
    }

    // 4. Optional upstream web-tree-sitter runtime (tree-sitter/tree-sitter)
    if (wantWebTreeSitter) {
      const wts = fetchAndVerifyWebTreeSitter({
        pin: pins.webTreeSitter,
        outDir,
        releaseCacheDir,
        keepUncompressed,
        tmpRoot,
      });
      checksumLines.push(`${wts.jsSha}  web-tree-sitter.js`);
      checksumLines.push(`${wts.wasmGzSha}  tree-sitter.wasm.gz`);
      toolchainManifest.webTreeSitter = {
        repo: pins.webTreeSitter.repo,
        version: pins.webTreeSitter.version,
        asset: wts.assetName,
        source: wts.source,
        sha256: pins.webTreeSitter.sha256,
        outputs: {
          'web-tree-sitter.js': wts.jsSha,
          'tree-sitter.wasm.gz': wts.wasmGzSha,
        },
      };
    }

    // 5. Optional upstream tree-sitter-c grammar Wasm (tree-sitter/tree-sitter-c)
    if (wantTreeSitterC) {
      const tsc = fetchAndVerifyPinnedWasmAsset({
        pin: pins.treeSitterC,
        outGzName: 'tree-sitter-c.wasm.gz',
        outRawName: 'tree-sitter-c.wasm',
        outDir,
        releaseCacheDir,
        keepUncompressed,
        tmpRoot,
        labelPrefix: 'treeSitterC',
      });
      checksumLines.push(`${tsc.wasmGzSha}  tree-sitter-c.wasm.gz`);
      toolchainManifest.treeSitterC = {
        repo: pins.treeSitterC.repo,
        version: pins.treeSitterC.version,
        asset: tsc.assetName,
        source: tsc.source,
        sha256: pins.treeSitterC.sha256,
        outputs: {
          'tree-sitter-c.wasm.gz': tsc.wasmGzSha,
        },
      };
    }

    // 6. Optional upstream clang-format Wasm (wasm-fmt/clang-format)
    if (wantClangFormat) {
      const cf = fetchAndVerifyPinnedWasmAsset({
        pin: pins.clangFormatWasm,
        outGzName: 'clang-format.wasm.gz',
        outRawName: 'clang-format.wasm',
        outDir,
        releaseCacheDir,
        keepUncompressed,
        tmpRoot,
        labelPrefix: 'clangFormatWasm',
      });
      checksumLines.push(`${cf.wasmGzSha}  clang-format.wasm.gz`);
      toolchainManifest.clangFormatWasm = {
        repo: pins.clangFormatWasm.repo,
        version: pins.clangFormatWasm.version,
        asset: cf.assetName,
        source: cf.source,
        sha256: pins.clangFormatWasm.sha256,
        outputs: {
          'clang-format.wasm.gz': cf.wasmGzSha,
        },
      };
    }

    // 7. Optional official STMicroelectronics/STM32_open_pin_data package index
    if (wantStm32Packages) {
      const st = fetchAndBuildStm32Packages({
        pin: pins.stm32OpenPinData,
        outDir,
        releaseCacheDir,
        tmpRoot,
      });
      checksumLines.push(`${st.gzSha}  stm32-packages.json.gz`);
      toolchainManifest.stm32OpenPinData = {
        repo: pins.stm32OpenPinData.repo,
        commit: pins.stm32OpenPinData.commit,
        license: pins.stm32OpenPinData.license || 'BSD-3-Clause',
        source: st.source,
        layoutCount: st.layoutCount,
        mcuCount: st.mcuCount,
        outputs: {
          'stm32-packages.json.gz': st.gzSha,
        },
      };
    }

    if (writeToolchainOutputs) {
      fs.writeFileSync(
        path.join(outDir, 'toolchain-manifest.json'),
        JSON.stringify(toolchainManifest, null, 2) + '\n',
        'utf8'
      );
    }

    if (checksumLines.length > 0) {
      fs.writeFileSync(path.join(outDir, 'SHA256SUMS.txt'), checksumLines.join('\n') + '\n', 'utf8');
    }

    if (wantSmoke) {
      if (wantLlvm) {
        const coreDistPath = path.resolve(__dirname, '..', 'packages', 'core', 'dist', 'index.js');
        await runSmokeTest({ outDir, coreDistPath, hasGdb });
      }
      if (wantWebTreeSitter || wantTreeSitterC || wantClangFormat) {
        smokeTestAuxiliaryWasmAssets({
          outDir,
          hasWebTreeSitter: wantWebTreeSitter,
          hasTreeSitterC: wantTreeSitterC,
          hasClangFormat: wantClangFormat,
        });
      }
      if (wantStm32Packages) {
        const idxPath = path.join(outDir, 'stm32-packages.json.gz');
        const idx = JSON.parse(zlib.gunzipSync(fs.readFileSync(idxPath)).toString('utf8'));
        const f407Idx = idx.mcus['STM32F407I(E-G)Hx'];
        const h723Idx = idx.mcus['STM32H723VGTx'] ?? idx.mcus['STM32H723V(E-G)Tx'];
        if (f407Idx === undefined || !String(idx.layouts[f407Idx]?.package || '').includes('BGA176')) {
          throw new Error('Smoke test failed: STM32F407IGH6 UFBGA176 entry missing in stm32-packages.json.gz');
        }
        if (h723Idx === undefined || idx.layouts[h723Idx]?.package !== 'LQFP100') {
          throw new Error('Smoke test failed: STM32H723VGT6 LQFP100 entry missing in stm32-packages.json.gz');
        }
        console.log(
          `[fetch_upstream_toolchains] STM32 packages smoke test PASSED: layouts=${idx.layouts.length}, mcus=${Object.keys(idx.mcus).length}, F407IGH=${idx.layouts[f407Idx].package}(${idx.layouts[f407Idx].pins.length}), H723VGT=${idx.layouts[h723Idx].package}(${idx.layouts[h723Idx].pins.length})`
        );
      }
      if (perfettoSummary) {
        console.log(
          `[fetch_upstream_toolchains] Perfetto UI smoke test PASSED: files=${perfettoSummary.fileCount}, maxFile=${perfettoSummary.maxFilePath} (${(perfettoSummary.maxFileBytes / 1024 / 1024).toFixed(2)} MB < 25 MB), traceProcessor=[${perfettoSummary.traceProcessorWasms.join(', ')}]`
        );
      }
    }
  } finally {
    fs.rmSync(tmpRoot, { recursive: true, force: true });
  }
}

main().catch((err) => {
  console.error('[fetch_upstream_toolchains] ERROR:', err instanceof Error ? err.message : err);
  process.exit(1);
});
