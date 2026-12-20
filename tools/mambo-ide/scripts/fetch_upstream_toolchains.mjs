#!/usr/bin/env node
// SPDX-License-Identifier: Apache-2.0
/**
 * Fetch and verify pinned upstream prebuilt Wasm toolchains from npm:
 *  - microbit-clang-wasm -> llvm-arm.wasm.gz (WASI preview1 core) + clang-res-bundle.json.gz
 *  - arm-none-eabi-gdb-wasm -> gdb.wasm.gz + gdb.js + gdb-licenses.tar.gz + gdb-manifest.json
 *
 * Every upstream binary is strictly verified against SHA-256 hashes in upstream-pins.json.
 * Optional `--smoke-test` compiles Cortex-M4F + Cortex-M7DP code, links with ld.lld, runs
 * llvm-objcopy + llvm-size via our WASI host, and verifies the gdb.wasm magic header.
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
  const only = args.only ? new Set(String(args.only).split(',')) : null;

  const pins = JSON.parse(fs.readFileSync(pinsPath, 'utf8'));
  fs.mkdirSync(outDir, { recursive: true });
  const tmpRoot = fs.mkdtempSync(path.join(os.tmpdir(), 'mambo-upstream-tc-'));

  try {
    const checksumLines = [];

    // 1. Upstream ARM LLVM/Clang/LLD/binutils WASI binary + Clang builtin headers
    if (!only || only.has('llvm')) {
      const llvmSpec = `${pins.llvmArm.package}@${pins.llvmArm.version}`;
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
      const maxPagesBytes = 25 * 1024 * 1024;
      if (wasmGz.byteLength >= maxPagesBytes) {
        throw new Error(
          `Compressed llvm-arm.wasm.gz exceeds 25 MB static limit (${(wasmGz.byteLength / 1024 / 1024).toFixed(2)} MB)`
        );
      }
      fs.writeFileSync(path.join(outDir, 'llvm-arm.wasm.gz'), wasmGz);
      checksumLines.push(`${sha256Buffer(wasmGz)}  llvm-arm.wasm.gz`);

      const { resourceVersion, files } = extractClangHeadersFromTar(resTarPath);
      const sortedFiles = {};
      for (const k of Object.keys(files).sort()) {
        sortedFiles[k] = files[k];
      }
      const resBundle = {
        schemaVersion: 1,
        source: `npm:${llvmSpec}`,
        upstream: pins.llvmArm.upstream,
        resourceVersion,
        resourceDir: `/clang/${resourceVersion}`,
        fileCount: Object.keys(sortedFiles).length,
        files: sortedFiles,
      };
      const resGz = zlib.gzipSync(Buffer.from(JSON.stringify(resBundle), 'utf8'), { level: 9, mtime: 0 });
      fs.writeFileSync(path.join(outDir, 'clang-res-bundle.json.gz'), resGz);
      checksumLines.push(`${sha256Buffer(resGz)}  clang-res-bundle.json.gz`);

      const licPath = path.join(pkgDir, 'LICENSES');
      if (fs.existsSync(licPath)) {
        fs.copyFileSync(licPath, path.join(outDir, 'llvm-LICENSES.txt'));
      }
      console.log(
        `[fetch_upstream_toolchains] Verified ${llvmSpec}: llvm-arm.wasm.gz=${(wasmGz.byteLength / 1024 / 1024).toFixed(2)} MB, clang-res-bundle.json.gz=${(resGz.byteLength / 1024).toFixed(1)} KB (${resBundle.fileCount} headers, clang ${resourceVersion})`
      );
    }

    // 2. Optional upstream arm-none-eabi-gdb-wasm (JSPI) when pinned
    const hasGdb = Boolean(pins.gdbWasm && (!only || only.has('gdb')));
    if (hasGdb) {
      const gdbSpec = `${pins.gdbWasm.package}@${pins.gdbWasm.version}`;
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
      console.log(
        `[fetch_upstream_toolchains] Verified ${gdbSpec}: gdb.wasm.gz=${(gdbWasmGz.byteLength / 1024 / 1024).toFixed(2)} MB, gdb.js=${(gdbFilesMeta['gdb.js'].size / 1024).toFixed(1)} KB`
      );
    }

    if (checksumLines.length > 0) {
      fs.writeFileSync(path.join(outDir, 'SHA256SUMS.txt'), checksumLines.join('\n') + '\n', 'utf8');
    }

    if (wantSmoke) {
      const coreDistPath = path.resolve(__dirname, '..', 'packages', 'core', 'dist', 'index.js');
      await runSmokeTest({ outDir, coreDistPath, hasGdb });
    }
  } finally {
    fs.rmSync(tmpRoot, { recursive: true, force: true });
  }
}

main().catch((err) => {
  console.error('[fetch_upstream_toolchains] ERROR:', err instanceof Error ? err.message : err);
  process.exit(1);
});
