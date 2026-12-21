#!/usr/bin/env node
// SPDX-License-Identifier: Apache-2.0
/**
 * Export a 3-tier transparent Board SDK from a standard Zephyr/Mambo west workspace.
 *
 * Usage:
 *   node export_board_sdk.mjs --workspace <dir> --board <board> --out <dir>
 *     [--build-dir <dir>] [--wasm <llvm-arm.wasm>] [--clang-res <clang-res-bundle.json.gz>]
 *
 * Outputs (each gzipped artifact strictly < 25 MB for Cloudflare Pages & GitHub Pages):
 *   - manifest.json
 *   - isa-runtime.bin.gz      (Tier-1: Cortex-M ABI archives: libc.a, libm.a, libgcc.a)
 *   - sdk-sources.json.gz     (Tier-2: headers, generated headers, linker.cmd, low-level .c/.S)
 *   - prewarmed-objs.bin.gz   (Tier-3: precompiled low-level .o cache built via llvm-arm.wasm)
 */

import { execFileSync, spawnSync } from 'node:child_process';
import crypto from 'node:crypto';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import zlib from 'node:zlib';

const SCRIPT_PATH = fileURLToPath(import.meta.url);
const PREWARM_BATCH_SIZE = 10;

const MAX_ARTIFACT_BYTES = 25 * 1024 * 1024;
const CONTAINER_MAGIC = Buffer.from('MSDK', 'ascii');
const CONTAINER_VERSION = 1;

const HEADER_EXTS = new Set(['.h', '.hpp', '.inc', '.def', '.inl']);
const SOURCE_EXTS = new Set(['.c', '.S', '.s']);
const LOW_LEVEL_SEGMENTS = [
  '/zephyr/',
  '/modules/',
  '/mambo/drivers/',
  '/mambo/lib/',
  '/mambo/boards/',
];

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

function sha256Hex(buffer) {
  return crypto.createHash('sha256').update(buffer).digest('hex');
}

function toPosix(p) {
  return p.split(path.sep).join('/');
}

function assertUnderLimit(filePath, bytes) {
  if (bytes >= MAX_ARTIFACT_BYTES) {
    throw new Error(
      `Artifact exceeds 25 MB platform limit: ${filePath} (${(bytes / 1024 / 1024).toFixed(2)} MB)`,
    );
  }
}

function writeGzipDeterministic(filePath, data) {
  const buf = Buffer.isBuffer(data) ? data : Buffer.from(data);
  const gz = zlib.gzipSync(buf, { level: 9, mtime: 0 });
  assertUnderLimit(filePath, gz.length);
  fs.writeFileSync(filePath, gz);
  return { size: gz.length, rawSize: buf.length, sha256: sha256Hex(gz) };
}

function packBinaryContainer(entries) {
  const index = [];
  const chunks = [];
  let offset = 0;

  for (const entry of entries) {
    const buf = entry.data;
    index.push({
      name: entry.name,
      ...(entry.meta || {}),
      offset,
      size: buf.length,
      sha256: sha256Hex(buf),
    });
    chunks.push(buf);
    offset += buf.length;
  }

  const headerBuf = Buffer.from(JSON.stringify({ schemaVersion: CONTAINER_VERSION, entries: index }), 'utf8');
  const preamble = Buffer.alloc(12);
  CONTAINER_MAGIC.copy(preamble, 0);
  preamble.writeUInt32LE(CONTAINER_VERSION, 4);
  preamble.writeUInt32LE(headerBuf.length, 8);
  return Buffer.concat([preamble, headerBuf, ...chunks]);
}

function splitCommandLine(cmd) {
  const tokens = [];
  let current = '';
  let quote = null;
  let escape = false;
  for (let i = 0; i < cmd.length; i++) {
    const ch = cmd[i];
    if (escape) {
      current += ch;
      escape = false;
      continue;
    }
    if (ch === '\\' && quote !== "'") {
      escape = true;
      continue;
    }
    if (quote) {
      if (ch === quote) quote = null;
      else current += ch;
      continue;
    }
    if (ch === '"' || ch === "'") {
      quote = ch;
      continue;
    }
    if (/\s/.test(ch)) {
      if (current.length > 0) {
        tokens.push(current);
        current = '';
      }
      continue;
    }
    current += ch;
  }
  if (current.length > 0) tokens.push(current);
  return tokens;
}

function findBoardYml(workspace, board) {
  const roots = [path.join(workspace, 'mambo', 'boards'), path.join(workspace, 'boards')];
  const stack = roots.filter((r) => fs.existsSync(r));
  while (stack.length > 0) {
    const dir = stack.pop();
    for (const ent of fs.readdirSync(dir, { withFileTypes: true })) {
      const full = path.join(dir, ent.name);
      if (ent.isDirectory()) {
        stack.push(full);
      } else if (ent.name === 'board.yml' && path.basename(dir) === board) {
        return full;
      }
    }
  }
  return null;
}

function parseBoardInfo(workspace, buildDir, board) {
  let fullName = board;
  let vendor = 'unknown';
  let soc = 'unknown';
  const boardYml = findBoardYml(workspace, board);
  if (boardYml) {
    const text = fs.readFileSync(boardYml, 'utf8');
    const fnMatch = text.match(/^\s*full_name:\s*(.+)$/m);
    const vendorMatch = text.match(/^\s*vendor:\s*(.+)$/m);
    const socMatch = text.match(/^\s*-\s*name:\s*(.+)$/m);
    if (fnMatch) fullName = fnMatch[1].trim().replace(/^['"]|['"]$/g, '');
    if (vendorMatch) vendor = vendorMatch[1].trim().replace(/^['"]|['"]$/g, '');
    if (socMatch) soc = socMatch[1].trim().replace(/^['"]|['"]$/g, '');
  }

  let flashBase = '0x08000000';
  const dotConfig = path.join(buildDir, 'zephyr', '.config');
  if (fs.existsSync(dotConfig)) {
    const cfg = fs.readFileSync(dotConfig, 'utf8');
    const baseMatch = cfg.match(/^CONFIG_FLASH_BASE_ADDRESS=(0x[0-9a-fA-F]+)/m);
    if (baseMatch) flashBase = baseMatch[1];
  }

  return { board, fullName, vendor, mcu: soc, flashBase };
}

function makeVirtualPathMapper(workspace, buildDir, externalIncMappings = []) {
  const wsPosix = toPosix(path.resolve(workspace)).replace(/\/+$/, '');
  const buildPosix = toPosix(path.resolve(buildDir)).replace(/\/+$/, '');
  const extNormalized = externalIncMappings.map((m) => ({
    real: toPosix(path.resolve(m.real)).replace(/\/+$/, ''),
    virtual: m.virtual.replace(/\/+$/, ''),
  }));

  return function toVirtual(rawPath) {
    if (!rawPath) return rawPath;
    const resolved = toPosix(path.resolve(rawPath));
    if (resolved === buildPosix || resolved.startsWith(`${buildPosix}/`)) {
      return `/sdk/build${resolved.slice(buildPosix.length)}`;
    }
    if (resolved === wsPosix || resolved.startsWith(`${wsPosix}/`)) {
      return `/workspace${resolved.slice(wsPosix.length)}`;
    }
    for (const m of extNormalized) {
      if (resolved === m.real || resolved.startsWith(`${m.real}/`)) {
        return `${m.virtual}${resolved.slice(m.real.length)}`;
      }
    }
    return null;
  };
}

function isConfigPicolibc(buildDir, compileEntries) {
  const dotConfig = path.join(buildDir, 'zephyr', '.config');
  if (fs.existsSync(dotConfig)) {
    const cfg = fs.readFileSync(dotConfig, 'utf8');
    if (/^CONFIG_PICOLIBC=y\b/m.test(cfg)) return true;
  }
  return compileEntries.some((e) => {
    const cmd = Array.isArray(e?.arguments) ? e.arguments.join(' ') : (e?.command || '');
    return cmd.includes('picolibc');
  });
}

function safeRealpath(dirPath) {
  try {
    return fs.realpathSync(dirPath);
  } catch {
    return path.resolve(dirPath);
  }
}

function isInsideDir(targetPath, rootDir) {
  const t = toPosix(path.resolve(targetPath)).replace(/\/+$/, '');
  const r = toPosix(path.resolve(rootDir)).replace(/\/+$/, '');
  return t === r || t.startsWith(`${r}/`);
}

function isGccPrivateIncludeDir(dirPath) {
  return toPosix(dirPath).includes('/lib/gcc/');
}

function dirHasAnyFile(dirPath) {
  try {
    return fs.statSync(dirPath).isDirectory() && fs.readdirSync(dirPath).length > 0;
  } catch {
    return false;
  }
}

function discoverExternalLibcIncludeDirs(buildDir, compileEntries, workspace) {
  const seenReal = new Set();
  const discovered = [];
  const wsAbs = path.resolve(workspace);
  const buildAbs = path.resolve(buildDir);
  const usePicolibc = isConfigPicolibc(buildDir, compileEntries);

  const firstCompiler = compileEntries[0]?.arguments?.[0] || splitCommandLine(compileEntries[0]?.command || '')[0];
  const toolchainRoot =
    firstCompiler && path.isAbsolute(firstCompiler)
      ? path.resolve(path.dirname(firstCompiler), '..')
      : null;

  const tryAdd = (rawDir) => {
    if (!rawDir) return;
    const abs = path.resolve(rawDir);
    if (isGccPrivateIncludeDir(abs)) return;
    if (isInsideDir(abs, wsAbs) || isInsideDir(abs, buildAbs)) return;
    if (!dirHasAnyFile(abs)) return;
    const canon = safeRealpath(abs);
    if (isGccPrivateIncludeDir(canon) || seenReal.has(canon)) return;
    seenReal.add(canon);
    discovered.push({
      real: abs,
      virtual: `/sdk/libc/inc${discovered.length}`,
    });
  };

  // 1. External -isystem / -I directories appearing in compile_commands.json
  for (const entry of compileEntries) {
    const baseDir = entry.directory || process.cwd();
    const tokens = Array.isArray(entry.arguments) ? entry.arguments : splitCommandLine(entry.command || '');
    for (let i = 1; i < tokens.length; i++) {
      const tok = tokens[i];
      if (tok === '-isystem' && i + 1 < tokens.length) {
        tryAdd(path.resolve(baseDir, tokens[++i]));
      } else if (tok.startsWith('-isystem') && tok.length > 8) {
        tryAdd(path.resolve(baseDir, tok.slice(8)));
      } else if (tok === '-I' && i + 1 < tokens.length) {
        tryAdd(path.resolve(baseDir, tokens[++i]));
      } else if (tok.startsWith('-I') && tok.length > 2) {
        tryAdd(path.resolve(baseDir, tok.slice(2)));
      }
    }
  }

  // 2. Zephyr SDK built-in picolibc headers (skip sys-include duplicate if picolibc/include already has string.h)
  const hasStringHInDiscovered = () =>
    fs.existsSync(path.join(buildDir, 'modules', 'picolibc', 'picolibc', 'include', 'string.h')) ||
    discovered.some((m) => fs.existsSync(path.join(m.real, 'string.h')));

  if (usePicolibc && toolchainRoot) {
    tryAdd(path.join(toolchainRoot, 'picolibc', 'include'));
    if (!hasStringHInDiscovered()) {
      tryAdd(path.join(toolchainRoot, 'picolibc', 'arm-zephyr-eabi', 'sys-include'));
    }
  }

  // 3. Probe --sysroot=<dir> candidates only if string.h is still missing
  if (!hasStringHInDiscovered()) {
    for (const entry of compileEntries) {
      const tokens = Array.isArray(entry.arguments) ? entry.arguments : splitCommandLine(entry.command || '');
      for (const tok of tokens) {
        if (tok.startsWith('--sysroot=')) {
          const sysroot = tok.slice('--sysroot='.length);
          if (usePicolibc) tryAdd(path.join(sysroot, 'picolibc', 'include'));
          if (!usePicolibc) tryAdd(path.join(sysroot, 'include'));
        }
      }
    }
  }

  // 4. Fallback to toolchain arm-zephyr-eabi/include if no string.h found anywhere yet
  if (!hasStringHInDiscovered() && toolchainRoot) {
    tryAdd(path.join(toolchainRoot, 'arm-zephyr-eabi', 'include'));
  }

  return discovered;
}

function normalizeFlagToken(token, baseDir, mapToVirtual) {
  const resolveAndMap = (p) => {
    const abs = path.isAbsolute(p) ? p : path.resolve(baseDir, p);
    return mapToVirtual(abs) || toPosix(abs);
  };

  if (token.startsWith('-I') && token.length > 2) {
    return `-I${resolveAndMap(token.slice(2))}`;
  }
  if (token.startsWith('-isystem') && token.length > 8) {
    return `-isystem${resolveAndMap(token.slice(8))}`;
  }
  if (token.startsWith('-imacros') && token.length > 8) {
    return `-imacros${resolveAndMap(token.slice(8))}`;
  }
  if (token.startsWith('-include') && token.length > 8) {
    return `-include${resolveAndMap(token.slice(8))}`;
  }
  return token;
}

function parseCompileEntry(entry, mapToVirtual) {
  const baseDir = entry.directory || process.cwd();
  const tokens = Array.isArray(entry.arguments)
    ? entry.arguments
    : splitCommandLine(entry.command || '');

  const flags = [];
  const defines = [];
  const includes = [];
  const forceIncludes = [];
  const sourceAbs = path.resolve(baseDir, entry.file);

  for (let i = 1; i < tokens.length; i++) {
    const tok = tokens[i];
    if (tok === '-c' || tok === '-o' || tok === '-MF' || tok === '-MT' || tok === '-MQ') {
      if (tok !== '-c') i++;
      continue;
    }
    if (tok === '-MD' || tok === '-MMD' || tok === '-MP') continue;
    if (tok === sourceAbs || path.resolve(baseDir, tok) === sourceAbs) continue;
    if (tok === '-D' && i + 1 < tokens.length) {
      defines.push(`-D${tokens[++i]}`);
      continue;
    }
    if (tok.startsWith('-D')) {
      defines.push(tok);
      continue;
    }
    if (tok === '-I' && i + 1 < tokens.length) {
      const incPath = path.resolve(baseDir, tokens[++i]);
      includes.push({ real: incPath, virtual: mapToVirtual(incPath) });
      continue;
    }
    if (tok.startsWith('-I') && tok.length > 2) {
      const incPath = path.resolve(baseDir, tok.slice(2));
      includes.push({ real: incPath, virtual: mapToVirtual(incPath) });
      continue;
    }
    if (tok === '-isystem' && i + 1 < tokens.length) {
      const incPath = path.resolve(baseDir, tokens[++i]);
      includes.push({ real: incPath, virtual: mapToVirtual(incPath), system: true });
      continue;
    }
    if ((tok === '-imacros' || tok === '-include') && i + 1 < tokens.length) {
      const hdrPath = path.resolve(baseDir, tokens[++i]);
      forceIncludes.push({ flag: tok, real: hdrPath, virtual: mapToVirtual(hdrPath) });
      continue;
    }
    if (tok.startsWith('-imacros') || tok.startsWith('-include')) {
      const flag = tok.startsWith('-imacros') ? '-imacros' : '-include';
      const hdrPath = path.resolve(baseDir, tok.slice(flag.length));
      forceIncludes.push({ flag, real: hdrPath, virtual: mapToVirtual(hdrPath) });
      continue;
    }
    if (tok.startsWith('--sysroot=') || tok.startsWith('-fmacro-prefix-map=')) continue;
    if (tok.startsWith('-specs=') || tok.startsWith('-param')) continue;
    // Guard against unquoted spaces in CMake `-o` paths (e.g. "modules/ARES framework/.../foo.c.obj")
    if (/\.(obj|o)$/i.test(tok) && !tok.startsWith('-')) continue;
    if (entry.output && tok.includes('/') && entry.output.includes(tok) && !tok.startsWith('-')) continue;
    flags.push(normalizeFlagToken(tok, baseDir, mapToVirtual));
  }

  const rawOutput = entry.output || '';
  const outputReal = rawOutput ? (path.isAbsolute(rawOutput) ? path.resolve(rawOutput) : path.resolve(baseDir, rawOutput)) : null;

  return {
    sourceReal: sourceAbs,
    sourceVirtual: mapToVirtual(sourceAbs),
    rawOutput,
    outputReal,
    flags,
    defines,
    includes,
    forceIncludes,
  };
}

function intersectOrdered(lists) {
  if (lists.length === 0) return [];
  const sets = lists.slice(1).map((list) => new Set(list));
  const seen = new Set();
  const out = [];
  for (const item of lists[0]) {
    if (seen.has(item)) continue;
    seen.add(item);
    if (sets.every((s) => s.has(item))) out.push(item);
  }
  return out;
}

function isLowLevelSource(virtualPath) {
  if (!virtualPath) return false;
  if (virtualPath.includes('/samples/') || virtualPath.includes('/tests/')) return false;
  if (virtualPath.endsWith('/main.c')) return false;
  if (virtualPath.startsWith('/sdk/build/')) return true;
  return LOW_LEVEL_SEGMENTS.some((seg) => virtualPath.includes(seg));
}

function extractArchFlags(compileEntries) {
  const firstEntry = compileEntries.find((e) => !/offsets|empty_file/.test(e.file || '')) || compileEntries[0];
  const tokens = Array.isArray(firstEntry?.arguments)
    ? firstEntry.arguments
    : splitCommandLine(firstEntry?.command || '');
  const archFlags = [];
  for (const tok of tokens) {
    if (
      tok === '-mthumb' ||
      tok.startsWith('-mcpu=') ||
      tok.startsWith('-mabi=') ||
      tok.startsWith('-mfpu=') ||
      tok.startsWith('-mfloat-abi=')
    ) {
      if (!archFlags.includes(tok)) archFlags.push(tok);
    }
  }
  return archFlags;
}

function queryCompilerLibPath(compiler, args) {
  if (!compiler || !path.isAbsolute(compiler) || !fs.existsSync(compiler)) return null;
  try {
    const out = execFileSync(compiler, args, {
      encoding: 'utf8',
      stdio: ['ignore', 'pipe', 'ignore'],
    }).trim();
    if (out && fs.existsSync(out) && fs.statSync(out).isFile()) {
      return path.resolve(out);
    }
  } catch {
    // ignore and fallback
  }
  return null;
}

function collectRuntimeArchives(buildDir, compileEntries) {
  const resolvedByName = new Map();
  const wantedNames = ['libc.a', 'libm.a', 'libgcc.a'];
  const firstCompiler = compileEntries[0]?.arguments?.[0] || splitCommandLine(compileEntries[0]?.command || '')[0];
  const archFlags = extractArchFlags(compileEntries);

  // 1. Highest priority for libc.a: Zephyr's board-specific picolibc/libc.a
  const picolibcPath = path.join(buildDir, 'modules', 'picolibc', 'libc.a');
  if (fs.existsSync(picolibcPath)) {
    resolvedByName.set('libc.a', picolibcPath);
  }

  // 1b. If CONFIG_PICOLIBC=y and no build-local libc.a, resolve Zephyr SDK picolibc multilib archives first
  if (isConfigPicolibc(buildDir, compileEntries) && firstCompiler) {
    const toolchainRoot = path.resolve(path.dirname(firstCompiler), '..');
    let multiDir = '';
    if (path.isAbsolute(firstCompiler) && fs.existsSync(firstCompiler)) {
      try {
        multiDir = execFileSync(firstCompiler, [...archFlags, '-print-multi-directory'], {
          encoding: 'utf8',
          stdio: ['ignore', 'pipe', 'ignore'],
        }).trim();
      } catch {
        multiDir = '';
      }
    }
    const picoLibRoots = [];
    if (multiDir && multiDir !== '.') {
      picoLibRoots.push(path.join(toolchainRoot, 'picolibc', 'arm-zephyr-eabi', 'lib', multiDir));
    }
    picoLibRoots.push(path.join(toolchainRoot, 'picolibc', 'arm-zephyr-eabi', 'lib'));
    for (const root of picoLibRoots) {
      for (const name of ['libc.a', 'libm.a']) {
        if (resolvedByName.has(name)) continue;
        const candidate = path.join(root, name);
        if (fs.existsSync(candidate) && fs.statSync(candidate).isFile()) {
          resolvedByName.set(name, path.resolve(candidate));
        }
      }
    }
  }

  // 2. Exact multilib resolution via compiler -print-file-name / -print-libgcc-file-name
  if (firstCompiler) {
    if (!resolvedByName.has('libc.a')) {
      const p = queryCompilerLibPath(firstCompiler, [...archFlags, '-print-file-name=libc.a']);
      if (p) resolvedByName.set('libc.a', p);
    }
    const libgccPath = queryCompilerLibPath(firstCompiler, [...archFlags, '-print-libgcc-file-name']);
    if (libgccPath) resolvedByName.set('libgcc.a', libgccPath);
    const libmPath = queryCompilerLibPath(firstCompiler, [...archFlags, '-print-file-name=libm.a']);
    if (libmPath) resolvedByName.set('libm.a', libmPath);
  }

  // 3. Fallback search only for any archive not resolved above
  if (resolvedByName.size < wantedNames.length) {
    const searchDirs = new Set();
    const linkTxt = path.join(buildDir, 'CMakeFiles', 'zephyr_final.dir', 'link.txt');
    if (fs.existsSync(linkTxt)) {
      const text = fs.readFileSync(linkTxt, 'utf8');
      for (const m of text.matchAll(/(\/[^\s'"]+\/(?:libc|libm|libgcc)\.a)/g)) {
        const name = path.basename(m[1]);
        if (!resolvedByName.has(name) && fs.existsSync(m[1])) resolvedByName.set(name, m[1]);
      }
      for (const m of text.matchAll(/-L([^\s'"]+)/g)) {
        if (fs.existsSync(m[1])) searchDirs.add(m[1]);
      }
    }
    for (const dir of searchDirs) {
      for (const name of wantedNames) {
        if (resolvedByName.has(name)) continue;
        const full = path.join(dir, name);
        if (fs.existsSync(full)) resolvedByName.set(name, full);
      }
    }
  }

  const out = [];
  for (const name of wantedNames) {
    const found = resolvedByName.get(name);
    if (found) {
      out.push({
        name,
        data: fs.readFileSync(found),
        meta: { abi: 'cortex-m-picolibc', archFlags: archFlags.join(' ') },
      });
    }
  }
  return out;
}

function sanitizeFlagsForClang(flags) {
  const out = [];
  const skipExact = new Set([
    '-mfp16-format=ieee',
    '-fno-printf-return-value',
    '-fno-reorder-functions',
    '-fconserve-stack',
    '-fno-freestanding',
    '-mthumb-interwork',
    '-fno-defer-pop',
    '-fno-ipa-sra',
    '-fno-tree-scev-cprop',
    '-fno-tree-loop-distribute-patterns',
    '-fno-reorder-blocks',
    '-fno-check-new',
    '-fno-threadsafe-statics',
    '-Werror=implicit-int',
    '-save-temps',
  ]);
  const skipPrefixes = [
    '-save-temps=',
    '--param=',
    '-mfp16-format=',
    '-specs=',
    '--sysroot=',
    '-fmacro-prefix-map=',
    '-ffile-prefix-map=',
    '-fdebug-prefix-map=',
    '-Wlogical-op',
    '-Wduplicated-cond',
    '-Wno-unused-but-set-variable',
    '-falign-functions=',
    '-falign-jumps=',
    '-falign-loops=',
    '-falign-labels=',
    '-fconcepts-diagnostics-depth=',
  ];
  const seenForceInc = new Set();
  for (let i = 0; i < flags.length; i++) {
    const tok = flags[i];
    if (tok === '--param' && i + 1 < flags.length) {
      i++;
      continue;
    }
    if (skipExact.has(tok)) continue;
    if (skipPrefixes.some((p) => tok.startsWith(p))) continue;
    if (tok.startsWith('-imacros') || tok.startsWith('-include')) {
      if (seenForceInc.has(tok)) continue;
      seenForceInc.add(tok);
    }
    out.push(tok);
  }
  return out;
}

function getGitHead(repoDir) {
  if (!repoDir || !fs.existsSync(path.join(repoDir, '.git'))) return null;
  try {
    return execFileSync('git', ['-C', repoDir, 'rev-parse', 'HEAD'], {
      encoding: 'utf8',
      stdio: ['ignore', 'pipe', 'ignore'],
    }).trim();
  } catch {
    return null;
  }
}

function detectWestPythonDir() {
  for (const py of ['python3', 'python']) {
    try {
      const out = execFileSync(
        py,
        ['-c', 'import os, west; print(os.path.dirname(west.__file__))'],
        { encoding: 'utf8', stdio: ['ignore', 'pipe', 'ignore'] },
      ).trim();
      if (out && fs.existsSync(out)) return out;
    } catch {
      // try next interpreter
    }
  }
  return null;
}

function detectKconfiglibPythonDir() {
  for (const py of ['python3', 'python']) {
    try {
      const out = execFileSync(
        py,
        ['-c', 'import os, kconfiglib; print(os.path.abspath(kconfiglib.__file__))'],
        { encoding: 'utf8', stdio: ['ignore', 'pipe', 'ignore'] },
      ).trim();
      if (out && fs.existsSync(out)) {
        if (path.basename(out) === '__init__.py') {
          return { kind: 'dir', path: path.dirname(out) };
        }
        return { kind: 'file', path: out };
      }
    } catch {
      // try next interpreter
    }
  }
  return null;
}

const CORE_DTS_BINDING_SUBDIRS = [
  'base',
  'gpio',
  'spi',
  'i2c',
  'can',
  'serial',
  'pwm',
  'adc',
  'clock',
  'pinctrl',
  'dma',
  'arm',
  'st',
];

function collectPythonInternals(workspace) {
  const pyFiles = {};
  const MAX_PY_FILE_BYTES = 512 * 1024;
  let totalBytes = 0;
  const MAX_TOTAL_BYTES = 8 * 1024 * 1024;

  function addPyFile(realPath, virtualPath) {
    if (totalBytes >= MAX_TOTAL_BYTES) return;
    if (!fs.existsSync(realPath) || pyFiles[virtualPath] !== undefined) return;
    let stat;
    try {
      stat = fs.statSync(realPath);
    } catch {
      return;
    }
    if (!stat.isFile() || stat.size > MAX_PY_FILE_BYTES) return;
    const text = fs.readFileSync(realPath, 'utf8');
    pyFiles[virtualPath] = text;
    totalBytes += stat.size;
  }

  function scanTree(rootDir, virtualPrefix, allowedExts) {
    if (!rootDir || !fs.existsSync(rootDir)) return;
    const stack = [rootDir];
    while (stack.length > 0 && totalBytes < MAX_TOTAL_BYTES) {
      const cur = stack.pop();
      let entries;
      try {
        entries = fs.readdirSync(cur, { withFileTypes: true });
      } catch {
        continue;
      }
      for (const ent of entries) {
        const full = path.join(cur, ent.name);
        if (ent.isDirectory()) {
          if (ent.name === '__pycache__' || ent.name === '.git' || ent.name === 'tests') continue;
          stack.push(full);
        } else if (allowedExts.has(path.extname(ent.name))) {
          const rel = toPosix(path.relative(rootDir, full));
          addPyFile(full, `${virtualPrefix}/${rel}`);
        }
      }
    }
  }

  const pyExts = new Set(['.py', '.yml', '.yaml']);
  const westDir = detectWestPythonDir();
  if (westDir) {
    scanTree(westDir, '/sdk/python/west', new Set(['.py']));
  }

  const kconfiglibLoc = detectKconfiglibPythonDir();
  if (kconfiglibLoc) {
    if (kconfiglibLoc.kind === 'dir') {
      scanTree(kconfiglibLoc.path, '/sdk/python/kconfiglib', new Set(['.py']));
    } else {
      addPyFile(kconfiglibLoc.path, '/sdk/python/kconfiglib/kconfiglib.py');
      addPyFile(kconfiglibLoc.path, '/sdk/python/kconfiglib.py');
    }
  }

  const zephyrScripts = path.join(workspace, 'zephyr', 'scripts');
  if (fs.existsSync(zephyrScripts)) {
    scanTree(path.join(zephyrScripts, 'west_commands'), '/sdk/python/zephyr/scripts/west_commands', pyExts);
    scanTree(
      path.join(zephyrScripts, 'dts', 'python-devicetree', 'src', 'devicetree'),
      '/sdk/python/zephyr/scripts/dts/python-devicetree/src/devicetree',
      new Set(['.py']),
    );
    addPyFile(path.join(zephyrScripts, 'dts', 'gen_defines.py'), '/sdk/python/zephyr/scripts/dts/gen_defines.py');
    scanTree(path.join(zephyrScripts, 'kconfig'), '/sdk/python/zephyr/scripts/kconfig', new Set(['.py']));
    addPyFile(
      path.join(zephyrScripts, 'build', 'gen_isr_tables.py'),
      '/sdk/python/zephyr/scripts/build/gen_isr_tables.py',
    );
    addPyFile(path.join(zephyrScripts, 'west-commands.yml'), '/sdk/python/zephyr/scripts/west-commands.yml');
  }

  const mamboDir = fs.existsSync(path.join(workspace, 'mambo')) ? path.join(workspace, 'mambo') : workspace;
  scanTree(path.join(mamboDir, 'scripts'), '/sdk/python/mambo/scripts', pyExts);
  addPyFile(path.join(mamboDir, 'west.yml'), '/sdk/python/mambo/west.yml');

  // Within remaining budget (< MAX_TOTAL_BYTES, strictly under 25 MB compressed SDK limit),
  // export core Zephyr & Mambo Devicetree YAML bindings so browser Pyodide edtlib can regenerate headers.
  const yamlExts = new Set(['.yaml', '.yml']);
  const zephyrBindingsDir = path.join(workspace, 'zephyr', 'dts', 'bindings');
  if (fs.existsSync(zephyrBindingsDir) && totalBytes < MAX_TOTAL_BYTES) {
    let rootEntries = [];
    try {
      rootEntries = fs.readdirSync(zephyrBindingsDir, { withFileTypes: true });
    } catch {
      rootEntries = [];
    }
    for (const ent of rootEntries) {
      if (totalBytes >= MAX_TOTAL_BYTES) break;
      if (ent.isFile() && yamlExts.has(path.extname(ent.name))) {
        addPyFile(
          path.join(zephyrBindingsDir, ent.name),
          `/sdk/python/zephyr/dts/bindings/${ent.name}`,
        );
      }
    }
    for (const sub of CORE_DTS_BINDING_SUBDIRS) {
      if (totalBytes >= MAX_TOTAL_BYTES) break;
      const subDir = path.join(zephyrBindingsDir, sub);
      if (fs.existsSync(subDir)) {
        scanTree(subDir, `/sdk/python/zephyr/dts/bindings/${sub}`, yamlExts);
      }
    }
  }

  const mamboBindingsDir = path.join(mamboDir, 'dts', 'bindings');
  if (fs.existsSync(mamboBindingsDir) && totalBytes < MAX_TOTAL_BYTES) {
    scanTree(mamboBindingsDir, '/sdk/python/mambo/dts/bindings', yamlExts);
  }

  return pyFiles;
}

function collectGeneratedDir(files, dirPath, virtualPrefix) {
  if (!fs.existsSync(dirPath)) return;
  const stack = [dirPath];
  while (stack.length > 0) {
    const cur = stack.pop();
    let entries;
    try {
      entries = fs.readdirSync(cur, { withFileTypes: true });
    } catch {
      continue;
    }
    for (const ent of entries) {
      const full = path.join(cur, ent.name);
      if (ent.isDirectory()) {
        stack.push(full);
      } else {
        const stat = fs.statSync(full);
        if (stat.isFile() && stat.size <= 12 * 1024 * 1024) {
          const ext = path.extname(ent.name);
          if (['.h', '.inc', '.c', '.dts', '.cmd', '.conf', '.json', '.py', '.txt'].includes(ext) || ent.name === '.config') {
            const rel = toPosix(path.relative(dirPath, full));
            const vPath = `${virtualPrefix}/${rel}`;
            if (files[vPath] === undefined) {
              files[vPath] = fs.readFileSync(full, 'utf8');
            }
          }
        }
      }
    }
  }
}

function findNativeObjectForSource(buildDir, sourceVirtual) {
  const rel = sourceVirtual.replace(/^\/+/, '');
  const baseName = path.basename(rel);
  const stack = [path.join(buildDir, 'zephyr')];
  while (stack.length > 0) {
    const cur = stack.pop();
    if (!fs.existsSync(cur)) continue;
    let entries;
    try {
      entries = fs.readdirSync(cur, { withFileTypes: true });
    } catch {
      continue;
    }
    for (const ent of entries) {
      const full = path.join(cur, ent.name);
      if (ent.isDirectory()) {
        stack.push(full);
      } else if (ent.name === `${baseName}.obj` || ent.name === `${baseName}.o`) {
        return full;
      }
    }
  }
  return null;
}

function collectSdkSources(workspace, parsedEntries, buildDir, mapToVirtual, externalIncMappings = []) {
  const files = {};
  const scannedDirs = new Set();

  function addFile(realPath, virtualPath) {
    if (!virtualPath || files[virtualPath] !== undefined) return;
    if (!fs.existsSync(realPath)) return;
    const stat = fs.statSync(realPath);
    if (!stat.isFile() || stat.size > 12 * 1024 * 1024) return;
    files[virtualPath] = fs.readFileSync(realPath, 'utf8');
  }

  function scanHeaderDir(dirPath) {
    if (!fs.existsSync(dirPath) || scannedDirs.has(dirPath)) return;
    scannedDirs.add(dirPath);
    const stack = [dirPath];
    while (stack.length > 0) {
      const cur = stack.pop();
      let entries;
      try {
        entries = fs.readdirSync(cur, { withFileTypes: true });
      } catch {
        continue;
      }
      for (const ent of entries) {
        const full = path.join(cur, ent.name);
        if (ent.isDirectory()) {
          if (ent.name === '.git' || ent.name === 'node_modules') continue;
          stack.push(full);
        } else if (HEADER_EXTS.has(path.extname(ent.name))) {
          addFile(full, mapToVirtual(full));
        }
      }
    }
  }

  for (const m of externalIncMappings) {
    scanHeaderDir(m.real);
  }

  for (const entry of parsedEntries) {
    for (const inc of entry.includes) {
      if (inc.virtual) scanHeaderDir(inc.real);
    }
    for (const fi of entry.forceIncludes) {
      if (fi.virtual) addFile(fi.real, fi.virtual);
    }
    if (isLowLevelSource(entry.sourceVirtual) && SOURCE_EXTS.has(path.extname(entry.sourceReal))) {
      addFile(entry.sourceReal, entry.sourceVirtual);
      // Scan sibling local headers (e.g., zephyr/lib/heap/heap.h)
      scanHeaderDir(path.dirname(entry.sourceReal));
    }
  }

  // Export baseline config/DTS/generated artifacts so browser builds can inspect & merge deterministically
  addFile(path.join(buildDir, 'zephyr', '.config'), '/sdk/build/zephyr/.config');
  addFile(path.join(buildDir, 'zephyr', 'zephyr.dts'), '/sdk/build/zephyr/zephyr.dts');
  addFile(path.join(buildDir, 'zephyr', 'linker.cmd'), '/sdk/build/zephyr/linker.cmd');
  collectGeneratedDir(files, path.join(buildDir, 'zephyr', 'include', 'generated'), '/sdk/build/zephyr/include/generated');
  collectGeneratedDir(files, path.join(buildDir, 'zephyr', 'misc', 'generated'), '/sdk/build/zephyr/misc/generated');

  // Export west, Zephyr west_commands/dts/kconfig, and Mambo scripts for transparent inspection & Pyodide execution
  const pythonFiles = collectPythonInternals(workspace);
  Object.assign(files, pythonFiles);

  const sorted = {};
  for (const key of Object.keys(files).sort()) {
    sorted[key] = files[key];
  }
  return { files: sorted, pythonFileCount: Object.keys(pythonFiles).length };
}

function materializeVirtualFiles(rootDir, fileMap) {
  for (const [vPath, content] of Object.entries(fileMap)) {
    const dest = path.join(rootDir, vPath.replace(/^\/+/, ''));
    fs.mkdirSync(path.dirname(dest), { recursive: true });
    fs.writeFileSync(dest, content, 'utf8');
  }
}

async function runPrewarmBatch(taskFilePath) {
  const { WASI } = await import('node:wasi');
  const task = JSON.parse(fs.readFileSync(taskFilePath, 'utf8'));
  const wasmBytes = fs.readFileSync(task.wasmPath);
  const wasmModule = await WebAssembly.compile(wasmBytes);
  const results = [];

  for (const rule of task.batchRules) {
    const isAsm = /\.(S|s)$/.test(rule.source);
    const outName = rule.outName;
    const args = [
      'clang',
      '--target=thumbv7em-none-eabihf',
      ...task.resourceDirArgs,
      ...sanitizeFlagsForClang(task.commonFlags),
      ...sanitizeFlagsForClang(rule.flags),
      ...task.commonDefines,
      ...rule.defines,
      ...task.commonIncludes.map((inc) => `-I${inc}`),
      ...rule.includes.map((inc) => `-I${inc}`),
      ...(isAsm ? ['-x', 'assembler-with-cpp'] : []),
      '-c',
      rule.source,
      '-o',
      '-',
    ];

    const outFile = path.join(task.objDir, outName);
    const outFd = fs.openSync(outFile, 'w');
    const wasi = new WASI({
      version: 'preview1',
      args,
      stdout: outFd,
      returnOnExit: true,
      preopens: {
        '/workspace': path.join(task.tempRoot, 'workspace'),
        '/sdk': path.join(task.tempRoot, 'sdk'),
        '/objs': task.objDir,
        '/tmp': task.tmpDir,
        ...(task.resourceDirArgs.length ? { '/clang': path.join(task.tempRoot, 'clang') } : {}),
      },
    });

    const instance = await WebAssembly.instantiate(wasmModule, {
      wasi_snapshot_preview1: wasi.wasiImport,
    });

    let ok = false;
    let exitCode = 1;
    try {
      exitCode = wasi.start(instance);
    } catch {
      ok = false;
    } finally {
      fs.closeSync(outFd);
    }
    if (exitCode === 0 && fs.existsSync(outFile)) {
      const stat = fs.statSync(outFile);
      if (stat.size >= 4) {
        const hdr = Buffer.alloc(4);
        const rfd = fs.openSync(outFile, 'r');
        fs.readSync(rfd, hdr, 0, 4, 0);
        fs.closeSync(rfd);
        ok = hdr[0] === 0x7f && hdr[1] === 0x45 && hdr[2] === 0x4c && hdr[3] === 0x46;
      }
    }
    if (!ok && fs.existsSync(outFile)) {
      fs.unlinkSync(outFile);
    }
    results.push({
      source: rule.source,
      outName,
      ok,
      exitCode,
      kind: isAsm ? 'wasm-asm' : 'wasm-c',
    });
  }

  fs.writeFileSync(`${taskFilePath}.out`, JSON.stringify(results), 'utf8');
}

async function prewarmObjectsWithWasm({ wasmPath, clangResPath, buildDir, sourceRules, commonFlags, commonDefines, commonIncludes, sdkFiles }) {
  const tempRoot = fs.mkdtempSync(path.join(os.tmpdir(), 'mambo-prewarm-'));
  const objDir = path.join(tempRoot, 'objs');
  const tmpDir = path.join(tempRoot, 'tmp');
  const batchDir = path.join(tempRoot, 'batches');
  fs.mkdirSync(objDir, { recursive: true });
  fs.mkdirSync(tmpDir, { recursive: true });
  fs.mkdirSync(batchDir, { recursive: true });

  try {
    materializeVirtualFiles(tempRoot, sdkFiles);

    let resourceDirArgs = [];
    if (clangResPath && fs.existsSync(clangResPath)) {
      const bundle = JSON.parse(zlib.gunzipSync(fs.readFileSync(clangResPath)).toString('utf8'));
      const rawFiles = bundle.files && typeof bundle.files === 'object' ? bundle.files : bundle;
      const ver = bundle.resourceVersion || 'resource';
      const resMount = path.join(tempRoot, 'clang', ver);
      let incSubdir = `/clang/${ver}/include`;
      for (const [rel, content] of Object.entries(rawFiles)) {
        if (typeof content !== 'string') continue;
        const cleanRel = rel.replace(/^clang-res\//, '').replace(/^\/+/, '');
        const dest = path.join(resMount, cleanRel);
        fs.mkdirSync(path.dirname(dest), { recursive: true });
        fs.writeFileSync(dest, content, 'utf8');
      }
      if (!fs.existsSync(path.join(resMount, 'include', 'stddef.h'))) {
        incSubdir = `/clang/${ver}`;
      }
      resourceDirArgs = ['-resource-dir', `/clang/${ver}`, '-isystem', incSubdir];
    }

    const dedupedRules = [];
    const seen = new Set();
    for (const rule of sourceRules) {
      const isAsm = /\.(S|s)$/.test(rule.source);
      const isC = rule.source.endsWith('.c');
      if ((!isC && !isAsm) || seen.has(rule.source)) continue;
      seen.add(rule.source);
      const outName = `${sha256Hex(Buffer.from(rule.source)).slice(0, 16)}.o`;
      dedupedRules.push({ ...rule, outName, isAsm });
    }

    const ruleBySource = new Map(dedupedRules.map((r) => [r.source, r]));
    const cRulesForWasm = dedupedRules.filter((r) => !r.isAsm);
    const batchResultMap = new Map();

    // Run WASI clang in isolated child processes per batch so 4GB Wasm guard pages are reclaimed cleanly.
    // Assembly (.S/.s) files skip WASI driver because WASI cannot spawn an external assembler subprocess.
    for (let i = 0; i < cRulesForWasm.length; i += PREWARM_BATCH_SIZE) {
      const batchRules = cRulesForWasm.slice(i, i + PREWARM_BATCH_SIZE).map((r) => ({
        source: r.source,
        outName: r.outName,
        flags: r.flags,
        defines: r.defines,
        includes: r.includes,
      }));
      const batchIdx = Math.floor(i / PREWARM_BATCH_SIZE);
      const taskFile = path.join(batchDir, `batch-${batchIdx}.json`);
      fs.writeFileSync(
        taskFile,
        JSON.stringify({
          wasmPath,
          tempRoot,
          objDir,
          tmpDir,
          resourceDirArgs,
          commonFlags,
          commonDefines,
          commonIncludes,
          batchRules,
        }),
        'utf8',
      );
      const child = spawnSync(process.execPath, [SCRIPT_PATH, '--prewarm-batch', taskFile], {
        encoding: 'utf8',
        stdio: ['ignore', 'pipe', 'pipe'],
      });
      if (child.stderr && child.stderr.trim()) {
        process.stderr.write(child.stderr);
      }
      const outFile = `${taskFile}.out`;
      if (fs.existsSync(outFile)) {
        const parsed = JSON.parse(fs.readFileSync(outFile, 'utf8'));
        for (const res of parsed) {
          batchResultMap.set(res.source, res);
        }
      } else if (child.status !== 0) {
        console.warn(`[export_board_sdk] Prewarm batch ${batchIdx} exited abnormally (status=${child.status}, signal=${child.signal})`);
      }
    }

    const entries = [];
    let wasmCount = 0;
    let fallbackCount = 0;

    for (const rule of dedupedRules) {
      const outFile = path.join(objDir, rule.outName);
      const res = batchResultMap.get(rule.source);
      let kind = rule.isAsm ? 'wasm-asm' : 'wasm-c';
      let builtBytes = null;

      if (!rule.isAsm && res?.ok === true && fs.existsSync(outFile)) {
        const candidate = fs.readFileSync(outFile);
        if (isCompleteArmRelocatableElf(candidate)) {
          builtBytes = candidate;
          wasmCount++;
        }
      }
      if (!builtBytes) {
        if (rule.outputReal && fs.existsSync(rule.outputReal)) {
          builtBytes = fs.readFileSync(rule.outputReal);
          kind = rule.isAsm ? 'native-asm-fallback' : 'native-obj-fallback';
          fallbackCount++;
        } else if (buildDir) {
          const nativeObj = findNativeObjectForSource(buildDir, rule.source);
          if (nativeObj) {
            builtBytes = fs.readFileSync(nativeObj);
            kind = rule.isAsm ? 'native-asm-fallback' : 'native-obj-fallback';
            fallbackCount++;
          }
        }
        if (!builtBytes) {
          console.warn(`[export_board_sdk] Skipping prewarm for ${rule.source} (exit=${res?.exitCode ?? 'batch-crash'})`);
          continue;
        }
      }

      entries.push({
        name: rule.outName,
        data: builtBytes,
        meta: {
          source: rule.source,
          flagsHash: ruleBySource.get(rule.source).flagsHash,
          kind,
        },
      });
    }

    console.log(`[export_board_sdk] Prewarm summary: wasm=${wasmCount}, fallback=${fallbackCount}, total=${entries.length}`);
    return entries;
  } finally {
    fs.rmSync(tempRoot, { recursive: true, force: true });
  }
}

function isCompleteArmRelocatableElf(buf) {
  if (!buf || buf.length < 52) return false;
  if (buf[0] !== 0x7f || buf[1] !== 0x45 || buf[2] !== 0x4c || buf[3] !== 0x46) return false;
  if (buf[4] !== 1 || buf[5] !== 1) return false; // ELFCLASS32, ELFDATA2LSB
  if (buf.readUInt16LE(16) !== 1 || buf.readUInt16LE(18) !== 40) return false; // ET_REL, EM_ARM
  const eShoff = buf.readUInt32LE(32);
  const eShentsize = buf.readUInt16LE(46);
  const eShnum = buf.readUInt16LE(48);
  if (eShnum === 0 || eShoff < 52 || eShentsize < 40) return false;
  if (eShoff + eShnum * eShentsize > buf.length) return false;
  for (let i = 0; i < eShnum; i++) {
    const sh = eShoff + i * eShentsize;
    const shType = buf.readUInt32LE(sh + 4);
    const shOffset = buf.readUInt32LE(sh + 16);
    const shSize = buf.readUInt32LE(sh + 20);
    if (shType !== 8 /* SHT_NOBITS */ && shSize > 0 && shOffset + shSize > buf.length) {
      return false;
    }
  }
  return true;
}

async function main() {
  if (process.argv[2] === '--prewarm-batch' && process.argv[3]) {
    await runPrewarmBatch(process.argv[3]);
    return;
  }

  const args = parseArgs(process.argv);
  const workspace = path.resolve(args.workspace || '');
  const board = args.board;
  const outDir = path.resolve(args.out || '');
  const buildDir = path.resolve(args['build-dir'] || path.join(workspace, 'build'));
  const wasmPath = args.wasm ? path.resolve(args.wasm) : null;
  const clangResPath = args['clang-res'] ? path.resolve(args['clang-res']) : null;

  if (!args.workspace || !board || !args.out) {
    throw new Error(
      'Usage: export_board_sdk.mjs --workspace <dir> --board <board> --out <dir> [--build-dir <dir>] [--wasm <llvm-arm.wasm>] [--clang-res <clang-res-bundle.json.gz>]',
    );
  }

  const compileCommandsPath = path.join(buildDir, 'compile_commands.json');
  if (!fs.existsSync(compileCommandsPath)) {
    throw new Error(`Missing compile_commands.json: ${compileCommandsPath}`);
  }

  fs.mkdirSync(outDir, { recursive: true });
  const compileCommands = JSON.parse(fs.readFileSync(compileCommandsPath, 'utf8'));
  const externalIncMappings = discoverExternalLibcIncludeDirs(buildDir, compileCommands, workspace);
  if (externalIncMappings.length > 0) {
    console.log(
      `[export_board_sdk] External libc include mappings: ${externalIncMappings.map((m) => `${m.real} -> ${m.virtual}`).join(', ')}`,
    );
  }
  const mapToVirtual = makeVirtualPathMapper(workspace, buildDir, externalIncMappings);
  const boardInfo = parseBoardInfo(workspace, buildDir, board);
  const parsedEntries = compileCommands.map((e) => parseCompileEntry(e, mapToVirtual));
  // Filter out zephyr_pre0.dir placeholders and deduplicate by sourceVirtual (preferring zephyr_final.dir)
  const lowLevelBySource = new Map();
  for (const e of parsedEntries) {
    if (!isLowLevelSource(e.sourceVirtual)) continue;
    if (e.rawOutput.includes('zephyr_pre0.dir')) continue;
    if (e.sourceVirtual.endsWith('/empty_file.c')) continue;
    // Exclude Zephyr pre-link stub isr_tables.c; keep generated /sdk/build/zephyr/isr_tables.c for zephyr_final
    if (e.sourceVirtual.endsWith('/zephyr/arch/common/isr_tables.c')) continue;
    const prev = lowLevelBySource.get(e.sourceVirtual);
    if (!prev || (!prev.rawOutput.includes('zephyr_final.dir') && e.rawOutput.includes('zephyr_final.dir'))) {
      lowLevelBySource.set(e.sourceVirtual, e);
    }
  }
  const lowLevelEntries = Array.from(lowLevelBySource.values());

  const externalVirtualSet = new Set(externalIncMappings.map((m) => m.virtual));
  const commonFlags = sanitizeFlagsForClang(intersectOrdered(lowLevelEntries.map((e) => e.flags)));
  for (const m of externalIncMappings) {
    // Keep external libc headers strictly as -isystem after /clang/<ver>/include so #include_next works
    commonFlags.push('-isystem', m.virtual);
  }
  const commonDefines = intersectOrdered(lowLevelEntries.map((e) => e.defines));
  const rawCommonIncludes = intersectOrdered(
    lowLevelEntries.map((e) => e.includes.map((i) => i.virtual).filter(Boolean)),
  );
  const commonIncludes = rawCommonIncludes.filter((inc) => !externalVirtualSet.has(inc));
  const commonFlagSet = new Set(intersectOrdered(lowLevelEntries.map((e) => e.flags)));
  const commonDefSet = new Set(commonDefines);
  const commonIncSet = new Set(rawCommonIncludes);

  // Keep outputReal only in-memory for prewarm fallback; never leak host absolute paths to manifest.json
  const prewarmRules = lowLevelEntries.map((e) => {
    const flags = sanitizeFlagsForClang(e.flags.filter((f) => !commonFlagSet.has(f)));
    const defines = e.defines.filter((d) => !commonDefSet.has(d));
    const includes = e.includes
      .map((i) => i.virtual)
      .filter((p) => p && !commonIncSet.has(p) && !externalVirtualSet.has(p));
    const forceIncludes = e.forceIncludes
      .filter((fi) => fi.virtual)
      .map((fi) => `${fi.flag}${fi.virtual}`);
    const flagsHash = sha256Hex(
      Buffer.from(JSON.stringify({ flags, defines, includes, forceIncludes })),
    ).slice(0, 16);
    return {
      source: e.sourceVirtual,
      objName: `${sha256Hex(Buffer.from(e.sourceVirtual)).slice(0, 16)}.o`,
      flags: [...flags, ...forceIncludes],
      defines,
      includes,
      flagsHash,
      outputReal: e.outputReal,
    };
  });
  const sourceRules = prewarmRules.map(({ outputReal: _omit, ...publicRule }) => publicRule);

  // Tier 1: ISA ABI runtime archives
  const runtimeEntries = collectRuntimeArchives(buildDir, compileCommands);
  const tier1Meta = writeGzipDeterministic(
    path.join(outDir, 'isa-runtime.bin.gz'),
    packBinaryContainer(runtimeEntries),
  );

  // Tier 2: Transparent SDK headers + generated headers + .config/zephyr.dts/linker.cmd + low-level sources + west/Zephyr Python internals
  const { files: sdkFiles, pythonFileCount } = collectSdkSources(
    workspace,
    parsedEntries,
    buildDir,
    mapToVirtual,
    externalIncMappings,
  );
  const tier2Meta = writeGzipDeterministic(
    path.join(outDir, 'sdk-sources.json.gz'),
    JSON.stringify({ schemaVersion: 1, board, fileCount: Object.keys(sdkFiles).length, pythonFileCount, files: sdkFiles }),
  );

  // Tier 3: Prewarmed low-level object cache
  let prewarmedEntries = [];
  if (wasmPath && fs.existsSync(wasmPath)) {
    prewarmedEntries = await prewarmObjectsWithWasm({
      wasmPath,
      clangResPath,
      buildDir,
      sourceRules: prewarmRules,
      commonFlags,
      commonDefines,
      commonIncludes,
      sdkFiles,
    });
  } else {
    console.log('[export_board_sdk] No --wasm provided; emitting empty prewarmed-objs.bin.gz placeholder.');
  }
  const tier3Meta = writeGzipDeterministic(
    path.join(outDir, 'prewarmed-objs.bin.gz'),
    packBinaryContainer(prewarmedEntries),
  );

  const mamboRepoDir = fs.existsSync(path.join(workspace, 'mambo', '.git')) ? path.join(workspace, 'mambo') : workspace;
  const manifest = {
    schemaVersion: 1,
    board: boardInfo.board,
    fullName: boardInfo.fullName,
    vendor: boardInfo.vendor,
    mcu: boardInfo.mcu,
    flashBase: boardInfo.flashBase,
    mamboCommit: getGitHead(mamboRepoDir),
    zephyrCommit: getGitHead(path.join(workspace, 'zephyr')),
    tier1Archives: runtimeEntries.map((r) => r.name),
    linkerScript: '/sdk/build/zephyr/linker.cmd',
    linkerFlags: [
      '--gc-sections',
      '--build-id=none',
      '-u',
      '_OffsetAbsSyms',
      '-u',
      '_ConfigAbsSyms',
      '-u',
      '_sw_isr_table',
      '-u',
      '_irq_vector_table',
      '-Map=build/zephyr/zephyr.map',
    ],
    baselineConfig: {
      dotConfig: '/sdk/build/zephyr/.config',
      zephyrDts: '/sdk/build/zephyr/zephyr.dts',
      autoconfH: '/sdk/build/zephyr/include/generated/zephyr/autoconf.h',
      devicetreeGeneratedH: '/sdk/build/zephyr/include/generated/zephyr/devicetree_generated.h',
    },
    pythonFileCount,
    commonFlags,
    commonDefines,
    commonIncludes,
    sourceRules,
    tiers: {
      isaRuntime: {
        file: 'isa-runtime.bin.gz',
        archives: runtimeEntries.map((r) => r.name),
        ...tier1Meta,
      },
      sdkSources: {
        file: 'sdk-sources.json.gz',
        fileCount: Object.keys(sdkFiles).length,
        pythonFileCount,
        ...tier2Meta,
      },
      prewarmedObjs: {
        file: 'prewarmed-objs.bin.gz',
        objectCount: prewarmedEntries.length,
        ...tier3Meta,
      },
    },
  };

  fs.writeFileSync(path.join(outDir, 'manifest.json'), `${JSON.stringify(manifest, null, 2)}\n`, 'utf8');
  console.log(
    `[export_board_sdk] Exported ${board}: runtime=${runtimeEntries.length} archives (${(tier1Meta.size / 1024).toFixed(1)} KB), sources=${Object.keys(sdkFiles).length} files (py=${pythonFileCount}) (${(tier2Meta.size / 1024 / 1024).toFixed(2)} MB), prewarmed=${prewarmedEntries.length} objs (${(tier3Meta.size / 1024 / 1024).toFixed(2)} MB)`,
  );
}

main().catch((err) => {
  console.error(`[export_board_sdk] ERROR: ${err?.stack || err}`);
  process.exit(1);
});
