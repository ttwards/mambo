#!/usr/bin/env node
// SPDX-License-Identifier: Apache-2.0
/**
 * Supply-chain cleanliness hard gate for Mambo Web IDE.
 *
 * Usage:
 *   node verify_clean_provenance.mjs [--repo <dir>]
 *
 * Checks:
 *   1. No tracked/pending file exceeds 1024 KB.
 *   2. No unauthorized binary artifacts (.wasm, .a, .o, .elf, .bin, .FLM, .flm, .gz, .vsix).
 *   3. No leaked local machine paths or private mirror URLs.
 *   4. Both Web IDE workflows exist and pin authoritative upstream versions.
 */

import { execFileSync } from 'node:child_process';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const __filename = fileURLToPath(import.meta.url);
const __dirname = path.dirname(__filename);

const MAX_FILE_BYTES = 1024 * 1024;
const EXCLUDED_DIRS = new Set(['node_modules', 'dist', '.pages-dist', '.sdk-out', '.git']);
const FORBIDDEN_EXTS = new Set(['.wasm', '.a', '.o', '.elf', '.bin', '.flm', '.gz', '.vsix']);
// Pre-existing upstream vendor/documentation files >1024 KB unrelated to Web IDE.
const LEGACY_OVERSIZED_ALLOWLIST = new Set([
  'boards/damiao/dm_mc02/support/STM32H723.svd',
  'boards/dji/robomaster_board_a/support/STM32F427.svd',
  'boards/dji/robomaster_board_c/support/stm32f407.svd',
  'skills/mambo/references/dm-mc02-manual-v1.1.pdf',
]);

// Generic local machine path detectors (avoids leaking developer usernames or paths).
const FORBIDDEN_PATTERNS = [
  {
    name: 'Hardcoded local Unix user home',
    regex: /\/home\/[a-z0-9._-]+\//i,
  },
  {
    name: 'Hardcoded local Windows user home',
    regex: /[A-Za-z]:[\\/]Users[\\/][A-Za-z0-9._-]+[\\/]/i,
  },
  {
    name: 'Hardcoded WSL Windows user mount',
    regex: /\/mnt\/[a-z]\/Users\/[a-z0-9._-]+\//i,
  },
  {
    name: 'Local scratch download directory',
    regex: new RegExp(['scratch', '[/\\\\]+', 'down', 'loads'].join(''), 'i'),
  },
  {
    name: 'Private/third-party mirror URL',
    regex: new RegExp(['mirrors', '\\.', 'ali', 'yun'].join(''), 'i'),
  },
];

const WORKFLOW_CHECKS = [
  {
    relPath: '.github/workflows/release-wasm-sdk.yml',
    requiredTokens: [
      'upstream-pins.json',
      'fetch_upstream_toolchains.mjs',
      'robomaster_board_c',
      'robomaster_board_a',
      'dm_mc02',
    ],
  },
  {
    relPath: '.github/workflows/deploy-web-ide.yml',
    requiredTokens: [
      'upstream-pins.json',
      'fetch_upstream_toolchains.mjs',
      'release-wasm-sdk.yml',
      'actions/deploy-pages@v4',
    ],
  },
  {
    relPath: '.github/workflows/roll-upstream-deps.yml',
    requiredTokens: [
      'check_upstream_updates.mjs',
      'fetch_upstream_toolchains.mjs',
      'upstream-pins.json',
    ],
  },
];

const SHA256_RE = /^[0-9a-f]{64}$/i;
const COMMIT40_RE = /^[0-9a-f]{40}$/i;

function parseArgs(argv) {
  const args = {};
  for (let i = 2; i < argv.length; i++) {
    const token = argv[i];
    if (!token.startsWith('--')) continue;
    const eq = token.indexOf('=');
    if (eq !== -1) args[token.slice(2, eq)] = token.slice(eq + 1);
    else if (i + 1 < argv.length && !argv[i + 1].startsWith('--')) args[token.slice(2)] = argv[++i];
    else args[token.slice(2)] = 'true';
  }
  return args;
}

function isExcludedRelPath(relPath) {
  const parts = relPath.split(/[\\/]+/);
  return parts.some((p) => EXCLUDED_DIRS.has(p));
}

function listCandidateFiles(repoDir) {
  try {
    const out = execFileSync(
      'git',
      ['-C', repoDir, 'ls-files', '-z', '--cached', '--others', '--exclude-standard'],
      { encoding: 'utf8', maxBuffer: 64 * 1024 * 1024 },
    );
    return out
      .split('\0')
      .filter((p) => p.length > 0 && !isExcludedRelPath(p));
  } catch {
    const files = [];
    const stack = [repoDir];
    while (stack.length > 0) {
      const dir = stack.pop();
      for (const ent of fs.readdirSync(dir, { withFileTypes: true })) {
        if (EXCLUDED_DIRS.has(ent.name)) continue;
        const full = path.join(dir, ent.name);
        if (ent.isDirectory()) stack.push(full);
        else if (ent.isFile()) files.push(path.relative(repoDir, full).split(path.sep).join('/'));
      }
    }
    return files;
  }
}

function isProbablyText(buf) {
  const sample = buf.subarray(0, Math.min(buf.length, 4096));
  for (let i = 0; i < sample.length; i++) {
    if (sample[i] === 0) return false;
  }
  return true;
}

function resolveDefaultRepoDir() {
  const cwd = process.cwd();
  if (fs.existsSync(path.join(cwd, 'tools/mambo-ide/upstream-pins.json'))) {
    return cwd;
  }
  const inferred = path.resolve(__dirname, '..', '..', '..');
  if (fs.existsSync(path.join(inferred, 'tools/mambo-ide/upstream-pins.json'))) {
    return inferred;
  }
  return cwd;
}

function main() {
  const args = parseArgs(process.argv);
  const repoDir = path.resolve(args.repo || resolveDefaultRepoDir());
  const violations = [];

  const files = listCandidateFiles(repoDir);
  for (const rel of files) {
    const full = path.join(repoDir, rel);
    if (!fs.existsSync(full)) continue;
    const stat = fs.statSync(full);
    if (!stat.isFile()) continue;

    // 1. File size limit
    if (stat.size > MAX_FILE_BYTES && !LEGACY_OVERSIZED_ALLOWLIST.has(rel)) {
      violations.push(`[SIZE] ${rel}: ${(stat.size / 1024).toFixed(1)} KB exceeds 1024 KB limit`);
    }

    // 2. Forbidden binary extensions
    const ext = path.extname(rel).toLowerCase();
    if (FORBIDDEN_EXTS.has(ext)) {
      violations.push(`[BINARY] ${rel}: unauthorized binary extension (${path.extname(rel)})`);
    }

    // 3. Text hygiene: local paths / private mirrors
    if (stat.size <= MAX_FILE_BYTES && isProbablyText(fs.readFileSync(full))) {
      const text = fs.readFileSync(full, 'utf8');
      for (const rule of FORBIDDEN_PATTERNS) {
        if (rule.regex.test(text)) {
          violations.push(`[LEAK] ${rel}: matched forbidden pattern (${rule.name})`);
        }
      }
    }
  }

  // 4. Workflow upstream lock checks
  for (const wf of WORKFLOW_CHECKS) {
    const full = path.join(repoDir, wf.relPath);
    if (!fs.existsSync(full)) {
      violations.push(`[WORKFLOW] Missing required workflow: ${wf.relPath}`);
      continue;
    }
    const content = fs.readFileSync(full, 'utf8');
    for (const token of wf.requiredTokens) {
      if (!content.includes(token)) {
        violations.push(`[WORKFLOW] ${wf.relPath}: missing pinned token "${token}"`);
      }
    }
  }

  // 5. Verify tools/mambo-ide/upstream-pins.json strict SHA-256 & 40-char commit locks
  const pinsPath = path.join(repoDir, 'tools/mambo-ide/upstream-pins.json');
  if (!fs.existsSync(pinsPath)) {
    violations.push('[PINS] Missing required tools/mambo-ide/upstream-pins.json');
  } else {
    try {
      const pins = JSON.parse(fs.readFileSync(pinsPath, 'utf8'));
      const pinKeys = ['llvmArm'];
      if (pins.gdbWasm) pinKeys.push('gdbWasm');
      for (const key of pinKeys) {
        const entry = pins[key];
        if (!entry?.package || !entry?.version || !entry?.files) {
          violations.push(`[PINS] upstream-pins.json.${key}: missing package/version/files`);
          continue;
        }
        for (const [relFile, meta] of Object.entries(entry.files)) {
          if (!SHA256_RE.test(String(meta?.sha256 || ''))) {
            violations.push(`[PINS] upstream-pins.json.${key}.files["${relFile}"]: invalid SHA-256`);
          }
        }
      }
      if (!COMMIT40_RE.test(String(pins.vscodeWeb?.commit || ''))) {
        violations.push('[PINS] upstream-pins.json.vscodeWeb.commit must be a 40-char commit SHA');
      }
      if (!SHA256_RE.test(String(pins.vscodeWeb?.sha256 || ''))) {
        violations.push('[PINS] upstream-pins.json.vscodeWeb.sha256 must be a 64-char SHA-256 hex digest');
      }
      if (!COMMIT40_RE.test(String(pins.plotter?.commit || ''))) {
        violations.push('[PINS] upstream-pins.json.plotter.commit must be a 40-char commit SHA');
      }
      const releasePinKeys = ['perfettoUi', 'webTreeSitter', 'treeSitterC', 'clangFormatWasm'];
      for (const key of releasePinKeys) {
        const entry = pins[key];
        if (!entry?.repo || !entry?.version || !entry?.asset || !entry?.url) {
          violations.push(`[PINS] upstream-pins.json.${key}: missing repo/version/asset/url`);
          continue;
        }
        if (!SHA256_RE.test(String(entry.sha256 || ''))) {
          violations.push(`[PINS] upstream-pins.json.${key}.sha256 must be a 64-char SHA-256 hex digest`);
        }
      }
    } catch (err) {
      violations.push(`[PINS] Invalid JSON in upstream-pins.json: ${err instanceof Error ? err.message : err}`);
    }
  }

  if (violations.length > 0) {
    console.error(`[verify_clean_provenance] FAILED with ${violations.length} violation(s):`);
    for (const v of violations) {
      console.error(`  - ${v}`);
    }
    process.exit(1);
  }

  console.log(`[verify_clean_provenance] PASSED: scanned ${files.length} files in ${repoDir}.`);
}

main();
