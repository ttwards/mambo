#!/usr/bin/env node
// SPDX-License-Identifier: Apache-2.0
/**
 * Check upstream sources for newer versions and update tools/mambo-ide/upstream-pins.json
 * with freshly computed SHA-256 hashes.
 *
 * Upstreams tracked:
 *  1. npm: microbit-clang-wasm (ARM LLVM/Clang/LLD/binutils WASI)
 *  2. npm: arm-none-eabi-gdb-wasm (GDB 17+ JSPI Wasm)
 *  3. VS Code Web standalone (official update.code.visualstudio.com API)
 *  4. web-serial-plotter (pinned branch HEAD via GitHub API)
 *  5. Perfetto UI (official GitHub Release perfetto-ui.zip)
 *  6. web-tree-sitter (tree-sitter/tree-sitter GitHub Release web-tree-sitter.tar.gz)
 *  7. tree-sitter-c (tree-sitter/tree-sitter-c GitHub Release tree-sitter-c.wasm)
 *  8. clang-format Wasm (wasm-fmt/clang-format GitHub Release clang-format.wasm)
 *  9. STMicroelectronics/STM32_open_pin_data (official BSD-3-Clause MCU pinout/package XMLs)
 */

import { execFileSync } from 'node:child_process';
import crypto from 'node:crypto';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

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
  return crypto.createHash('sha256').update(fs.readFileSync(filePath)).digest('hex');
}

async function fetchJson(url, headers = {}) {
  try {
    const resp = await fetch(url, {
      headers: { 'User-Agent': 'mambo-upstream-roller', ...headers },
    });
    if (!resp.ok) {
      throw new Error(`HTTP ${resp.status} fetching ${url}`);
    }
    return await resp.json();
  } catch {
    // Fallback to curl (inherits system proxy / IPv4 preference cleanly)
    const curlArgs = ['-fsSL', '--retry', '3', '-H', 'User-Agent: mambo-upstream-roller'];
    for (const [k, v] of Object.entries(headers)) {
      curlArgs.push('-H', `${k}: ${v}`);
    }
    curlArgs.push(url);
    const body = execFileSync('curl', curlArgs, { encoding: 'utf8' });
    return JSON.parse(body);
  }
}

async function fetchNpmLatestVersion(pkgName) {
  try {
    const out = execFileSync('npm', ['view', pkgName, 'dist-tags.latest'], { encoding: 'utf8' }).trim();
    if (out) return out;
  } catch {
    // Fallback to registry HTTP query
  }
  const meta = await fetchJson(`https://registry.npmjs.org/${encodeURIComponent(pkgName)}`);
  const latestTag = meta['dist-tags']?.latest;
  if (latestTag) return latestTag;
  const versions = Object.keys(meta.versions || {});
  if (versions.length === 0) throw new Error(`No versions published for npm package ${pkgName}`);
  return versions[versions.length - 1];
}

function computeNpmFileHashes(pkgSpec, relPaths, workDir) {
  fs.mkdirSync(workDir, { recursive: true });
  const tgzName = execFileSync('npm', ['pack', '--silent', pkgSpec], {
    cwd: workDir,
    encoding: 'utf8',
  })
    .trim()
    .split(/\r?\n/)
    .filter(Boolean)
    .pop();
  if (!tgzName) throw new Error(`npm pack produced no tarball for ${pkgSpec}`);
  execFileSync('tar', ['-xzf', tgzName], { cwd: workDir });

  const out = {};
  for (const rel of relPaths) {
    const full = path.join(workDir, 'package', rel);
    if (!fs.existsSync(full)) {
      throw new Error(`Expected file ${rel} missing in ${pkgSpec}`);
    }
    out[rel] = { sha256: sha256File(full) };
  }
  return out;
}

async function checkGithubReleaseAssetUpdate({
  currentEntry,
  updatedEntry,
  label,
  defaultAsset,
  ghHeaders,
  tmpRoot,
  subdir,
}) {
  if (!currentEntry?.repo) return null;
  const release = await fetchJson(
    `https://api.github.com/repos/${currentEntry.repo}/releases/latest`,
    ghHeaders
  );
  const latestTag = release?.tag_name;
  const assetName = currentEntry.asset || defaultAsset;
  if (!latestTag || latestTag === currentEntry.version) {
    return null;
  }

  const assets = Array.isArray(release.assets) ? release.assets : [];
  const asset = assets.find((a) => a && a.name === assetName);
  if (!asset?.browser_download_url) {
    throw new Error(
      `${label} release ${latestTag} (${currentEntry.repo}) missing expected asset "${assetName}"`
    );
  }

  const workDir = path.join(tmpRoot, subdir);
  fs.mkdirSync(workDir, { recursive: true });
  const assetDest = path.join(workDir, assetName);
  execFileSync('curl', [
    '-fsSL',
    '--retry',
    '3',
    '-H',
    'User-Agent: mambo-upstream-roller',
    '-o',
    assetDest,
    asset.browser_download_url,
  ]);
  const sha256 = sha256File(assetDest);
  updatedEntry.version = latestTag;
  updatedEntry.url = asset.browser_download_url;
  updatedEntry.sha256 = sha256;
  return `- \`${label}\` (\`${currentEntry.repo}\`): \`${currentEntry.version}\` -> \`${latestTag}\``;
}

async function main() {
  const args = parseArgs(process.argv);
  const pinsPath = path.resolve(args.pins || DEFAULT_PINS_PATH);
  const write = args.write === 'true';
  const summaryPath = args['summary-out'] ? path.resolve(args['summary-out']) : null;

  const current = JSON.parse(fs.readFileSync(pinsPath, 'utf8'));
  const updated = JSON.parse(JSON.stringify(current));
  const changes = [];
  let hasThirdPartyWasmUpdates = false;
  const tmpRoot = fs.mkdtempSync(path.join(os.tmpdir(), 'mambo-roll-'));

  try {
    // 1. microbit-clang-wasm
    const latestLlvm = await fetchNpmLatestVersion(current.llvmArm.package);
    if (latestLlvm !== current.llvmArm.version) {
      const files = computeNpmFileHashes(
        `${current.llvmArm.package}@${latestLlvm}`,
        Object.keys(current.llvmArm.files),
        path.join(tmpRoot, 'llvm')
      );
      updated.llvmArm.version = latestLlvm;
      updated.llvmArm.files = files;
      hasThirdPartyWasmUpdates = true;
      changes.push(`- \`${current.llvmArm.package}\`: \`${current.llvmArm.version}\` -> \`${latestLlvm}\``);
    }

    // 2. Optional arm-none-eabi-gdb-wasm (when pinned)
    if (current.gdbWasm?.package) {
      const latestGdb = await fetchNpmLatestVersion(current.gdbWasm.package);
      if (latestGdb !== current.gdbWasm.version) {
        const files = computeNpmFileHashes(
          `${current.gdbWasm.package}@${latestGdb}`,
          Object.keys(current.gdbWasm.files),
          path.join(tmpRoot, 'gdb')
        );
        updated.gdbWasm.version = latestGdb;
        updated.gdbWasm.files = files;
        hasThirdPartyWasmUpdates = true;
        changes.push(`- \`${current.gdbWasm.package}\`: \`${current.gdbWasm.version}\` -> \`${latestGdb}\``);
      }
    }

    // 3. VS Code Web standalone
    const channel = current.vscodeWeb.channel || 'stable';
    const vscMeta = await fetchJson(
      `https://update.code.visualstudio.com/api/update/web-standalone/${channel}/0000000000000000000000000000000000000000`
    );
    if (vscMeta?.version && vscMeta.version !== current.vscodeWeb.commit) {
      updated.vscodeWeb.commit = vscMeta.version;
      updated.vscodeWeb.version = vscMeta.productVersion || vscMeta.name || current.vscodeWeb.version;
      updated.vscodeWeb.sha256 = vscMeta.sha256hash || '';
      changes.push(
        `- \`vscode-web\`: \`${current.vscodeWeb.version}\` (\`${current.vscodeWeb.commit.slice(0, 10)}\`) -> \`${updated.vscodeWeb.version}\` (\`${updated.vscodeWeb.commit.slice(0, 10)}\`)`
      );
    }

    // 4. web-serial-plotter
    const ghToken = process.env.GITHUB_TOKEN || process.env.GH_TOKEN || '';
    const ghHeaders = ghToken ? { Authorization: `Bearer ${ghToken}` } : {};
    const plotterMeta = await fetchJson(
      `https://api.github.com/repos/${current.plotter.repo}/commits/${encodeURIComponent(current.plotter.branch)}`,
      ghHeaders
    );
    if (plotterMeta?.sha && plotterMeta.sha !== current.plotter.commit) {
      updated.plotter.commit = plotterMeta.sha;
      changes.push(
        `- \`${current.plotter.repo}@${current.plotter.branch}\`: \`${current.plotter.commit.slice(0, 10)}\` -> \`${plotterMeta.sha.slice(0, 10)}\``
      );
    }

    // 5. Perfetto UI static release bundle (google/perfetto)
    const perfettoChange = await checkGithubReleaseAssetUpdate({
      currentEntry: current.perfettoUi,
      updatedEntry: updated.perfettoUi,
      label: 'perfetto-ui',
      defaultAsset: 'perfetto-ui.zip',
      ghHeaders,
      tmpRoot,
      subdir: 'perfetto-ui',
    });
    if (perfettoChange) {
      changes.push(perfettoChange);
    }

    // 6. web-tree-sitter runtime (tree-sitter/tree-sitter)
    const webTreeSitterChange = await checkGithubReleaseAssetUpdate({
      currentEntry: current.webTreeSitter,
      updatedEntry: updated.webTreeSitter,
      label: 'web-tree-sitter',
      defaultAsset: 'web-tree-sitter.tar.gz',
      ghHeaders,
      tmpRoot,
      subdir: 'web-tree-sitter',
    });
    if (webTreeSitterChange) {
      hasThirdPartyWasmUpdates = true;
      changes.push(webTreeSitterChange);
    }

    // 7. tree-sitter-c grammar Wasm (tree-sitter/tree-sitter-c)
    const treeSitterCChange = await checkGithubReleaseAssetUpdate({
      currentEntry: current.treeSitterC,
      updatedEntry: updated.treeSitterC,
      label: 'tree-sitter-c',
      defaultAsset: 'tree-sitter-c.wasm',
      ghHeaders,
      tmpRoot,
      subdir: 'tree-sitter-c',
    });
    if (treeSitterCChange) {
      hasThirdPartyWasmUpdates = true;
      changes.push(treeSitterCChange);
    }

    // 8. clang-format CLI Wasm (wasm-fmt/clang-format)
    const clangFormatChange = await checkGithubReleaseAssetUpdate({
      currentEntry: current.clangFormatWasm,
      updatedEntry: updated.clangFormatWasm,
      label: 'clang-format-wasm',
      defaultAsset: 'clang-format.wasm',
      ghHeaders,
      tmpRoot,
      subdir: 'clang-format-wasm',
    });
    if (clangFormatChange) {
      hasThirdPartyWasmUpdates = true;
      changes.push(clangFormatChange);
    }

    // 9. STMicroelectronics/STM32_open_pin_data (official MCU package pinout XMLs)
    if (current.stm32OpenPinData?.repo) {
      const stBranch = current.stm32OpenPinData.branch || 'master';
      const stMeta = await fetchJson(
        `https://api.github.com/repos/${current.stm32OpenPinData.repo}/commits/${encodeURIComponent(stBranch)}`,
        ghHeaders
      );
      if (stMeta?.sha && stMeta.sha !== current.stm32OpenPinData.commit) {
        updated.stm32OpenPinData.commit = stMeta.sha;
        hasThirdPartyWasmUpdates = true;
        changes.push(
          `- \`${current.stm32OpenPinData.repo}@${stBranch}\`: \`${current.stm32OpenPinData.commit.slice(0, 10)}\` -> \`${stMeta.sha.slice(0, 10)}\``
        );
      }
    }

    if (changes.length === 0) {
      console.log('[check_upstream_updates] All upstream pins are already up to date.');
    } else {
      console.log(
        `[check_upstream_updates] Detected upstream updates (has_third_party_wasm_updates=${hasThirdPartyWasmUpdates}):\n` +
          changes.join('\n')
      );
      if (write) {
        fs.writeFileSync(pinsPath, JSON.stringify(updated, null, 2) + '\n', 'utf8');
        console.log(`[check_upstream_updates] Updated ${pinsPath}`);
      }
    }

    if (summaryPath) {
      fs.writeFileSync(summaryPath, changes.join('\n') + (changes.length ? '\n' : ''), 'utf8');
    }

    if (process.env.GITHUB_OUTPUT) {
      fs.appendFileSync(
        process.env.GITHUB_OUTPUT,
        `has_updates=${changes.length > 0 ? 'true' : 'false'}\n` +
          `has_third_party_wasm_updates=${hasThirdPartyWasmUpdates ? 'true' : 'false'}\n`
      );
    }
  } finally {
    fs.rmSync(tmpRoot, { recursive: true, force: true });
  }
}

main().catch((err) => {
  console.error('[check_upstream_updates] ERROR:', err instanceof Error ? err.message : err);
  process.exit(1);
});
