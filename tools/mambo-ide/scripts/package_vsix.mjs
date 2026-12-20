#!/usr/bin/env node
// SPDX-License-Identifier: Apache-2.0
/**
 * Package a VS Code extension directory into a verified `.vsix` archive using `@vscode/vsce`.
 *
 * Usage:
 *   node package_vsix.mjs --ext-dir <dir> --out <file.vsix> [--license <path>]
 */

import { execFileSync } from 'node:child_process';
import fs from 'node:fs';
import path from 'node:path';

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

function main() {
  const args = parseArgs(process.argv);
  if (!args['ext-dir'] || !args.out) {
    throw new Error('Usage: package_vsix.mjs --ext-dir <dir> --out <file.vsix> [--license <path>]');
  }

  const extDir = path.resolve(args['ext-dir']);
  const outFile = path.resolve(args.out);
  const pkgJsonPath = path.join(extDir, 'package.json');
  if (!fs.existsSync(pkgJsonPath)) {
    throw new Error(`Missing package.json in ${extDir}`);
  }

  fs.mkdirSync(path.dirname(outFile), { recursive: true });
  const extLicensePath = path.join(extDir, 'LICENSE');
  let copiedLicense = false;

  try {
    if (!fs.existsSync(extLicensePath) && args.license) {
      const srcLicense = path.resolve(args.license);
      if (fs.existsSync(srcLicense)) {
        fs.copyFileSync(srcLicense, extLicensePath);
        copiedLicense = true;
      }
    }

    execFileSync(
      'npx',
      [
        '--yes',
        '@vscode/vsce@3.2.1',
        'package',
        '--no-dependencies',
        '--allow-missing-repository',
        '--allow-star-activation',
        '--skip-license',
        '-o',
        outFile,
      ],
      {
        cwd: extDir,
        stdio: 'inherit',
      },
    );
  } finally {
    if (copiedLicense && fs.existsSync(extLicensePath)) {
      fs.rmSync(extLicensePath, { force: true });
    }
  }

  if (!fs.existsSync(outFile)) {
    throw new Error(`VSIX output missing: ${outFile}`);
  }
  const buf = fs.readFileSync(outFile);
  if (buf.length < 10 * 1024) {
    throw new Error(`VSIX output unexpectedly small (${buf.length} bytes): ${outFile}`);
  }
  // OPC/VSIX is a ZIP archive starting with PK\x03\x04
  if (buf[0] !== 0x50 || buf[1] !== 0x4b || buf[2] !== 0x03 || buf[3] !== 0x04) {
    throw new Error(`VSIX output is not a valid ZIP archive: ${outFile}`);
  }

  console.log(`[package_vsix] Packaged ${path.basename(outFile)} (${(buf.length / 1024).toFixed(1)} KB)`);
}

main();
