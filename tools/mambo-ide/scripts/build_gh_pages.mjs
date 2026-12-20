#!/usr/bin/env node
// SPDX-License-Identifier: Apache-2.0
/**
 * Assemble a same-origin static deployment bundle (pages-dist/) for GitHub Pages / Cloudflare Pages.
 *
 * Usage:
 *   node build_gh_pages.mjs \
 *     --vscode-web-dir <dir> \
 *     --mambo-ext-dir <dir> \
 *     --plotter-ext-dir <dir> \
 *     --assets-dir <dir> \
 *     [--perfetto-dir <dir>] \
 *     --repo-root <dir> \
 *     --out-dir <dir>
 */

import { execFileSync } from 'node:child_process';
import crypto from 'node:crypto';
import fs from 'node:fs';
import path from 'node:path';
import zlib from 'node:zlib';

const MAX_STATIC_FILE_BYTES = 25 * 1024 * 1024;
const MAX_SEED_SINGLE_FILE_BYTES = 512 * 1024;

const SEED_EXCLUDED_DIRS = new Set([
  '.git',
  'build',
  'node_modules',
  '.pages-dist',
  '.sdk-out',
  '.wasm-build',
  '.wasm-out',
  'dist',
  'out',
  'zephyr',
]);

const SEED_ALLOWED_EXTS = new Set([
  '.c',
  '.h',
  '.cpp',
  '.hpp',
  '.S',
  '.s',
  '.dts',
  '.dtsi',
  '.overlay',
  '.conf',
  '.yml',
  '.yaml',
  '.json',
  '.md',
  '.txt',
  '.cmake',
  '.sh',
  '.py',
]);

const SEED_ALLOWED_NAMES = new Set(['CMakeLists.txt', 'Kconfig', 'Makefile', 'prj.conf']);

const BOARD_SVD_SOURCES = [
  {
    board: 'robomaster_board_c',
    sourceRelPath: 'boards/dji/robomaster_board_c/support/stm32f407.svd',
  },
  {
    board: 'robomaster_board_a',
    sourceRelPath: 'boards/dji/robomaster_board_a/support/STM32F427.svd',
  },
  {
    board: 'dm_mc02',
    sourceRelPath: 'boards/damiao/dm_mc02/support/STM32H723.svd',
  },
];

const MAMBO_HW_BRIDGE_JS = `// SPDX-License-Identifier: Apache-2.0
(function () {
  "use strict";
  const CHANNEL_NAME = "mambo-hw-bridge";
  if (typeof BroadcastChannel !== "function") return;
  const ch = new BroadcastChannel(CHANNEL_NAME);
  const hidSessions = new Map();

  let activeBanner = null;
  function clearBanner() {
    if (activeBanner) {
      activeBanner.remove();
      activeBanner = null;
    }
  }

  function showGesturePrompt(title, desc, actionLabel) {
    clearBanner();
    return new Promise((resolve, reject) => {
      const bar = document.createElement("div");
      bar.style.cssText = [
        "position:fixed",
        "top:12px",
        "left:50%",
        "transform:translateX(-50%)",
        "z-index:2147483647",
        "display:flex",
        "align-items:center",
        "gap:12px",
        "padding:10px 14px",
        "border-radius:6px",
        "background:#1f2937",
        "border:1px solid #38bdf8",
        "box-shadow:0 8px 24px rgba(0,0,0,0.45)",
        "color:#f8fafc",
        "font-family:system-ui,-apple-system,Segoe UI,sans-serif",
        "font-size:13px",
      ].join(";");
      const textWrap = document.createElement("div");
      const titleEl = document.createElement("div");
      titleEl.style.fontWeight = "600";
      titleEl.textContent = title;
      const descEl = document.createElement("div");
      descEl.style.cssText = "font-size:11.5px;color:#cbd5e1;margin-top:2px;";
      descEl.textContent = desc;
      textWrap.appendChild(titleEl);
      textWrap.appendChild(descEl);

      const okBtn = document.createElement("button");
      okBtn.textContent = actionLabel;
      okBtn.style.cssText = "background:#0e639c;color:#fff;border:none;border-radius:4px;padding:6px 12px;cursor:pointer;font-weight:600;";
      const cancelBtn = document.createElement("button");
      cancelBtn.textContent = "取消";
      cancelBtn.style.cssText = "background:#374151;color:#e5e7eb;border:none;border-radius:4px;padding:6px 10px;cursor:pointer;";

      bar.appendChild(textWrap);
      bar.appendChild(okBtn);
      bar.appendChild(cancelBtn);
      document.body.appendChild(bar);
      activeBanner = bar;

      okBtn.addEventListener("click", () => {
        clearBanner();
        resolve();
      });
      cancelBtn.addEventListener("click", () => {
        clearBanner();
        reject(new Error("用户已取消授权"));
      });
    });
  }

  async function runWithUserGesture(fn, title, desc, actionLabel) {
    try {
      return await fn();
    } catch (err) {
      const name = err && err.name ? String(err.name) : "";
      const msg = err && err.message ? String(err.message) : "";
      if (name === "SecurityError" || name === "NotAllowedError" || /user gesture/i.test(msg)) {
        await showGesturePrompt(title, desc, actionLabel);
        return await fn();
      }
      throw err;
    }
  }

  ch.addEventListener("message", async (ev) => {
    const msg = ev.data;
    if (!msg || typeof msg !== "object") return;

    if (msg.type === "usb.authorize") {
      try {
        if (!navigator.usb || typeof navigator.usb.requestDevice !== "function") {
          throw new Error("当前浏览器不支持 WebUSB，请使用 Chrome 或 Edge。");
        }
        const chosen = await runWithUserGesture(
          () => navigator.usb.requestDevice({ filters: msg.filters || [] }),
          "需要授权连接 USB 调试器",
          "请在浏览器弹窗中选择 " + (msg.label || "ST-Link") + " 调试接口。",
          "授权连接"
        );
        ch.postMessage({
          type: "usb.authorized",
          id: msg.id,
          ok: true,
          serialNumber: chosen && chosen.serialNumber ? chosen.serialNumber : "",
          productId: chosen && typeof chosen.productId === "number" ? chosen.productId : 0,
        });
      } catch (err) {
        ch.postMessage({
          type: "usb.authorized",
          id: msg.id,
          ok: false,
          error: err && err.message ? err.message : String(err),
        });
      }
      return;
    }

    if (msg.type === "hid.open") {
      try {
        if (!navigator.hid || typeof navigator.hid.requestDevice !== "function") {
          throw new Error("当前浏览器不支持 WebHID，请使用 Chrome 或 Edge。");
        }
        let dev = null;
        if (typeof navigator.hid.getDevices === "function") {
          const existing = await navigator.hid.getDevices();
          dev = existing.find((d) => (d.productName || "").toUpperCase().includes("CMSIS-DAP")) || existing[0] || null;
        }
        if (!dev) {
          const list = await runWithUserGesture(
            () => navigator.hid.requestDevice({ filters: msg.filters || [{ usagePage: 0xff00 }] }),
            "需要授权连接 CMSIS-DAP (WebHID)",
            "请在浏览器弹窗中选择免驱 CMSIS-DAP 调试器。",
            "授权连接"
          );
          dev = (list && list[0]) || null;
        }
        if (!dev) throw new Error("未选择任何 CMSIS-DAP 设备");
        if (!dev.opened) await dev.open();
        const listener = (iev) => {
          const src = new Uint8Array(iev.data.buffer, iev.data.byteOffset, iev.data.byteLength);
          const copy = new Uint8Array(src);
          ch.postMessage({ type: "hid.input", sessionId: msg.sessionId, reportId: iev.reportId, data: copy });
        };
        dev.addEventListener("inputreport", listener);
        hidSessions.set(msg.sessionId, { dev, listener });
        ch.postMessage({
          type: "hid.opened",
          id: msg.id,
          ok: true,
          vendorId: dev.vendorId,
          productId: dev.productId,
          productName: dev.productName || "CMSIS-DAP",
        });
      } catch (err) {
        ch.postMessage({
          type: "hid.opened",
          id: msg.id,
          ok: false,
          error: err && err.message ? err.message : String(err),
        });
      }
      return;
    }

    if (msg.type === "hid.send") {
      const s = hidSessions.get(msg.sessionId);
      if (s && s.dev && s.dev.opened) {
        try {
          await s.dev.sendReport(msg.reportId || 0, msg.data);
        } catch (_) { /* ignore */ }
      }
      return;
    }

    if (msg.type === "hid.close") {
      const s = hidSessions.get(msg.sessionId);
      hidSessions.delete(msg.sessionId);
      if (s) {
        try { s.dev.removeEventListener("inputreport", s.listener); } catch (_) { /* ignore */ }
        try { if (s.dev.opened) await s.dev.close(); } catch (_) { /* ignore */ }
      }
      return;
    }

    if (msg.type === "fs.pickDirectory") {
      try {
        if (typeof window.showDirectoryPicker !== "function") {
          throw new Error("当前浏览器不支持 showDirectoryPicker，请使用桌面版 Chrome 或 Edge。");
        }
        const handle = await runWithUserGesture(
          () => window.showDirectoryPicker({ mode: "readwrite" }),
          "选择本地代码目录",
          "将使用 File System Access API 直接读写本地项目目录。",
          "选择本地文件夹"
        );
        ch.postMessage({ type: "fs.pickedDirectory", id: msg.id, ok: true, handle });
      } catch (err) {
        ch.postMessage({
          type: "fs.pickedDirectory",
          id: msg.id,
          ok: false,
          error: err && err.message ? err.message : String(err),
        });
      }
    }
  });
})();
`;

const WEBMCP_HOST_SHIM_JS = `// SPDX-License-Identifier: Apache-2.0
(function () {
  "use strict";
  const CHANNEL_NAME = "mambo-mcp";
  const RPC_TIMEOUT_MS = 15000;
  const tools = new Map();
  const pending = new Map();
  let seq = 0;

  const channel = typeof BroadcastChannel === "function" ? new BroadcastChannel(CHANNEL_NAME) : null;

  function post(msg) {
    if (channel) channel.postMessage(msg);
  }

  function invokeRemote(name, args) {
    if (!channel) return Promise.reject(new Error("BroadcastChannel unavailable"));
    const id = "mcp-" + Date.now() + "-" + (++seq);
    return new Promise((resolve, reject) => {
      const timer = setTimeout(() => {
        pending.delete(id);
        reject(new Error("WebMCP tool call timed out: " + name));
      }, RPC_TIMEOUT_MS);
      pending.set(id, { resolve, reject, timer });
      post({ type: "tool.call", id, name, args: args || {} });
    });
  }

  function registerLocalTool(def) {
    if (!def || !def.name) return;
    tools.set(def.name, {
      name: def.name,
      description: def.description || "",
      inputSchema: def.inputSchema || { type: "object", properties: {} },
      execute: typeof def.execute === "function" ? def.execute : (args) => invokeRemote(def.name, args),
    });
  }

  if (channel) {
    channel.addEventListener("message", (ev) => {
      const msg = ev.data;
      if (!msg || typeof msg !== "object") return;
      if (msg.type === "tools.sync" && Array.isArray(msg.tools)) {
        for (const t of msg.tools) {
          registerLocalTool({
            name: t.name,
            description: t.description,
            inputSchema: t.inputSchema,
          });
        }
      } else if (msg.type === "tool.register" && msg.tool) {
        registerLocalTool(msg.tool);
      } else if (msg.type === "tool.unregister" && msg.name) {
        tools.delete(msg.name);
      } else if (msg.type === "tool.result" && msg.id && pending.has(msg.id)) {
        const entry = pending.get(msg.id);
        clearTimeout(entry.timer);
        pending.delete(msg.id);
        if (msg.error) entry.reject(new Error(String(msg.error)));
        else entry.resolve(msg.result);
      }
    });
    post({ type: "host.ready" });
  }

  const existing = navigator.modelContext || {};
  const shim = {
    registerTool(def) {
      registerLocalTool(def);
      if (typeof existing.registerTool === "function") {
        try { existing.registerTool(def); } catch (_) { /* ignore host mismatch */ }
      }
    },
    provideContext(ctx) {
      if (ctx && Array.isArray(ctx.tools)) {
        for (const t of ctx.tools) registerLocalTool(t);
      }
      if (typeof existing.provideContext === "function") {
        try { existing.provideContext(ctx); } catch (_) { /* ignore host mismatch */ }
      }
    },
    listTools() {
      return Array.from(tools.values()).map(({ name, description, inputSchema }) => ({
        name,
        description,
        inputSchema,
      }));
    },
    async callTool(name, args) {
      const entry = tools.get(name);
      if (!entry) return invokeRemote(name, args);
      return entry.execute(args || {});
    },
  };

  try {
    Object.defineProperty(navigator, "modelContext", {
      value: shim,
      configurable: true,
      writable: true,
    });
  } catch (_) {
    window.__MAMBO_WEBMCP__ = shim;
  }
})();
`;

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

const EXT_SKIP_DIRS = new Set(['node_modules', 'src', 'tests', 'scripts', '.vscode', '.git']);

function copyDirRecursive(src, dst, skipDirs) {
  fs.mkdirSync(dst, { recursive: true });
  for (const ent of fs.readdirSync(src, { withFileTypes: true })) {
    if (skipDirs && ent.isDirectory() && skipDirs.has(ent.name)) continue;
    const srcPath = path.join(src, ent.name);
    const dstPath = path.join(dst, ent.name);
    if (ent.isDirectory()) {
      copyDirRecursive(srcPath, dstPath, skipDirs);
    } else if (ent.isSymbolicLink()) {
      const target = fs.readlinkSync(srcPath);
      fs.symlinkSync(target, dstPath);
    } else {
      fs.copyFileSync(srcPath, dstPath);
    }
  }
}

function readExtensionId(extDir, fallback) {
  const pkgPath = path.join(extDir, 'package.json');
  if (!fs.existsSync(pkgPath)) {
    throw new Error(`Missing extension package.json: ${pkgPath}`);
  }
  const pkg = JSON.parse(fs.readFileSync(pkgPath, 'utf8'));
  if (pkg.publisher && pkg.name) return `${pkg.publisher}.${pkg.name}`;
  return fallback;
}

function detectRepoCommit(repoRoot) {
  try {
    return execFileSync('git', ['-C', repoRoot, 'rev-parse', 'HEAD'], { encoding: 'utf8' }).trim();
  } catch {
    return 'unknown';
  }
}

function buildWorkspaceSeed(repoRoot, outFile) {
  const files = {};
  const rootResolved = path.resolve(repoRoot);

  function walk(dir) {
    for (const ent of fs.readdirSync(dir, { withFileTypes: true })) {
      if (ent.isDirectory()) {
        if (SEED_EXCLUDED_DIRS.has(ent.name)) continue;
        // Skip tools/mambo-ide/.pages-dist explicitly if nested
        const relDir = path.relative(rootResolved, path.join(dir, ent.name)).split(path.sep).join('/');
        if (relDir === 'tools/mambo-ide/.pages-dist' || relDir.startsWith('tools/mambo-ide/.pages-dist/')) {
          continue;
        }
        walk(path.join(dir, ent.name));
      } else if (ent.isFile()) {
        const full = path.join(dir, ent.name);
        const ext = path.extname(ent.name);
        // Never bundle raw CMSIS-SVD files into workspace-seed.json.gz; they are
        // packaged separately as per-board gzipped assets under svd/<board>.svd.gz.
        if (ext.toLowerCase() === '.svd') continue;
        if (!SEED_ALLOWED_NAMES.has(ent.name) && !SEED_ALLOWED_EXTS.has(ext)) continue;
        const stat = fs.statSync(full);
        if (stat.size > MAX_SEED_SINGLE_FILE_BYTES) continue;
        const rel = path.relative(rootResolved, full).split(path.sep).join('/');
        files[rel] = fs.readFileSync(full, 'utf8');
      }
    }
  }

  walk(rootResolved);
  const sorted = {};
  for (const key of Object.keys(files).sort()) {
    sorted[key] = files[key];
  }

  const seed = {
    schemaVersion: 1,
    commit: detectRepoCommit(rootResolved),
    fileCount: Object.keys(sorted).length,
    files: sorted,
  };
  const payload = Buffer.from(JSON.stringify(seed), 'utf8');
  const gz = zlib.gzipSync(payload, { level: 9, mtime: 0 });
  if (gz.length >= MAX_STATIC_FILE_BYTES) {
    throw new Error(`workspace-seed.json.gz exceeds 25 MB limit (${(gz.length / 1024 / 1024).toFixed(2)} MB)`);
  }
  fs.mkdirSync(path.dirname(outFile), { recursive: true });
  fs.writeFileSync(outFile, gz);
  return { fileCount: seed.fileCount, size: gz.length, commit: seed.commit };
}

function buildRuntimeBootstrapScript(extMeta) {
  return `<script>
(function () {
  "use strict";
  const baseUrl = new URL(".", window.location.href);
  const basePath = baseUrl.pathname.replace(/\\/+$/, "");
  const extPaths = [
    { path: basePath + "/extensions/serial-plotter-vscode", id: ${JSON.stringify(extMeta.plotterId)} },
    { path: basePath + "/extensions/mambo-vscode", id: ${JSON.stringify(extMeta.mamboId)} }
  ];
  window.__MAMBO_IDE_CONFIG__ = {
    baseUrl: baseUrl.href,
    additionalBuiltinExtensions: extPaths.map(function (e) {
      return {
        scheme: baseUrl.protocol.replace(":", ""),
        authority: baseUrl.host,
        path: e.path
      };
    })
  };

  // Patch workbench configuration meta tag dynamically for subpath deployments (e.g. GitHub Pages)
  const cfgMeta = document.getElementById("vscode-workbench-web-configuration");
  if (cfgMeta) {
    try {
      const cfg = JSON.parse(cfgMeta.getAttribute("data-settings") || "{}");
      cfg.additionalBuiltinExtensions = window.__MAMBO_IDE_CONFIG__.additionalBuiltinExtensions;
      cfgMeta.setAttribute("data-settings", JSON.stringify(cfg));
    } catch (_) { /* keep static fallback */ }
  }
})();
</script>
<script src="./webmcp-host-shim.js"></script>
<script src="./mambo-hw-bridge.js"></script>`;
}

function renderStandaloneIndexHtml(extMeta) {
  const plotterDir = extMeta.plotterDir || 'serial-plotter-vscode';
  const mamboDir = extMeta.mamboDir || 'mambo-vscode';
  const vscodeVersion = extMeta.vscodeVersion || '1.151.1';
  const bootstrap = buildRuntimeBootstrapScript(extMeta);

  return `<!DOCTYPE html>
<html lang="zh-CN">
<head>
  <meta charset="utf-8" />
  <meta name="viewport" content="width=device-width, initial-scale=1.0, maximum-scale=1.0, user-scalable=no" />
  <meta name="mobile-web-app-capable" content="yes" />
  <meta name="apple-mobile-web-app-capable" content="yes" />
  <meta name="apple-mobile-web-app-title" content="Mambo Web IDE" />
  <title>Mambo Web IDE</title>
  <link rel="icon" href="./favicon.ico" type="image/x-icon" />
  <link rel="apple-touch-icon" href="./code-192.png" />
  <link rel="manifest" href="./manifest.json" crossorigin="use-credentials" />
  <link rel="stylesheet" href="./out/vs/workbench/workbench.web.main.internal.css" />
  <style>
    html, body {
      margin: 0;
      padding: 0;
      width: 100%;
      height: 100%;
      overflow: hidden;
      background: #1e1e1e;
      color: #cccccc;
      font-family: system-ui, -apple-system, "Segoe UI", sans-serif;
    }
    #mambo-boot-splash {
      position: fixed;
      inset: 0;
      display: flex;
      flex-direction: column;
      align-items: center;
      justify-content: center;
      gap: 10px;
      background: #1e1e1e;
      z-index: 999999;
      transition: opacity 180ms ease;
    }
    #mambo-boot-splash.hidden {
      opacity: 0;
      pointer-events: none;
    }
    #mambo-boot-splash h1 { font-size: 16px; margin: 0; font-weight: 600; color: #e2e8f0; }
    #mambo-boot-splash p { font-size: 12px; margin: 0; color: #94a3b8; }
  </style>
${bootstrap}
</head>
<body>
  <div id="mambo-boot-splash">
    <h1>Mambo Web IDE</h1>
    <p id="mambo-boot-status">Loading VS Code Web workbench...</p>
  </div>
  <script src="./out/nls.messages.js"></script>
  <script>
  (function () {
    const statusEl = document.getElementById('mambo-boot-status');
    const setStatus = (msg) => { if (statusEl) statusEl.textContent = msg; };

    // Clean up any legacy root COI service worker registered by older sessions.
    if ('serviceWorker' in navigator && typeof navigator.serviceWorker.getRegistrations === 'function') {
      navigator.serviceWorker.getRegistrations().then(async (regs) => {
        const legacy = regs.filter((reg) => {
          const url = (reg.active && reg.active.scriptURL) || (reg.waiting && reg.waiting.scriptURL) || (reg.installing && reg.installing.scriptURL) || '';
          return url.endsWith('/coi-serviceworker.js');
        });
        if (legacy.length > 0) {
          await Promise.all(legacy.map((reg) => reg.unregister().catch(() => false)));
          if (window.crossOriginIsolated === true) {
            window.location.reload();
          }
        }
      }).catch(() => {});
    }

    function bootWorkbench() {
      const base = new URL('.', window.location.href);
      globalThis._VSCODE_FILE_ROOT = new URL('./out/', base).toString();
      window.__MAMBO_SITE_ROOT__ = base.toString();
      setStatus('Loading VS Code Web workbench...');

      const script = document.createElement('script');
      script.type = 'module';
      script.textContent = [
        "import { create, URI } from './out/vs/workbench/workbench.web.main.internal.js';",
        "const siteBase = new URL('.', window.location.href);",
        "const plotterUrl = new URL('./extensions/${plotterDir}', siteBase).toString();",
        "const mamboUrl = new URL('./extensions/${mamboDir}', siteBase).toString();",
        "const splash = document.getElementById('mambo-boot-splash');",
        "try {",
        "  await create(document.body, {",
        "    workspaceProvider: {",
        "      workspace: { folderUri: URI.from({ scheme: 'mambo-fs', path: '/mambo' }) },",
        "      trusted: true,",
        "      open: async () => true,",
        "    },",
        "    additionalBuiltinExtensions: [URI.parse(plotterUrl), URI.parse(mamboUrl)],",
        "    productConfiguration: {",
        "      nameShort: 'Mambo Web IDE',",
        "      nameLong: 'Mambo Web IDE',",
        "      applicationName: 'mambo-web',",
        "      dataFolderName: '.mambo-web',",
        "      version: '${vscodeVersion}',",
        "      quality: 'stable',",
        "      webEndpointUrlTemplate: siteBase.toString().replace(/[/]+$/, ''),",
        "      webviewContentExternalBaseUrlTemplate: siteBase.toString().replace(/[/]+$/, '') + '/out/vs/workbench/contrib/webview/browser/pre/',",
        "    },",
        "    configurationDefaults: {",
        "      'workbench.colorTheme': 'Default Dark Modern',",
        "      'workbench.startupEditor': 'none',",
        "      'security.workspace.trust.enabled': false,",
        "      'telemetry.telemetryLevel': 'off',",
        "    },",
        "  });",
        "  if (splash) { splash.classList.add('hidden'); setTimeout(() => splash.remove(), 220); }",
        "} catch (err) {",
        "  console.error('[mambo-web] Failed to start VS Code workbench:', err);",
        "  const el = document.getElementById('mambo-boot-status');",
        "  if (el) el.textContent = 'Startup error: ' + (err && err.message ? err.message : String(err));",
        "}",
      ].join('\\n');
      document.body.appendChild(script);
    }

    bootWorkbench();
  })();
  </script>
</body>
</html>
`;
}

function ensureCspAllowsLocalGdbAndSvd(html) {
  return html.replace(/<meta\b[^>]*>/gi, (metaTag) => {
    if (!/\bhttp-equiv\s*=\s*(?:"Content-Security-Policy"|'Content-Security-Policy')/i.test(metaTag)) {
      return metaTag;
    }
    return metaTag.replace(
      /(\bcontent\s*=\s*)(?:"([^"]*)"|'([^']*)')/i,
      (_attrMatch, prefix, doubleQuoted, singleQuoted) => {
        const quote = doubleQuoted !== undefined ? '"' : "'";
        const rawPolicy = doubleQuoted !== undefined ? doubleQuoted : singleQuoted;
        const directives = [];
        const byName = new Map();

        for (const chunk of rawPolicy.split(';')) {
          const trimmed = chunk.trim();
          if (!trimmed) continue;
          const tokens = trimmed.split(/\s+/);
          const name = tokens[0].toLowerCase();
          const values = tokens.slice(1);
          if (!byName.has(name)) {
            const entry = { name, values };
            byName.set(name, entry);
            directives.push(entry);
          } else {
            const existing = byName.get(name);
            for (const v of values) {
              if (!existing.values.includes(v)) existing.values.push(v);
            }
          }
        }

        const ensureTokens = (name, requiredTokens) => {
          let entry = byName.get(name);
          if (!entry) {
            entry = { name, values: [] };
            byName.set(name, entry);
            directives.push(entry);
          }
          // Remove 'none' if we are explicitly granting sources for this directive.
          entry.values = entry.values.filter((t) => t.toLowerCase() !== "'none'");
          for (const token of requiredTokens) {
            if (!entry.values.includes(token)) {
              entry.values.push(token);
            }
          }
        };

        const defaultSrc = byName.get('default-src');
        const defaultIsNone = defaultSrc && defaultSrc.values.some((t) => t.toLowerCase() === "'none'");
        if (byName.has('script-src') || defaultIsNone) {
          ensureTokens('script-src', ["'self'", "'wasm-unsafe-eval'", 'blob:']);
        }
        ensureTokens('worker-src', ["'self'", 'blob:']);
        ensureTokens('connect-src', ["'self'", 'blob:', 'data:']);

        const rebuilt =
          directives
            .map((d) => (d.values.length > 0 ? `${d.name} ${d.values.join(' ')}` : d.name))
            .join('; ') + ';';
        return `${prefix}${quote}${rebuilt}${quote}`;
      },
    );
  });
}

function renderIndexHtml(html, extMeta) {
  let rendered = html.replaceAll('{{WORKBENCH_WEB_BASE_URL}}', '.');

  const defaultConfig = {
    additionalBuiltinExtensions: [
      { path: './extensions/serial-plotter-vscode' },
      { path: './extensions/mambo-vscode' },
    ],
    productConfiguration: {
      nameShort: 'Mambo Web IDE',
      nameLong: 'Mambo Web IDE',
    },
  };
  if (rendered.includes('{{WORKBENCH_WEB_CONFIGURATION}}')) {
    rendered = rendered.replaceAll(
      '{{WORKBENCH_WEB_CONFIGURATION}}',
      JSON.stringify(defaultConfig).replace(/"/g, '&quot;'),
    );
  }
  if (rendered.includes('{{WORKBENCH_AUTH_SESSION}}')) {
    rendered = rendered.replaceAll('{{WORKBENCH_AUTH_SESSION}}', '');
  }

  const bootstrap = buildRuntimeBootstrapScript(extMeta);

  if (rendered.includes('</head>')) {
    rendered = rendered.replace('</head>', `${bootstrap}\n</head>`);
  } else {
    rendered = `${bootstrap}\n${rendered}`;
  }

  return ensureCspAllowsLocalGdbAndSvd(rendered);
}

function findWorkbenchHtml(vscodeWebDir) {
  const candidates = [
    path.join(vscodeWebDir, 'out', 'vs', 'code', 'browser', 'workbench', 'workbench.html'),
    path.join(vscodeWebDir, 'workbench.html'),
    path.join(vscodeWebDir, 'index.html'),
  ];
  for (const c of candidates) {
    if (fs.existsSync(c)) return c;
  }
  throw new Error(`Could not find workbench.html inside ${vscodeWebDir}`);
}

function copyAssetsTree(assetsDir, outAssetsDir) {
  if (!assetsDir || !fs.existsSync(assetsDir)) return;
  const subdirs = ['toolchain', 'sdk', 'pyodide'];
  for (const sub of subdirs) {
    const src = path.join(assetsDir, sub);
    if (fs.existsSync(src)) {
      copyDirRecursive(src, path.join(outAssetsDir, sub));
    }
  }
}

function writeSdkIndex(outAssetsDir) {
  const sdkDir = path.join(outAssetsDir, 'sdk');
  fs.mkdirSync(sdkDir, { recursive: true });

  const directories = [];
  const variantMap = new Map();
  const variantOrder = { standard: 0, tracing: 1 };

  for (const ent of fs.readdirSync(sdkDir, { withFileTypes: true })) {
    if (!ent.isDirectory()) continue;
    const dirName = ent.name;
    const dirPath = path.join(sdkDir, dirName);
    if (!fs.existsSync(path.join(dirPath, 'manifest.json'))) continue;

    directories.push(dirName);
    const isTracing = dirName.endsWith('-tracing');
    const baseBoard = isTracing ? dirName.slice(0, -'-tracing'.length) : dirName;
    const variant = isTracing ? 'tracing' : 'standard';
    if (!variantMap.has(baseBoard)) {
      variantMap.set(baseBoard, new Set());
    }
    variantMap.get(baseBoard).add(variant);
  }

  directories.sort();
  const boards = Array.from(variantMap.keys()).sort();
  const variants = {};
  for (const board of boards) {
    variants[board] = Array.from(variantMap.get(board)).sort(
      (a, b) => (variantOrder[a] ?? 99) - (variantOrder[b] ?? 99) || a.localeCompare(b),
    );
  }

  const index = {
    schemaVersion: 1,
    boards,
    directories,
    variants,
  };
  fs.writeFileSync(path.join(sdkDir, 'index.json'), JSON.stringify(index, null, 2) + '\n', 'utf8');
  return index;
}

function copyPerfettoUiBundle(perfettoDir, outDir) {
  const skipped = { available: false, path: null, fileCount: 0, totalBytes: 0, maxFileBytes: 0 };
  if (!perfettoDir) return skipped;

  const indexPath = path.join(perfettoDir, 'index.html');
  if (!fs.existsSync(indexPath)) {
    console.warn(`[build_gh_pages] WARNING: Skipping Perfetto UI (missing index.html in ${perfettoDir})`);
    return skipped;
  }

  const targetDir = path.join(outDir, 'perfetto');
  copyDirRecursive(perfettoDir, targetDir);

  // Inject same-origin theme bridge so embedded Perfetto UI v60 follows VS Code Dark/Light theme natively.
  const themeBridgeJs = `// SPDX-License-Identifier: Apache-2.0
(function () {
  "use strict";
  var STORAGE_KEY = "perfettoSettings";

  function readStoredSettings() {
    try {
      var raw = window.localStorage.getItem(STORAGE_KEY);
      var parsed = JSON.parse(raw || "{}");
      return parsed && typeof parsed === "object" ? parsed : {};
    } catch (_) {
      return {};
    }
  }

  function applyThemeToStorage(theme) {
    if (theme !== "dark" && theme !== "light") return false;
    var current = readStoredSettings();
    var changed = current.theme !== theme;
    current.theme = theme;
    try {
      window.localStorage.setItem(STORAGE_KEY, JSON.stringify(current));
    } catch (_) {
      // Ignore storage quota / sandbox restrictions
    }
    var styleId = "mambo-perfetto-boot-bg";
    var bg = theme === "dark" ? "#1e1e1e" : "#f3f3f3";
    var style = document.getElementById(styleId);
    if (!style) {
      style = document.createElement("style");
      style.id = styleId;
      document.head.appendChild(style);
    }
    style.textContent = "html,body,#app_load{background-color:" + bg + " !important;}";
    return changed;
  }

  try {
    var params = new URLSearchParams(window.location.search);
    var initTheme = params.get("mamboTheme");
    if (initTheme === "dark" || initTheme === "light") {
      applyThemeToStorage(initTheme);
    }
  } catch (_) {}

  window.addEventListener("message", function (ev) {
    var msg = ev.data;
    if (!msg || typeof msg !== "object" || msg.type !== "mambo:setTheme") return;
    var targetTheme = msg.theme === "dark" ? "dark" : "light";
    var changed = applyThemeToStorage(targetTheme);
    var alreadyDark = !!document.querySelector(".pf-theme-provider--dark");
    var alreadyLight = !!document.querySelector(".pf-theme-provider--light");
    var domMatches = (targetTheme === "dark" && alreadyDark) || (targetTheme === "light" && alreadyLight);
    if (changed || ((alreadyDark || alreadyLight) && !domMatches)) {
      try {
        if (window.parent && window.parent !== window) {
          window.parent.postMessage({ type: "mambo:themeReloading", theme: targetTheme }, "*");
        }
      } catch (_) {}
      try {
        var nextUrl = new URL(window.location.href);
        nextUrl.searchParams.set("mamboTheme", targetTheme);
        window.location.replace(nextUrl.toString());
      } catch (_) {
        window.location.reload();
      }
    }
  });
})();
`;
  fs.writeFileSync(path.join(targetDir, 'mambo-theme-bridge.js'), themeBridgeJs, 'utf8');
  const outIndexPath = path.join(targetDir, 'index.html');
  const rawHtml = fs.readFileSync(outIndexPath, 'utf8');
  if (!rawHtml.includes('mambo-theme-bridge.js')) {
    const patchedHtml = rawHtml.replace(
      /<head([^>]*)>/i,
      '<head$1>\n  <script src="mambo-theme-bridge.js"></script>'
    );
    fs.writeFileSync(outIndexPath, patchedHtml, 'utf8');
  }

  let fileCount = 0;
  let totalBytes = 0;
  let maxFileBytes = 0;

  function walk(dir) {
    for (const ent of fs.readdirSync(dir, { withFileTypes: true })) {
      const full = path.join(dir, ent.name);
      if (ent.isDirectory()) {
        walk(full);
      } else if (ent.isFile()) {
        const stat = fs.statSync(full);
        const rel = path.relative(outDir, full).split(path.sep).join('/');
        if (stat.size >= MAX_STATIC_FILE_BYTES) {
          throw new Error(
            `Perfetto UI file exceeds 25 MB limit: ${rel} (${(stat.size / 1024 / 1024).toFixed(2)} MB)`,
          );
        }
        fileCount++;
        totalBytes += stat.size;
        if (stat.size > maxFileBytes) maxFileBytes = stat.size;
      }
    }
  }
  walk(targetDir);

  return {
    available: true,
    path: 'perfetto/index.html',
    fileCount,
    totalBytes,
    maxFileBytes,
  };
}

function sha256Buffer(buf) {
  return crypto.createHash('sha256').update(buf).digest('hex');
}

function copyGdbToolchainAssets(toolchainDir, outDir, outAssetsDir) {
  const result = {
    available: false,
    gdbWasm: null,
    gdbJs: null,
    gdbLicenses: null,
    gdbManifest: null,
  };
  if (!toolchainDir || !fs.existsSync(toolchainDir)) return result;

  const srcGdbWasm = path.join(toolchainDir, 'gdb.wasm.gz');
  const srcGdbJs = path.join(toolchainDir, 'gdb.js');
  if (!fs.existsSync(srcGdbWasm) || !fs.existsSync(srcGdbJs)) {
    // Ensure partial GDB files are never left exposed in assets/toolchain/.
    for (const stale of ['gdb.wasm.gz', 'gdb.js', 'gdb-licenses.tar.gz', 'gdb-manifest.json']) {
      fs.rmSync(path.join(outAssetsDir, 'toolchain', stale), { force: true });
    }
    return result;
  }

  const rootToolchainDir = path.join(outDir, 'toolchain');
  const assetsToolchainDir = path.join(outAssetsDir, 'toolchain');
  fs.mkdirSync(rootToolchainDir, { recursive: true });
  fs.mkdirSync(assetsToolchainDir, { recursive: true });

  const mirrorFile = (name) => {
    const src = path.join(toolchainDir, name);
    if (!fs.existsSync(src)) return false;
    fs.copyFileSync(src, path.join(rootToolchainDir, name));
    fs.copyFileSync(src, path.join(assetsToolchainDir, name));
    return true;
  };

  mirrorFile('gdb.wasm.gz');
  mirrorFile('gdb.js');
  result.available = true;
  result.gdbWasm = 'toolchain/gdb.wasm.gz';
  result.gdbJs = 'toolchain/gdb.js';
  if (mirrorFile('gdb-licenses.tar.gz')) {
    result.gdbLicenses = 'toolchain/gdb-licenses.tar.gz';
  }
  if (mirrorFile('gdb-manifest.json')) {
    result.gdbManifest = 'toolchain/gdb-manifest.json';
  }
  return result;
}

function packageCompressedSvds(repoRoot, outDir, outAssetsDir) {
  const rootSvdDir = path.join(outDir, 'svd');
  const assetsSvdDir = path.join(outAssetsDir, 'svd');
  const svdPaths = {};
  const svdMeta = {};

  for (const entry of BOARD_SVD_SOURCES) {
    const srcPath = path.join(repoRoot, entry.sourceRelPath);
    if (!fs.existsSync(srcPath)) {
      console.warn(`[build_gh_pages] WARNING: Missing SVD source for ${entry.board}: ${srcPath}`);
      continue;
    }
    const raw = fs.readFileSync(srcPath);
    const gz = zlib.gzipSync(raw, { level: 9, mtime: 0 });
    if (gz.length >= MAX_STATIC_FILE_BYTES) {
      throw new Error(
        `Compressed SVD for ${entry.board} exceeds 25 MB limit (${(gz.length / 1024 / 1024).toFixed(2)} MB)`,
      );
    }

    fs.mkdirSync(rootSvdDir, { recursive: true });
    fs.mkdirSync(assetsSvdDir, { recursive: true });
    const filename = `${entry.board}.svd.gz`;
    fs.writeFileSync(path.join(rootSvdDir, filename), gz);
    fs.writeFileSync(path.join(assetsSvdDir, filename), gz);

    const relPath = `svd/${filename}`;
    svdPaths[entry.board] = relPath;
    svdMeta[entry.board] = {
      path: relPath,
      source: entry.sourceRelPath,
      rawSize: raw.length,
      size: gz.length,
      sha256: sha256Buffer(gz),
    };
  }

  return { svdPaths, svdMeta };
}

function writeAssetsManifest(outDir, outAssetsDir, meta) {
  const hasLlvmWasm = fs.existsSync(path.join(outAssetsDir, 'toolchain', 'llvm-arm.wasm.gz'));
  const hasClangRes = fs.existsSync(path.join(outAssetsDir, 'toolchain', 'clang-res-bundle.json.gz'));

  const rootManifest = {
    schemaVersion: 1,
    commit: meta.seedMeta.commit,
    workspaceSeed: 'assets/workspace-seed.json.gz',
    gdbWasm: meta.gdbMeta.gdbWasm,
    gdbJs: meta.gdbMeta.gdbJs,
    gdbLicenses: meta.gdbMeta.gdbLicenses,
    gdbManifest: meta.gdbMeta.gdbManifest,
    toolchain: {
      llvmWasm: hasLlvmWasm ? 'assets/toolchain/llvm-arm.wasm.gz' : null,
      clangResBundle: hasClangRes ? 'assets/toolchain/clang-res-bundle.json.gz' : null,
      gdbWasm: meta.gdbMeta.gdbWasm,
      gdbJs: meta.gdbMeta.gdbJs,
      gdbLicenses: meta.gdbMeta.gdbLicenses,
      gdbManifest: meta.gdbMeta.gdbManifest,
    },
    svd: meta.svdResult.svdPaths,
    svdMeta: meta.svdResult.svdMeta,
    sdkIndex: 'assets/sdk/index.json',
    perfettoUi: meta.perfettoMeta?.available ? meta.perfettoMeta.path : null,
  };

  const fileHashes = {};
  (function walkAssetHashes(dir) {
    if (!fs.existsSync(dir)) return;
    for (const ent of fs.readdirSync(dir, { withFileTypes: true })) {
      const full = path.join(dir, ent.name);
      if (ent.isDirectory()) {
        walkAssetHashes(full);
      } else if (ent.isFile() && ent.name !== 'assets-manifest.json') {
        if (
          ent.name.endsWith('.gz') ||
          ent.name === 'gdb.js' ||
          ent.name.endsWith('.svd') ||
          ent.name === 'manifest.json'
        ) {
          const rel = path.relative(outAssetsDir, full).split(path.sep).join('/');
          const buf = fs.readFileSync(full);
          fileHashes[rel] = {
            size: buf.length,
            sha256: crypto.createHash('sha256').update(buf).digest('hex'),
          };
        }
      }
    }
  })(outAssetsDir);

  const assetsManifest = {
    schemaVersion: 1,
    commit: meta.seedMeta.commit,
    workspaceSeed: 'workspace-seed.json.gz',
    gdbWasm: meta.gdbMeta.gdbWasm,
    gdbJs: meta.gdbMeta.gdbJs,
    gdbLicenses: meta.gdbMeta.gdbLicenses,
    gdbManifest: meta.gdbMeta.gdbManifest,
    toolchain: {
      llvmWasm: hasLlvmWasm ? 'toolchain/llvm-arm.wasm.gz' : null,
      clangResBundle: hasClangRes ? 'toolchain/clang-res-bundle.json.gz' : null,
      gdbWasm: meta.gdbMeta.gdbWasm,
      gdbJs: meta.gdbMeta.gdbJs,
      gdbLicenses: meta.gdbMeta.gdbLicenses,
      gdbManifest: meta.gdbMeta.gdbManifest,
    },
    svd: meta.svdResult.svdPaths,
    svdMeta: meta.svdResult.svdMeta,
    sdkIndex: 'sdk/index.json',
    perfettoUi: meta.perfettoMeta?.available ? `../${meta.perfettoMeta.path}` : null,
    fileHashes,
  };

  fs.writeFileSync(path.join(outDir, 'assets-manifest.json'), JSON.stringify(rootManifest, null, 2) + '\n', 'utf8');
  fs.writeFileSync(
    path.join(outAssetsDir, 'assets-manifest.json'),
    JSON.stringify(assetsManifest, null, 2) + '\n',
    'utf8',
  );
}

function verifyStaticLimits(outDir) {
  const MAX_PAGES_FILE_BYTES = 100 * 1024 * 1024;
  const oversized = [];
  function walk(dir) {
    for (const ent of fs.readdirSync(dir, { withFileTypes: true })) {
      const full = path.join(dir, ent.name);
      if (ent.isDirectory()) walk(full);
      else if (ent.isFile()) {
        const stat = fs.statSync(full);
        const rel = path.relative(outDir, full).split(path.sep).join('/');
        const limit =
          rel.startsWith('assets/') ||
          rel.startsWith('toolchain/') ||
          rel.startsWith('svd/') ||
          rel.startsWith('perfetto/')
            ? MAX_STATIC_FILE_BYTES
            : MAX_PAGES_FILE_BYTES;
        if (stat.size >= limit) {
          oversized.push({ file: rel, size: stat.size, limit });
        }
      }
    }
  }
  walk(outDir);
  if (oversized.length > 0) {
    const detail = oversized
      .map((o) => `${o.file} (${(o.size / 1024 / 1024).toFixed(2)} MB >= ${(o.limit / 1024 / 1024).toFixed(0)} MB)`)
      .join(', ');
    throw new Error(`Static bundle contains oversized files: ${detail}`);
  }
}

function main() {
  const args = parseArgs(process.argv);
  const required = ['vscode-web-dir', 'mambo-ext-dir', 'plotter-ext-dir', 'assets-dir', 'repo-root', 'out-dir'];
  for (const key of required) {
    if (!args[key]) {
      throw new Error(`Missing required argument --${key}`);
    }
  }

  const vscodeWebDir = path.resolve(args['vscode-web-dir']);
  const mamboExtDir = path.resolve(args['mambo-ext-dir']);
  const plotterExtDir = path.resolve(args['plotter-ext-dir']);
  const assetsDir = path.resolve(args['assets-dir']);
  const perfettoDir = args['perfetto-dir'] ? path.resolve(args['perfetto-dir']) : null;
  const toolchainDir = args['toolchain-dir']
    ? path.resolve(args['toolchain-dir'])
    : path.join(assetsDir, 'toolchain');
  const repoRoot = path.resolve(args['repo-root']);
  const outDir = path.resolve(args['out-dir']);

  const mamboId = readExtensionId(mamboExtDir, 'ttwards.mambo-vscode');
  const plotterId = readExtensionId(plotterExtDir, 'captainkaz.serial-plotter-vscode');

  fs.rmSync(outDir, { recursive: true, force: true });
  fs.mkdirSync(outDir, { recursive: true });

  // 1. Copy official vscode-web standalone
  copyDirRecursive(vscodeWebDir, outDir);

  // 2. Embed both independent VS Code Web extensions (ensure package.nls.json exists to avoid 404s)
  const mamboOut = path.join(outDir, 'extensions', 'mambo-vscode');
  const plotterOut = path.join(outDir, 'extensions', 'serial-plotter-vscode');
  copyDirRecursive(mamboExtDir, mamboOut, EXT_SKIP_DIRS);
  copyDirRecursive(plotterExtDir, plotterOut, EXT_SKIP_DIRS);
  for (const extOut of [mamboOut, plotterOut]) {
    const nlsPath = path.join(extOut, 'package.nls.json');
    if (!fs.existsSync(nlsPath)) fs.writeFileSync(nlsPath, '{}\n', 'utf8');
  }
  // Cache-bust fixed webview asset filenames (webview.js / webview.css) per deploy commit
  const plotterWebviewHtml = path.join(plotterOut, 'media', 'plotter', 'webview.html');
  if (fs.existsSync(plotterWebviewHtml)) {
    const ver = detectRepoCommit(repoRoot).slice(0, 10) + '-' + Date.now().toString(36);
    const html = fs.readFileSync(plotterWebviewHtml, 'utf8');
    const busted = html.replace(/(webview\.(?:js|css))(?=["'])/g, `$1?v=${ver}`);
    fs.writeFileSync(plotterWebviewHtml, busted, 'utf8');
  }

  // 3. Emit WebMCP host shim and top-level Window <-> Worker hardware/FS bridge
  fs.writeFileSync(path.join(outDir, 'webmcp-host-shim.js'), WEBMCP_HOST_SHIM_JS, 'utf8');
  fs.writeFileSync(path.join(outDir, 'mambo-hw-bridge.js'), MAMBO_HW_BRIDGE_JS, 'utf8');

  // 4. Render workbench.html -> index.html (prefer direct ES module bootstrap for standalone vscode-web)
  let vscodeVersion = '1.151.1';
  try {
    const vscPkg = JSON.parse(fs.readFileSync(path.join(vscodeWebDir, 'package.json'), 'utf8'));
    if (typeof vscPkg.version === 'string' && vscPkg.version.length > 0) vscodeVersion = vscPkg.version;
  } catch {
    // Keep fallback version
  }
  const internalMain = path.join(outDir, 'out', 'vs', 'workbench', 'workbench.web.main.internal.js');
  const indexHtml = fs.existsSync(internalMain)
    ? renderStandaloneIndexHtml({ mamboId, plotterId, vscodeVersion })
    : renderIndexHtml(fs.readFileSync(findWorkbenchHtml(vscodeWebDir), 'utf8'), {
        mamboId,
        plotterId,
      });
  fs.writeFileSync(path.join(outDir, 'index.html'), indexHtml, 'utf8');

  // 5. Patch webview pre/index.html to permit strict same-origin hosting (GitHub Pages / localhost),
  //    grant WebUSB/WebSerial/WebHID permissions to embedded webview iframes,
  //    ensure CSP permits same-origin toolchain/gdb.js, toolchain/gdb.wasm.gz, svd/*.svd.gz, and WebAssembly,
  //    AND recompute the CSP <meta> script-src 'sha256-...' hash dynamically so any vscode-web version works.
  const webviewPrePath = path.join(outDir, 'out', 'vs', 'workbench', 'contrib', 'webview', 'browser', 'pre', 'index.html');
  if (fs.existsSync(webviewPrePath)) {
    const preHtml = fs.readFileSync(webviewPrePath, 'utf8');
    let patched = preHtml;
    const targetCheck = 'if (hostname === parentOriginHash || hostname.startsWith(parentOriginHash + \'.\')) {';
    if (patched.includes(targetCheck)) {
      patched = patched.replace(
        targetCheck,
        'if (hostname === parentOriginHash || hostname.startsWith(parentOriginHash + \'.\') || window.location.origin === parentOrigin) {',
      );
    }
    const targetAllow = "const allowRules = ['cross-origin-isolated;', 'autoplay;'];";
    if (patched.includes(targetAllow)) {
      patched = patched.replace(
        targetAllow,
        "const allowRules = ['usb;', 'serial;', 'hid;', 'cross-origin-isolated;', 'autoplay;'];",
      );
    }
    if (patched !== preHtml) {
      const inlineMatch = patched.match(/<script(?:\s+[^>]*)?>([\s\S]*?)<\/script>/i);
      if (inlineMatch) {
        const newHash = crypto.createHash('sha256').update(inlineMatch[1], 'utf8').digest('base64');
        patched = patched.replace(
          /(script-src\s+)'sha256-[^']+'/i,
          `$1'sha256-${newHash}'`,
        );
      }
    }
    patched = ensureCspAllowsLocalGdbAndSvd(patched);
    if (patched !== preHtml) {
      fs.writeFileSync(webviewPrePath, patched, 'utf8');
    }
  }

  // 5a. Ensure webWorkerExtensionHostIframe.html CSP (if present) allows same-origin Wasm/Worker/SVD loading
  const workerHostIframePath = path.join(
    outDir,
    'out',
    'vs',
    'workbench',
    'services',
    'extensions',
    'worker',
    'webWorkerExtensionHostIframe.html',
  );
  if (fs.existsSync(workerHostIframePath)) {
    const workerHtml = fs.readFileSync(workerHostIframePath, 'utf8');
    const patchedWorkerHtml = ensureCspAllowsLocalGdbAndSvd(workerHtml);
    if (patchedWorkerHtml !== workerHtml) {
      fs.writeFileSync(workerHostIframePath, patchedWorkerHtml, 'utf8');
    }
  }

  // 5b. Also allow usb/serial/hid on the outer iframe.webview container created by vscode-web workbench
  const workbenchInternalPath = path.join(outDir, 'out', 'vs', 'workbench', 'workbench.web.main.internal.js');
  if (fs.existsSync(workbenchInternalPath)) {
    const wbJs = fs.readFileSync(workbenchInternalPath, 'utf8');
    const targetWbAllow = '["cross-origin-isolated","autoplay"]';
    if (wbJs.includes(targetWbAllow)) {
      fs.writeFileSync(
        workbenchInternalPath,
        wbJs.replaceAll(targetWbAllow, '["usb","serial","hid","cross-origin-isolated","autoplay"]'),
        'utf8',
      );
    }
  }

  // 6. Generate workspace seed archive, copy toolchain/sdk/pyodide assets,
  //    write assets/sdk/index.json, mirror optional GDB Wasm & Perfetto UI assets,
  //    package per-board gzipped SVDs, and emit assets-manifest.json
  const outAssetsDir = path.join(outDir, 'assets');
  fs.mkdirSync(outAssetsDir, { recursive: true });
  const seedMeta = buildWorkspaceSeed(repoRoot, path.join(outAssetsDir, 'workspace-seed.json.gz'));
  copyAssetsTree(assetsDir, outAssetsDir);
  const sdkIndex = writeSdkIndex(outAssetsDir);
  const gdbMeta = copyGdbToolchainAssets(toolchainDir, outDir, outAssetsDir);
  const perfettoMeta = copyPerfettoUiBundle(perfettoDir, outDir);
  const svdResult = packageCompressedSvds(repoRoot, outDir, outAssetsDir);
  writeAssetsManifest(outDir, outAssetsDir, { seedMeta, gdbMeta, svdResult, perfettoMeta });

  // 7. Enforce <25 MB single-file limit across static assets and <100 MB across entire bundle
  verifyStaticLimits(outDir);

  const svdSummary = Object.entries(svdResult.svdMeta)
    .map(([board, info]) => `${board}=${(info.size / 1024).toFixed(1)}KB`)
    .join(', ');
  const perfettoSummary = perfettoMeta.available
    ? `${perfettoMeta.fileCount} files (${(perfettoMeta.totalBytes / 1024 / 1024).toFixed(2)} MB)`
    : 'skipped';
  const sdkSummary =
    sdkIndex.directories.length > 0 ? sdkIndex.directories.join(', ') : 'none';
  console.log(
    `[build_gh_pages] Assembled ${outDir}: extensions=[${plotterId}, ${mamboId}], seed=${seedMeta.fileCount} files (${(seedMeta.size / 1024).toFixed(1)} KB, commit=${seedMeta.commit.slice(0, 12)}), gdb=${gdbMeta.available ? 'bundled' : 'skipped'}, perfetto=${perfettoSummary}, sdk=[${sdkSummary}], svd=[${svdSummary}]`,
  );
}

main();
