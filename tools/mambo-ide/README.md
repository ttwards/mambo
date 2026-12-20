# Mambo Web IDE Monorepo (`tools/mambo-ide`)

本目录承载零安装 Mambo Web IDE 的全部 TypeScript 源码与可重现构建脚本。完整架构原理、使用手册与 27 工具 MCP 契约见 [Documents/platform/web-ide.md](../../Documents/platform/web-ide.md)。

<p align="center">
  <img src="../../assets/web-ide/workbench-overview.png" width="920" alt="Mambo Web IDE 实机工作台截图">
</p>
<p align="center">
  <img src="../../assets/web-ide/west-build-binutils.png" width="920" alt="west build 纯净构建与 ARM binutils 实机运行截图">
</p>

## 包依赖与双目标构建

```mermaid
flowchart LR
  CORE["@mambo/core (纯 TS 跨平台引擎)"] --> EXT["ttwards.mambo-vscode (通用扩展)"]
  CORE --> CLI["@mambo/cli (stdio MCP + 回环 WS)"]
  EXT -->|"esbuild browser"| WEBDIST["dist/web/extension.js (VS Code Web Worker)"]
  EXT -->|"esbuild node"| NODEDIST["dist/node/extension.js (桌面 VS Code)"]
  CLI -->|"esbuild node"| CLIDIST["dist/cli.js (npx @mambo/cli mcp)"]
```

## 目录结构

```text
tools/mambo-ide/
├── package.json                 # npm workspaces 根配置与 esbuild 构建脚本
├── tsconfig.base.json           # 共享 TypeScript 编译选项
├── packages/
│   ├── core/                    # @mambo/core：纯 TS 跨平台引擎
│   │   ├── src/
│   │   │   ├── types.ts         # 板卡规格 (Board C / A / DM-MC02)、SRAM 区间与公共类型
│   │   │   ├── wasi-llvm-app.ts # WASI Preview 1 内存运行时 (stdout '-' 重定向)
│   │   │   ├── compiler-pipeline.ts # 三层透明 Board SDK + 增量缓存编译管线
│   │   │   ├── object-cache.ts  # SHA-256 增量 .o 缓存
│   │   │   ├── cmake-parser.ts  # CMakeLists.txt 解析
│   │   │   ├── pyodide-kconfig-dts.ts # Kconfig/DTS 配置代码生成调度
│   │   │   ├── gzip-loader.ts   # 流式解压与魔数校验
│   │   │   ├── webusb-stlink.ts # WebUSB ST-Link 严格请求-响应状态机
│   │   │   ├── webhid-cmsis-dap.ts # 纯 TS SWD MEM-AP CMSIS-DAP (零 .FLM)
│   │   │   └── precommit-checker.ts # SPDX / LF / 尾随空白检查
│   │   └── tests/core.test.ts   # Node 内置 test runner 单元测试
│   ├── vscode-ext/              # ttwards.mambo-vscode：通用 VS Code 扩展 (Node + Web)
│   │   └── src/
│   │       ├── extension.ts     # 扩展激活入口
│   │       ├── mambo-fs-provider.ts # mambo-fs 与本地目录挂载
│   │       ├── sidebar-view.ts  # mambo.sidebar 快捷操作面板
│   │       ├── west-terminal.ts # Mambo West Pseudoterminal & Fault 解码
│   │       ├── hardware-arbiter.ts # 全局互斥锁 + Level 0/1/2 安全门禁
│   │       ├── agent-bridge.ts  # MamboMcpRouter (6 大域 27 工具, WebMCP/vscode.lm/WS)
│   │       ├── c-symbol-indexer.ts # C 语法诊断与符号索引
│   │       ├── repo-workspace-manager.ts # 开放多仓库导入、west.yml 解析与 PR 路由
│   │       └── default-core-adapter.ts # 默认 @mambo/core 适配器
│   └── cli/                     # @mambo/cli：本机 stdio MCP Server + 回环 WS Bridge
│       └── src/
│           ├── cli.ts           # npx @mambo/cli mcp CLI 入口
│           ├── mcp-server.ts    # JSON-RPC 2.0 (NDJSON/Content-Length) + Origin 白名单
│           └── tool-catalog.ts  # 与 agent-bridge.ts 严格对齐的 27 工具目录
└── scripts/
    ├── build_wasm_toolchain.sh  # 基于 wasi-sdk-29 与锁定 LLVM commit 编译 llvm-arm.wasm
    ├── export_board_sdk.mjs     # 导出三层透明 Board SDK (严格 <25 MB/件)
    ├── build_gh_pages.mjs       # 组装同源 pages-dist/ (hw-bridge + webmcp shim + CSP sha256 动态重算)
    └── verify_clean_provenance.mjs # 供应链洁净度硬门禁
```

## 环境要求

- Node.js `>= 20.0.0`（GitHub Actions 使用 Node 22）
- npm workspaces

## 构建与测试命令

在 `tools/mambo-ide/` 目录下执行：

```shell
# 安装开发依赖 (esbuild)
npm install --no-audit --no-fund

# 全量构建：@mambo/core、mambo-vscode (node + web)、@mambo/cli
npm run build

# 也可以按包单独构建
npm run build:core
npm run build:ext:node
npm run build:ext:web
npm run build:cli

# 运行核心单元测试 (node --test)
npm test

# 运行供应链洁净度硬门禁
npm run verify:provenance
```

## 启动本地 MCP 桥接服务

构建完成后，可通过以下方式启动 stdio MCP Server 并监听 `ws://127.0.0.1:17890`：

```shell
node packages/cli/dist/cli.js mcp --host 127.0.0.1 --port 17890
```

安全限制：仅允许绑定 `127.0.0.1`、`localhost` 或 `::1`，且 WebSocket 握手严格校验 Origin 白名单。

## 本地导出 Board SDK

在已初始化并构建过样例的 `west` 工作区中执行（以 `robomaster_board_c` 为例）：

```shell
node tools/mambo-ide/scripts/export_board_sdk.mjs \
  --workspace <west-workspace> \
  --build-dir <west-build-dir> \
  --board robomaster_board_c \
  --out .sdk-out/robomaster_board_c \
  --wasm <path-to-llvm-arm.wasm> \
  --clang-res <path-to-clang-res-bundle.json.gz>
```

输出产物（每个 `.gz` 文件严格 `< 25 MB`）：
- `manifest.json`
- `isa-runtime.bin.gz`（Tier-1）
- `sdk-sources.json.gz`（Tier-2）
- `prewarmed-objs.bin.gz`（Tier-3）

## 组装同源 `pages-dist/`

准备好官方 `vscode-web` standalone、构建好的 `mambo-vscode` 与 `serial-plotter-vscode`（`CaptainKAZ/web-serial-plotter`，锁定提交 `0cf09307a255f4934ad40d53141f388166aa0f16`）以及 `assets/`（`toolchain/` + `sdk/`）后执行：

```shell
node tools/mambo-ide/scripts/build_gh_pages.mjs \
  --vscode-web-dir <vscode-web> \
  --mambo-ext-dir tools/mambo-ide/packages/vscode-ext \
  --plotter-ext-dir <serial-plotter-vscode> \
  --assets-dir <assets> \
  --repo-root . \
  --out-dir tools/mambo-ide/.pages-dist
```

组装过程会自动完成：
1. 复制 `vscode-web` 与两个扩展目录并补齐缺失的 `package.nls.json`；
2. 生成 `mambo-hw-bridge.js`（顶层 `Window` ↔ Extension Worker 的 WebUSB/WebHID/`showDirectoryPicker` 授权桥接）与 `webmcp-host-shim.js`；
3. 生成直开式 `index.html`（无首屏二次 reload，自动清理旧会话残留的 `coi-serviceworker.js`）；
4. 对 `webview/browser/pre/index.html` 注入同源校验补丁并动态重算 CSP `script-src 'sha256-...'`；
5. 生成 `assets/workspace-seed.json.gz` 并验证全站静态文件体积限制。

## 供应链规范

仓库内不得提交任何 `.wasm`、`.a`、`.o`、`.elf`、`.bin`、`.flm`、`.gz`、`.vsix` 二进制产物或本机路径。提交改动前请运行：

```shell
node tools/mambo-ide/scripts/verify_clean_provenance.mjs --repo .
```
