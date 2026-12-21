# Mambo Web IDE Monorepo (`tools/mambo-ide`)

本目录承载零安装 Mambo Web IDE 的全部 TypeScript 源码与可重现构建脚本。完整架构原理、使用手册与 **35 工具** MCP 契约见 [Documents/platform/web-ide.md](../../Documents/platform/web-ide.md)。

## 发布 Web IDE

进入 [Deploy Mambo Web IDE](https://github.com/ttwards/mambo/actions/workflows/deploy-web-ide.yml)，点 Run workflow。工作流分支始终选 `master`，在 `source_ref` 填要预览的本仓库分支、标签或提交号。

| channel | source_ref | 发布结果 |
|---|---|---|
| alpha（默认） | 留空取 develop | 更新[预览站](https://ttwards.github.io/mambo/preview/)，创建 Alpha 预发布 |
| beta | 留空取 develop | 更新同一预览站，创建 Beta 预发布 |
| production | 必须留空 | 从 master 更新[正式站](https://ttwards.github.io/mambo/)及 vscode-ext-latest |

推送到 master 仍自动发布正式站。develop 的提交不会自动发布。预览不会自动晋升为正式版。上线前合并已审核的改动到 master。可指定历史提交重新发布预览。每站的 `channel.json` 提供渠道与源码提交，预览右上角也显示短提交号。

Pages 一次替换整个站点。正式发布保留最近一次成功预发布的 preview.tar.gz，预览发布保留 vscode-ext-latest 的 production.tar.gz。首次启用先运行正式发布。不要删除正在使用的归档或改动对应发布标签。归档步骤失败时先重跑同一渠道，确认成功后再发布另一渠道。合并大小上限 1 GB。

预览站公开可访问，只能选择受信任的源码。两个路径共享浏览器来源和 USB/HID 授权，工作区、Mambo 缓存与硬件通信通道分开。请勿在两个页面同时操作同一探针。需要隔离授权时请用独立浏览器配置文件。

<p align="center">
  <img src="../../assets/web-ide/workbench-overview.png" width="920" alt="Mambo Web IDE 实机工作台截图">
</p>

<table>
  <tr>
    <td align="center" width="50%">
      <img src="../../assets/web-ide/zephyr-tree-lsp-override.png" width="450" alt="Zephyr/HAL 懒加载树、Tree-sitter 7 大 C LSP 与 SDK 覆写"><br/>
      <sub>Zephyr/HAL 懒加载树、Tree-sitter 7 大 C LSP 与 SDK 覆写</sub>
    </td>
    <td align="center" width="50%">
      <img src="../../assets/web-ide/build-analyzer-pinout-dts.png" width="450" alt="Build Analyzer Treemap 与 Pinout & DTS 冲突检视"><br/>
      <sub>Build Analyzer Treemap 与 Pinout &amp; DTS 冲突检视</sub>
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <img src="../../assets/web-ide/live-watch-hex-crash.png" width="450" alt="Live Watch 非停核监视、Hex Memory 与 Crash Inspector"><br/>
      <sub>Live Watch 非停核监视、Hex Memory 与 Crash Inspector</sub>
    </td>
    <td align="center" width="50%">
      <img src="../../assets/web-ide/menuconfig-console-pwa.png" width="450" alt="浏览器 Menuconfig、Target Console 与离线 PWA 状态"><br/>
      <sub>浏览器 Menuconfig、Target Console 与离线 PWA 状态</sub>
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <img src="../../assets/web-ide/web-gdb-svd-paused.png" width="450" alt="Web GDB 17.2 断点单步与 CMSIS-SVD 外设树"><br/>
      <sub>Web GDB 17.2 断点单步与 CMSIS-SVD 外设树</sub>
    </td>
    <td align="center" width="50%">
      <img src="../../assets/web-ide/perfetto-mode-c-sysview-flow.png" width="450" alt="Perfetto / SystemView RTT 硬件中断到线程 Flow 因果链"><br/>
      <sub>Perfetto / SystemView RTT 硬件中断到线程 Flow 因果链</sub>
    </td>
  </tr>
</table>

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
├── upstream-pins.json           # 统一上游锁清单 (LLVM/GDB Wasm、Perfetto v60.0、web-tree-sitter v0.27.3、tree-sitter-c v0.24.2、clang-format v23.1.7、vscode-web、Plotter SHA-256)
├── configs/
│   └── tracing.conf             # -tracing SystemView Board SDK 叠加配置 (CONFIG_SEGGER_SYSTEMVIEW=y)
├── packages/
│   ├── core/                    # @mambo/core：纯 TS 跨平台引擎
│   │   ├── src/
│   │   │   ├── index.ts         # @mambo/core 统一公共导出入口
│   │   │   ├── types.ts         # 板卡规格 (Board C / A / DM-MC02)、SRAM 区间与 Clang/LLD 诊断解析
│   │   │   ├── wasi-llvm-app.ts # WASI Preview 1 内存运行时 (stdout '-' 重定向，兼供 llvm-arm 与 clang-format 复用)
│   │   │   ├── compiler-pipeline.ts # 三层透明 Board SDK + 增量缓存 + --debug/--opt/--opt-all 全源码优化管线
│   │   │   ├── object-cache.ts  # SHA-256 增量 .o 缓存 (支持 standard / tracing 变体隔离)
│   │   │   ├── cmake-parser.ts  # CMakeLists.txt 解析
│   │   │   ├── pyodide-kconfig-dts.ts # Kconfig/DTS 配置代码生成调度
│   │   │   ├── gzip-loader.ts   # 流式解压、魔数硬校验与基于 assets-manifest.json SHA-256 的浏览器持久化缓存 (Cache API + IndexedDB)
│   │   │   ├── zephyr-tree-overlay.ts # 两级只读 Zephyr/HAL 懒加载树 (Tier-2 + Git Tree IDB 缓存) 与 SDK Override 闭环
│   │   │   ├── c-ast-lsp.ts     # web-tree-sitter + tree-sitter-c + compile_commands.json 驱动的 7 大 C/Zephyr LSP 引擎
│   │   │   ├── clang-format-wasm.ts # @wasm-fmt/clang-format (WASI) 仓储规则格式化引擎与确定性 C 排版兜底
│   │   │   ├── build-analyzer.ts # ELF32 / zephyr.map / .su 静态与运行时栈风险及增量体积分析引擎
│   │   │   ├── dts-pinout-analyzer.ts # 递归下降 DTS 解析、物理引脚/DMA 分配反推与冲突检测引擎
│   │   │   ├── kconfig-dts-browser.ts # 浏览器端 Kconfig Menuconfig 目录解析、prj.conf 无损写回与 Pyodide/确定性热重生成
│   │   │   ├── live-watch.ts    # 1..200 Hz / Max 非停核 SWD Live Watch 聚类块读与 Level 2 对齐写引擎
│   │   │   ├── hex-memory.ts    # 4B 对齐分页内存查看、逐字节 Diff 解码与 FLASH_OPTCR/GPIOA 硬写保护引擎
│   │   │   ├── crash-inspector.ts # Cortex-M4/M7 SCB 故障寄存器解码、异常栈帧还原与 Thumb BL/BLX Backtrace 引擎
│   │   │   ├── target-console.ts # ANSI SGR 彩色日志解析、Zephyr Logging 过滤、5000 行环形缓冲与非停核 RTT 收发
│   │   │   ├── probe-registry.ts # 多探针 (WebUSB ST-Link / WebHID CMSIS-DAP) 序列号记忆、别名与活跃绑定管理
│   │   │   ├── repro-bundle.ts  # 一键可复现现场包 (.mambo-repro.json / ?repro= 6KB 短链) 与 FIPS 180-4 SHA-256 校验
│   │   │   ├── webusb-stlink.ts # WebUSB ST-Link 驱动 (可调 SWD 频率、序列号选择与 WFI FORCEDEBUG 唤醒重试)
│   │   │   ├── webhid-cmsis-dap.ts # 纯 TS SWD MEM-AP CMSIS-DAP (零 .FLM，支持 DAP_Info(0x03) 序列号读取)
│   │   │   ├── cortex-m-rsp.ts  # ARMv7-M 硬件 GDB RSP 服务端 (FPB/DWT/DBGMCU 冻结 + Zephyr RTOS 多线程感知与休眠上下文还原)
│   │   │   ├── gdb-wasm-host.ts # arm-none-eabi-gdb-wasm (JSPI /dev/remote) 宿主封装
│   │   │   ├── svd-parser.ts    # 零依赖 CMSIS-SVD 1.1 解析器 (derivedFrom/Cluster/Dim/Enum)
│   │   │   ├── perfetto-encoder.ts # 零依赖 Google Perfetto .pftrace Protobuf 编码器 + Plotter CSV 无损融合
│   │   │   ├── sysview-decoder.ts # SEGGER SystemView 流式与离线 .SVDat 解码器 (含 Flow 因果链与 sched_waking)
│   │   │   ├── swd-profiler.ts  # 三模非停核追踪引擎 (swd-kernel / mambo-ring / sysview-rtt + _sw_isr_table 反解)
│   │   │   └── precommit-checker.ts # SPDX / LF / 尾随空白检查
│   │   └── tests/               # Node 内置 test runner 单元测试 (共 141 项)
│   │       ├── core.test.ts
│   │       ├── diagnostics-analyzers.test.ts
│   │       ├── gdb-mi-parser.test.ts
│   │       ├── gdb-rsp.test.ts
│   │       ├── live-hex-console-probe-repro.test.ts
│   │       ├── lsp-overlay-format.test.ts
│   │       ├── perfetto-encoder.test.ts
│   │       ├── pwa-and-pins.test.ts
│   │       ├── svd-parser.test.ts
│   │       ├── swd-profiler.test.ts
│   │       ├── sysview-decoder.test.ts
│   │       └── west-shell.test.ts
│   ├── vscode-ext/              # ttwards.mambo-vscode：通用 VS Code 扩展 (Node + Web)
│   │   ├── src/
│   │   │   ├── extension.ts     # 扩展激活入口、Problems 诊断、深链 (?repo/?repro)、命令/视图/LSP/格式化 wiring 与 USB 状态栏
│   │   │   ├── types.ts         # 扩展侧共享状态、DeepLinkParams、安全门禁与适配器类型定义
│   │   │   ├── mambo-fs-provider.ts # mambo-fs、本地目录挂载、Zephyr 两级只读覆盖层与 SDK/RO/OVR 装饰器
│   │   │   ├── sidebar-view.ts  # mambo.sidebar 快捷操作面板 (精简主区 + 10 键诊断赛场折叠区 + 高级设置 + 探针/PWA/OVR 徽章)
│   │   │   ├── west-terminal.ts # Mambo West Pseudoterminal (完整 west 命令含 analyze/pinout/menuconfig/console/probe/repro/format/override)
│   │   │   ├── hardware-arbiter.ts # 全局互斥锁 + Level 0/1/2 安全门禁
│   │   │   ├── c-symbol-indexer.ts # 7 大标准 C LSP Provider、条件编译感知与 WASI .clang-format 文档格式化接入
│   │   │   ├── live-watch-view.ts # mambo.liveWatch 侧边栏非停核实时变量监视表 (1..200 Hz / Max + 趋势线 + Level 2 写门禁)
│   │   │   ├── hex-memory-view.ts # 原生 Hex Memory 十六进制实时内存视图 (预设/符号跳转/多类型解码/危险区写保护)
│   │   │   ├── build-analyzer-view.ts # 原生 Build Analyzer 视图 (Squarified Treemap + Δ 增量对比 + Top 符号与栈风险)
│   │   │   ├── pinout-dts-view.ts # 原生 Pinout & DTS 视图 (外设卡片、物理引脚/DMA 冲突检测与源码跳转)
│   │   │   ├── kconfig-menuconfig-view.ts # 原生 Kconfig Menuconfig 视图 (分组编辑、依赖提示与热重生成引擎标注)
│   │   │   ├── crash-inspector-view.ts # 原生 Crash Inspector 视图 (故障位徽章、异常栈帧、可点击 Backtrace 与 Markdown 导出)
│   │   │   ├── target-console-view.ts # 原生 Target Console 视图 (ANSI 彩色日志、Shell 快捷指令与 ARES Plotter 零 USB 抢占协同)
│   │   │   ├── gdb-mi-parser.ts # 标准 GDB/MI3 递归下降解析器
│   │   │   ├── gdb-debug-adapter.ts # 内联 mambo-gdb DAP (断点/观察点/反汇编/统一收口 mambo-fs:/zephyr 源码懒加载)
│   │   │   ├── svd-peripheral-view.ts # Run & Debug CMSIS-SVD 外设寄存器树视图
│   │   │   ├── perfetto-view.ts # 原生 Perfetto Trace Viewer Tab (同源 Perfetto v60.0 + 主题跟随 + CSV 叠加 + .SVDat 导入)
│   │   │   ├── agent-bridge.ts  # MamboMcpRouter (6 大域 35 工具, WebMCP/vscode.lm/WS)
│   │   │   ├── repo-workspace-manager.ts # 开放多仓库导入、west.yml 解析与 PR 路由
│   │   │   └── default-core-adapter.ts # 默认 @mambo/core 适配器 (SHA-256 缓存、-tracing SDK、Tree-sitter/clang-format、多探针与 SVD)
│   │   └── tests/               # 扩展层单元测试 (共 19 项)
│   │       ├── ide-panels.test.ts
│   │       ├── mcp-and-wiring.test.ts
│   │       └── perfetto-view.test.ts
│   └── cli/                     # @mambo/cli：本机 stdio MCP Server + 回环 WS Bridge
│       └── src/
│           ├── cli.ts           # npx @mambo/cli mcp CLI 入口
│           ├── mcp-server.ts    # JSON-RPC 2.0 (NDJSON/Content-Length) + Origin 白名单
│           └── tool-catalog.ts  # 与 agent-bridge.ts 严格对齐的 35 工具目录
└── scripts/
    ├── fetch_upstream_toolchains.mjs # 拉取并 SHA-256 校验 LLVM/GDB/Tree-sitter/clang-format Wasm 与 Perfetto UI (优先复用 Release 镜像 + 冒烟)
    ├── check_upstream_updates.mjs # 探测 8 个上游新版、重算 upstream-pins.json SHA-256 并标记第三方 alpha Wasm 更新
    ├── build_wasm_toolchain.sh  # 可选源码复现兜底：编译 llvm-arm.wasm
    ├── build_gdb_wasm.sh        # 可选源码复现兜底：编译 gdb.wasm
    ├── export_board_sdk.mjs     # 导出三层透明 Board SDK (标准与 -tracing 变体，严格 <25 MB/件)
    ├── package_vsix.mjs         # 打包通用桌面/Web .vsix 扩展
    ├── build_gh_pages.mjs       # 组装同源 pages-dist/ (hw-bridge 多探针/URL/PWA 桥接 + 无 COI 离线壳 manifest/sw-offline + LSP/格式化资产 + Perfetto + CSP 重算)
    └── verify_clean_provenance.mjs # 供应链洁净度与 upstream-pins.json SHA-256 硬门禁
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

# 运行 Core 单元测试 (node --test，共 141 项)
npm test

# 运行 Extension 单元测试 (node --test，共 19 项；全量合计 160 项)
node --test packages/vscode-ext/tests/*.test.ts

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

准备好官方 `vscode-web` standalone、构建好的 `mambo-vscode` 与 `serial-plotter-vscode`（`CaptainKAZ/web-serial-plotter`，锁定提交 `64285ff00478f2be0692aac4e6c01eaf9b6c879c`）、`assets/`（`toolchain/` + 6 套 `sdk/`，含标准与 `-tracing` 变体）以及可选同源 `perfetto-ui`（`google/perfetto@v60.0`）后执行：

```shell
node tools/mambo-ide/scripts/build_gh_pages.mjs \
  --vscode-web-dir <vscode-web> \
  --mambo-ext-dir tools/mambo-ide/packages/vscode-ext \
  --plotter-ext-dir <serial-plotter-vscode> \
  --assets-dir <assets> \
  --perfetto-dir <perfetto-ui> \
  --repo-root . \
  --out-dir tools/mambo-ide/.pages-dist
```

组装过程会自动完成：
1. 复制 `vscode-web` 与两个扩展目录并补齐缺失的 `package.nls.json`；
2. 生成 `mambo-hw-bridge.js`（顶层 `Window` ↔ Extension Worker 桥接：覆盖 WebUSB/WebHID/`showDirectoryPicker` 用户手势授权、多探针序列号枚举与防盲连选择 `usb.list`/`hid.list`/`hid.open`、顶层地址栏查询参数透传 `host.getUrlSearch` 以支撑 `?repro=`/`?repo=` 深链，以及 PWA 状态查询与预缓存进度回传 `host.pwaStatus`/`host.pwaPrecache`）与 `webmcp-host-shim.js`；
3. 生成直开式 `index.html` 与无 COI 篡改的纯离线 PWA 壳（`manifest.webmanifest`、`assets/icon.svg`、`sw-offline.js`）：首屏自动注销旧会话残留的 `coi-serviceworker.js`，注册绝不篡改 COOP/COEP 响应头的同源离线 Service Worker（静态资产 Cache-First、HTML/Manifest Stale-While-Revalidate，支持一键全量预缓存）；
4. 对 `webview/browser/pre/index.html` 注入同源校验补丁与 `usb`/`serial`/`hid` 权限，并动态重算 CSP `script-src 'sha256-...'`；
5. 复制辅助 Wasm 工具链资产（来自 `upstream-pins.json` 锁定的 `web-tree-sitter@v0.27.3`、`tree-sitter-c@v0.24.2` 与 `clang-format@v23.1.7`，输出 `assets/toolchain/web-tree-sitter.js`、`tree-sitter.wasm.gz`、`tree-sitter-c.wasm.gz`、`clang-format.wasm.gz`）、复制同源 `/perfetto/` 并注入 `mambo-theme-bridge.js`、压缩各板卡 `.svd.gz`、生成 `assets/sdk/index.json`（标记标准与 `-tracing` 变体）与 `assets/workspace-seed.json.gz`；
6. 扫描全量静态资产生成根目录与 `assets/assets-manifest.json`（含 `lsp`、`formatter`、`toolchain`、`svd` 字段及 `fileHashes` SHA-256 清单，供 `gzip-loader.ts` 执行 Cache API / IndexedDB 持久化缓存与 `sw-offline.js` 赛场离线预缓存），并强制校验单静态资产 `< 25 MB` 限制。

## 上游锁清单（`upstream-pins.json`）与关键能力说明

- **统一上游 SHA-256 锁定（8 项）**：`upstream-pins.json` 除锁定 `microbit-clang-wasm`、`arm-none-eabi-gdb-wasm`、`vscode-web`、`web-serial-plotter` 与 `google/perfetto@v60.0` 外，现已纳入 **`web-tree-sitter@v0.27.3`**、**`tree-sitter-c@v0.24.2`** 与 **`@wasm-fmt/clang-format@v23.1.7`**，全部经 `fetch_upstream_toolchains.mjs` 做 SHA-256 与 `WebAssembly.validate()` 双校验并由 `check_upstream_updates.mjs` 每周自动巡检；
- **Zephyr/HAL 懒加载树、7 大 C LSP 与 SDK 覆写**：`ZephyrTreeOverlay` + `CAstLspEngine` + `ClangFormatEngine` 提供两级只读树（Tier-2 离线秒开 + `west.yml` commit Git Tree IDB 缓存、`SDK`/`RO`/`OVR` 角标）、7 大标准 C LSP、`west override` 秒级局部重编与独立 `.patch` 导出（与主仓 PR 隔离），以及 `Shift+Alt+F` / `west format` 仓库 `.clang-format` 格式化；
- **7 大原生诊断工作台与赛场离线基建**：内置 `Live Watch (SWD)`、`Hex Memory`、`Build Analyzer`、`Pinout & DTS`、`Menuconfig`、`Crash Inspector`、`Target Console`（与 `ARES: Stream Terminal` 零 USB 抢占协同），配合无 COI PWA 离线壳、多探针序列号记忆（含 CMSIS-DAP `DAP_Info(0x03)`）与 SHA-256 校验的 `.mambo-repro.json` / `?repro=...` 现场分享包；
- **全源码优化（`--opt-all`）与 SystemView 变体（`--tracing`）**：`west build --opt <Og|O0|O2|Os> --opt-all` 连同 Tier-2 Zephyr/HAL/Mambo 底层源码按指定优化等级全源码重编并写入 IndexedDB 缓存；`west build --tracing` 自动链接预编译 `<board>-tracing` Board SDK，与标准 SDK 独立缓存，配合 `west trace` 实现三模非停核追踪与 Flow 唤醒因果分析；
- **资产持久化缓存**：浏览器端基于 `assets/assets-manifest.json` 的 SHA-256 哈希优先缓存至 Cache API（`mambo-assets-v1`）并支持 IndexedDB（`mambo-assets-cache-v1`）回退，升级自动清理旧哈希条目，亦可点击侧边栏「清理本地工具链缓存」一键重置或「离线 PWA 预缓存」一键进入赛场断网就绪态。

## 供应链规范

仓库内不得提交任何 `.wasm`、`.a`、`.o`、`.elf`、`.bin`、`.flm`、`.gz`、`.vsix` 二进制产物或本机路径。提交改动前请运行：

```shell
node tools/mambo-ide/scripts/verify_clean_provenance.mjs --repo .
```
