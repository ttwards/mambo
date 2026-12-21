# HAJIMI Web IDE & MCP 工具参考

本参考面向希望协同操作 [HAJIMI Web IDE](https://captainkaz.github.io/hajimi/) 或本地 VS Code `captainkaz.hajimi-vscode` 扩展的 AI Agent。所有工具名、参数与安全门禁等级均严格对齐 `packages/vscode-ext/src/agent-bridge.ts` 与 `packages/cli/src/tool-catalog.ts`。

> **同源纯文本直连指南**（可在左侧 `Control Panel` 点击 **`连接 LLM Agent`** 一键复制给任意 AI）：`https://captainkaz.github.io/hajimi/ai-connect.txt`

## 1. 三端接入方式

同一套 6 大域 37 个 MCP 工具通过 `MamboMcpRouter` 同时暴露到三个通道，共享统一的 Level 0/1/2 物理安全门禁：

| 通道 | 传输机制 | 适用场景 | 关键入口 |
| :--- | :--- | :--- | :--- |
| **浏览器 WebMCP** | 宿主页 `webmcp-host-shim.js` 注入 `navigator.modelContext`，经 `BroadcastChannel('hajimi-mcp')` 转发到 Extension Worker | 浏览器内置 Agent / 扩展直调 | `navigator.modelContext.listTools()` / `callTool(name, args)` |
| **VS Code Language Model** | `vscode.lm.registerTool`（读取扩展 `package.json` 中的 `contributes.languageModelTools`） | 桌面端或 Web 端 Copilot / 内置聊天 Agent | `captainkaz.hajimi-vscode` |
| **外部 CLI Agent（stdio MCP）** | `npx @hajimi/cli mcp` 启动 stdio JSON-RPC 2.0 服务（自动兼容 `Content-Length` 与 NDJSON），同时监听本机回环 `ws://127.0.0.1:17890` | Codex / Claude Code / Cursor 等外部终端 Agent | `packages/cli` |

### 外部 CLI Agent MCP 配置示例

```json
{
  "mcpServers": {
    "hajimi-web-ide": {
      "command": "npx",
      "args": ["@hajimi/cli", "mcp", "--host", "127.0.0.1", "--port", "17890"]
    }
  }
}
```

如果本地直接从源码运行（未发布到 npm registry 时）：

```json
{
  "mcpServers": {
    "hajimi-web-ide": {
      "command": "node",
      "args": ["packages/cli/dist/cli.js", "mcp", "--host", "127.0.0.1", "--port", "17890"]
    }
  }
}
```

安全边界说明：
- `--host` 强制限制为本机回环地址（`127.0.0.1`、`localhost`、`::1`），拒绝监听公网或局域网接口。
- WebSocket 握手强制校验 Origin 白名单：`https://ttwards.github.io`、`https://*.github.io`、`http://localhost:*`、`http://127.0.0.1:*`。
- 多标签页同时在线时，会话路由优先级为：显式 `sessionId` > `usbAuthorized === true`（优先 `focused`）> `focused === true` > 最新活跃会话。
- 资源端点：`mambo://skills/mambo` 提供本仓库 `skills/mambo/SKILL.md` 契约文本。

## 2. 6 大域 37 个 MCP 工具速查表

安全门禁定义（`HardwareArbiter.enforceSafetyGate` / `enforceHardwareWriteGate`）：
- **Level 0（免确认只读/工作区）**：文件读写、编辑器与 LSP 符号查询、构建与内存占用分析、Kconfig 热编辑、DeviceTree 引脚复用与冲突审查、多探针列表/切换/别名管理、硬件状态与 ELF 符号查询、Live Watch 只读监视/采样/CSV 导出、Web GDB 只读检视（`status`、`bt`、`info`、`disassemble`、`x/`、`p`）、示波器只读统计/会话控制、故障寄存器与调用栈解码、非停核实时追踪采集与 PerfettoSQL 查询、pre-commit 检查、可复现现场包导出/解析。
- **Level 1（需硬件授权与断电确认）**：`hajimi_west_flash` 与用户侧 `west flash` / `Build & Flash`（`HardwareArbiter.flashAtomic` 会在擦写复位前弹出原生模态断电确认框，要求确认已断开 24V 动力电或架空车轮；Agent 侧默认 `prompt` 模式每次弹窗确认，仅在用户显式选择 `session_trust` 后才在同一会话内自动放行）。
- **Level 2（强物理安全门禁）**：`hajimi_hw_control`、`hajimi_swd_access_symbol`（`mode: "write"`）、`hajimi_target_io`（`action: "write"`）、`hajimi_live_watch`（`action: "write"`）、`hajimi_debug_session`（`start`/`stop` 或断点/单步/续行/改寄存器/写内存/复位等非只读 GDB 命令）。无论是否启用 `session_trust`，均强制弹窗并要求确认电机/XT30 动力电源已断开或已落实物理防护。在 UI 侧，CMSIS-SVD 外设寄存器写回、Hex Memory 内存写入与 Live Watch 在线改写同样经由 `enforceHardwareWriteGate` 强制触发 Level 2 模态确认。

6 大域分布：`fs`（8）+ `editor`（4）+ `build`（5）+ `hw`（10）+ `plotter`（4）+ `workflow`（6）= **37 个工具**。

| # | 域 | 工具名 | 功能与核心参数 / 返回要点 | 门禁级别 |
| :-: | :--- | :--- | :--- | :---: |
| 1 | `fs` | `hajimi_fs_tree` | 列出 `hajimi-fs` 工作区目录树（`path?`, `maxDepth?=4`） | Level 0 |
| 2 | `fs` | `hajimi_fs_read_file` | 读取工作区文本文件（`path`, `startLine?`, `endLine?`） | Level 0 |
| 3 | `fs` | `hajimi_fs_write_file` | 创建或覆盖工作区文件（`path`, `content`） | Level 0 |
| 4 | `fs` | `hajimi_fs_edit_file` | 精确文本替换编辑（`path`, `oldText`, `newText`, `replaceAll?`） | Level 0 |
| 5 | `fs` | `hajimi_fs_move_or_delete` | 重命名/移动或删除文件/目录（`action: "move"\|"delete"`, `path`, `targetPath?`, `recursive?`） | Level 0 |
| 6 | `fs` | `hajimi_fs_search` | 内存级文本或正则 grep 搜索（`pattern`, `isRegex?`, `caseSensitive?`, `pathPrefix?`, `maxResults?`） | Level 0 |
| 7 | `fs` | `hajimi_fs_export_patch` | 导出相对基线的 unified diff 补丁（`paths?`） | Level 0 |
| 8 | `fs` | `hajimi_fs_apply_patch` | 应用标准 unified diff 补丁到工作区（`patch`） | Level 0 |
| 9 | `editor` | `hajimi_editor_get_context` | 获取活动编辑器文件、光标位置、选区与已打开文档列表 | Level 0 |
| 10 | `editor` | `hajimi_editor_open_location` | 打开指定文件并跳转到指定行列（`path`, `line?`, `column?`） | Level 0 |
| 11 | `editor` | `hajimi_editor_get_diagnostics` | 获取当前 VS Code 诊断集合，含 Wasm `-fsyntax-only` C 诊断（`path?`） | Level 0 |
| 12 | `editor` | `hajimi_lsp_query` | 通过内置 C/Zephyr AST LSP 与符号引擎跨 Mambo + Zephyr/HAL 查询定义/声明/实现/悬停/补全/签名/文档与工作区符号/引用（`action: "definition"\|"declaration"\|"implementation"\|"hover"\|"completion"\|"signatureHelp"\|"documentSymbols"\|"workspaceSymbols"\|"references"` [必填], `path?`, `line?` [0-based], `column?` [0-based], `query?`, `limit?`） | Level 0 |
| 13 | `build` | `hajimi_list_targets` | 列出支持开发板、烧录器（`stlink`/`cmsis-dap`）与可用应用目录 | Level 0 |
| 14 | `build` | `hajimi_west_build` | 在 `HAJIMI West` 终端回显并执行构建（`app?`, `board?`, `pristine?`, `debug?`, `optLevel?: "default"\|"Og"\|"O0"\|"O2"\|"Os"`, `optAll?`, `tracing?`, `verbose?`, `extraOverlay?`, `extraConf?`） | Level 0 |
| 15 | `build` | `hajimi_terminal_run` | 在 `HAJIMI West` 交互终端执行命令并返回输出（`command`） | Level 0 |
| 16 | `build` | `hajimi_build_analyze` | 分析最近构建的 `zephyr.elf` / `zephyr.map` 内存占用，返回 `totals`、Flash/RAM 各分区 `regions`（含相对上次构建 `deltaBytes`）、`topSymbols`、`stackRisks` 与 `warnings`（`board?: "robomaster_board_c"\|"dm_mc02"\|"robomaster_board_a"`, `topN?=50`） | Level 0 |
| 17 | `build` | `hajimi_kconfig_edit` | 浏览、搜索或修改应用 Kconfig（`prj.conf`），`apply` 支持按需热重生成构建配置（`pyodide` / `deterministic-merge`）并刷新 LSP 索引（`action: "list"\|"search"\|"apply"` [必填], `app?`, `query?`, `edits?`, `regenerate?=true`） | Level 0 |
| 18 | `hw` | `hajimi_hw_status` | 查询探针锁状态、授权模式、示波器连接与最近烧录结果 | Level 0 |
| 19 | `hw` | `hajimi_west_flash` | 原子化烧录：`suspendHardwareProbe` -> 擦写校验复位 -> `loadElf` -> `resumeHardwareProbe`（`board?`, `runner?`, `swdSpeedKhz?`, `verify?=true`, `reset?=true`） | **Level 1** |
| 20 | `hw` | `hajimi_hw_control` | 硬件控制指令（`action: "reset"\|"halt"\|"resume"\|"custom"`, `powerDisconnectedConfirmed?`, `params?`；当前执行期支持 `reset`/`halt`/`resume`） | **Level 2** |
| 21 | `hw` | `hajimi_elf_query_symbols` | 查询最近构建的 `zephyr.elf` 符号表（`filter?`, `limit?=100`） | Level 0 |
| 22 | `hw` | `hajimi_swd_access_symbol` | SWD 读写目标 SRAM 符号（`mode: "read"\|"write"`, `address`, `size`, `type?`, `value?`, `powerDisconnectedConfirmed?`） | read: L0 / **write: L2** |
| 23 | `hw` | `hajimi_target_io` | 读写目标板 UART/RTT 控制台 IO（`action: "read"\|"write"`, `payload?`, `powerDisconnectedConfirmed?`） | read: L0 / **write: L2** |
| 24 | `hw` | `hajimi_dts_pinout` | 查询目标板 DeviceTree 引脚复用映射、DMA 分配与冲突检测结果，返回 `dtsPath`、`healthScore`、`healthGrade`、`conflicts` 及可选 `peripherals`/`pins`/`dmas`（`board?`, `category?`, `conflictsOnly?`） | Level 0 |
| 25 | `hw` | `hajimi_live_watch` | 非停核 SWD Live Watch 实时监视变量：列表/增删/采样/直接导出 CSV 波形（只读）或在线改写目标 SRAM 变量值（`action: "list"\|"add"\|"remove"\|"sample"\|"export_csv"\|"write"` [必填], `expression?`, `type?`, `value?`, `sampleCount?`, `maxRows?=2000`, `runner?`, `board?`, `powerDisconnectedConfirmed?`） | `list`/`add`/`remove`/`sample`/`export_csv`: L0 / **`write`: L2** |
| 26 | `hw` | `hajimi_probe_manage` | 枚举、切换或别名标记已授权的 ST-Link / CMSIS-DAP 调试探针，按 `(kind, vendorId, productId, serialNumber)` 稳定 ID 记忆首选序列号（`action: "list"\|"select"\|"alias"` [必填], `kind?: "stlink"\|"cmsis-dap"`, `probeId?`, `alias?`） | Level 0 |
| 27 | `hw` | `hajimi_debug_session` | 控制内置 `arm-none-eabi-gdb` Wasm 调试会话并直接执行 GDB 控制台/MI 命令（`action: "status"\|"start"\|"stop"\|"exec"` [必填], `command?`, `commands?`, `app?`, `board?`, `runner?`, `request?: "launch"\|"attach"`, `buildBeforeDebug?`, `flashBeforeDebug?`, `runToEntryPoint?`, `timeoutMs?`, `powerDisconnectedConfirmed?`）；支持 `disassemble /m main`、`x/16i $pc`、`bt full`、`info locals/threads` 等只读命令及完整断点/单步控制 | `status`/只读 GDB: L0 / **`start`/`stop`/控制写命令: L2** |
| 28 | `plotter` | `hajimi_plotter_session` | 代理 `captainkaz.serial-plotter-vscode` 会话控制（`action: "open"\|"status"\|"suspend"\|"resume"`, `mode?: "rtt"\|"serial"\|"swd"`, `board?`, `baudRate?`） | Level 0 |
| 29 | `plotter` | `hajimi_plotter_configure_math_views` | 配置示波器虚拟数学轴与波形视图（`config`） | Level 0 |
| 30 | `plotter` | `hajimi_plotter_get_channel_stats` | 读取通道统计指标：均值、极值、RMS、抖动等（`channels?`） | Level 0 |
| 31 | `plotter` | `hajimi_plotter_get_fft_report` | 读取指定通道双时基 FFT 频谱报告（`channel`, `options?`） | Level 0 |
| 32 | `workflow` | `hajimi_diagnose_fault` | 读取并解码 Cortex-M Fault 寄存器（`CFSR`/`HFSR`/`DFSR`/`AFSR`/`MMFAR`/`BFAR`/`ICSR`），结合 Crash Inspector 按 ARMv7-M 压栈规约解出 MSP/PSP/FPU 异常帧与 ELF/Thumb-2 `BL`/`BLX` 多帧调用栈 Backtrace，输出根因诊断建议 | Level 0 |
| 33 | `workflow` | `hajimi_trace_capture` | 非停核采集 Cortex-M 实时追踪并注入 Perfetto UI，返回结构化诊断摘要（`app` [必填], `mode?: "swd-kernel"\|"mambo-ring"\|"sysview-rtt"`, `durationMs?=3000` [500–30000], `watchSymbols?`） | Level 0 |
| 34 | `workflow` | `hajimi_trace_query` | 对当前会话最新 `.pftrace`（含 Mode A/B/C 录制、导入的 `.pftrace`/`.SVDat` 与叠加的 ARES Plotter CSV 波形）执行只读 PerfettoSQL 查询，内置 `slice`/`sched_slice`/`counter`/`thread`/`track`/`flow`/`irq`/`hotspot` 8 张表（`sql` [必填], `maxRows?=200` [上限 1000]） | Level 0 |
| 35 | `workflow` | `hajimi_run_precommit` | 运行内置静态规范检查：SPDX 头、LF 换行、行尾空白（`allFiles?`） | Level 0 |
| 36 | `workflow` | `hajimi_git_create_pr` | 基于本地 SecretStorage PAT（或桌面端 VS Code 原生 GitHub OAuth）直调 GitHub REST API 执行 Fork -> Tree -> Commit -> Ref -> PR（`title`, `repo?`, `base?`, `branch?`, `body?`） | Level 0 |
| 37 | `workflow` | `hajimi_repro_bundle` | 导出或校验解析一键可复现现场分享包（`schemaVersion: 1`，含 Unified Diff、板卡/App/构建参数、可选 Trace/Plotter/Crash 快照及 FIPS 180-4 SHA-256 校验；`<= 6 KB` 生成 `?repro=` 短链，超限输出 `.mambo-repro.json`）（`action: "export"\|"inspect"` [必填], `title?`, `notes?`, `includeTrace?`, `bundleJson?`） | Level 0 |

> 注：在工具目录元数据中，`hajimi_swd_access_symbol`、`hajimi_target_io`、`hajimi_live_watch`、`hajimi_debug_session` 均以最高潜在风险标记 `safetyLevel: 2`；在 `MamboMcpRouter.invokeTool` 运行时，只读分支（`read` / `list` / `add` / `remove` / `sample` / `export_csv` / `status` / 只读 GDB 命令）按 Level 0 放行，写/控制分支一律强制触发 Level 2 物理安全确认门禁。

## 3. Web Shell 与原生 ARM `binutils` 诊断范式

在 Web IDE 中存在两类互补终端环境：
- **`HAJIMI West` 终端（`captainkaz.hajimi-vscode` 内置 `Pseudoterminal`）**：对应 MCP 工具 `hajimi_terminal_run`，内置以下 `west` 子命令与常用工具：
  - `west build [-b <board>] [-p|--pristine] [--debug|-g] [--opt default|Og|O0|O2|Os | -O0|-Og|-O2|-Os] [--opt-all] [--tracing|--no-tracing] [-v] [--dry-run] [--extra-dtc-overlay <file>] [--extra-conf <file>] [app]`
  - `west flash [-b <id>] [-r stlink|cmsis-dap] [--speed|--freq <4M|1.8M|950k|480|auto>] [--verify|--no-verify] [--reset|--no-reset]`
  - `west debug`（触发 Web GDB 真机调试会话）
  - `west trace [--mode swd|ring|sysview] [--duration <3|3s|3000ms>] [--app <app>] [--watch <sym1,sym2>]`
  - `west fault-dump [-r <runner>] [--speed <freq>]`
  - `west analyze` / `west pinout` / `west menuconfig` / `west console`（打开内存分析器、引脚/DTS 检视器、Kconfig 面板与目标板控制台）
  - `west probe [list|select|alias]` / `west repro [export|import|inspect]`（多探针序列号切换与一键可复现现场包导出/校验/还原）
  - `west format [file]` / `west override [list|unlock|revert|export-patch]`（C/H 代码 `.clang-format` 格式化与上游 Zephyr/HAL SDK 覆写管理）
  - `west (new|inspect|which|topdir|list|config|status|import|update|rtt|boards|clean)`、`pre-commit run [--all-files]`、`python3`（首次调用按需加载 Pyodide CPython 并自动注入 `/workspace/sdk/python`）、`ls`、`cd`、`pwd`、`cat`、`grep`、`tree`、`mkdir`、`rm`、`git (status|diff|add|commit|log)`、`gh (auth|pr)`（支持多仓自动路由并剥离 `mountPrefix`）。
- **Web Shell（基于 `just-bash` 的浏览器 POSIX 沙盒与原生 ARM `binutils`）**：用于对构建产物（`zephyr.elf` / `zephyr.bin` / `.o`）执行离线管道诊断，无需上传文件到任何后端。内置 60+ 常用 BusyBox 风格命令以及完整 ARM `binutils` 家族（`objdump`、`readelf`、`addr2line`、`nm`、`size`、`objcopy`、`strip`、`ar`、`c++filt`）与二进制查看工具（`xxd`、`hexdump`）。

高频 ELF 排障命令范式：

```shell
# 1. 查看 Flash / SRAM 占用
size build/zephyr/zephyr.elf

# 2. 按地址降序排查最大全局符号 / 静态缓冲
nm -S --size-sort -n build/zephyr/zephyr.elf | tail -n 20

# 3. HardFault 后把 PC / LR 地址反解到源码文件与行号
addr2line -e build/zephyr/zephyr.elf -f -C 0x08001234

# 4. 反汇编异常函数附近指令
objdump -d -S --start-address=0x08001200 --stop-address=0x08001280 build/zephyr/zephyr.elf

# 5. 检查段表、对齐与向量表头
readelf -S build/zephyr/zephyr.elf
xxd -l 64 build/zephyr/zephyr.bin
```

注意：Web Shell 中的沙盒命令不直接访问真实宿主机文件系统或 OS 进程；涉及实际文件修改请优先通过 `hajimi_fs_*` 工具，涉及真实硬件请通过 `hajimi_west_flash`、`hajimi_diagnose_fault` 等受控工具。

## 4. 三层 Board SDK、纯离线 PWA 与原生 `west` 边界判定

Web IDE 为三块核心板卡提供预构建的三层透明 Board SDK（`robomaster_board_c` / `robomaster_board_a` / `dm_mc02`）：

| 板卡 ID | MCU | Flash / SRAM | `DBGMCU_IDCODE` / 期望 `DEV_ID` |
| :--- | :--- | :--- | :--- |
| `robomaster_board_c` | `STM32F407IGH6` (Cortex-M4F) | 1024 KB / 128 KB + 64 KB CCM | `0xE0042000` / `0x413` |
| `robomaster_board_a` | `STM32F427IIH6` (Cortex-M4F) | 2048 KB / 192 KB + 64 KB CCM | `0xE0042000` / `0x419` |
| `dm_mc02` | `STM32H723VGT6` (Cortex-M7) | 1024 KB / 320 KB AXI + 128 KB DTCM + SRAM1/2/4 | `0x5C001000` / `0x483` |

**何时用浏览器 Web IDE（Wasm 秒编 + 纯离线 PWA）**：
- 修改应用层 `.c`/`.h`、`samples/**` 或已导出板卡覆盖范围内的驱动/库文件（Tier-2 源码透明可覆写，默认通过两级只读懒加载树 `zephyr/`、`modules/`、`sdk/generated/` 浏览，修改上游驱动需显式解锁 SDK Override）。
- **无 COI 纯离线 PWA**：通过 `manifest.webmanifest` 与 `sw-offline.js` 提供离线外壳（加载时先主动清理历史 `coi-serviceworker.js`，严格不注入 COOP/COEP 响应头，不依赖 `SharedArrayBuffer`），可点击或执行 `hajimi.precacheOfflinePwa` 一键预缓存静态界面、Wasm LLVM/GDB/Tree-sitter/`clang-format` 工具链与 Board SDK（按 `assets-manifest.json` SHA-256 哈希写入 Cache API / IndexedDB，同哈希零网络下载，断网赛场可直接编译/烧录/调试；需要时可通过 `HAJIMI: Clear Local Toolchain & SDK Asset Cache` 清理）。
- 每块板卡同时提供标准 SDK 与可选的 `-tracing` SystemView Board SDK 变体（通过 `--tracing` 或 `hajimi_west_build({ tracing: true })` 切换，开启 `CONFIG_SEGGER_SYSTEMVIEW=y` 且关闭 `CONFIG_TRACING_SYSCALL` 并使用独立 `ObjectCache`；未部署时自动回退标准 SDK）。
- 支持通过 `--opt <Og|O0|O2|Os>` 调整应用源码优化等级，附加 `--opt-all`（或 `hajimi_west_build({ optLevel, optAll: true })`）可连同底层 Tier-2 Zephyr / HAL / Mambo 源码一并按指定优化等级全源码重编并写入本地 IndexedDB 缓存。
- 支持通过 `hajimi_kconfig_edit` 编辑应用 `prj.conf` 并在浏览器内按需触发热重生成（`pyodide` `kconfiglib` 优先，离线自动回退确定性合并引擎）与刷新 LSP 索引；但整体编译仍需落在现有板卡 SDK `linker.cmd` 与已导出驱动源码集合边界内。

**何时切换本地原生 Linux / WSL `west build`**：
- 需要构建未包含在三块板卡 SDK 矩阵中的目标板（如 `native_sim` 或第三方板卡）。
- 新增板级/子系统 Kconfig 符号定义、新增未包含在 Tier-2 SDK 中的 Zephyr 驱动编译单元、修改复杂设备树 binding 依赖完整 Zephyr CMake/Ninja/DTC 生成 `linker.cmd` 与代码生成链路，超出浏览器端增量层覆盖边界。
- 需要运行完整 `west twister` 测试套件、J-Link 原生 GDB Server 调试或无头 CI 回归。

## 5. 授权门禁下的多探针管理、烧录与异常诊断流程

1. **检查状态与核验探针序列号（Level 0）**：先调用 `hajimi_hw_status` 确认探针锁、授权模式（`prompt` / `session_trust`）及示波器连接状态；在多板/多探针环境下，**先调用 `hajimi_probe_manage({ action: "list" })`** 核对目标探针序列号与别名并用 `select` 显式锁定目标探针，严防误刷。
2. **先构建后烧录**：调用 `hajimi_west_build` 确认 `exitCode === 0` 且输出 Flash/SRAM 占比合理（必要时再调 `hajimi_build_analyze` 核查分区增量与栈风险）；区分“构建成功”与“已烧录”。
3. **原子化烧录（Level 1）**：向用户确认板卡、目标探针序列号、runner（`stlink` / `cmsis-dap`）和动力电源安全后，调用 `hajimi_west_flash`。仲裁器会自动执行：
   `suspendHardwareProbe()` -> 擦写 + 100% 字节级回读校验 + 复位 -> `loadElf(newElf, 'zephyr.elf')` -> `resumeHardwareProbe()`。
4. **HardFault 崩溃深度诊断（Level 0）**：若板卡异常卡死或复位，调用 `hajimi_diagnose_fault`（或 `west fault-dump`）执行 Crash Inspector 采集：读取并解码 `CFSR`/`HFSR`/`DFSR`/`AFSR`/`MMFAR`/`BFAR`/`ICSR`，按 ARMv7-M 异常压栈规约还原 MSP/PSP 与 FPU 扩展帧，并结合 `zephyr.elf` `.symtab` 与 Thumb-2 `BL`/`BLX` 验证输出多帧 Backtrace 与中文根因建议；必要时再用 `hajimi_lsp_query` 或 Web Shell `addr2line`/`objdump` 精确定位源码行。
5. **高风险控制与目标写回（Level 2）**：任何 `hajimi_hw_control`、`hajimi_swd_access_symbol(mode="write")`、`hajimi_target_io(action="write")`、`hajimi_live_watch(action="write")` 调用前，必须明确告知风险并由用户通过物理电源断开确认弹窗。

## 6. ARES Plotter 调参闭环

在 Web IDE 中配合预装的 `captainkaz.serial-plotter-vscode` 扩展完成只读观测与频谱分析闭环：

1. **确认会话**：`hajimi_plotter_session({ action: "open", mode: "rtt", board: "robomaster_board_c" })`（或 `serial` / `swd`），并用 `hajimi_elf_query_symbols` 核对新构建 `zephyr.elf` 中的目标符号地址。
2. **配置虚拟数学轴**：通过 `hajimi_plotter_configure_math_views` 注入零 `eval` 的 RPN 数学表达式（如误差 `ref meas -`、模长或低通残差），避免污染嵌入式固件源码。
3. **读取统计指标**：`hajimi_plotter_get_channel_stats` 获取均值、极值、RMS 与采样抖动（`jitter`），判定当前链路是否丢帧或存在异常偏置。
4. **双时基抗抖动 FFT 分析**：调用 `hajimi_plotter_get_fft_report({ channel: "<ch>" })` 对比浏览器到达时间与硬件微秒时间戳下的主频峰值与底噪。若存在显著 USB/JS 调度抖动，优先依据硬件微秒时间戳（6 点非均匀拉格朗日重采样）判断共振频率。
5. **单变量迭代**：每次基于证据提出一个假设，仅修改一个参数或一行代码，重新执行 `hajimi_west_build` -> 用户授权 `hajimi_west_flash`（自动刷新 ELF 地址）-> 复测对比。
6. **保留旧版兼容**：在需要离线复现或无浏览器环境时，仍可使用本 Skill 自带的 `scripts/aresplot_capture.py`（只读、禁止 `SET_VARIABLE`）和 `scripts/render_aresplot_csv.py`。

## 7. 浏览器原生 Web GDB 硬件调试与 CMSIS-SVD 外设视图

在 Chromium 137+（原生支持 WebAssembly JSPI，无需 `SharedArrayBuffer`）中，HAJIMI Web IDE 内置零本地工具链的 `hajimi-gdb` 调试适配器（GNU GDB 17.2 Wasm + 纯 TS ARMv7-M RSP）与 `HAJIMI: Peripherals (SVD)` 寄存器树视图：

- **调试构建与启动**：
  - 终端执行 `west build -b <board> --debug <app>`（或调用 `hajimi_west_build({ debug: true })`）生成 `-Og -g` 带完整 DWARF 的 `build/zephyr/zephyr.elf`；如需深入单步底层驱动/内核，可配合 `--opt O0 --opt-all` 重编 Tier-2 源码；
  - 通过 `Control Panel` 点击 **`Debug (F5)`**、在 `Run and Debug` 点击蓝色 **`Run and Debug`**（弹窗显式选择目标 App）或终端运行 `west debug` 启动真机调试。
- **Zephyr RTOS 多线程视图**：
  - `CortexMRspServer` 自动基于 ELF `_kernel` 符号与 SDK `offsets.h`/`.config` 枚举全部 Zephyr 线程，在原生 `CALL STACK` 面板展示每个线程的名称、状态、优先级与栈使用率；点击任意休眠/就绪线程时，自动通过 `callee_saved` + `psp` 栈帧（含 FPU 扩展帧）还原其 17 个核心寄存器以展开调用栈与局部变量（非当前线程禁止写寄存器）；在 `Debug Console` 中支持 `monitor threads` 输出完整线程表。
- **物理安全与硬件独占**：
  - Web GDB 启动属于 **Level 2 物理安全操作**，必须经用户确认已断开 24V 动力电或架空车轮；停核期间自动冻结 STM32 `DBGMCU` 定时器与看门狗防飞车；
  - 启动时自动暂停 ARES Plotter RTT；退出后左下角状态栏自动切回 `USB: 探针已释放`，点击状态栏项可随时核查打开句柄数或一键彻底释放全部 WebUSB/WebHID 探针给本地 OpenOCD/CubeProgrammer。
- **CMSIS-SVD 外设视图与 Hex Memory 写门禁规范**：
  - 优先自动扫描工作区 `boards/**/<board>/**/*.svd` 适配自定义板卡，未命中时懒加载同源 `.svd.gz`；
  - 仅在调试暂停态共享 GDB SWD 通道读写实时寄存器与位域（支持变化 `●` 高亮），退出调试瞬间自动清空全部过期值并恢复 `—`，未调试态绝不私自占用 USB；
  - 所有面向目标硬件的写操作（CMSIS-SVD 写外设寄存器、Hex Memory 写内存、Live Watch 在线改写）均统一经由 `HardwareArbiter.enforceHardwareWriteGate` 执行 **Level 2 物理安全确认**（确认已断 24V 动力电或架空车轮）。

## 8. Google Perfetto 与 SEGGER SystemView 实时追踪闭环

在无需 halt CPU 的前提下，HAJIMI Web IDE 内置三模 SWD 实时追踪引擎（`packages/core/src/swd-profiler.ts` 与 `sysview-decoder.ts`）和原生 Editor Tab **`HAJIMI: Perfetto Trace Viewer`**，面向 AI Agent 形成“采集 -> 结构化摘要 -> 时间轴可视化”的性能与调度排障闭环：

### 8.1 按场景选择三种非停核采集模式

| 模式 (`mode`) | 终端别名 | 固件前提 | 采集机制与核心产出 | 典型适用场景 |
| :--- | :--- | :--- | :--- | :--- |
| **`swd-kernel`**（默认） | `swd` | **零改动代码**，仅需匹配当前板卡的 `zephyr.elf`（含 `_kernel` 符号） | 经 SWD AHB-AP 读取 Zephyr `_kernel`/线程链表（结合 `offsets.h`/`.config` 与运行时偏移自校准）、`0xAA` 栈水印、`SCB->ICSR` 活跃中断、`DWT->PCSR` 热点采样，并支持同轴 `watchSymbols` 监视变量（如 `g_yaw:f32`、`g_loop_cnt:i32`） | 快速定位各线程 CPU%、栈峰值水位（`>=80%` 高风险预警）与热点函数 |
| **`mambo-ring`** | `ring` | 在源码 `#include <ares/trace/mambo_trace.h>` 并调用 `MAMBO_TRACE_INIT(cpu_hz)` 与埋点宏 | 读取全局环形缓冲 `__mambo_trace_ring`（魔数 `0x4D425452`），利用 `DWT->CYCCNT` 周期计数与 `SCB->ICSR` 中断号生成纳秒级火焰图（`MAMBO_TRACE_SCOPE` / `BEGIN` / `END` / `INSTANT`）及 `i32`/`f32` Counter 轨，可选同轴 `watchSymbols` | 精确测量控制环、滤波算法或驱动函数的纳秒级耗时火焰图与自定义数值变化 |
| **`sysview-rtt`** | `sysview` | 使用 `-tracing` Board SDK 构建（`west build --tracing` 或 `hajimi_west_build({ tracing: true })`）并烧录，固件启用 `CONFIG_USE_SEGGER_RTT` 与 `CONFIG_SEGGER_SYSTEMVIEW` | 定位 `_SEGGER_RTT` 后自动经 RTT Down 通道发送 `STOP -> START -> GET_SYSDESC -> GET_TASKLIST` 握手（结束时发 `STOP`），解码微秒/周期级任务切换、嵌套 ISR、Timer、Marker 与栈信息；自动通过 Zephyr `_sw_isr_table` + ELF 符号表反解硬件外设驱动中断名（如 EXTI/SPI/DMA/CAN ISR），并生成 Perfetto `Flow` 唤醒因果箭头与 `woken_by` / `waker_kind` / `wakeup_latency_us` | 排查线程调度抖动、优先级反转、中断抢占与“硬件中断 -> 线程唤醒”精确因果链与唤醒延迟 |

### 8.2 Agent 调用与 Perfetto 可视化闭环

1. **显式指定 `app` 发起采集**：调用 `hajimi_trace_capture`（`app` 为必填项，路由器绝不静默推断目标应用；`board` 与 `runner` 沿用当前工作台配置；`watchSymbols` 适用于 `swd-kernel` 与 `mambo-ring` 模式）：
   ```json
   {
     "app": "samples/motor/dji_m3508_demo",
     "mode": "swd-kernel",
     "durationMs": 3000,
     "watchSymbols": ["g_yaw:f32", "g_loop_cnt:i32"]
   }
   ```
   等效终端命令：`west trace --app samples/motor/dji_m3508_demo --mode swd --duration 3s --watch g_yaw:f32,g_loop_cnt:i32`（终端时长允许 `0.1s`–`300s`，MCP 工具 `durationMs` 默认 `3000`、限制 `500`–`30000`）。
2. **读取结构化诊断摘要**：`hajimi_trace_capture` 自动过滤二进制 `pftrace` 本体，向 Agent 返回紧凑 JSON 摘要，包含 `mode`、`durationMs`、`sampleCount`、`eventCount`、`droppedCount`、`sampleRateHz`、`threads`（线程名、优先级、CPU%、栈大小与峰值占用）、`hotspots`（函数热点 Top 列表）、`irqs`（中断号、反解驱动名与命中次数）、`notes` 及 `pftraceBytes`。
3. **在 `HAJIMI: Perfetto Trace Viewer` 中交互分析**：采集完成自动将 `.pftrace` 注入同源离线 Perfetto UI（无同源静态包时自动回退 `https://ui.perfetto.dev`）。面板支持：
   - 点击或执行 `hajimi.overlayPlotterCsv` 叠加 **ARES Plotter CSV** 波形为 Perfetto Counter 轨，实现控制波形与 RTOS 调度同轴对齐；
   - 点击或执行 `hajimi.importTraceFile` 离线导入 `.pftrace` 或 SEGGER SystemView `.SVDat` 文件；
   - 一键导出 `.pftrace` 供离线归档或复现。

### 8.3 非停核安全边界与硬件探针互斥

- **全程非停核**：三种模式底层均只执行非停核 SWD 连接（`ENTER_SWD` / AHB-AP 内存读写与 RTT 握手），严禁写入 `DHCSR.C_HALT`、绝不 halt CPU，不中断实时控制回路。尽管工具属于 Level 0，Agent 仍须遵循物理硬件礼仪——未经用户明确许可，不得私自连接或占用用户的调试探针。
- **探针互斥与必定释放**：采集启动前通过 `HardwareArbiter` 获取 `captainkaz.serial-plotter-vscode` API 自动暂停 ARES Plotter 探针（`suspendHardwareProbe`），在 `finally` 阶段无论成功、取消或异常均必定关闭 `transport.close()` 彻底释放 WebUSB/WebHID 探针句柄并恢复示波器（`resumeHardwareProbe`）；左下角状态栏同步显示 `USB: Perfetto 采集中` / `USB: 探针已释放`。
- **探针约束**：仅支持 `stlink`（WebUSB）与 `cmsis-dap`（WebHID），DFU 模式不支持 SWD 实时追踪。

## 9. Agent 端到端最佳实践闭环

以下四条闭环组合新增的 7 个高阶 MCP 工具与核心工作流，适用于复杂驱动排障、配置优化、真机观测与多人协同复现。

### 9.1 跨仓源码导航与 SDK Override 隔离闭环（`hajimi_lsp_query` + 两级 Zephyr 懒加载树）

Web IDE 通过 `ZephyrTreeOverlay` 提供两级只读懒加载树：
- **一级（离线秒开，角标 `SDK`）**：将 Tier-2 `sdk-sources` 归一化挂载为 `zephyr/...`、`modules/...`、`sdk/generated/...`（含 `autoconf.h`、`devicetree_generated.h`、`zephyr.dts`、`.config`）；
- **二级（完整上游按需补全，角标 `RO`）**：按 `zephyrCommit` 拉取完整 Zephyr 上游目录树并持久化至 IndexedDB `hajimi-zephyr-tree-v1`，离线或受限网络自动降级为纯一级树。

推荐操作闭环：
1. **跨层符号追踪**：使用 `hajimi_lsp_query`（坐标 `line`/`column` 为 **0-based**）在 Mambo 与 Zephyr/HAL 之间精准跳转：
   - `action: "definition"` / `"declaration"` / `"implementation"`：自动按编译参数 `-I`/`-isystem` 解析 `#include`，点击 `CONFIG_*` 直跳 `.config`/`autoconf.h`，点击 `DT_NODELABEL` / `DT_ALIAS` 直跳 `zephyr.dts`，常规符号按当前板卡编译集合优先排序；
   - `action: "hover"`：一次获取完整签名、清洗后的 Doxygen 注释、来源层（`mambo` / `zephyr` / `hal` / `sdk-generated`）以及 `CONFIG_*` 当前启用态与值；
   - `action: "workspaceSymbols"` / `"documentSymbols"` / `"references"`：跨仓快速定位驱动实现与所有调用点。
2. **SDK Override 严格隔离修改**：排查确认是 Zephyr 或 HAL 底层驱动缺陷、需要临时修复验证时，**绝不直接修改或污染 Mambo 主仓 PR**：
   - 解锁单文件覆写：在 `HAJIMI West` 终端执行 `west override unlock <zephyr/...|modules/...>`（或命令 `hajimi.unlockSdkOverride`），文件角标切换为 `OVR`；
   - 修改并本地验证：`hajimi_fs_edit_file` 编辑覆写文件后运行 `hajimi_west_build` 验证修复（构建管线自动优先命中 `OVR` 源码）；
   - 导出独立上游补丁：验证通过后运行 `west override export-patch`（或 `hajimi.exportSdkOverridePatch`）生成标准 unified diff `.patch` 提交给上游仓库；若需放弃修改，运行 `west override revert <path>` 一键恢复只读原版。

### 9.2 编译前/后静态诊断与热配置闭环（`hajimi_dts_pinout` + `hajimi_kconfig_edit` + `hajimi_build_analyze`）

1. **外设引脚与冲突预审**：启用新外设或修改 `.overlay` 前后，调用 `hajimi_dts_pinout({ board: "dm_mc02", conflictsOnly: true })` 检查 `conflicts` 与 `healthScore`/`healthGrade`；需要查看特定总线时传入 `category`（如 `CAN`、`SPI`、`UART`、`PWM`）检查引脚复用与 `dmas` 通道占用。
2. **Kconfig 热编辑与索引同步**：调用 `hajimi_kconfig_edit({ action: "search", query: "CAN" })` 检索目标项，再调用 `hajimi_kconfig_edit({ action: "apply", app: "<app>", edits: { "CONFIG_...": true }, regenerate: true })` 更新 `prj.conf`，自动触发配置热重生成并刷新 LSP 的 `CONFIG_*` 索引（若超出浏览器端增量层边界，按第 4 节切换原生 `west build`）。
3. **编译后体积与栈风险验收**：执行 `hajimi_west_build` 成功后，调用 `hajimi_build_analyze({ board: "dm_mc02", topN: 20 })` 检查 Flash/SRAM 各分区的 `percent`、相对上次构建的 `deltaBytes`、`topSymbols` 体积大户以及 `stackRisks` 告警，验证配置调整是否真正带来体积或栈安全收益。

### 9.3 非停核真机观测与故障定位闭环（`hajimi_live_watch` + `hajimi_diagnose_fault` + `hajimi_trace_capture`）

1. **运行态非停核变量监视（`hajimi_live_watch`）**：
   - 添加并只读采样（Level 0）：先调用 `hajimi_live_watch({ action: "add", expression: "g_yaw", type: "f32" })`，再调用 `hajimi_live_watch({ action: "sample" })` 在不 halt CPU 的前提下读取当前值与原始十六进制字节；
   - 在线调参改写（**Level 2 强门禁**）：仅在用户显式授权且确认已断开 24V 动力电或架空车轮后，方可调用 `hajimi_live_watch({ action: "write", expression: "g_kp", type: "f32", value: 12.5, powerDisconnectedConfirmed: true })`，执行器仍会弹出模态安全确认框。
2. **调度、热点与 IRQ 因果链采集（`hajimi_trace_capture`）**：配合 `swd-kernel` / `mambo-ring` / `sysview-rtt` 三模采集非停核追踪，定位线程 CPU%、栈峰值水印与外设中断唤醒延迟。
3. **崩溃现场全栈反解（`hajimi_diagnose_fault`）**：一旦目标板触发 HardFault / MemManage / BusFault / UsageFault，立即调用 `hajimi_diagnose_fault`（Level 0），直接获取 Crash Inspector 解码的 SCB 故障寄存器、ARMv7-M 硬件压栈异常帧（自动区分 MSP/PSP 与 18 字 FPU 扩展帧）以及基于 ELF `.symtab` + Thumb-2 `BL`/`BLX` 指令校验重建的多帧调用栈 Backtrace；再结合 `hajimi_lsp_query` 与 Web Shell `addr2line`/`objdump` 定位到具体代码行。

### 9.4 多探针防误刷与可复现现场协同排障闭环（`hajimi_probe_manage` + `hajimi_repro_bundle`）

1. **多探针序列号绑定防误刷**：当一台开发机同时连接多块板卡（例如底盘 `dm_mc02` 接 ST-Link、云台 `robomaster_board_c` 接 CMSIS-DAP）时：
   - 先调用 `hajimi_probe_manage({ action: "list" })` 获取所有在线与历史记忆探针的稳定 `id`（`kind:vid:pid:serialNumber`）、`serialNumber`、`online` 状态与 `active` 槽位；
   - 使用 `hajimi_probe_manage({ action: "alias", probeId: "<id_or_sn>", alias: "chassis-dm-mc02" })` 为每台探针赋予可读别名；
   - 每次切换目标板操作前，调用 `hajimi_probe_manage({ action: "select", probeId: "<id_or_sn>" })` 显式锁定 `preferredSerial` 与活跃 `runner`，再执行 `hajimi_west_flash`、`hajimi_live_watch` 或 `hajimi_trace_capture`，杜绝误刷或误读写另一块板卡。
2. **一键打包与完整性验真协同排障**：
   - **导出复现现场**：遇到难以口述复现的构建/运行时/崩溃问题，调用 `hajimi_repro_bundle({ action: "export", title: "...", notes: "...", includeTrace: false })`，自动封装当前板卡、App、构建选项、工作区 Unified Diff、可选 Trace/Plotter/Crash 快照并计算 FIPS 180-4 SHA-256 校验和；载荷 `<= 6 KB` 时直接返回 gzip + base64url `?repro=` 短链（`urlQuery`），超出上限则明确标注 `tooLargeForUrl: true` 并改用 `.mambo-repro.json` 文件流转；
   - **先检后用**：接收方 Agent 或维护者先调用 `hajimi_repro_bundle({ action: "inspect", bundleJson: "<json_or_repro_url>" })` 校验 `schemaVersion: 1` 与 SHA-256 完整性，审核 `summary` 中的涉及文件与增删行数，再由用户在确认界面中一键还原现场。
