# Mambo Web IDE & MCP 工具参考

本参考面向希望协同操作 [Mambo Web IDE](https://ttwards.github.io/Mambo/) 或本地 VS Code `ttwards.mambo-vscode` 扩展的 AI Agent。所有工具名、参数与安全门禁等级均严格对齐 `tools/mambo-ide/packages/vscode-ext/src/agent-bridge.ts` 与 `tools/mambo-ide/packages/cli/src/tool-catalog.ts`。

## 1. 三端接入方式

同一套 6 大域 28 个 MCP 工具通过 `MamboMcpRouter` 同时暴露到三个通道，共享统一的 Level 0/1/2 物理安全门禁：

| 通道 | 传输机制 | 适用场景 | 关键入口 |
| :--- | :--- | :--- | :--- |
| **浏览器 WebMCP** | 宿主页 `webmcp-host-shim.js` 注入 `navigator.modelContext`，经 `BroadcastChannel('mambo-mcp')` 转发到 Extension Worker | 浏览器内置 Agent / 扩展直调 | `navigator.modelContext.listTools()` / `callTool(name, args)` |
| **VS Code Language Model** | `vscode.lm.registerTool`（读取扩展 `package.json` 中的 `contributes.languageModelTools`） | 桌面端或 Web 端 Copilot / 内置聊天 Agent | `ttwards.mambo-vscode` |
| **外部 CLI Agent（stdio MCP）** | `npx @mambo/cli mcp` 启动 stdio JSON-RPC 2.0 服务（自动兼容 `Content-Length` 与 NDJSON），同时监听本机回环 `ws://127.0.0.1:17890` | Codex / Claude Code / Cursor 等外部终端 Agent | `tools/mambo-ide/packages/cli` |

### 外部 CLI Agent MCP 配置示例

```json
{
  "mcpServers": {
    "mambo-web-ide": {
      "command": "npx",
      "args": ["@mambo/cli", "mcp", "--host", "127.0.0.1", "--port", "17890"]
    }
  }
}
```

如果本地直接从源码运行（未发布到 npm registry 时）：

```json
{
  "mcpServers": {
    "mambo-web-ide": {
      "command": "node",
      "args": ["tools/mambo-ide/packages/cli/dist/cli.js", "mcp", "--host", "127.0.0.1", "--port", "17890"]
    }
  }
}
```

安全边界说明：
- `--host` 强制限制为本机回环地址（`127.0.0.1`、`localhost`、`::1`），拒绝监听公网或局域网接口。
- WebSocket 握手强制校验 Origin 白名单：`https://ttwards.github.io`、`https://*.github.io`、`http://localhost:*`、`http://127.0.0.1:*`。
- 多标签页同时在线时，会话路由优先级为：显式 `sessionId` > `usbAuthorized === true`（优先 `focused`）> `focused === true` > 最新活跃会话。
- 资源端点：`mambo://skills/mambo` 提供本仓库 `skills/mambo/SKILL.md` 契约文本。

## 2. 6 大域 28 个 MCP 工具速查表

安全门禁定义（`HardwareArbiter.enforceSafetyGate`）：
- **Level 0（免确认只读/工作区）**：文件读写、构建、诊断、状态与符号查询、示波器只读统计/会话控制、故障寄存器解码、非停核实时追踪采集、pre-commit 检查。
- **Level 1（需硬件授权与断电确认）**：`mambo_west_flash` 与用户侧 `west flash` / `Build & Flash`（`HardwareArbiter.flashAtomic` 会在擦写复位前弹出原生模态断电确认框，要求确认已断开 24V 动力电或架空车轮；Agent 侧默认 `prompt` 模式每次弹窗确认，仅在用户显式选择 `session_trust` 后才在同一会话内自动放行）。
- **Level 2（强物理安全门禁）**：`mambo_hw_control`、`mambo_swd_access_symbol`（`mode: "write"`）、`mambo_target_io`（`action: "write"`）。无论是否启用 `session_trust`，均强制弹窗并要求确认电机/XT30 动力电源已断开或已落实物理防护。

| # | 域 | 工具名 | 功能与核心参数 | 门禁级别 |
| :-: | :--- | :--- | :--- | :---: |
| 1 | `fs` | `mambo_fs_tree` | 列出 `mambo-fs` 工作区目录树（`path?`, `maxDepth?=4`） | Level 0 |
| 2 | `fs` | `mambo_fs_read_file` | 读取工作区文本文件（`path`, `startLine?`, `endLine?`） | Level 0 |
| 3 | `fs` | `mambo_fs_write_file` | 创建或覆盖工作区文件（`path`, `content`） | Level 0 |
| 4 | `fs` | `mambo_fs_edit_file` | 精确文本替换编辑（`path`, `oldText`, `newText`, `replaceAll?`） | Level 0 |
| 5 | `fs` | `mambo_fs_move_or_delete` | 重命名/移动或删除文件/目录（`action: "move"\|"delete"`, `path`, `targetPath?`, `recursive?`） | Level 0 |
| 6 | `fs` | `mambo_fs_search` | 内存级文本或正则 grep 搜索（`pattern`, `isRegex?`, `caseSensitive?`, `pathPrefix?`, `maxResults?`） | Level 0 |
| 7 | `fs` | `mambo_fs_export_patch` | 导出相对基线的 unified diff 补丁（`paths?`） | Level 0 |
| 8 | `fs` | `mambo_fs_apply_patch` | 应用标准 unified diff 补丁到工作区（`patch`） | Level 0 |
| 9 | `editor` | `mambo_editor_get_context` | 获取活动编辑器文件、光标位置、选区与已打开文档列表 | Level 0 |
| 10 | `editor` | `mambo_editor_open_location` | 打开指定文件并跳转到指定行列（`path`, `line?`, `column?`） | Level 0 |
| 11 | `editor` | `mambo_editor_get_diagnostics` | 获取当前 VS Code 诊断集合，含 Wasm `-fsyntax-only` C 诊断（`path?`） | Level 0 |
| 12 | `build` | `mambo_list_targets` | 列出支持开发板、烧录器（`stlink`/`cmsis-dap`）与可用应用目录 | Level 0 |
| 13 | `build` | `mambo_west_build` | 在 `Mambo West` 终端回显并执行构建（`app?`, `board?`, `pristine?`, `debug?`, `optLevel?: "default"\|"Og"\|"O0"\|"O2"\|"Os"`, `optAll?`, `tracing?`, `verbose?`, `extraOverlay?`, `extraConf?`） | Level 0 |
| 14 | `build` | `mambo_terminal_run` | 在 `Mambo West` 交互终端执行命令并返回输出（`command`） | Level 0 |
| 15 | `hw` | `mambo_hw_status` | 查询探针锁状态、授权模式、示波器连接与最近烧录结果 | Level 0 |
| 16 | `hw` | `mambo_west_flash` | 原子化烧录：`suspendHardwareProbe` -> 擦写校验复位 -> `loadElf` -> `resumeHardwareProbe`（`board?`, `runner?`, `swdSpeedKhz?`, `verify?=true`, `reset?=true`） | **Level 1** |
| 17 | `hw` | `mambo_hw_control` | 硬件控制指令（`action: "reset"\|"halt"\|"resume"\|"custom"`, `powerDisconnectedConfirmed?`, `params?`） | **Level 2** |
| 18 | `hw` | `mambo_elf_query_symbols` | 查询最近构建的 `zephyr.elf` 符号表（`filter?`, `limit?=100`） | Level 0 |
| 19 | `hw` | `mambo_swd_access_symbol` | SWD 读写目标 SRAM 符号（`mode: "read"\|"write"`, `address`, `size`, `type?`, `value?`, `powerDisconnectedConfirmed?`） | read: L0 / **write: L2** |
| 20 | `hw` | `mambo_target_io` | 读写目标板 UART/RTT 控制台 IO（`action: "read"\|"write"`, `payload?`, `powerDisconnectedConfirmed?`） | read: L0 / **write: L2** |
| 21 | `plotter` | `mambo_plotter_session` | 代理 `captainkaz.serial-plotter-vscode` 会话控制（`action: "open"\|"status"\|"suspend"\|"resume"`, `mode?: "rtt"\|"serial"\|"swd"`, `board?`, `baudRate?`） | Level 0 |
| 22 | `plotter` | `mambo_plotter_configure_math_views` | 配置示波器虚拟数学轴与波形视图（`config`） | Level 0 |
| 23 | `plotter` | `mambo_plotter_get_channel_stats` | 读取通道统计指标：均值、极值、RMS、抖动等（`channels?`） | Level 0 |
| 24 | `plotter` | `mambo_plotter_get_fft_report` | 读取指定通道双时基 FFT 频谱报告（`channel`, `options?`） | Level 0 |
| 25 | `workflow` | `mambo_diagnose_fault` | 读取并解码 Cortex-M Fault 寄存器（`CFSR`/`HFSR`/`MMFAR`/`BFAR`）输出排障建议 | Level 0 |
| 26 | `workflow` | `mambo_trace_capture` | 非停核采集 Cortex-M 实时追踪并注入 Perfetto UI，返回结构化诊断摘要（`app` [必填], `mode?: "swd-kernel"\|"mambo-ring"\|"sysview-rtt"`, `durationMs?=3000` [500–30000], `watchSymbols?`） | Level 0 |
| 27 | `workflow` | `mambo_run_precommit` | 运行内置静态规范检查：SPDX 头、LF 换行、行尾空白（`allFiles?`） | Level 0 |
| 28 | `workflow` | `mambo_git_create_pr` | 基于 SecretStorage Fine-grained PAT 直调 GitHub REST API 执行 Fork -> Tree -> Commit -> Ref -> PR（`title`, `repo?`, `base?`, `branch?`, `body?`） | Level 0 |

## 3. Web Shell 与原生 ARM `binutils` 诊断范式

在 Web IDE 中存在两类互补终端环境：
- **`Mambo West` 终端（`ttwards.mambo-vscode` 内置 `Pseudoterminal`）**：对应 MCP 工具 `mambo_terminal_run`，内置以下 `west` 子命令与常用工具：
  - `west build [-b <board>] [-p|--pristine] [--debug|-g] [--opt default|Og|O0|O2|Os | -O0|-Og|-O2|-Os] [--opt-all] [--tracing|--no-tracing] [-v] [--dry-run] [--extra-dtc-overlay <file>] [--extra-conf <file>] [app]`
  - `west flash [-b <id>] [-r stlink|cmsis-dap] [--speed|--freq <4M|1.8M|950k|480|auto>] [--verify|--no-verify] [--reset|--no-reset]`
  - `west debug`（触发 Web GDB 真机调试会话）
  - `west trace [--mode swd|ring|sysview] [--duration <3|3s|3000ms>] [--app <app>] [--watch <sym1,sym2>]`
  - `west fault-dump [-r <runner>] [--speed <freq>]`
  - `west (inspect|which|topdir|list|config|status|import|update|rtt|boards|clean)`、`pre-commit run [--all-files]`、`python3`（首次调用按需加载 Pyodide CPython 并自动注入 `/workspace/sdk/python`）、`ls`、`cd`、`pwd`、`cat`、`grep`、`tree`、`mkdir`、`rm`、`git (status|diff|add|commit|log)`、`gh (auth|pr)`（支持多仓自动路由并剥离 `mountPrefix`）。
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

注意：Web Shell 中的沙盒命令不直接访问真实宿主机文件系统或 OS 进程；涉及实际文件修改请优先通过 `mambo_fs_*` 工具，涉及真实硬件请通过 `mambo_west_flash`、`mambo_diagnose_fault` 等受控工具。

## 4. 三层 Board SDK 与工具链边界判定

Web IDE 为三块核心板卡提供预构建的三层透明 Board SDK（`robomaster_board_c` / `robomaster_board_a` / `dm_mc02`）：

| 板卡 ID | MCU | Flash / SRAM | `DBGMCU_IDCODE` / 期望 `DEV_ID` |
| :--- | :--- | :--- | :--- |
| `robomaster_board_c` | `STM32F407IGH6` (Cortex-M4F) | 1024 KB / 128 KB + 64 KB CCM | `0xE0042000` / `0x413` |
| `robomaster_board_a` | `STM32F427IIH6` (Cortex-M4F) | 2048 KB / 192 KB + 64 KB CCM | `0xE0042000` / `0x419` |
| `dm_mc02` | `STM32H723VGT6` (Cortex-M7) | 1024 KB / 320 KB AXI + 128 KB DTCM + SRAM1/2/4 | `0x5C001000` / `0x483` |

**何时用浏览器 Wasm 秒编**：
- 修改应用层 `.c`/`.h`、`samples/**` 或已导出板卡覆盖范围内的驱动/库文件（Tier-2 源码透明可覆写）。
- 无需 COI（不依赖 `SharedArrayBuffer` / `coi-serviceworker`），直开单 Worker Wasm 增量编译并依赖 Tier-3 预热 `.o` 缓存实现秒级构建；LLVM/GDB Wasm 工具链与 Board SDK 资产按 `assets-manifest.json` 的 SHA-256 哈希写入浏览器持久化本地缓存（Cache API / IndexedDB），同哈希二次访问零网络下载（需要时可通过命令 `Mambo: Clear Local Toolchain & SDK Asset Cache` 清理）。
- 每块板卡同时提供标准 SDK 与可选的 `-tracing` SystemView Board SDK 变体（通过 `--tracing` 或 `mambo_west_build({ tracing: true })` 切换，开启 `CONFIG_SEGGER_SYSTEMVIEW=y` 且关闭 `CONFIG_TRACING_SYSCALL` 并使用独立 `ObjectCache`；未部署时自动回退标准 SDK）。
- 支持通过 `--opt <Og|O0|O2|Os>` 调整应用源码优化等级，附加 `--opt-all`（或 `mambo_west_build({ optLevel, optAll: true })`）可连同底层 Tier-2 Zephyr / HAL / Mambo 源码一并按指定优化等级全源码重编并写入本地 IndexedDB 缓存。
- 仅调整可在现有 SDK `autoconf.h` / `devicetree_generated.h` / `linker.cmd` 范围内生效的逻辑与调参。

**何时切换本地原生 Linux / WSL `west build`**：
- 需要构建未包含在三块板卡 SDK 矩阵中的目标板（如 `native_sim` 或第三方板卡）。
- 新增/变更了 Kconfig 选项、设备树节点或依赖完整 Zephyr CMake/Ninja/DTC 代码生成链路，超出浏览器端增量层覆盖边界。
- 需要运行完整 `west twister` 测试套件、J-Link 原生 GDB Server 调试或无头 CI 回归。

## 5. 授权门禁下的烧录与异常诊断流程

1. **检查状态（Level 0）**：调用 `mambo_hw_status` 确认探针是否空闲、授权模式（`prompt` / `session_trust`）以及示波器连接状态。
2. **先构建后烧录**：调用 `mambo_west_build` 确认 `exitCode === 0` 且输出 Flash/SRAM 占比合理；区分“构建成功”与“已烧录”。
3. **原子化烧录（Level 1）**：向用户确认板卡、runner（`stlink` / `cmsis-dap`）和动力电源安全后，调用 `mambo_west_flash`。仲裁器会自动执行：
   `suspendHardwareProbe()` -> 擦写 + 100% 字节级回读校验 + 复位 -> `loadElf(newElf, 'zephyr.elf')` -> `resumeHardwareProbe()`。
4. **HardFault 诊断（Level 0）**：若板卡异常卡死或复位，调用 `mambo_diagnose_fault`（或在 `Mambo West` 终端执行 `west fault-dump`）读取并解码 `CFSR`、`HFSR`、`MMFAR`、`BFAR` 及 `PC`/`LR`，再配合 Web Shell `addr2line` 定位源码行。
5. **高风险控制（Level 2）**：任何 `mambo_hw_control`、`mambo_swd_access_symbol(mode="write")`、`mambo_target_io(action="write")` 调用前，必须明确告知风险并由用户通过物理电源断开确认弹窗。

## 6. ARES Plotter 调参闭环

在 Web IDE 中配合预装的 `captainkaz.serial-plotter-vscode` 扩展完成只读观测与频谱分析闭环：

1. **确认会话**：`mambo_plotter_session({ action: "open", mode: "rtt", board: "robomaster_board_c" })`（或 `serial` / `swd`），并用 `mambo_elf_query_symbols` 核对新构建 `zephyr.elf` 中的目标符号地址。
2. **配置虚拟数学轴**：通过 `mambo_plotter_configure_math_views` 注入零 `eval` 的 RPN 数学表达式（如误差 `ref meas -`、模长或低通残差），避免污染嵌入式固件源码。
3. **读取统计指标**：`mambo_plotter_get_channel_stats` 获取均值、极值、RMS 与采样抖动（`jitter`），判定当前链路是否丢帧或存在异常偏置。
4. **双时基抗抖动 FFT 分析**：调用 `mambo_plotter_get_fft_report({ channel: "<ch>" })` 对比浏览器到达时间与硬件微秒时间戳下的主频峰值与底噪。若存在显著 USB/JS 调度抖动，优先依据硬件微秒时间戳（6 点非均匀拉格朗日重采样）判断共振频率。
5. **单变量迭代**：每次基于证据提出一个假设，仅修改一个参数或一行代码，重新执行 `mambo_west_build` -> 用户授权 `mambo_west_flash`（自动刷新 ELF 地址）-> 复测对比。
6. **保留旧版兼容**：在需要离线复现或无浏览器环境时，仍可使用本 Skill 自带的 `scripts/aresplot_capture.py`（只读、禁止 `SET_VARIABLE`）和 `scripts/render_aresplot_csv.py`。

## 7. 浏览器原生 Web GDB 硬件调试与 CMSIS-SVD 外设视图

在 Chromium 137+（原生支持 WebAssembly JSPI，无需 `SharedArrayBuffer`）中，Mambo Web IDE 内置零本地工具链的 `mambo-gdb` 调试适配器（GNU GDB 17.2 Wasm + 纯 TS ARMv7-M RSP）与 `Mambo: Peripherals (SVD)` 寄存器树视图：

- **调试构建与启动**：
  - 终端执行 `west build -b <board> --debug <app>`（或调用 `mambo_west_build({ debug: true })`）生成 `-Og -g` 带完整 DWARF 的 `build/zephyr/zephyr.elf`；如需深入单步底层驱动/内核，可配合 `--opt O0 --opt-all` 重编 Tier-2 源码；
  - 通过 `Mambo Control` 点击 **`Debug (F5)`**、在 `Run and Debug` 点击蓝色 **`Run and Debug`**（弹窗显式选择目标 App）或终端运行 `west debug` 启动真机调试。
- **Zephyr RTOS 多线程视图**：
  - `CortexMRspServer` 自动基于 ELF `_kernel` 符号与 SDK `offsets.h`/`.config` 枚举全部 Zephyr 线程，在原生 `CALL STACK` 面板展示每个线程的名称、状态、优先级与栈使用率；点击任意休眠/就绪线程时，自动通过 `callee_saved` + `psp` 栈帧（含 FPU 扩展帧）还原其 17 个核心寄存器以展开调用栈与局部变量（非当前线程禁止写寄存器）；在 `Debug Console` 中支持 `monitor threads` 输出完整线程表。
- **物理安全与硬件独占**：
  - Web GDB 启动属于 **Level 2 物理安全操作**，必须经用户确认已断开 24V 动力电或架空车轮；停核期间自动冻结 STM32 `DBGMCU` 定时器与看门狗防飞车；
  - 启动时自动暂停 ARES Plotter RTT；退出后左下角状态栏自动切回 `USB: 探针已释放`，点击状态栏项可随时核查打开句柄数或一键彻底释放全部 WebUSB/WebHID 探针给本地 OpenOCD/CubeProgrammer。
- **CMSIS-SVD 外设视图规范**：
  - 优先自动扫描工作区 `boards/**/<board>/**/*.svd` 适配自定义板卡，未命中时懒加载同源 `.svd.gz`；
  - 仅在调试暂停态共享 GDB SWD 通道读写实时寄存器与位域（支持变化 `●` 高亮与写回门禁），退出调试瞬间自动清空全部过期值并恢复 `—`，未调试态绝不私自占用 USB。

## 8. Google Perfetto 与 SEGGER SystemView 实时追踪闭环

在无需 halt CPU 的前提下，Mambo Web IDE 内置三模 SWD 实时追踪引擎（`tools/mambo-ide/packages/core/src/swd-profiler.ts` 与 `sysview-decoder.ts`）和原生 Editor Tab **`Mambo: Perfetto Trace Viewer`**，面向 AI Agent 形成“采集 -> 结构化摘要 -> 时间轴可视化”的性能与调度排障闭环：

### 8.1 按场景选择三种非停核采集模式

| 模式 (`mode`) | 终端别名 | 固件前提 | 采集机制与核心产出 | 典型适用场景 |
| :--- | :--- | :--- | :--- | :--- |
| **`swd-kernel`**（默认） | `swd` | **零改动代码**，仅需匹配当前板卡的 `zephyr.elf`（含 `_kernel` 符号） | 经 SWD AHB-AP 读取 Zephyr `_kernel`/线程链表（结合 `offsets.h`/`.config` 与运行时偏移自校准）、`0xAA` 栈水印、`SCB->ICSR` 活跃中断、`DWT->PCSR` 热点采样，并支持同轴 `watchSymbols` 监视变量（如 `g_yaw:f32`、`g_loop_cnt:i32`） | 快速定位各线程 CPU%、栈峰值水位（`>=80%` 高风险预警）与热点函数 |
| **`mambo-ring`** | `ring` | 在源码 `#include <ares/trace/mambo_trace.h>` 并调用 `MAMBO_TRACE_INIT(cpu_hz)` 与埋点宏 | 读取全局环形缓冲 `__mambo_trace_ring`（魔数 `0x4D425452`），利用 `DWT->CYCCNT` 周期计数与 `SCB->ICSR` 中断号生成纳秒级火焰图（`MAMBO_TRACE_SCOPE` / `BEGIN` / `END` / `INSTANT`）及 `i32`/`f32` Counter 轨，可选同轴 `watchSymbols` | 精确测量控制环、滤波算法或驱动函数的纳秒级耗时火焰图与自定义数值变化 |
| **`sysview-rtt`** | `sysview` | 使用 `-tracing` Board SDK 构建（`west build --tracing` 或 `mambo_west_build({ tracing: true })`）并烧录，固件启用 `CONFIG_USE_SEGGER_RTT` 与 `CONFIG_SEGGER_SYSTEMVIEW` | 定位 `_SEGGER_RTT` 后自动经 RTT Down 通道发送 `STOP -> START -> GET_SYSDESC -> GET_TASKLIST` 握手（结束时发 `STOP`），解码微秒/周期级任务切换、嵌套 ISR、Timer、Marker 与栈信息；自动通过 Zephyr `_sw_isr_table` + ELF 符号表反解硬件外设驱动中断名（如 EXTI/SPI/DMA/CAN ISR），并生成 Perfetto `Flow` 唤醒因果箭头与 `woken_by` / `waker_kind` / `wakeup_latency_us` | 排查线程调度抖动、优先级反转、中断抢占与“硬件中断 -> 线程唤醒”精确因果链与唤醒延迟 |

### 8.2 Agent 调用与 Perfetto 可视化闭环

1. **显式指定 `app` 发起采集**：调用 `mambo_trace_capture`（`app` 为必填项，路由器绝不静默推断目标应用；`board` 与 `runner` 沿用当前工作台配置；`watchSymbols` 适用于 `swd-kernel` 与 `mambo-ring` 模式）：
   ```json
   {
     "app": "samples/motor/dji_m3508_demo",
     "mode": "swd-kernel",
     "durationMs": 3000,
     "watchSymbols": ["g_yaw:f32", "g_loop_cnt:i32"]
   }
   ```
   等效终端命令：`west trace --app samples/motor/dji_m3508_demo --mode swd --duration 3s --watch g_yaw:f32,g_loop_cnt:i32`（终端时长允许 `0.1s`–`300s`，MCP 工具 `durationMs` 默认 `3000`、限制 `500`–`30000`）。
2. **读取结构化诊断摘要**：`mambo_trace_capture` 自动过滤二进制 `pftrace` 本体，向 Agent 返回紧凑 JSON 摘要，包含 `mode`、`durationMs`、`sampleCount`、`eventCount`、`droppedCount`、`sampleRateHz`、`threads`（线程名、优先级、CPU%、栈大小与峰值占用）、`hotspots`（函数热点 Top 列表）、`irqs`（中断号、反解驱动名与命中次数）、`notes` 及 `pftraceBytes`。
3. **在 `Mambo: Perfetto Trace Viewer` 中交互分析**：采集完成自动将 `.pftrace` 注入同源离线 Perfetto UI（无同源静态包时自动回退 `https://ui.perfetto.dev`）。面板支持：
   - 点击或执行 `mambo.overlayPlotterCsv` 叠加 **ARES Plotter CSV** 波形为 Perfetto Counter 轨，实现控制波形与 RTOS 调度同轴对齐；
   - 点击或执行 `mambo.importTraceFile` 离线导入 `.pftrace` 或 SEGGER SystemView `.SVDat` 文件；
   - 一键导出 `.pftrace` 供离线归档或复现。

### 8.3 非停核安全边界与硬件探针互斥

- **全程非停核**：三种模式底层均只执行非停核 SWD 连接（`ENTER_SWD` / AHB-AP 内存读写与 RTT 握手），严禁写入 `DHCSR.C_HALT`、绝不 halt CPU，不中断实时控制回路。尽管工具属于 Level 0，Agent 仍须遵循物理硬件礼仪——未经用户明确许可，不得私自连接或占用用户的调试探针。
- **探针互斥与必定释放**：采集启动前通过 `HardwareArbiter` 获取 `captainkaz.serial-plotter-vscode` API 自动暂停 ARES Plotter 探针（`suspendHardwareProbe`），在 `finally` 阶段无论成功、取消或异常均必定关闭 `transport.close()` 彻底释放 WebUSB/WebHID 探针句柄并恢复示波器（`resumeHardwareProbe`）；左下角状态栏同步显示 `USB: Perfetto 采集中` / `USB: 探针已释放`。
- **探针约束**：仅支持 `stlink`（WebUSB）与 `cmsis-dap`（WebHID），DFU 模式不支持 SWD 实时追踪。
