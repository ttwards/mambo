# Mambo Web IDE & MCP 工具参考

本参考面向希望协同操作 [Mambo Web IDE](https://ttwards.github.io/Mambo/) 或本地 VS Code `ttwards.mambo-vscode` 扩展的 AI Agent。所有工具名、参数与安全门禁等级均严格对齐 `tools/mambo-ide/packages/vscode-ext/src/agent-bridge.ts` 与 `tools/mambo-ide/packages/cli/src/tool-catalog.ts`。

## 1. 三端接入方式

同一套 6 大域 27 个 MCP 工具通过 `MamboMcpRouter` 同时暴露到三个通道，共享统一的 Level 0/1/2 物理安全门禁：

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

## 2. 6 大域 27 个 MCP 工具速查表

安全门禁定义（`HardwareArbiter.enforceSafetyGate`）：
- **Level 0（免确认只读/工作区）**：文件读写、构建、诊断、状态与符号查询、示波器只读统计/会话控制、故障寄存器解码、pre-commit 检查。
- **Level 1（需硬件授权）**：`mambo_west_flash`。默认 `prompt` 模式每次弹窗确认；仅在用户显式选择 `session_trust` 后才在同一会话内自动放行。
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
| 13 | `build` | `mambo_west_build` | 在 `Mambo West` 终端回显并执行构建（`app?`, `board?`, `pristine?`, `verbose?`, `extraOverlay?`, `extraConf?`） | Level 0 |
| 14 | `build` | `mambo_terminal_run` | 在 `Mambo West` 交互终端执行命令并返回输出（`command`） | Level 0 |
| 15 | `hw` | `mambo_hw_status` | 查询探针锁状态、授权模式、示波器连接与最近烧录结果 | Level 0 |
| 16 | `hw` | `mambo_west_flash` | 原子化烧录：`suspendHardwareProbe` -> 擦写校验复位 -> `loadElf` -> `resumeHardwareProbe`（`board?`, `runner?`） | **Level 1** |
| 17 | `hw` | `mambo_hw_control` | 硬件控制指令（`action: "reset"\|"halt"\|"resume"\|"custom"`, `powerDisconnectedConfirmed?`, `params?`） | **Level 2** |
| 18 | `hw` | `mambo_elf_query_symbols` | 查询最近构建的 `zephyr.elf` 符号表（`filter?`, `limit?=100`） | Level 0 |
| 19 | `hw` | `mambo_swd_access_symbol` | SWD 读写目标 SRAM 符号（`mode: "read"\|"write"`, `address`, `size`, `type?`, `value?`, `powerDisconnectedConfirmed?`） | read: L0 / **write: L2** |
| 20 | `hw` | `mambo_target_io` | 读写目标板 UART/RTT 控制台 IO（`action: "read"\|"write"`, `payload?`, `powerDisconnectedConfirmed?`） | read: L0 / **write: L2** |
| 21 | `plotter` | `mambo_plotter_session` | 代理 `captainkaz.serial-plotter-vscode` 会话控制（`action: "open"\|"status"\|"suspend"\|"resume"`, `mode?: "rtt"\|"serial"\|"swd"`, `board?`, `baudRate?`） | Level 0 |
| 22 | `plotter` | `mambo_plotter_configure_math_views` | 配置示波器虚拟数学轴与波形视图（`config`） | Level 0 |
| 23 | `plotter` | `mambo_plotter_get_channel_stats` | 读取通道统计指标：均值、极值、RMS、抖动等（`channels?`） | Level 0 |
| 24 | `plotter` | `mambo_plotter_get_fft_report` | 读取指定通道双时基 FFT 频谱报告（`channel`, `options?`） | Level 0 |
| 25 | `workflow` | `mambo_diagnose_fault` | 读取并解码 Cortex-M Fault 寄存器（`CFSR`/`HFSR`/`MMFAR`/`BFAR`）输出排障建议 | Level 0 |
| 26 | `workflow` | `mambo_run_precommit` | 运行内置静态规范检查：SPDX 头、LF 换行、行尾空白（`allFiles?`） | Level 0 |
| 27 | `workflow` | `mambo_git_create_pr` | 基于 SecretStorage Fine-grained PAT 直调 GitHub REST API 执行 Fork -> Tree -> Commit -> Ref -> PR（`title`, `repo?`, `base?`, `branch?`, `body?`） | Level 0 |

## 3. Web Shell 与原生 ARM `binutils` 诊断范式

在 Web IDE 中存在两类互补终端环境：
- **`Mambo West` 终端（`ttwards.mambo-vscode` 内置 `Pseudoterminal`）**：对应 MCP 工具 `mambo_terminal_run`，内置 `west (build [--dry-run|-v|-p]|inspect|which|topdir|list|config|status|import|update|flash|rtt|fault-dump|boards|clean)`、`pre-commit run [--all-files]`、`python3`（首次调用按需加载 Pyodide CPython 并自动注入 `/workspace/sdk/python`）、`ls`、`cd`、`pwd`、`cat`、`grep`、`tree`、`mkdir`、`rm`、`git (status|diff|add|commit|log)`、`gh (auth|pr)`（支持多仓自动路由并剥离 `mountPrefix`）。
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
- 在支持 `SharedArrayBuffer`（COI 就绪）下并行编译、依赖 Tier-3 预热 `.o` 缓存做秒级增量验证。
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
  - 终端执行 `west build -b <board> --debug <app>` 生成 `-Og -g` 带完整 DWARF 的 `build/zephyr/zephyr.elf`；
  - 通过 `Mambo Control` 点击 **`Debug (F5)`**、在 `Run and Debug` 点击蓝色 **`Run and Debug`**（弹窗显式选择目标 App）或终端运行 `west debug` 启动真机调试。
- **物理安全与硬件独占**：
  - Web GDB 启动属于 **Level 2 物理安全操作**，必须经用户确认已断开 24V 动力电或架空车轮；停核期间自动冻结 STM32 `DBGMCU` 定时器与看门狗防飞车；
  - 启动时自动暂停 ARES Plotter RTT；退出后左下角状态栏自动切回 `USB: 探针已释放`，点击状态栏项可随时核查打开句柄数或一键彻底释放全部 WebUSB/WebHID 探针给本地 OpenOCD/CubeProgrammer。
- **CMSIS-SVD 外设视图规范**：
  - 优先自动扫描工作区 `boards/**/<board>/**/*.svd` 适配自定义板卡，未命中时懒加载同源 `.svd.gz`；
  - 仅在调试暂停态共享 GDB SWD 通道读写实时寄存器与位域（支持变化 `●` 高亮与写回门禁），退出调试瞬间自动清空全部过期值并恢复 `—`，未调试态绝不私自占用 USB。
