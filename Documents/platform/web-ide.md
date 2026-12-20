# Mambo Web IDE

Mambo Web IDE 是基于官方 `vscode-web` standalone、纯静态 Wasm 工具链（Clang + LLD Unified `llvm-driver`）与双独立 VS Code Web 扩展构建的零安装浏览器端机器人研发环境：

- **`ttwards.mambo-vscode`**：`mambo-fs` 虚拟/本地混合文件系统、三层透明 Board SDK 加载、Wasm 增量编译、WebUSB/WebHID 原子烧录、`Mambo West` 终端与 27 工具 MCP 路由器。
- **`captainkaz.serial-plotter-vscode`**：ARES Plotter 原生多标签示波器，支持串口 AresPlot、SEGGER RTT、SWD 符号观测、RPN 虚拟数学轴与双时基抗抖动 FFT 分析。

<p align="center">
  <img src="../../assets/web-ide/workbench-overview.png" width="920" alt="Mambo Web IDE 实机工作台总览">
</p>

| 分区 | 对应组件 | 主要作用 |
| :-: | :--- | :--- |
| **左侧活动栏** | Explorer / Mambo / Plotter | 快速切换文件浏览器、Mambo 快捷面板、ARES Plotter 示波器、搜索与源代码管理 |
| **左侧侧边栏** | `mambo.sidebar` | 选择 `App` / `Board` / `Runner` 与参数（含 `--pristine`、`-v`），一键触发构建/烧录/诊断/干跑检视/导仓，并同步回显命令到终端 |
| **主编辑区** | 标准 Zephyr 工作区 | 完整代码编辑，支持本地文件夹直挂与 `compile_commands.json` / `zephyr.dts` / `/sdk/python/` 查阅 |
| **底部终端** | `Mambo West` 终端 | 交互式 POSIX 沙盒 + Wasm ARM `binutils` + 按需 Pyodide `python3`；完整支持 `↑` / `↓` 调出快捷面板命令历史与 `←` `→` `Home` `End` `Delete` 行内光标编辑 |

<p align="center">
  <img src="../../assets/web-ide/west-build-binutils.png" width="920" alt="west build 纯净编译与 readelf / xxd 实机截图">
</p>

---

## 1. 总体架构

```mermaid
flowchart TB
  subgraph Browser["浏览器同源静态运行时 (GitHub Pages / Cloudflare Pages)"]
    HWB["mambo-hw-bridge.js (顶层 Window ↔ Worker 授权桥接)"]
    SHIM["webmcp-host-shim.js (navigator.modelContext)"]
    VSC["vscode-web standalone Workbench"]

    subgraph ExtMambo["扩展 1: ttwards.mambo-vscode"]
      FS["MamboFsProvider (mambo-fs / File System Access API)"]
      SIDEBAR["快捷操作面板 (mambo.sidebar)"]
      TERM["MamboWestTerminal (Pseudoterminal)"]
      SHELL["Web Shell (just-bash 60+ 命令 + ARM binutils)"]
      ARB["HardwareArbiter (全局互斥锁 + Level 0/1/2 安全门禁)"]
      MCP["MamboMcpRouter (6 大域 27 工具)"]
    end

    subgraph ExtPlotter["扩展 2: captainkaz.serial-plotter-vscode"]
      HUB["PlotterSessionHub (主从同步 + 3 帧背压)"]
      TABS["侧边栏 + 6 个独立原生 Tab (默认开 3 窗: 波形/终端/3D姿态·6D位姿; 按需开 XY/XYZ/FFT)"]
      RPN["零 eval RPN 引擎 & 双时基抗抖动 FFT"]
    end

    subgraph Core["@mambo/core (纯 TS 跨平台引擎)"]
      WASI["WASI Preview 1 内存运行时 (llvm-arm.wasm)"]
      CACHE["ObjectCache (SHA-256 增量 .o 缓存)"]
      SDK["三层透明 Board SDK (Tier-1 / Tier-2 / Tier-3)"]
      STLINK["WebUSB ST-Link 严格状态机 (RM0090 / RM0468)"]
      DAP["WebHID CMSIS-DAP MEM-AP (零 .FLM 二进制)"]
    end
  end

  subgraph Agents["三端 AI Agent"]
    WEBMCP["浏览器 WebMCP (BroadcastChannel mambo-mcp)"]
    VSCLM["VS Code vscode.lm.registerTool"]
    CLI["npx @mambo/cli mcp (ws://127.0.0.1:17890)"]
  end

  subgraph Hardware["目标板硬件"]
    BOARDS["robomaster_board_c / robomaster_board_a / dm_mc02"]
  end

  HWB <--> ExtMambo
  VSC --> ExtMambo
  VSC --> ExtPlotter
  SIDEBAR --> TERM
  TERM --> Core
  ARB <-->|"suspend / loadElf / resume"| HUB
  HUB --> TABS
  HUB --> RPN
  SHIM <--> WEBMCP
  MCP <--> WEBMCP
  MCP <--> VSCLM
  MCP <--> CLI
  MCP --> FS
  MCP --> ARB
  MCP --> TERM
  MCP -->|"跨插件 API 代理"| HUB
  STLINK --> BOARDS
  DAP --> BOARDS
  HUB --> BOARDS
```

### 双插件硬件探针互斥仲裁时序

为彻底杜绝 RTT 示波器与固件烧录抢占同一个 USB 调试探针导致死锁或旧 ELF 符号地址漂移，所有烧录请求（按钮、`west flash` 与 MCP `mambo_west_flash`）均经由 `HardwareArbiter.flashAtomic()` 串行执行：

```mermaid
sequenceDiagram
  participant Caller as "用户 / Agent (mambo_west_flash)"
  participant Arb as "HardwareArbiter (全局互斥锁)"
  participant Plotter as "serial-plotter-vscode (PlotterSessionHub)"
  participant Core as "@mambo/core (WebUSB ST-Link / WebHID DAP)"
  participant MCU as "目标板 (STM32F4 / STM32H7)"

  Caller->>Arb: "请求原子烧录 (board, runner, bin, elf)"
  Arb->>Arb: "Level 1 安全门禁校验 (prompt / session_trust)"
  Arb->>Arb: "acquireLock() 互斥入队"
  Arb->>Plotter: "suspendHardwareProbe()"
  Plotter-->>Arb: "暂停轮询并释放 USB 接口"
  Arb->>Core: "flashFirmware(verify: true, reset: true)"
  Core->>MCU: "GET_CURRENT_MODE -> ENTER_SWD -> 校验 TVCC/IDCODE"
  Core->>MCU: "扇区擦除 -> 写入 -> 100% 字节级回读校验"
  Core->>MCU: "AIRCR.SYSRESETREQ 复位 -> EXIT_DEBUG_MODE"
  Core-->>Arb: "FlashResult (success, verified, bytesWritten)"
  alt "烧录成功且存在新 zephyr.elf"
    Arb->>Plotter: "loadElf(newElf, \"zephyr.elf\")"
    Plotter-->>Arb: "同步更新符号表与监视地址"
  end
  Arb->>Plotter: "resumeHardwareProbe() (finally 必执行)"
  Plotter-->>Arb: "恢复 RTT / SWD 观测会话"
  Arb->>Arb: "releaseLock()"
  Arb-->>Caller: "返回烧录与校验结果"
```

---

## 2. 使用方式

### 典型角色用户旅程

```mermaid
flowchart LR
  subgraph Newbie["路径 A: 新队员零环境上手"]
    N1["打开在线链接"] --> N2["侧边栏选板卡与样例"]
    N2 --> N3["点击 Build & Flash (自动回显)"]
    N3 --> N4["示波器默认 3 窗调参"]
  end

  subgraph Expert["路径 B: 老队员分仓开发与检视"]
    E1["?repo= 或打开本地独立仓"] --> E2["west build --dry-run / -v"]
    E2 --> E3["west inspect / binutils / python3"]
    E3 --> E4["gh pr create 自动剥离前缀提 PR"]
  end

  subgraph Agent["路径 C: AI Agent 三端协同"]
    A1["WebMCP / vscode.lm / @mambo/cli"] --> A2["读写代码 & 诊断 & 构建"]
    A2 --> A3["HardwareArbiter Level 0/1/2 门禁"]
    A3 --> A4["原子烧录 & FFT 报告闭环"]
  end
```

### 2.1 在线入口与 URL 深链接

- **GitHub Pages 静态入口**：当前测试预览地址 `https://captainkaz.github.io/mambo/`（合入主仓后对应 `https://ttwards.github.io/Mambo/`）。
- **首次构建资产流式下载与本地缓存**：首次执行 `west build` 时，浏览器会按需从同源静态资产拉取 Wasm 工具链（`llvm-arm.wasm.gz` ~20 MB + `clang-res-bundle.json.gz` ~1 MB）以及当前板卡的三层 SDK 包（合计 ~13 MB，单文件严格 `< 25 MB`），并在终端实时显示下载进度；下载完成后写入浏览器 IndexedDB 缓存，后续增量构建或刷新页面免重复下载。
- 完全同源静态托管，零后端编译服务器依赖；同时兼容 GitHub Pages 子路径与 Cloudflare Pages 根路径部署（单静态资产 `< 25 MB`）。
- 支持通过 URL 查询参数直达特定工程与板卡（对应扩展层 `DeepLinkParams`）：

| 参数 | 说明 | 示例 |
| :--- | :--- | :--- |
| `board` | 目标板卡（`robomaster_board_c` / `robomaster_board_a` / `dm_mc02`） | `?board=dm_mc02` |
| `app` | 默认打开并编译的应用目录 | `?app=samples/motor/dm_demo` |
| `repo` | 上游仓库引用 | `?repo=ttwards/Mambo` |
| `ref` / `pr` | 分支、提交或 PR 编号 | `?ref=master` |

### 2.2 本地目录挂载（File System Access API）

首次访问时，Web IDE 自动加载同源种子包 `assets/workspace-seed.json.gz`（由当前仓库 commit 生成，自动排除 `.git`、`build`、`node_modules` 与产物目录）。

在支持 File System Access API 的桌面端 Chrome / Edge 中，点击左侧 **Mambo 快捷面板** 中的 **打开本地文件夹** 按钮（页面顶部会弹出授权确认条，点击即可触发系统目录选择器），即可直接挂载本地 Mambo 仓库：
- 所有源码修改即时写回磁盘，与本地 Git / VS Code 桌面版无缝协作；
- 仅在内存中维护构建缓存与临时产物，不污染源码树。

### 2.3 三平台探针驱动准备

| 平台 | ST-Link（WebUSB） | CMSIS-DAP（WebHID） | 备注 |
| :--- | :--- | :--- | :--- |
| **Windows 10/11** | 需使用 [Zadig](https://zadig.akeo.ie/) 将 **ST-Link 调试接口**（非 VCP 虚拟串口 / 大容量存储接口）替换为 `WinUSB` | **免驱**（即插即用） | 浏览器需为 HTTPS 或 `http://localhost`；退出 OpenOCD / STM32CubeProgrammer 防占用 |
| **Linux** | 添加定向 `udev` 规则（VID `0483`，`GROUP="plugdev"` / `MODE="0660"` / `TAG+="uaccess"`）并执行 `sudo udevadm control --reload-rules && sudo udevadm trigger` | 添加定向 `udev` 规则（VID `0d28` / `c251`）或使用 `hidraw` 访问权限 | 将当前用户加入 `plugdev`（串口加 `dialout`），重新登录后插拔探针 |
| **macOS** | **免驱** | **免驱** | 串口使用 `/dev/cu.*` 节点，无需 `udev` 或 `dialout` 配置 |

#### 释放调试器给本地 OpenOCD / pyOCD 或其他网页

由于 USB 调试探针同一时刻只能被一个进程或浏览器标签页独占，左下角状态栏提供常驻 **USB 探针状态指示器**（实时显示 `USB: 探针空闲` / `USB: Web GDB 占用中` / `USB: 探针已释放`）：
1. **一键彻底释放（推荐）**：点击左下角 `USB: ...` 状态栏项 → 选择 **“立即释放全部 USB 调试探针”**（自动停止 Web GDB、暂停 ARES Plotter RTT 并关闭所有打开的 WebUSB/WebHID 句柄），或点 **“仅刷新状态”** 核实当前打开句柄数为 `0`；
2. 常规情况下，点击 Web GDB 调试工具栏 **Stop (`Shift+F5`)**、`west flash` 或 `west fault-dump` 结束后均会自动执行 `EXIT_DEBUG_MODE` 并关闭设备句柄，状态栏自动切回 `USB: 探针已释放`；
3. 若想彻底撤销浏览器缓存的设备授权，可点击地址栏左侧**网站信息/锁图标 → 撤销 USB / HID 设备权限**，或重插一次 USB 探针。

### 2.4 快捷操作面板 vs 标准 Zephyr 工作区

- **快捷操作面板（`mambo.sidebar`）**：集中提供目标板卡下拉框、应用路径、烧录器选择（`stlink` / `cmsis-dap`，切换 `dm_mc02` 时自动联动为 `cmsis-dap`）、`--pristine` / `--debug` / `-v` 开关、`extraOverlay` / `extraConf` 输入框、安全授权模式（`prompt` / `session_trust`）以及全部一键按钮（`Build & Flash`、`West Build`、`West Flash`、`Debug (F5)`、`RTT Plotter`、`Fault 诊断`、`Pre-commit`、`Commit & PR`、`构建检视 (Dry-Run)`、`导入外部仓库`、`打开本地文件夹`）。
  - **`--debug`（调试优化级别）**：默认普通构建已对用户源码附带 `-g`（零 Flash 增量）；勾选 `--debug`（或执行 `west build --debug`）会将用户源码优化等级切换为 `-Og -g`，避免变量被优化折叠（`<optimized out>`），提供精准单步体验。
  - **`--pristine`（简写 `-p`，纯净重编）**：清理上一次增量编译缓存后从头编译。平时仅改 `.c` / `.h` 业务代码时不勾选（走增量 `.o` 缓存最快）；修改了 `prj.conf` / `.overlay` / `CMakeLists.txt` 或切换板卡时勾选。在 Mambo Web IDE 中，勾选 `--pristine` 会清空应用与覆写产生的增量缓存（`ObjectCache.clearIncremental()`），但**保留只读的板卡 SDK 预编译基线（`prewarm:*`）**，因此纯净重编也仅需约 0.5~1 秒。
  - **`-v`（详细模式）**：打印每个编译单元（`[CACHE HIT]` / `[WASI CLANG]`）及链接步骤的完整命令行。
- **硬性回显契约与命令历史**：点击任意快捷面板按钮，均会在底部 `Mambo West` 终端无冗余 `$` 回显真实命令并自动写入历史栈；随后在终端按 **`↑` / `↓`** 即可直接调出刚才快捷面板执行的命令，并支持 `←` `→` `Home` `End` `Delete`、`Ctrl+A/E/U/K/W/L/C` 行内编辑。
- **标准 Zephyr 工作区**：保持与原生仓库一致的目录结构（`boards/`、`drivers/`、`lib/`、`samples/`、`build/zephyr/`），构建产物包含 `compile_commands.json`、`.config`、`zephyr.dts`、`autoconf.h`、`devicetree_generated.h`、`zephyr.elf` 与 `zephyr.bin`。

### 2.5 Web IDE 终端手册

```mermaid
flowchart TD
  CMD["用户输入命令 (Mambo West 终端)"] --> ROUTE{"命令路由器"}
  ROUTE -->|"west build / inspect / which / import"| WEST["West 引擎 (含 /sdk/python/ 源码定位)"]
  ROUTE -->|"objdump / readelf / nm / size / addr2line"| BIN["WASI llvm-arm.wasm (12 个 ARM binutils)"]
  ROUTE -->|"python3 / custom west-commands.yml"| PY["Pyodide CPython (按需懒加载 + 进度条)"]
  ROUTE -->|"grep / awk / sed / jq / xxd / 管道"| SH["just-bash POSIX 沙盒 (60+ 命令)"]
  ROUTE -->|"git / gh pr create"| GH["GitHub REST API (PAT 存 SecretStorage)"]
  ROUTE -->|"apt / sudo / openocd / gcc"| BLK["沙盒边界友好提示 (指引本地或替代命令)"]
```

Web IDE 提供两类互补的终端与命令行能力：

1. **`Mambo West` 交互终端（`vscode.Pseudoterminal`）**
   - `west build [-b <board>] [-p|--pristine] [--debug] [-v|--verbose] [--dry-run] [--extra-dtc-overlay <file>] [--extra-conf <file>] [app]`
     - `-v` 逐条回显 `[CACHE HIT]` / `[WASI CLANG]`、`ld.lld`、`llvm-objcopy`、`llvm-size` 完整命令行；
     - `--dry-run` 秒级干跑展开 CMake 递归源文件、宏定义、SDK 覆写清单与计划链接命令；
     - 每次构建自动落盘 `build/compile_commands.json`、`build/zephyr/zephyr.{elf,bin,map,.config,dts}`、`build/zephyr/linker.cleaned.cmd`、`build/build.log` 与 `build/west-trace.json`。
   - `west debug`（拉起同源内联 `mambo-gdb` Web GDB 硬件调试会话）
   - `west inspect [--json] <build|cmake|kconfig|dts|linker|sdk|python|env>`（透明检视构建图谱、CMake 展开详情、链接映射表、三层 SDK 元信息与 `/sdk/python/` 脚本清单）
   - `west which <subcommand>`（定位上游 `west` / `zephyr/scripts/west_commands/` 或自定义 `west-commands.yml` 对应的 Python 源码文件，直接执行 `code <path>` 阅读）
   - `west topdir` / `west list` / `west config` / `west status`（标准 West 工作区与多仓状态检视）
   - `west import <owner/repo|url> [--ref <ref>] [--into <dir>]` / `west update [--project <name>]`（零后端导入公开/私有独立兵种仓或驱动模块仓，自动比对 `west.yml` 与预编译 SDK 版本）
   - `west flash [--board <board>] [-r|--runner <stlink|cmsis-dap>]`
   - `west rtt`（通知 `serial-plotter-vscode` 打开 RTT 会话）
   - `west fault-dump`（读取并解码 Cortex-M `CFSR`/`HFSR`/`MMFAR`/`BFAR`）
   - `pre-commit run [--all-files]`（SPDX 头、LF 换行、行尾空白检查）
   - `git <status|diff|add|commit|log>`、`gh <auth|pr>`（按最长 `mountPrefix` 自动路由并剥离前缀，通过 SecretStorage Fine-grained PAT 零后端直调 GitHub REST API 执行 Fork -> Tree -> Commit -> Ref -> PR）
   - `python3 [-c <code> | <script.py> | -m <module>]`（首次调用按需懒加载 Pyodide CPython，自动挂载 `mambo-fs` 到 `/workspace` 并将 `/workspace/sdk/python` 注入 `sys.path`，支持直接运行脚本并回写产物）
   - 基础文件命令：`help`、`clear`、`pwd`、`ls`、`cd`、`cat`、`grep [-E]`、`tree`、`mkdir`、`rm [-rf]`

2. **开放式分仓库开发（不设框架拓扑限制）**
   - **独立兵种仓一条链接直开**：访问 `?repo=<owner>/<robot-repo>&ref=<branch>&board=dm_mc02`（或在终端执行 `west import <owner>/<robot-repo>`），自动挂载到 `/apps/<robot-repo>/`，保留底层 Mambo 树与 `/sdk/python/` 供查阅跳转；私有仓自动复用 `gh auth login` 存在 `SecretStorage` 中的 PAT。
   - **本地独立仓无损挂载**：点击「打开本地文件夹」选择纯应用仓（根目录含 `CMakeLists.txt` 但无 `drivers/`）时自动挂载到 `/apps/<dirName>` 并识别应用；递归解析 `add_subdirectory`、`include`、`target_compile_definitions`、`target_compile_options`。
   - **按仓自动路由 PR**：`west status` 按挂载仓库分组展示修改，`gh pr create` 自动剥离 `/apps/<robot-repo>/` 前缀向对应兵种仓发起 PR。

```mermaid
flowchart LR
  SRC1["?repo=owner/robot-repo"] --> MNT["挂载到 /apps/robot-repo/"]
  SRC2["west import (公开/私有仓)"] --> MNT
  SRC3["本地纯应用文件夹"] --> MNT
  MNT --> STATUS["west status 按挂载仓分组"]
  STATUS --> PR["gh pr create 最长 mountPrefix 匹配"]
  PR --> STRIP["自动剥离 /apps/robot-repo/ 前缀"]
  STRIP --> TARGET["直调 GitHub API 提交至目标兵种仓"]
```

3. **Web Shell（`just-bash` 60+ BusyBox 命令 + 全套 ARM `binutils`）**
   - 面向固件与构建产物的纯浏览器 POSIX 沙盒，支持管道、重定向与文本过滤（60+ 常用命令，如 `grep`、`awk`、`sed`、`sort`、`uniq`、`head`、`tail`、`wc`、`cut`、`find`、`xargs` 等）。
   - 内置全套 ARM `binutils` 家族与二进制查看工具：`objdump`、`readelf`、`addr2line`、`nm`、`size`、`objcopy`、`strip`、`ar`、`c++filt`、`xxd`、`hexdump`。

高频管道诊断示例：

```shell
# 1. 段体积总览
size build/zephyr/zephyr.elf

# 2. 按符号体积排序找出最大的 15 个全局缓冲或函数
nm -S --size-sort build/zephyr/zephyr.elf | tail -n 15

# 3. 结合 fault-dump 输出的 PC/LR 反解源码文件与行号
addr2line -e build/zephyr/zephyr.elf -f -C 0x08004a2c

# 4. 导出异常指令附近反汇编
objdump -d -S --start-address=0x08004a00 --stop-address=0x08004a80 build/zephyr/zephyr.elf

# 5. 检查 ELF 节头与生成的 BIN 向量表（前 64 字节: 初始 MSP + Reset_Handler）
readelf -S build/zephyr/zephyr.elf | head -n 30
xxd -l 64 build/zephyr/zephyr.bin
```

**沙盒边界说明**：Web Shell 仅运行在浏览器虚拟文件树与内存中，不会接触宿主机 OS、本地网络套接字或真实 USB 设备；涉及真实磁盘同步应通过 `mambo-fs` / File System Access API，涉及硬件烧录与寄存器读取必须走 `HardwareArbiter` 受控路径。

### 2.6 ARES Plotter 原生多标签示波器使用指南

<p align="center">
  <img src="../../assets/web-ide/plotter-waveform-fft.png" width="920" alt="ARES Plotter 原生多标签示波器与 MATH1 虚拟轴实机截图">
</p>
<p align="center">
  <img src="../../assets/web-ide/plotter-6d-pose.png" width="920" alt="ARES 3D Attitude 原地升级为 6D 位姿三维轨迹实机截图">
</p>

预装扩展 `captainkaz.serial-plotter-vscode` 提供 **原生左侧 `Control & Tuning` 侧边栏 + 6 个独立原生 VS Code Editor Tab** 的模块化调试视图（默认仅打开前 3 个经典窗口，新增分析窗口默认关闭按需开启）：

1. **实时波形 Tab（`ARES: Waveform Scope`）**：默认打开。多通道 WebGL 高速折线、缩放平移、自动跟随、自适应 Y 轴与游标测量。
2. **数据流终端 Tab（`ARES: Stream Terminal`）**：默认打开。UTF-8 / HEX 收发终端、行计数、CRLF 控制与原始调试日志。
3. **3D 姿态 / 6D 位姿轨迹 Tab（`ARES: 3D Attitude`）**：默认打开。未设置位置轴时为纯原地 Three.js 3D 姿态仪（支持 **四元数 `WXYZ`** 与 **欧拉角 `RPY` (`deg`/`rad`)**）；一旦在弹窗中绑定任意可选 `Pos X / Y / Z` 通道（例如只绑 `X, Y` 看平面底盘，或绑 `X, Y, Z` 看三维飞行），即原地无感升级为 **6D 位姿轨迹**（渐变尾迹线 + 沿途等间隔历史姿态 RGB 三轴架 + 头部 ARES 立体刚体实时平移旋转）。
4. **XY 轨迹 / 李萨如 Tab（`ARES: XY Trajectory`）**：按需开启。二维相平面轨迹、电机 dq 电流矢量圆、1:1 比例锁定与荧光余辉渐变。
5. **3D 空间轨迹 Tab（`ARES: 3D Trajectory`）**：按需开启。零 GC `BufferAttribute` 三维渐变尾迹、网格参考盒与自适应居中缩放。
6. **双时基 FFT 频谱 Tab（`ARES: FFT Spectrum`）**：按需开启。支持浏览器到达时间基与硬件 `us`/`ms`/`s` 时间戳轴（`Float64` 高精度旁路 + 6 点非均匀拉格朗日重采样）、5 种窗函数、去直流与 Top-3 峰值防重叠标注。

> **ELF 符号监视与免重编调参**：在左侧原生侧边栏 `Control & Tuning` 中导入 `zephyr.elf` 后可按变量名搜索并加入 AresPlot 监控/在线修改槽位；烧录成功时由 `HardwareArbiter` 自动同步新 ELF，杜绝地址漂移。

**RPN 虚拟数学轴表达式（零 `eval`）**：无需修改下位机源码或重新编译，即可用逆波兰表达式实时派生新通道：

```text
# 位置/速度跟踪误差
target_vel actual_vel -

# dq 电流矢量幅值: sqrt(id^2 + iq^2)
id dup * iq dup * + sqrt

# 角速度绝对值缩放
gyro_z abs 57.2958 *
```

### 2.7 浏览器原生 Web GDB 硬件调试与 CMSIS-SVD 外设视图

在 Chromium 137+（原生支持 WebAssembly JSPI，无需 `SharedArrayBuffer` / COOP / COEP）下，Mambo Web IDE 内置零安装 **Web GDB 硬件单步调试（GNU GDB 17.2 Wasm）** 与 **CMSIS-SVD 外设寄存器树视图**。

<p align="center">
  <img src="../../assets/web-ide/web-gdb-svd-paused.png" width="920" alt="Mambo Web IDE 大疆 C 板真机 Web GDB 断点单步与 CMSIS-SVD 外设寄存器解码实机截图">
</p>

<p align="center">
  <img src="../../assets/web-ide/web-gdb-zephyr-kernel-src.png" width="920" alt="Web GDB 暂停于 Zephyr 内核中断时自动按需加载只读源码与彩色 C 语法高亮">
</p>

- **启动方式（任选其一）**：
  1. 在 `Mambo Control` 快捷面板勾选 `--debug` 并点击 **`Debug (F5)`**；
  2. 在 `Run and Debug` 侧边栏直接点击蓝色 **`Run and Debug`** 按钮（或按 `F5`），在弹窗中显式选择目标 App；
  3. 在 `Mambo West` 终端执行 `west debug`。
- **核心硬件调试能力（对标 `cortex-debug`，零 OpenOCD / 零本地工具链）**：
  - **真机硬件断点与观察点**：纯 TypeScript `CortexMRspServer` 直接驱动 Cortex-M4/M7 的 `DHCSR`/`DEMCR`/`FPB v1&v2`/`DWT`，支持源码断点、条件/命中次数断点、函数断点、DWT 硬件数据观察点（Watchpoints）与屏蔽中断单步（`C_MASKINTS`）。
  - **完整 VS Code 原生视图**：调用栈（Call Stack）、局部变量与复杂 C 结构体无限展开、Watch/Hover、`Registers` 核心寄存器视图、`Debug Console`（支持 `info reg`、`monitor reset halt`、`monitor fault`）、**Disassembly View**（Thumb 指令反汇编与指令级单步）以及内存读写。
  - **Zephyr 内核只读源码自动按需加载**：暂停在预编译静态库中的 Zephyr 内核/中断（如 `sys_clock_isr` / `cortex_m_systick.c`）时，自动依据 `west.yml` 锁定 commit 按需拉取只读源码、自动打开定位当前执行行并启用完整 C 语法高亮（离线时优雅提示切换反汇编）。
  - **机器人物理安全防护**：启动前强制弹出 Level 2 断动力电确认门禁；停核期间自动配置 STM32 `DBGMCU` 冻结 TIM/WWDG/IWDG 防止 PWM 锁死飞车；自动暂停并隔离 ARES Plotter RTT 探针，退出时通过状态栏实时反馈 USB 释放状态。
- **CMSIS-SVD 外设寄存器树（`Run and Debug -> Mambo: Peripherals (SVD)`）**：
  - 自动优先扫描工作区 `boards/**/<board>/**/*.svd`（支持自定义新板卡零配置适配），未命中则按需加载同源 `.svd.gz`（`STM32F407` / `STM32F427` / `STM32H723`）；
  - **未调试态**：作为离线芯片参考手册显示外设地址、寄存器偏移与位域说明（全部值显示 `—`，绝不偷占 USB）；
  - **调试暂停态**：展开外设自动合并连续块读避免 BusFault，完整解码位域枚举与单步变化高亮（`●` + `was 0x...`），支持搜索过滤、置顶、HEX/BIN/DEC 切换与受安全门禁保护的位域写回；退出调试瞬间自动清空全部过期缓存值。

### 2.8 桌面本地 VS Code 协同与 VSIX 安装

`ttwards.mambo-vscode` 与 `captainkaz.serial-plotter-vscode` 采用通用（Universal）架构，同一份源码同时打包为 `dist/web/extension.js`（浏览器 Worker）与 `dist/node/extension.js`（桌面 Node.js），并由 GitHub Actions 自动构建发布到 **`vscode-ext-latest` Release**（含 `mambo-vscode.vsix`、`serial-plotter-vscode.vsix` 与 `SHA256SUMS.txt`）：

```shell
# 从 Release 下载并校验安装到本地桌面版 VS Code（以当前 Release 地址为例）
gh release download vscode-ext-latest -R CaptainKAZ/mambo
sha256sum -c SHA256SUMS.txt
code --install-extension serial-plotter-vscode.vsix
code --install-extension mambo-vscode.vsix
```

- 在本地桌面 VS Code 打开 `Mambo` 仓库时，可直接复用 `mambo.sidebar`、`Mambo West` 终端、原生 `west build`/`west flash` 以及 `vscode.lm` 工具注册。
- 推荐扩展清单见 `VSC_sample_configs/extensions.json`。

### 2.8 三端 Agent MCP 接入配置与 27 工具完整契约

#### 接入方式 1：浏览器 `WebMCP`
宿主页 `webmcp-host-shim.js` 将工具列表与调用挂载到顶层 `navigator.modelContext`，并通过 `BroadcastChannel('mambo-mcp')` 转发到 VS Code Extension Worker：

```js
const tools = navigator.modelContext.listTools();
const res = await navigator.modelContext.callTool('mambo_hw_status', {});
```

#### 接入方式 2：VS Code `vscode.lm`
扩展启动时自动遍历 `contributes.languageModelTools`，调用 `vscode.lm.registerTool()` 注册同名工具，供内置聊天 Agent / Copilot 直接调用。

#### 接入方式 3：外部 CLI Agent（`npx @mambo/cli mcp`）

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

源码直跑配置（未发布 npm 包时）：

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

安全约束：`@mambo/cli` 强制仅绑定本机回环地址（`127.0.0.1` / `localhost` / `::1`），WebSocket 握手强制校验 Origin 白名单（`https://ttwards.github.io`、`https://*.github.io`、`http://localhost:*`、`http://127.0.0.1:*`）；多 Tab 在线时按 `显式 sessionId > usbAuthorized (优先 focused) > focused > 最新活跃` 自动路由。

#### 6 大域 27 个 MCP 工具完整契约表

| # | 域 | 工具名 | 说明与关键参数 | 安全级别 |
| :-: | :--- | :--- | :--- | :---: |
| 1 | `fs` | `mambo_fs_tree` | 列出 `mambo-fs` 目录树（`path?`, `maxDepth?=4`） | Level 0 |
| 2 | `fs` | `mambo_fs_read_file` | 读取指定文本文件（`path`, `startLine?`, `endLine?`） | Level 0 |
| 3 | `fs` | `mambo_fs_write_file` | 创建或覆盖文件（`path`, `content`） | Level 0 |
| 4 | `fs` | `mambo_fs_edit_file` | 精确文本替换编辑（`path`, `oldText`, `newText`, `replaceAll?`） | Level 0 |
| 5 | `fs` | `mambo_fs_move_or_delete` | 移动/重命名或删除（`action: "move"\|"delete"`, `path`, `targetPath?`, `recursive?`） | Level 0 |
| 6 | `fs` | `mambo_fs_search` | 内存级文本/正则搜索（`pattern`, `isRegex?`, `caseSensitive?`, `pathPrefix?`, `maxResults?`） | Level 0 |
| 7 | `fs` | `mambo_fs_export_patch` | 导出相对基线的 unified diff 补丁（`paths?`） | Level 0 |
| 8 | `fs` | `mambo_fs_apply_patch` | 应用标准 unified diff 补丁（`patch`） | Level 0 |
| 9 | `editor` | `mambo_editor_get_context` | 获取活动文件、光标位置、选区及已打开文档列表 | Level 0 |
| 10 | `editor` | `mambo_editor_open_location` | 打开文件并跳转到行列（`path`, `line?`, `column?`） | Level 0 |
| 11 | `editor` | `mambo_editor_get_diagnostics` | 获取 VS Code 诊断集合，含 Wasm `-fsyntax-only` C 诊断（`path?`） | Level 0 |
| 12 | `build` | `mambo_list_targets` | 列出支持板卡、烧录器与应用目录 | Level 0 |
| 13 | `build` | `mambo_west_build` | 终端回显并执行构建（`app?`, `board?`, `pristine?`, `verbose?`, `extraOverlay?`, `extraConf?`） | Level 0 |
| 14 | `build` | `mambo_terminal_run` | 在 `Mambo West` 交互终端执行命令并返回输出（`command`） | Level 0 |
| 15 | `hw` | `mambo_hw_status` | 查询探针锁状态、授权模式、示波器连接与最近烧录结果 | Level 0 |
| 16 | `hw` | `mambo_west_flash` | 原子化烧录：`suspend` -> 擦写校验复位 -> `loadElf` -> `resume`（`board?`, `runner?`） | **Level 1** |
| 17 | `hw` | `mambo_hw_control` | 硬件控制（`action: "reset"\|"halt"\|"resume"\|"custom"`, `powerDisconnectedConfirmed?`, `params?`） | **Level 2** |
| 18 | `hw` | `mambo_elf_query_symbols` | 查询 `zephyr.elf` 符号表（`filter?`, `limit?=100`） | Level 0 |
| 19 | `hw` | `mambo_swd_access_symbol` | SWD 读写目标 SRAM 符号（`mode: "read"\|"write"`, `address`, `size`, `type?`, `value?`, `powerDisconnectedConfirmed?`） | read: L0 / **write: L2** |
| 20 | `hw` | `mambo_target_io` | 读写目标板 UART/RTT 控制台 IO（`action: "read"\|"write"`, `payload?`, `powerDisconnectedConfirmed?`） | read: L0 / **write: L2** |
| 21 | `plotter` | `mambo_plotter_session` | 会话控制（`action: "open"\|"status"\|"suspend"\|"resume"`, `mode?: "rtt"\|"serial"\|"swd"`, `board?`, `baudRate?`） | Level 0 |
| 22 | `plotter` | `mambo_plotter_configure_math_views` | 配置虚拟数学轴与波形视图（`config`） | Level 0 |
| 23 | `plotter` | `mambo_plotter_get_channel_stats` | 读取通道统计（均值、极值、RMS、抖动）（`channels?`） | Level 0 |
| 24 | `plotter` | `mambo_plotter_get_fft_report` | 读取通道双时基 FFT 频谱报告（`channel`, `options?`） | Level 0 |
| 25 | `workflow` | `mambo_diagnose_fault` | 读取并解码 `CFSR`/`HFSR`/`MMFAR`/`BFAR` 输出排障建议 | Level 0 |
| 26 | `workflow` | `mambo_run_precommit` | 运行内置静态规范检查（SPDX、LF、尾随空白）（`allFiles?`） | Level 0 |
| 27 | `workflow` | `mambo_git_create_pr` | 基于 SecretStorage PAT 直调 GitHub REST API 创建 PR（`title`, `repo?`, `base?`, `branch?`, `body?`） | Level 0 |

---

## 3. 实现原理

### 3.1 Wasm Clang/LLVM Unified `llvm-driver` 与 WASI Preview 1 内存运行时

- **为何选择 Unified `llvm-driver`**：独立编译 `clang.wasm` + `ld.lld.wasm` + `llvm-objcopy.wasm` + `llvm-size.wasm` + `llvm-nm.wasm` 会重复打包 LLVM 后端与 IR 基础设施，体积成倍膨胀。通过 `LLVM_TOOL_LLVM_DRIVER_BUILD=ON`（`non-LTO`、`-Os`、`-ffunction-sections -fdata-sections`、`-Wl,--gc-sections -Wl,--strip-all`、仅保留 `ARM` 目标后端）将所有工具合入单一 `llvm-arm.wasm`，在严格压缩到 `< 25 MB` 静态托管限制内的同时，支持浏览器端多 Worker 共享同一个 `WebAssembly.Module`。
- **WASI Preview 1 内存运行时（`wasi-llvm-app.ts`）**：
  - 零 Node/DOM 专有依赖，同一份运行时兼容浏览器 WebWorker、VS Code Web Extension 与 Node.js 22+。
  - **规避 32-bit WASI `lseek >64KB EINVAL` 与 `wasi-libc fchmod() ENOSYS`**：`rewriteArgsForStdoutCapture()` 自动拦截 `clang -cc1 ... -emit-obj ... -o <file>` 与 `llvm-objcopy ... <out>`，透明重定向输出到 `stdout ('-')` 内存缓冲流，在退出码为 `0` 后再整体写回虚拟文件系统目标路径。
  - **`clang-res` 头隔离**：Clang 内置资源头（`stddef.h`、`stdint.h`、`arm_acle.h` 等）独立打包为 `clang-res-bundle.json.gz`，作为只读 `baseFilesystem` 注入每次 `run()`，与用户工作区写时复制隔离，避免污染或跨任务串扰。

### 3.2 三层透明 Board SDK 与增量编译边界

三块板卡（`robomaster_board_c`、`robomaster_board_a`、`dm_mc02`）各自导出独立的 `MSDK` 二进制容器与元数据：

| 层级 | 文件 | 内容 | 典型用户可修改性与边界 |
| :--- | :--- | :--- | :--- |
| 元数据 | `manifest.json` | 板卡信息、MCU、`flashBase`、`compile_commands.json` 公共参数与编译规则 | 描述固定板卡配置与生成数据库基线 |
| **Tier-1** | `isa-runtime.bin.gz` | Cortex-M ABI 静态库（`picolibc/libc.a`、`libm.a`、`libgcc.a`） | 架构级只读运行库，随指令集固定 |
| **Tier-2** | `sdk-sources.json.gz` | 全透明头文件、生成头（`autoconf.h`/`devicetree_generated.h`）、`linker.cmd` 与底层 `.c/.S` 源码 | 用户可透明覆写任意驱动/库/应用源文件（`sdkOverrides`） |
| **Tier-3** | `prewarmed-objs.bin.gz` | 由 CI 使用同一份 `llvm-arm.wasm` 现场预编译的底层 `.o` 缓存包 | 通过 `ObjectCache` 按 SHA-256 命中复用；仅重编变更文件 |

并发策略：由于 WASI `llvm-arm.wasm` 为单线程编译模块，默认采用单 Worker（`maxWorkers: 1`）编译管线，避免多余 Worker 重复克隆 20+ MB Wasm 线性内存；配合 Tier-3 预热 `.o` 缓存与 IndexedDB SHA-256 增量复用，实现亚秒级至秒级构建。

### 3.3 WebUSB ST-Link 与纯 TS SWD `MEM-AP` CMSIS-DAP

- **WebUSB ST-Link 严格请求-响应状态机（`webusb-stlink.ts`）**：
  - 覆盖 ST-Link V2 / V2-1 / V3 全系列 PID（`0x3748`、`0x374b`、`0x374d`–`0x374f`、`0x3752`–`0x3754`）。
  - **零 `0x81` 盲读**：绝不在未发送 Bulk OUT 命令前盲读 Bulk IN 端点，彻底消除 WinUSB 挂起 URB 吞掉真实响应帧的经典问题。
  - **禁无条件端点 halt 复位**：避免触发 ST-Link/V2 DATA0/DATA1 toggle 失步死锁。
  - 会话握手严格执行 `GET_CURRENT_MODE (0xF5)` -> 按需退出 DFU (`0xF3 0x07`) -> `ENTER_SWD (0xF2 0x30 0xA3)`；结束必发 `EXIT_DEBUG_MODE (0xF2 0x21)`。
  - 内置 TVCC 目标电压检查、`DBGMCU_IDCODE` `DEV_ID` 防呆（F407=`0x413` / F427=`0x419` / H723=`0x483`）、SRAM 合法区间越界硬拦截以及 **100% 字节级回读校验**。
- **纯 TS CMSIS-DAP WebHID 驱动（`webhid-cmsis-dap.ts`）**：
  - 仅依赖 WebHID `usagePage: 0xFF00`，在 Windows / macOS 免驱。
  - 通过标准 SWD `MEM-AP` 直接读写 ST 官方公开参考手册中的 Flash 控制器寄存器（STM32F4: **RM0090** `FLASH_KEYR`/`FLASH_CR`/`FLASH_SR`；STM32H7: **RM0468** `FLASH_KEYR1`/`FLASH_CR1`/`FLASH_SR1`/`FLASH_CCR1`），实现 **零第三方闭源 `.FLM` 二进制算法依赖**。

### 3.4 `PlotterSessionHub` 与双时基抗抖动 FFT 原理

- **多原生 Tab 主从同步 + 3 帧背压**：`PlotterSessionHub` 持有唯一的硬件传输与解析会话，向侧边栏和 6 个独立原生 Tab 扇出渲染快照；通过 **3 帧背压上限**防止后台 Tab 或高帧率波形阻塞 JS 主线程和 OOM。
- **零 `eval` RPN 计算引擎**：数学派生通道使用确定性逆波兰栈求值器，避免动态代码执行（符合严格 CSP，零 XSS / 注入风险）。
- **`Float64` 时间戳解缠绕与 6 点非均匀拉格朗日 `O(N)` 抗抖动 FFT**：
  - USB 批量传输与浏览器事件循环调度会引入毫秒级到达时间抖动（Jitter），直接对到达时间做等间距 FFT 会严重抬高底噪、淹没弱谐波。
  - 通过 `Float64` 单调解缠绕还原硬件 32 位微秒时间戳回绕，并在均匀重采样网格上采用 6 点非均匀拉格朗日插值（整体复杂度 `O(N)`），恢复等间隔高精度采样序列后再加窗做 FFT。
  - **大疆 C 板（`robomaster_board_c`）真机实测对比**：

| 时基来源 | 底噪实测值 | 改善幅度 |
| :--- | :---: | :---: |
| Browser Time（浏览器到达时间） | `-41.31 dB` | 基线 |
| **硬件微秒时间戳 + 6 点非均匀拉格朗日重采样** | **`-153.91 dB`** | **`112.59 dB` 底噪改善** |

### 3.5 同源直开架构、硬件授权桥接与 CSP 动态补丁

由 `tools/mambo-ide/scripts/build_gh_pages.mjs` 自动组装生成：

1. **无刷新首屏直开**：WASI `llvm-arm.wasm` 不依赖 `SharedArrayBuffer`，已移除易导致首屏二次 reload 与 Webview `ERR_BLOCKED_BY_RESPONSE` 的 `coi-serviceworker.js`；旧浏览器残留的旧版 SW 会在启动时自动注销。
2. **顶层硬件与目录授权桥接（`mambo-hw-bridge.js`）**：VS Code Web 的 Extension Host 运行在 Web Worker 中，无法直接调用需要顶层用户手势的 `navigator.usb.requestDevice()`、`navigator.hid` 与 `window.showDirectoryPicker()`。`mambo-hw-bridge.js` 通过 `BroadcastChannel('mambo-hw-bridge')` 在宿主页顶部弹出轻量点击授权栏完成授权，并透明代理 WebHID 64B 报文与 `FileSystemDirectoryHandle`（ST-Link 授权一次后 Worker 内 `navigator.usb.getDevices()` 即可零弹窗直连）。
3. **`pre/index.html` 同源补丁与 CSP `sha256` 动态重算**：对 `vscode-web` 内置的 `webview/browser/pre/index.html` 注入 `|| window.location.origin === parentOrigin` 放行严格同源托管（GitHub Pages / `localhost`），随后**动态计算内联 `<script>` 的 SHA-256 摘要并回写 `<meta>` CSP `script-src 'sha256-...'`**，保证对任意 `vscode-web` 版本均开箱即用。

### 3.6 100% GitHub Actions 零二进制可重现供应链

```mermaid
flowchart LR
  PUSH["push master / workflow_dispatch"] --> CHK["check-releases 探测 Release 资产"]
  CHK -->|"首次缺失 (冷启动)"| BOOT["release-wasm-sdk.yml (workflow_call)"]
  BOOT --> WASM["Build llvm-arm.wasm (wasi-sdk-29 + ccache)"]
  WASM --> SDK["矩阵并发导出 3 板卡 SDK (<25 MB/件)"]
  SDK --> REL["发布 wasm-toolchain-v1 与 web-sdk-latest"]
  REL --> PAGES["Build & Deploy GitHub Pages"]
  CHK -->|"资产已存在 (日常快路径 1~2 min)"| PAGES
  PAGES --> VER["verify_clean_provenance 硬门禁 + build_gh_pages.mjs"]
```

仓库源码绝不提交任何预编译二进制（`.wasm`、`.a`、`.o`、`.elf`、`.bin`、`.flm`、`.gz`、`.vsix`）或本机路径，全部资产由两条工作流从权威上游源码构建：

- **[`.github/workflows/release-wasm-sdk.yml`](../../.github/workflows/release-wasm-sdk.yml)**
  - `build-wasm-toolchain`：执行 `tools/mambo-ide/scripts/build_wasm_toolchain.sh`，基于官方 `WebAssembly/wasi-sdk`（`wasi-sdk-29`，严格校验 SHA-256）与锁定提交 `97196c8eeb1d495fa43bb8af2fb26af5ef5b89fb` 的 `YoWASP/llvm-project` 交叉编译 `llvm-arm.wasm.gz` 与 `clang-res-bundle.json.gz`，发布至 Release `wasm-toolchain-v1`。
  - `build-board-sdk`：按矩阵 `[robomaster_board_c, robomaster_board_a, dm_mc02]` 标准执行 `west init -l mambo && west update` 与 `west sdk install -t arm-zephyr-eabi`，调用 `tools/mambo-ide/scripts/export_board_sdk.mjs` 导出并发布三层 SDK 至 Release `web-sdk-latest`。
- **[`.github/workflows/deploy-web-ide.yml`](../../.github/workflows/deploy-web-ide.yml)**
  - **智能冷启动**：检测 `wasm-toolchain-v1` 与 `web-sdk-latest`，缺失时经 `workflow_call` 自动调用 `release-wasm-sdk.yml` 从零生成全部资产；下载资产时强制执行 `sha256sum -c SHA256SUMS.txt`。
  - **现场源码组装、VSIX 发布与硬门禁**：按锁定 `PLOTTER_REPO`（`CaptainKAZ/web-serial-plotter`）/ `PLOTTER_REF`（`0cf09307a255f4934ad40d53141f388166aa0f16`）现场构建 `serial-plotter-vscode`，现场构建 `mambo-vscode`，调用 `package_vsix.mjs` 打包并发布 `mambo-vscode.vsix`、`serial-plotter-vscode.vsix` 与 `SHA256SUMS.txt` 至 **`vscode-ext-latest` Release**；从微软官方更新 API 拉取锁定提交 `5333c1dd678257d8b3d71cbd683e0923ad2d3d0d` 的 `vscode-web` standalone，执行 `verify_clean_provenance.mjs` 硬门禁后调用 `build_gh_pages.mjs` 部署 GitHub Pages。
- **供应链洁净度硬门禁（`verify_clean_provenance.mjs`）**：强制检查单文件 `<= 1024 KB`（白名单仅保留历史 SVD/手册 PDF）、禁止二进制扩展名、扫描禁止本机路径与私有镜像 URL，并校验两条工作流的上游锁定字段。

---

## 4. 本地验证与构建命令

详情见 [`tools/mambo-ide/README.md`](../../tools/mambo-ide/README.md)：

```shell
# 供应链洁净度硬门禁
node tools/mambo-ide/scripts/verify_clean_provenance.mjs --repo .

# 基于已有 west 构建目录导出单板 SDK
node tools/mambo-ide/scripts/export_board_sdk.mjs \
  --workspace <west-workspace> \
  --build-dir <build-dir> \
  --board robomaster_board_c \
  --out .sdk-out/robomaster_board_c \
  --wasm <path-to-llvm-arm.wasm> \
  --clang-res <path-to-clang-res-bundle.json.gz>

# 组装同源静态站点
node tools/mambo-ide/scripts/build_gh_pages.mjs \
  --vscode-web-dir <vscode-web> \
  --mambo-ext-dir tools/mambo-ide/packages/vscode-ext \
  --plotter-ext-dir <serial-plotter-vscode> \
  --assets-dir <assets> \
  --repo-root . \
  --out-dir tools/mambo-ide/.pages-dist
```
