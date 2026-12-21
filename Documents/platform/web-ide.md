# Mambo Web IDE

> **首次上手推荐**：沿着「开箱 → 新建 App / 导入兵种仓 → 读底层与写代码 → 编译烧录 → 全栈调试 → 提 PR」完整旅程手把手演练，请先阅读 [Mambo Web IDE 零基础实战教程](web-ide-tutorial.md)。
> **给 AI Agent 直接读取的纯文本接入与排障指南**：[web-ide-ai-connect.txt](web-ide-ai-connect.txt)。

Mambo Web IDE 是基于官方 `vscode-web` standalone、纯静态 Wasm 工具链（Clang + LLD Unified `llvm-driver`）与双独立 VS Code Web 扩展构建的零安装浏览器端机器人研发环境：

- **`ttwards.mambo-vscode`**：`mambo-fs` 虚拟/本地混合文件系统、两级懒加载 Zephyr/HAL 只读树与 SDK Override 闭环、`web-tree-sitter` 7 大 C LSP 与 WASI `.clang-format`、三层透明 Board SDK 加载、Wasm 增量编译、WebUSB/WebHID 多探针原子烧录、浏览器原生 Web GDB 17.2 / CMSIS-SVD 调试、Google Perfetto / SEGGER SystemView 三模实时追踪、7 大原生嵌入式诊断工作台、无 COI 纯离线 PWA 壳、`Mambo West` 终端与 **35 工具** MCP 路由器。
- **`captainkaz.serial-plotter-vscode`**：ARES Plotter 原生多标签示波器，支持串口 AresPlot、SEGGER RTT、SWD 符号观测、RPN 虚拟数学轴与双时基抗抖动 FFT 分析。

<p align="center">
  <img src="../../assets/web-ide/workbench-overview.png" width="920" alt="Mambo Web IDE 实机工作台总览">
</p>

| 分区 | 对应组件 | 主要作用 |
| :-: | :--- | :--- |
| **左侧活动栏** | Explorer / Mambo / Plotter / Run & Debug | 快速切换文件浏览器（含 Zephyr/HAL 懒加载只读树与 `SDK`/`RO`/`OVR` 教学角标）、Mambo 快捷面板与 Live Watch、ARES Plotter 示波器、Web GDB / CMSIS-SVD 外设树与源代码管理 |
| **左侧侧边栏** | `mambo.sidebar` + `mambo.liveWatch` | 精简主区选择 `App` / `Board` / `Runner` / `SWD 频率` 及高频开关；折叠区集中承载「诊断分析与赛场工具」（10 个一键直达按钮）与「高级构建与硬件设置」；底部实时显示工作区/探针/离线 PWA/SDK 覆写徽章；下方紧接非停核 `Live Watch (SWD)` 实时变量表 |
| **主编辑区** | 标准 Zephyr 工作区 / 原生分析 Tab | 完整 C/DTS 代码编辑（含 Tree-sitter 7 大 LSP、`.clang-format` 格式化与 `Problems` 精准跳转），同屏承载 Build Analyzer、Pinout & DTS、Menuconfig、Hex Memory、Crash Inspector、Target Console、ARES Plotter 示波器与同源 Google Perfetto UI (`v60.0`) |
| **底部终端** | `Mambo West` 终端 | 交互式 POSIX 沙盒 + Wasm ARM `binutils` + 按需 Pyodide `python3`；覆盖 `west build/flash/debug/trace/analyze/pinout/menuconfig/console/probe/repro/format/override`，支持 `↑`/`↓` 命令历史与完整行内光标编辑 |

<p align="center">
  <img src="../../assets/web-ide/west-build-binutils.png" width="920" alt="west build 纯净编译与 readelf / xxd 实机截图">
</p>

---

## 1. 总体架构

```mermaid
flowchart TB
  subgraph Browser["浏览器同源静态运行时 (GitHub Pages / Cloudflare Pages + 纯离线 PWA 壳)"]
    PWA["sw-offline.js + manifest.webmanifest (零 COI 篡改离线壳)"]
    HWB["mambo-hw-bridge.js (顶层 Window ↔ Worker 授权 / 多探针 / URL / PWA 桥接)"]
    SHIM["webmcp-host-shim.js (navigator.modelContext)"]
    VSC["vscode-web standalone Workbench"]

    subgraph ExtMambo["扩展 1: ttwards.mambo-vscode"]
      FS["MamboFsProvider (mambo-fs / 本地目录 / Zephyr 两级只读树 & SDK Override)"]
      LSP["CSymbolIndexer (Tree-sitter 7 大 C LSP + WASI .clang-format)"]
      SIDEBAR["快捷面板 (mambo.sidebar) & Live Watch (mambo.liveWatch)"]
      TERM["MamboWestTerminal (just-bash 60+ 命令 + ARM binutils + 扩展 west 子命令)"]
      DIAGVIEWS["6 大原生诊断工作台 (Build Analyzer / Pinout / Menuconfig / Hex / Crash / Console)"]
      GDBEXT["Web GDB 17.2 DAP & CMSIS-SVD 外设视图"]
      PERFETTO["Perfetto Trace View (同源 Google Perfetto UI v60.0)"]
      ARB["HardwareArbiter (全局互斥锁 + Level 0/1/2 安全门禁)"]
      MCP["MamboMcpRouter (6 大域 35 工具)"]
    end

    subgraph ExtPlotter["扩展 2: captainkaz.serial-plotter-vscode"]
      HUB["PlotterSessionHub (主从同步 + 3 帧背压)"]
      TABS["侧边栏 + 6 个独立原生 Tab (默认开 3 窗: 波形/终端/3D姿态·6D位姿; 按需开 XY/XYZ/FFT)"]
      RPN["零 eval RPN 引擎 & 双时基抗抖动 FFT"]
    end

    subgraph Core["@mambo/core (纯 TS 跨平台引擎)"]
      WASI["WASI Preview 1 内存运行时 (llvm-arm.wasm / clang-format-cli.wasm)"]
      CACHE["ObjectCache (SHA-256 增量 .o + 资产持久化缓存)"]
      SDK["三层透明 Board SDK (标准 / -tracing 变体) & ZephyrTreeOverlay"]
      AST["CAstLspEngine (web-tree-sitter + tree-sitter-c) & 7 大诊断分析引擎"]
      GDBCORE["Web GDB 17.2 Wasm (JSPI) + CortexMRspServer + SVD"]
      TRACECORE["三模非停核追踪 (SWD / mambo-ring / SystemView) + .pftrace"]
      STLINK["WebUSB ST-Link & WebHID CMSIS-DAP (序列号多探针记忆 ProbeRegistry)"]
      REPRO["ReproBundle (.mambo-repro.json / ?repro= SHA-256 校验编解码)"]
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

  PWA -.-> VSC
  HWB <--> ExtMambo
  VSC --> ExtMambo
  VSC --> ExtPlotter
  SIDEBAR --> TERM
  SIDEBAR --> DIAGVIEWS
  TERM --> Core
  LSP --> AST
  DIAGVIEWS --> Core
  GDBEXT --> GDBCORE
  PERFETTO --> TRACECORE
  ARB <-->|"suspend / loadElf / resume"| HUB
  HUB --> TABS
  HUB --> RPN
  SHIM <--> WEBMCP
  MCP <--> WEBMCP
  MCP <--> VSCLM
  MCP <--> CLI
  MCP --> FS
  MCP --> LSP
  MCP --> ARB
  MCP --> TERM
  MCP --> DIAGVIEWS
  MCP --> PERFETTO
  MCP -->|"跨插件 API 代理"| HUB
  STLINK --> BOARDS
  HUB --> BOARDS
```

### 双插件硬件探针互斥仲裁时序

为彻底杜绝 RTT 示波器与固件烧录抢占同一个 USB 调试探针导致死锁或旧 ELF 符号地址漂移，所有烧录请求（`Build & Flash` / `West Flash` 按钮、`west flash` 与 MCP `mambo_west_flash`）均经由 `HardwareArbiter.flashAtomic()` 串行执行；**烧录前统一弹出与 Web GDB 同款的模态安全确认框**（要求确认已断开 24V 动力电或架空车轮，仅在已通过前置断电确认的 `Debug (F5)` 联动流程中免重复弹窗）：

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

- **GitHub Pages 静态入口**：`https://captainkaz.github.io/hajimi/`。
- **资产流式下载与基于 `assets-manifest.json` SHA-256 的浏览器持久化本地缓存**：首次执行 `west build`（或拉起 Web GDB / SVD）时，浏览器按需从同源静态资产流式拉取 Wasm 工具链（`llvm-arm.wasm.gz` ~20 MB + `clang-res-bundle.json.gz` ~1 MB）、当前板卡三层 SDK 包（合计 ~13 MB，单文件严格 `< 25 MB`）及 GDB / SVD 资源，并在终端实时显示下载进度；加载器（`gzip-loader.ts`）依据站点 `assets/assets-manifest.json` 中的 `fileHashes` SHA-256 摘要，以带哈希键的方式写入浏览器持久化本地缓存（**Cache API `mambo-assets-v1` 优先，异常或不可用时自动回退 IndexedDB `mambo-assets-cache-v1`**）。同哈希资源跨会话/刷新零网络直出（命中仍执行魔数硬校验）；新版本发布后自动按新 SHA-256 回源拉取并顺手淘汰同 URL 的旧哈希条目防止磁盘膨胀；也可随时在侧边栏折叠区点击 **「清理本地工具链缓存」** 一键清空。
- 完全同源静态托管，零后端编译服务器依赖；同时兼容 GitHub Pages 子路径与 Cloudflare Pages 根路径部署（单静态资产 `< 25 MB`）。
- 支持通过 URL 查询参数直达特定工程与板卡（对应扩展层 `DeepLinkParams`）：

| 参数 | 说明 | 示例 |
| :--- | :--- | :--- |
| `board` | 目标板卡（`robomaster_board_c` / `robomaster_board_a` / `dm_mc02`） | `?board=dm_mc02` |
| `app` | 默认打开并编译的应用目录 | `?app=samples/motor/dm_demo` |
| `repo` | 上游仓库引用 | `?repo=ttwards/Mambo` |
| `ref` / `pr` | 分支、提交或 PR 编号 | `?ref=master` |
| `repro` | 一键可复现现场短链（gzip + base64url，打开后经 SHA-256 校验与 Diff 确认还原） | `?repro=gz1...` |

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

- **快捷操作面板（`mambo.sidebar`）与 `Live Watch (SWD)`（`mambo.liveWatch`）**：`Mambo IDE` 侧边栏容器包含主控制面板 `mambo.sidebar`（分为**精简主区**、默认折叠的 **「诊断分析与赛场工具」**、默认折叠的 **「高级构建与硬件设置」** 以及底部状态徽章）和紧随其下的非停核实时变量监视表 `Live Watch (SWD)`：
  - **精简主区**：提供 `App`（应用目录）、`Board`（目标板卡）、**`Runner` 与 `SWD 频率` 双列布局**（`Runner` 支持 `stlink` / `cmsis-dap`，切换 `dm_mc02` 自动联动 `cmsis-dap`；`SWD 频率` 支持 `Auto (1.8M/4M)` / `4 MHz` / `1.8 MHz (稳健)` / `950 kHz` / `480 kHz` / `240 kHz` / `125 kHz`，统一作用于烧录、Web GDB 调试、Perfetto 追踪与 Fault 诊断）、4 个高频开关（`--pristine`、`--debug`、`-v`、`Tracing (SystemView SDK)`）以及 12 个核心一键按钮（`Build & Flash`、`West Build`、`West Flash`、`Debug (F5)`、**`Perfetto Trace`**、`RTT Plotter`、`Fault 诊断`、`Pre-commit`、`Commit & PR`、`构建检视 (Dry-Run)`、`导入外部仓库`、`打开本地文件夹`）。
    - **`--pristine`（简写 `-p`，纯净重编）**：清理上一次增量编译缓存后从头编译。仅改 `.c` / `.h` 业务代码时不勾选（走增量 `.o` 缓存最快）；修改 `prj.conf` / `.overlay` / `CMakeLists.txt` 或切换板卡时勾选。勾选 `--pristine` 仅清空应用与覆写增量缓存（`ObjectCache.clearIncremental()`），**保留只读板卡 SDK 预热基线（`prewarm:*`）**，纯净重编约 0.5~1 秒即可完成。
    - **`--debug`（调试优化级别）**：默认构建已对用户源码附带 `-g`（零 Flash 增量）；勾选 `--debug`（或执行 `west build --debug`）会将用户源码优化等级切换为 `-Og -g`，避免变量被优化折叠（`<optimized out>`），提供精准单步体验。
    - **`-v`（详细模式）**：打印每个编译单元（`[CACHE HIT]` / `[WASI CLANG]`）及链接步骤的完整命令行。
    - **`Tracing (SystemView SDK)`**：勾选后（或执行 `west build --tracing`）优先链接预编译的 `<board>-tracing` Board SDK（内置 `CONFIG_SEGGER_SYSTEMVIEW=y`），用于 Mode C SystemView RTT 纳秒级中断与任务调度追踪，并与标准 SDK 缓存隔离。
  - **折叠区「诊断分析与赛场工具」（10 个一键直达按钮）**：
    - `Build Analyzer`（固件 Flash/SRAM 分区与 Treemap 体积分析）、`Pinout & DTS`（板卡引脚复用与 DMA 冲突检视）、`Menuconfig`（浏览器可视化 Kconfig 编辑与热重生成）、`Hex Memory`（十六进制实时内存查看与安全编辑）、`Crash Inspector`（HardFault 异常栈帧还原与 Backtrace）、`Target Console`（目标板彩色日志与 Zephyr Shell 控制台）、`多探针切换`（多台 ST-Link / CMSIS-DAP 序列号别名管理与绑定）、`分享现场包`（导出 `.mambo-repro.json` 或 `?repro=` 短链）、`导入现场包`（SHA-256 校验与 Diff 确认还原）、`离线 PWA 预缓存`（一键下载工具链与 SDK 供无网赛场使用）。
  - **折叠区「高级构建与硬件设置」**：
    - **优化等级**：支持 `默认 (SDK)` / `-Og (调试友好)` / `-O0 (零优化)` / `-O2 (速度优先)` / `-Os (体积优先)`，覆写用户与覆写源码的编译器优化等级，并自动将 `optLevel` 纳入 SHA-256 配置指纹隔离增量 `.o` 缓存。
    - **`--opt-all`（连同底层 Zephyr/HAL/驱动一并重编）**：在优化等级非默认时可勾选；启用后跳过 Tier-3 预热基线，将 Tier-2 全部 Zephyr / HAL / Mambo 底层源码与用户代码统一按指定优化等级全源码重编并持久化缓存到浏览器 IndexedDB（首次约 1.5~2.5 分钟，后续修改应用代码仍保持秒级增量构建）。
    - **烧录控制**：`100% 回读校验 (--verify)`（关闭时附加 `--no-verify`）与 `烧录后自动复位 (--reset)`（关闭时保持停核并附加 `--no-reset`）。
    - **配置扩展与安全**：`Extra Overlay (.overlay)`、`Extra Conf (.conf)` 与 `Agent 硬件控制授权`（`prompt` / `session_trust`）。
    - **维护按钮**：**「释放 USB 探针」**（停止调试/追踪并立即关闭所有打开的 WebUSB/WebHID 探针句柄）、**「清理本地工具链缓存」**（清空 Cache API / IndexedDB 中持久化的 Wasm 工具链、SDK 与 GDB 资源）以及 **「导出 SDK 覆写补丁」**（导出针对上游 `zephyr/` / `modules/` 源码的独立 unified diff `.patch`，绝不混入主仓 PR）。
  - **底部实时状态徽章**：实时展示工作区模式与脏文件数（`Workspace: <模式> | Dirty: <数量>`）以及 **`探针: <活跃探针别名或自动> | 离线 PWA: <在线/已就绪>`**；当存在已解锁的上游 SDK 覆写文件时，自动在右侧亮显橙色 **`| SDK 覆写: <数量>`** 提示，提醒当前构建包含本地 SDK 覆写。
- **实时编译报错与 `Problems` 面板精确跳转**：`west build` 编译期间会实时流式回显 Clang 与 LLD 报错，经 `parseCompilerDiagnostics()` 自动剥离 ANSI 颜色码，完整保留紧随其后的 `note:` 宏展开链/候选声明以及 `ld.lld` 链接错误与 `>>> referenced by ... (file:line)` 引用位置，并同步写入 VS Code `Problems` 面板（`mambo-west-build` / `mambo-lld`），点击直接跳转到对应源码精确行号与列号。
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
   - `west build [-b <board>] [-p|--pristine] [--debug|-g] [--opt <default|Og|O0|O2|Os> | -O0|-Og|-O2|-Os] [--opt-all|--no-opt-all] [--tracing|--no-tracing] [-v|--verbose] [--dry-run|-n] [--extra-dtc-overlay <file>] [--extra-conf <file>] [app]`
     - `--debug`（`-g`）将用户源码优化切换为 `-Og -g`；`--opt` / `-O0|-Og|-O2|-Os` 显式覆盖优化等级；`--opt-all` 连同 Tier-2 Zephyr/HAL/驱动全源码重编并写入本地 IndexedDB 缓存；`--tracing` 切换链接预编译 `-tracing` SystemView Board SDK（`--no-tracing` 显式回切标准 SDK）；
     - `-v` 逐条回显 `[CACHE HIT]` / `[WASI CLANG]`、`ld.lld`、`llvm-objcopy`、`llvm-size` 完整命令行；
     - `--dry-run` 秒级干跑展开 CMake 递归源文件、宏定义、SDK 覆写清单与计划链接命令；
     - 每次构建自动落盘 `build/compile_commands.json`、`build/zephyr/zephyr.{elf,bin,map,.config,dts}`、`build/zephyr/linker.cleaned.cmd`、`build/build.log` 与 `build/west-trace.json`，同时实时回显 Clang/LLD 报错并写入 `Problems` 面板。
   - `west debug`（拉起同源内联 `mambo-gdb` Web GDB 硬件调试会话）
   - `west trace [--mode swd|ring|sysview] [--duration <3|3s|3000ms>] [--app <app>] [--watch <sym1,sym2>] [app]`
     - 自动打开 `Mambo: Perfetto Trace Viewer` 面板并执行三模非停核采集（`swd` -> `swd-kernel`，`ring` -> `mambo-ring`，`sysview` -> `sysview-rtt`）；`--duration` 支持 `0.1s` ~ `300s`（如 `3`、`3s`、`5000ms`）；`--watch` 可同轴采集逗号分隔的 ELF 符号（支持 `:f32` / `:i32` / `:u32` / `:i16` / `:u16` 类型后缀）；若未指定 `--app` 且侧边栏未选定有效应用，则仅打开面板等待手动选择。
   - `west inspect [--json] <build|cmake|kconfig|dts|linker|sdk|python|env>`（透明检视构建图谱、CMake 展开详情、链接映射表、三层 SDK 元信息与 `/sdk/python/` 脚本清单）
   - `west which <subcommand>`（定位上游 `west` / `zephyr/scripts/west_commands/` 或自定义 `west-commands.yml` 对应的 Python 源码文件，直接执行 `code <path>` 阅读）
   - `west topdir` / `west list` / `west config` / `west status`（标准 West 工作区与多仓状态检视）
   - `west new [app] [--repo <name>] [--public|--private|--local]`（一键生成带 SPDX 头与 `west.yml` 的标准 Mambo App，并可选直调 GitHub API 自动新建独立仓库与推送初始模板）
   - `west import <owner/repo|url> [--ref <ref>] [--into <dir>]` / `west update [--project <name>]`（零后端导入公开/私有独立兵种仓或驱动模块仓，自动比对 `west.yml` 与预编译 SDK 版本）
   - `west flash [-b|--board <board>] [-r|--runner <stlink|cmsis-dap>] [--speed|--freq <4M|1.8M|950k|480k|240k|125k|auto>] [--verify|--no-verify] [--reset|--no-reset]`
   - `west rtt`（通知 `serial-plotter-vscode` 打开 RTT 会话）
   - `west fault-dump [-r|--runner <stlink|cmsis-dap>] [--speed|--freq <4M|1.8M|950k|480k|auto>]`（读取并解码 Cortex-M `CFSR`/`HFSR`/`MMFAR`/`BFAR`）
   - `west analyze`（打开构建内存分析器 `Build Analyzer`，可视化查看 Flash/RAM 分区、Squarified Treemap、增量差值与栈风险）
   - `west pinout`（打开板卡引脚复用与 DeviceTree 冲突检视器，查看外设卡片与 DMA Stream/通道分配）
   - `west menuconfig`（打开浏览器端可视化 Kconfig Menuconfig 编辑器，支持原地更新 `prj.conf` 与热重生成）
   - `west console`（打开目标板 ANSI 彩色日志与 Zephyr Shell 交互控制台，自动与 `ARES: Stream Terminal` 零抢占协同）
   - `west probe [list|select <id|serial>|alias <id|serial> <name>|info]`（枚举已授权/已记忆的多台 ST-Link 与 CMSIS-DAP 探针、按序列号或别名切换活跃探针、设置持久化别名）
   - `west repro [export|import <file>|share|inspect <file>]`（导出、校验或还原一键可复现现场分享包 `.mambo-repro.json` 及 `?repro=...` 短链）
   - `west format [path/to/file.c]`（使用仓库 `.clang-format` 与 WASI `clang-format` 格式化指定文件或当前活动编辑器中的 C/C++ 源码）
   - `west override [list|unlock <path>|revert <path>|diff|export-patch]`（查看、解锁覆写、还原上游 `zephyr/` / `modules/` 文件，或导出独立 `.patch` 补丁）
   - `pre-commit run [--all-files]`（SPDX 头、LF 换行、行尾空白检查）
   - `git <status|diff|add|commit|log>`、`gh <auth|pr>`（按最长 `mountPrefix` 自动路由并剥离前缀；网页端通过一键预填 PAT 向导存入 `SecretStorage`，桌面端优先复用 VS Code 原生 GitHub OAuth，零后端直调 GitHub REST API 执行 Fork -> Tree -> Commit -> Ref -> PR）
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

<p align="center">
  <img src="../../assets/web-ide/web-gdb-rtos-threads.png" width="920" alt="Web GDB Zephyr RTOS 多线程视图、真实栈水位与休眠线程调用栈展开实拍">
</p>

- **启动方式（任选其一）**：
  1. 在 `Mambo Control` 快捷面板勾选 `--debug` 并点击 **`Debug (F5)`**；
  2. 在 `Run and Debug` 侧边栏直接点击蓝色 **`Run and Debug`** 按钮（或按 `F5`），在弹窗中显式选择目标 App；
  3. 在 `Mambo West` 终端执行 `west debug`。
- **核心硬件调试能力（对标 `cortex-debug`，零 OpenOCD / 零本地工具链）**：
  - **真机硬件断点与观察点**：纯 TypeScript `CortexMRspServer` 直接驱动 Cortex-M4/M7 的 `DHCSR`/`DEMCR`/`FPB v1&v2`/`DWT`，支持源码断点、条件/命中次数断点、函数断点、DWT 硬件数据观察点（Watchpoints）与屏蔽中断单步（`C_MASKINTS`）。
  - **Zephyr RTOS 多线程视图（类似 OpenOCD `-rtos Zephyr`）**：`CortexMRspServer` 自动借助 ELF `_kernel` 符号与 SDK `offsets.h`/`.config` 枚举全部 Zephyr 线程链表，通过标准 `qXfer:threads:read` / `qThreadExtraInfo` 在 VS Code 原生 `CALL STACK` 面板中完整展示每个线程的名称、状态（`RUNNING`/`READY`/`PENDING`/`SLEEPING`/`SUSPENDED`）、优先级与栈使用率；点击任意休眠或就绪线程时，自动从 `k_thread.callee_saved` 与 `psp` 硬件异常栈帧（含 FPU 扩展栈帧与 `xPSR` 8 字节对齐修正）还原其全部 17 个核心寄存器，直接展开该线程的 C 调用栈与局部变量（非当前线程自动开启寄存器写保护，防误改 CPU 硬件状态）；在 `Debug Console` 中还可执行 `monitor threads` 打印完整线程表。
  - **完整 VS Code 原生视图**：调用栈（Call Stack）、局部变量与复杂 C 结构体无限展开、Watch/Hover（内置 C `EvaluatableExpressionProvider`，鼠标浮在 `motors[i]->pid.out` 等结构体成员或数组下标链上可直接求值并递归展开）、`Registers` 核心寄存器视图、`Debug Console`（支持 `info reg`、`monitor threads`、`monitor reset halt`、`monitor fault`）、**Disassembly View**（Thumb 指令反汇编与指令级单步）以及内存读写。
  - **Zephyr 内核只读源码自动按需加载**：暂停在预编译静态库中的 Zephyr 内核/中断（如 `sys_clock_isr` / `cortex_m_systick.c`）时，自动依据 `west.yml` 锁定 commit 按需拉取只读源码、自动打开定位当前执行行并启用完整 C 语法高亮（离线时优雅提示切换反汇编）。
  - **机器人物理安全防护**：启动前强制弹出 Level 2 断动力电确认门禁；停核期间自动配置 STM32 `DBGMCU` 冻结 TIM/WWDG/IWDG 防止 PWM 锁死飞车；自动暂停并隔离 ARES Plotter RTT 探针，退出时通过状态栏实时反馈 USB 释放状态。
- **CMSIS-SVD 外设寄存器树（`Run and Debug -> Mambo: Peripherals (SVD)`）**：
  - 自动优先扫描工作区 `boards/**/<board>/**/*.svd`（支持自定义新板卡零配置适配），未命中则按需加载同源 `.svd.gz`（`STM32F407` / `STM32F427` / `STM32H723`）；
  - **未调试态**：作为离线芯片参考手册显示外设地址、寄存器偏移与位域说明（全部值显示 `—`，绝不偷占 USB）；
  - **调试暂停态**：展开外设自动合并连续块读避免 BusFault，完整解码位域枚举与单步变化高亮（`●` + `was 0x...`），支持搜索过滤、置顶、HEX/BIN/DEC 切换与受安全门禁保护的位域写回；退出调试瞬间自动清空全部过期缓存值。

### 2.8 Google Perfetto 与 SEGGER SystemView 实时追踪（三模采集）

Mambo Web IDE 内置同源静态托管的官方 **Google Perfetto UI (`v60.0`)**（`<site-root>/perfetto/index.html`，桌面或离线不可用时自动回退至 `https://ui.perfetto.dev`）与纯 TypeScript 零依赖 `.pftrace` 编码器（`perfetto-encoder.ts`）和 SEGGER SystemView 流解码器（`sysview-decoder.ts`）。点击侧边栏 **`Perfetto Trace`** 按钮或在终端执行 `west trace` 即可打开原生 `Mambo: Perfetto Trace Viewer` 视图。

三种模式全程仅通过 SWD `AHB-AP` 非停核读写内存（**绝不 halt CPU**，不打断控制环路），并由 `HardwareArbiter` 自动暂停/恢复 ARES Plotter 探针避免冲突：

| 模式 | 对应标识 / 命令 | 固件改动 | 时间精度与原理 | 核心观测内容 | 适用场景与边界 |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **Mode A：零改动 SWD 剖析** | `swd-kernel`<br>`west trace --mode swd` | **零改动**（标准固件 + `zephyr.elf`） | 主机 ~200+ Hz 轮询（物理采样间隔约 **4~5 ms**） | Zephyr 线程切换与 CPU%、0xAA 线程栈水位（≥80% 标红告警）、`SCB->ICSR` 活跃中断、`DWT_PCSR` PC 热点、同轴 Watch 符号 | 适合稳态 CPU 负载、线程栈水位摸底、热点函数定位与变量联动；**受限于 4~5 ms 轮询周期，无法看清几十微秒级硬件中断与唤醒因果** |
| **Mode B：纳秒级硬件埋点** | `mambo-ring`<br>`west trace --mode ring` | 引入单头文件 `#include <ares/trace/mambo_trace.h>` | MCU 内部读 `DWT->CYCCNT`（168 MHz 下约 **6 ns** 精度）写入 SRAM 环形缓冲 | 函数/算法段嵌套火焰图（自动区分线程与 `SCB->ICSR` 中断轨道）、Instant 标记、自定义 `i32`/`f32` 数值 Counter 波形 | 适合精确测量 PID/ESKF/SPI/CAN 关键代码段微秒/纳秒级耗时、算法抖动与阶段流水线，无需重编 Board SDK |
| **Mode C：SEGGER SystemView RTT** | `sysview-rtt`<br>`west trace --mode sysview` | 勾选 `Tracing (SystemView SDK)` 或 `west build --tracing` | MCU 内部 `DWT->CYCCNT` 事件驱动（**~6 ns** 精度）经 RTT 上行流无遗漏搬运 | 全量 RTOS 调度切换、**每次微秒级硬件中断（EXTI/SPI/DMA/CAN/SysTick）**、`_sw_isr_table` 真实驱动函数名、**Perfetto 原生 `Flow` 唤醒因果箭头与微秒级调度延迟** | **看清微秒级硬件中断、中断抢占嵌套与「硬件中断 → 线程 / 线程 → 线程」完整唤醒因果链的首选模式**；同时支持导入离线 `.SVDat` 文件 |

#### Mode A：`swd-kernel`（零改动固件实时剖析）

无需改动业务代码，只需先执行一次常规 `west build` 获取 `zephyr.elf`：
- 运行时通过 `_kernel` 符号与 `offsets.h`/`.config` 自动自校准 `_kernel.threads` 链表偏移，周期扫描 `0xAA` 栈填充区计算各线程真实峰值栈水位（诊断抽屉中 ≥80% 自动标红警示）；
- 自动使能 `DEMCR.TRCENA` 与 `DWT_CTRL.PCSAMPLEENA`，采样 `DWT_PCSR` 并在 ELF 符号表中反解热点函数 Top 排行；
- 支持在面板「监视」输入框或 `--watch g_imu_hz,g_eskf_roll:f32` 中附加全局符号，与线程轨道同轴绘出。

<p align="center">
  <img src="../../assets/web-ide/perfetto-mode-a-swd-live.png" width="920" alt="Mode A 零改动 SWD 暗色 Perfetto 实时追踪实拍">
</p>

#### Mode B：`mambo-ring`（`include/ares/trace/mambo_trace.h` 单头文件纳秒埋点）

[`include/ares/trace/mambo_trace.h`](../../include/ares/trace/mambo_trace.h) 是纯 C99/C11/C++17 零外部依赖单头文件（仅依赖 `<stdint.h>` / `<stddef.h>`，无需 CMSIS，多翻译单元可直接 `#include`），通过 `__mambo_trace_ring`（魔数 `0x4D425452` `'MBTR'`）将 `DWT->CYCCNT` 事件写入 SRAM 环形缓冲，主机通过 SWD 非停核搬运并还原为 64 位单调纳秒时间轴（定义 `MAMBO_TRACE_DISABLE` 即可零开销编译期关闭）。

对外提供完整埋点宏：`MAMBO_TRACE_INIT(cpu_hz)`、`MAMBO_TRACE_SCOPE(name)`（GCC/Clang `cleanup` 属性自动成对闭合）、`MAMBO_TRACE_BEGIN(name)`、`MAMBO_TRACE_END(name)`、`MAMBO_TRACE_INSTANT(name)`、`MAMBO_TRACE_COUNTER(name, val_i32)`（内联函数 `mambo_trace_counter_i32`）、`MAMBO_TRACE_COUNTER_F(name, val_f32)`（内联函数 `mambo_trace_counter_f32`）。

最小可复制示例：

```c
#include <ares/trace/mambo_trace.h>

void control_init(void)
{
	/* STM32F407 C 板主频 168 MHz；按实际板卡主频传入即可 */
	MAMBO_TRACE_INIT(CONFIG_SYS_CLOCK_HW_CYCLES_PER_SEC);
}

void control_loop_step(float iq_ref, int32_t err_cnt)
{
	MAMBO_TRACE_SCOPE("control_step"); /* 离开作用域自动写入 END */

	MAMBO_TRACE_BEGIN("imu_read");
	/* ... 读取陀螺仪 / 解算姿态 ... */
	MAMBO_TRACE_END("imu_read");

	MAMBO_TRACE_INSTANT("can_tx_kick");
	MAMBO_TRACE_COUNTER_F("iq_ref_A", iq_ref);
	MAMBO_TRACE_COUNTER("can_err_cnt", err_cnt);
}
```

<p align="center">
  <img src="../../assets/web-ide/perfetto-mode-b-mambo-trace.png" width="920" alt="Mode B mambo_trace.h 纳秒火焰图与计数器实拍">
</p>

#### Mode C：`sysview-rtt`（SEGGER SystemView RTT + `-tracing` SDK + 因果唤醒链）

1. **一键切换 SystemView 固件**：在侧边栏勾选 **`Tracing (SystemView SDK)`**（或执行 `west build --tracing`）并烧录，编译管线自动加载预编译的 `<board>-tracing` Board SDK（内置 `tools/mambo-ide/configs/tracing.conf`，开启 `CONFIG_SEGGER_SYSTEMVIEW=y` 与 4 KB RTT 上行缓冲），无需手写任何追踪初始化代码。
2. **RTT Down 通道自动主机握手**：采集启动时自动定位 `_SEGGER_RTT` 上/下行通道，向 RTT Down 通道写入 `STOP -> START -> GET_SYSDESC -> GET_TASKLIST` 命令序列（停止时发送 `STOP`），确保无论固件是否开机自启均完整获取精确主频、系统描述与全部线程名称/优先级。
3. **Zephyr `_sw_isr_table` 驱动 ISR 自动反解**：无需为不同芯片维护硬编码中断向量表，采集收尾时自动从目标板读取 Zephyr `_sw_isr_table` 中的 ISR 函数指针，并结合 `zephyr.elf` 符号表反解出真实驱动处理函数名（如 `IRQ#... (stm32_can_isr)` / `spi_stm32_isr` / `dma_stm32_isr`），跨 STM32F4/H7 通用。
4. **Perfetto 原生 `Flow` 唤醒因果箭头与延迟分析**：解码器（`sysview-decoder.ts`）将 SystemView `TASK_START_READY` / `TASK_START_EXEC` 映射为 Perfetto 原生 `TrackEvent.flow_ids` / `terminating_flow_ids` 连线与 `FtraceEvent.sched_waking` 事件，并在被唤醒线程切片上自动写入 **`woken_by`**、**`waker_kind`**（`irq` / `timer` / `task`）、**`wakeup_latency_us`** 与 **`woken_tasks`** 调试注解——点击任意线程切片即可沿着橙色 Flow 箭头一眼看清「是哪个硬件中断或线程唤醒了它、从就绪到真正上核延迟了多少微秒」。

<p align="center">
  <img src="../../assets/web-ide/perfetto-mode-c-sysview-flow.png" width="920" alt="Mode C SystemView RTT 硬件中断到线程 Flow 唤醒因果链实拍">
</p>

#### ARES Plotter CSV 波形叠加、原生主题跟随与离线文件互通

- **ARES Plotter CSV 波形无损叠加**：点击工具栏 **「叠加 Plotter CSV」** 或直接将 ARES Plotter 导出的 `.csv` / `.txt` 文件拖入 Perfetto 视图，经 `parsePlotterCsvToCounters()` 自动识别分隔符与时间单位并调用 `mergePlotterCountersIntoTrace()`，利用 Protobuf `repeated TracePacket` Wire 可拼接特性将电机电流、转速、姿态曲线以独立 `ARES Plotter` Counter Tracks 无损叠加到同一时间轴上，与 RTOS 调度火焰图同屏对照。
- **同源 Perfetto UI 原生暗/亮色主题跟随**：`build_gh_pages.mjs` 在同源 `/perfetto/` 中注入 `mambo-theme-bridge.js`，通过 `MutationObserver` 实时监听 VS Code 主题类变化并同步写入 Perfetto 原生 `perfettoSettings.theme`；切换暗/亮色时自动重载 iframe 并重新握手注入当前轨迹，不丢失已录波形。
- **`.pftrace` / `.SVDat` 双向互通**：点击 **「导出 .pftrace」** 可下载标准 Perfetto 轨迹（兼容官方 `ui.perfetto.dev`）；点击 **「导入 .pftrace / .SVDat」** 或直接拖放文件即可离线打开 `.pftrace` 或由 J-Link/Ozone 录制的 SEGGER SystemView `.SVDat` 文件。

### 2.9 Zephyr/HAL 完整懒加载树、Tree-sitter 7 大 C LSP、SDK 一键覆写与 `.clang-format` 格式化

<p align="center">
  <img src="../../assets/web-ide/zephyr-tree-lsp-override.png" width="920" alt="Zephyr/HAL 两级只读懒加载树、Tree-sitter 7 大 C LSP 跳转与 SDK 一键覆写实拍">
</p>

#### 两级只读 Zephyr/HAL 懒加载树与教学角标

为了让新老队员在浏览器内无需完整克隆数 GB Zephyr 仓库即可畅读内核、STM32 HAL 与生成头文件，`MamboFsProvider` 集成了 `ZephyrTreeOverlay` 两级只读覆盖层：

- **一级树（离线秒开）**：加载板卡 Tier-2 `sdk-sources.json.gz` 后，自动将实际参编的 Zephyr / HAL 源码、头文件与生成配置归一化挂载到工作区顶层 **`zephyr/`**、**`modules/`** 与 **`sdk/generated/`**（含 `autoconf.h`、`devicetree_generated.h`、`zephyr.dts`、`.config` 等），纯离线零等待秒开。
- **二级树（完整上游懒拉取缓存）**：依据仓库 `west.yml` 锁定的精确 Zephyr commit，按需经 GitHub Git Trees API 补齐完整上游目录树并将目录结构与已打开文件持久化至浏览器 IndexedDB **`mambo-zephyr-tree-v1`**；无网络或 IndexedDB 受限时静默降级为纯一级树，绝不阻塞编码与编译。
- **三态教学角标**：资源管理器自动为覆盖层文件附加直观 2 字符合规角标（悬浮提示展示完整说明），一眼区分文件来源与参编状态：
  - **`SD`（Tooltip `[SDK]`）**：实际参与当前板卡编译的 Tier-2 源码/头文件与生成配置；
  - **`RO`（Tooltip `[RO]`）**：来自上游完整 Zephyr 树的按需只读参考文件；
  - **`OV`（Tooltip `[OVR]`）**：已由用户显式解锁覆写的上游文件（侧边栏底部同时亮显橙色 `| SDK 覆写: N` 徽章）。
- **Web GDB 源码路径统一收口**：Web GDB 暂停在内核或 HAL 源码（如 `zephyr/drivers/timer/cortex_m_systick.c`）时，自动剥离 CI/容器构建路径前缀并统一映射到 `mambo-fs:/zephyr/...` 与 `mambo-fs:/modules/...`，与资源管理器和 LSP 共用同一路径体系，避免重复打开只读副本。

#### `web-tree-sitter` + `compile_commands.json` 驱动的 7 大标准 C LSP

`CAstLspEngine`（`packages/core/src/c-ast-lsp.ts`）加载同源锁定的 **`web-tree-sitter` (`v0.27.3`)** + **`tree-sitter-c` (`v0.24.2`)** Wasm AST 解析器（离线不可用时自动无缝降级为零依赖确定性词法/语法引擎），并结合 `west build` 落盘的 `build/compile_commands.json`（真实 `-I` / `-isystem` / `-D` / `-U` 与 `compiledSourceSet`），提供完整的 VS Code 7 大标准 C/Zephyr 语言服务及条件编译感知：

1. **Go to Definition / Declaration / Implementation（`F12` / `Ctrl+Click`）**：
   - `#include <...>` / `#include "..."` 按当前编译单元真实 `-I` / `-isystem` 搜索链直达 `zephyr/`、`modules/` 与 `include/`；
   - `CONFIG_*` 宏直跳 `build/zephyr/.config` 与 `autoconf.h` 定义行；
   - `DT_NODELABEL(...)` / `DT_ALIAS(...)` 直跳展平后的 `build/zephyr/zephyr.dts` 节点定义；
   - 同名常规符号优先排序当前板卡实际参编源码（`compiledSourceSet`），避免误跳未启用的驱动分支。
2. **Doxygen 富文本 Hover**：悬停展示多行完整函数/结构体/宏签名、清洗后的 Doxygen 注释、`[Mambo]` / `[Zephyr 内核]` / `[STM32 HAL]` / `[Board SDK 生成]` 来源层角标，以及 `CONFIG_*` 当前启用状态与取值。
3. **上下文感知 Completion**：支持 `#include` 头文件路径补全、`CONFIG_*` / `DT_*` 宏补全、结构体 `.` / `->` 递归成员字段补全以及跨层全局前缀符号补全。
4. **Signature Help**：自动识别外层函数/宏调用、高亮当前形参（`activeParameter` 逗号计数）并显示参数说明。
5. **Document Symbols（Outline 大纲）**：提取函数、宏及嵌套结构体/枚举/成员的大纲树与精确起止行。
6. **Workspace Symbols（`Ctrl+T`）**：跨 Mambo 工作区与 Zephyr/HAL 覆盖层的全局快速模糊符号检索。
7. **Find References（`Shift+F12`）**：自动跳过注释与字符串字面量，精准定位跨文件全部标识符引用。

#### SDK 一键覆写（SDK Override）与主仓 PR 隔离闭环

面对「想临时改一行 Zephyr 驱动或 HAL 源码验证硬件问题，又不想本地重搭完整 West 环境或弄脏 Mambo 主仓 PR」的高频场景，Web IDE 提供受控的 SDK Override 闭环：

1. **默认只读保护**：`zephyr/`、`modules/` 与 `sdk/generated/` 默认不可直接修改、删除或重命名，防误触。
2. **一键解锁覆写**：在资源管理器右键目标文件、点击编辑器右上角解锁图标，或在终端执行 `west override unlock <zephyr/...|modules/...>`，角标立即切为 **`OVR`** 并开放编辑。
3. **秒级局部增量重编**：执行 `west build` 时，修改后的文件经 `getSdkOverridesMap()`（兼容原始路径与带前缀路径双键）注入 `compiler-pipeline.ts`，仅重编译该单个覆写单元并重新链接，1~2 秒即可烧录验证。
4. **一键还原与独立补丁导出**：验证完毕后可执行 `west override revert <path>`（或点击右上角还原按钮）一键恢复上游原版；如需保留上游改动，可点击侧边栏折叠区 **「导出 SDK 覆写补丁」** 或运行 `west override export-patch` 导出独立的标准 unified diff `.patch`。
5. **绝不污染 Mambo 主仓 PR**：`MamboFsProvider` 将整个上游覆盖层（`zephyr/`、`modules/`、`sdk/`）严格排除在 `git status`、`Dirty` 计数与 `gh pr create` 变更集之外，确保提交给 Mambo 主仓的 PR 始终纯净。

#### `@wasm-fmt/clang-format` 仓库规则一键格式化

内置官方 **`@wasm-fmt/clang-format` (`v23.1.7`)** 纯 WASI Preview 1 模块（复用 `WasiLlvmApp` 零 Node 依赖内存运行时），自动读取仓库根目录 `.clang-format` 规则执行 `clang-format -style=file`：

- 在任意 `.c` / `.h` 编辑器中按 **`Shift+Alt+F`**（`Format Document`）、调用命令面板 **`Mambo: 使用仓库 .clang-format 格式化 C/C++`**，或在终端执行 **`west format [path/to/file.c]`** 即可一键对齐仓库代码规范；
- 若离线状态下 `clang-format-cli.wasm.gz` 尚未加载，自动启用确定性 C 排版兜底引擎（解析 `.clang-format` 中的 `UseTab` / `IndentWidth` / `TabWidth` / `BreakBeforeBraces` / `IndentCaseLabels`，严格保护注释与字符串、规范 LF 与行尾空白）并明确标注引擎来源。

### 2.10 嵌入式深度诊断工作台（Live Watch、Hex Memory、Build Analyzer、Pinout & DTS、Menuconfig、Crash Inspector、Target Console）

除示波器与 Perfetto 外，Mambo Web IDE 内置 7 大原生嵌入式诊断视图，除 `Live Watch (SWD)` 常驻左侧 `Mambo IDE` 侧边栏外，其余 6 大视图均可在侧边栏折叠区 **「诊断分析与赛场工具」** 或 `Mambo West` 终端一键打开：

<p align="center">
  <img src="../../assets/web-ide/build-analyzer-pinout-dts.png" width="920" alt="Build Analyzer Squarified Treemap 增量对比与 Pinout & DTS 引脚冲突检视实拍">
</p>

<p align="center">
  <img src="../../assets/web-ide/live-watch-hex-crash.png" width="920" alt="Live Watch 非停核变量监视、Hex Memory 内存检视与 Crash Inspector 崩溃栈帧还原实拍">
</p>

<p align="center">
  <img src="../../assets/web-ide/menuconfig-console-pwa.png" width="920" alt="浏览器端 Kconfig Menuconfig、Target Console 彩色日志与离线 PWA 就绪状态实拍">
</p>

1. **Live Watch (SWD)（`mambo.liveWatch`，非停核实时变量表）**
   - 按 F5 后在「运行和调试」中展开 Live Watch，添加 ELF 变量。默认 10 Hz，支持 1、5、10、20、50、100、200 Hz 和 Max。每轮完成才发起下一轮。状态栏显示实测速率、平均读取时间、最近一轮块数和相对目标的欠采比例。
   - 快通道按目标采样，慢通道最高 20 Hz。趋势图约每 50 ms 刷新，保留最近两秒内的分段极值。每个变量保留最近 4096 个数值样本，CSV 按变量导出主机接收时间和数值。Plotter 按表格顺序转发快通道，请选 Default 协议。
   - **安全边界**：在线修改目标变量值强制触发 **Level 2 物理安全强门禁**（需确认断动力电或架空车轮），校验 STM32F4/H7 合法 SRAM 区间，采用 4 字节对齐 RMW（读-改-写）并执行回读验证；探针断开或异常时自动停表，避免挂死会话。

2. **Hex Memory（十六进制实时内存查看器）**
   - **入口**：侧边栏折叠区 **`Hex Memory`** 或命令 `Mambo: 打开十六进制内存查看器 (Hex Memory)`。
   - **核心用法**：内置 `robomaster_board_c` / `robomaster_board_a` / `dm_mc02` 官方地址段快捷预设与 ELF 符号定位，强制 4 字节对齐读取（单页上限 `4096 B` 防阻塞探针），以 `16 B/行 + ASCII` 展示并高亮刷新前后的逐字节 Diff；点击任意字节即时解码 `u8`/`i8`/`u16`/`i16`/`u32`/`i32`/`f32`/`hex`/`bin`/`ascii`。
   - **安全边界**：默认仅允许写入合法 SRAM 区间；即便显式放开外设写权限，底层仍**硬拒绝写入 Flash 主程序区（`0x08000000`）、STM32F4/H7 Option Bytes 及 `FLASH_OPTCR` 控制区（杜绝误写 RDP Level 2 导致芯片永久锁死）以及 `GPIOA` SWD 引脚区（PA13 SWDIO / PA14 SWCLK，防止切断 ST-Link 连接）**。

3. **Build Analyzer（构建内存与栈风险分析器）**
   - **入口**：侧边栏折叠区 **`Build Analyzer`** 或终端执行 **`west analyze`**。
   - **核心用法**：零外部依赖纯 TS 解析 `zephyr.elf`、`zephyr.map`（兼容 LLD 与 GNU ld 格式）及 `.su` 静态栈帧文件，按当前板卡硬件规格精确切分 `FLASH` / `SRAM` / `CCM`（C/A 板）及 `DTCM` / `AXI_SRAM` / `SRAM1_2` / `ITCM`（达妙 H723）占用进度条；内置标准 Bruls-Huizing-van Wijk **Squarified Treemap** 模块体积分布图、相对上次构建的 **`+Δ` / `-Δ` 字节级增量对比胶囊**、Top 体积符号排行，并将静态栈深与运行时 `0xAA` 栈水位联立评估栈溢出风险。

4. **Pinout & DTS（板卡引脚复用与 DeviceTree 检视器）**
   - **入口**：侧边栏折叠区 **`Pinout & DTS`** 或终端执行 **`west pinout`**。
   - **核心用法**：纯 TS 递归下降解析展平后的 `build/zephyr/zephyr.dts` 与 `.overlay`，展示全部 `status = "okay"` 外设卡片（SPI/CAN/UART/I2C/TIM/PWM/ADC/USB/GPIO）及其总线子节点摘要，精准反推 `pinctrl-*` 与 `*-gpios` 对应的物理引脚（如 `PA5` / `PC4`）以及 STM32 `dma1`/`dma2`/`dmamux1` Stream/Channel 分配表；自动检测 **物理引脚冲突（`pin-conflict`）** 与 **DMA Stream/通道冲突（`dma-conflict`）**，点击任意引脚或冲突条目直接跳转 `zephyr.dts` 精确行号。

5. **Kconfig Menuconfig（浏览器可视化配置与热重生成）**
   - **入口**：侧边栏折叠区 **`Menuconfig`** 或终端执行 **`west menuconfig`**。
   - **核心用法**：解析 `.config`、`autoconf.h`、`prj.conf` 与工作区 `Kconfig*` 源码，按 `ARES / Mambo`、`Zephyr Kernel`、`Drivers / CAN & Motor`、`Tracing & Logging`、`Networking & USB` 等子系统分组展示，支持搜索、查看依赖链/Help 帮助文档并高亮标注已被 App 覆写的配置项。
   - **热重生成机制**：保存改动时保留原有注释与 LF 换行原地写回 `prj.conf`，随即触发浏览器端热重生成——优先通过 Pyodide 运行真实 Zephyr `kconfiglib` / `edtlib`；在离线或脚本不可用时无缝降级为增强确定性增量合并（同步刷新 `autoconf.h` 与 overlay `DT_N_NODELABEL_*` 宏），永不阻塞编译。

6. **Crash Inspector（一键崩溃现场还原）**
   - **入口**：侧边栏折叠区 **`Crash Inspector`** 或命令 `Mambo: 打开一键崩溃现场还原 (Crash Inspector)`。
   - **核心用法**：支持在线 SWD 现场抓取与离线 `.mambo-repro.json` 快照导入双模式；完整解码 `CFSR`（MMFSR/BFSR/UFSR）、`HFSR`、`DFSR`、`MMFAR`、`BFAR`、`AFSR`、`SHCSR`、`ICSR`，按 ARMv7-M 硬件压栈规约还原异常栈帧（通过 `EXC_RETURN` 判断 MSP/PSP 与 18 字 FPU 扩展帧、通过 `xPSR[9]` 修正 8 字节对齐填充）；结合 ELF `.symtab` 与 Thumb-2 `BL`/`BLX` 指令验证重建多帧**可点击跳转源码的 Backtrace 调用栈**，输出中文根因诊断与排查建议，支持一键导出 Markdown 崩溃报告。

7. **Target Console（目标板彩色日志与 Zephyr Shell 控制台）**
   - **入口**：侧边栏折叠区 **`Target Console`** 或终端执行 **`west console`**。
   - **核心用法**：完整解析 ANSI SGR 彩色码（严格白名单防注入）并识别 Zephyr Logging（`<err>`/`<wrn>`/`<inf>`/`<dbg>`、目标时间戳、模块名），内置 5000 行核心环形缓冲（前端 2000 行高速渲染）、按级别/模块/文本或正则过滤、常用 Zephyr Shell 快捷按钮（`help`、`kernel threads`、`kernel stacks`、`device list`、`log status`）、命令历史上下翻页与带时间戳的 `.log` 导出。
   - **与 `ARES: Stream Terminal` 的零 USB 抢占极简分工**：遵循 KISS 原则，`Target Console` 启动时主动探测 ARES Plotter 连接状态——若 `serial-plotter-vscode` 正在占用 USB 调试口/串口，面板立即提示「USB 零抢占协同」并提供一键 **「切换/聚焦 ARES Stream Terminal」** 按钮，绝不抢占或打断示波器波形采集；仅在 Plotter 空闲时直连非停核 SEGGER RTT Up/Down 通道收发 Zephyr 日志与 Shell 指令。

### 2.11 赛场离线基建（纯离线 PWA 壳、多探针序列号记忆与一键可复现现场包）

针对 RoboMaster 赛场检录区/调试台无外网、双板同机调试易误刷、队员跨机定位 Bug 难复现三大痛点，Web IDE 内置完整的赛场离线基建：

#### 纯离线赛场模式（零 COOP/COEP 篡改的 PWA 壳）

- **标准 PWA 安装与同源离线壳**：`build_gh_pages.mjs` 生成标准 `manifest.webmanifest`（`display: "standalone"`，可在 Chrome/Edge 地址栏一键安装为桌面独立窗口）与极简同源 Service Worker **`sw-offline.js`**。
- **绝不篡改 COOP/COEP**：`sw-offline.js` 严格原样透传静态 HTTP 响应，不注入任何跨域隔离响应头（旧会话残留的 `coi-serviceworker.js` 在首屏自动注销），保证无首屏二次 reload、Webview 零阻断；对不可变静态资产（`/assets/`、`/toolchain/`、`/svd/`、`/perfetto/`、`/extensions/`、`/out/`）采用 Cache-First，对 HTML 与 Manifest 采用 Stale-While-Revalidate。
- **赛前一键预缓存**：有网时点击侧边栏折叠区 **「离线 PWA 预缓存」**（或执行命令 `Mambo: 预缓存纯离线赛场模式 (PWA)`），进度条实时反馈并把 `assets-manifest.json` 覆盖的 Wasm 工具链、6 套 Board SDK、GDB/SVD、Tree-sitter/clang-format、Perfetto UI 与工作区种子全量写入 `mambo-ide-offline-*` 缓存；完成后底部状态徽章切换为 **`离线 PWA: 已就绪`**，断网赛场仍可全功能完成编译、烧录、Web GDB 调试、Perfetto 追踪与 ARES Plotter 调参。

#### 多探针序列号记忆与防误刷保护

- **全探针硬件序列号读取**：`ProbeRegistry` 统一纳管在线与历史已记忆的多台调试器——WebUSB ST-Link 直接读取 USB `serialNumber`；WebHID CMSIS-DAP 在握手时自动发送标准 **`DAP_Info(0x00, 0x03)`** 读取硬件序列号，按 `(kind, vendorId, productId, serialNumber)` 生成跨会话稳定 ID。
- **持久化别名与快速切换**：点击侧边栏折叠区 **「多探针切换」** 或在终端执行 `west probe list` / `west probe select <id|serial>` / `west probe alias <id|serial> <别名>`，可为每台探针设置易辨识的持久化别名（例如 **`云台-STLink`**、**`底盘-DAP`**），按探针类型分别记忆活跃目标并在侧边栏底部徽章实时显示 `探针: 云台-STLink (SN: ...)`。
- **双板防盲连保护**：当电脑同时接入两台以上同类探针且用户尚未指定首选探针时，底层 `mambo-hw-bridge.js` 自动弹出浏览器设备选择器而绝不盲目连接第一台设备，彻底杜绝「想刷底盘却误刷云台」的赛场事故。

#### 一键「可复现现场」分享包（`.mambo-repro.json` 与 `?repro=...` 短链）

- **结构化现场打包**：版本化 Schema（`schemaVersion: 1`），一次封装当前目标板卡、App 目录、Runner、构建参数、工作区 Unified Diff，以及可选的 Perfetto Trace、ARES Plotter CSV 采样与 Crash Inspector 崩溃快照。
- **双形态分享**：点击侧边栏 **「分享现场包」** 或运行 `west repro export`，轻量现场包自动经浏览器标准 `CompressionStream('gzip')` + `base64url` 压缩为 **`?repro=gz1...` 短链**（体积上限 `6 KB`），一键复制发给队友点击直达；包含完整 Trace/大型改动超出 `6 KB` 时自动提示导出标准 **`.mambo-repro.json`** 文件分享（导入解压强制 `8 MB` 防炸弹上限）。
- **SHA-256 完整性硬校验与还原前 Diff 确认**：点击侧边栏 **「导入现场包」**、执行 `west repro inspect/import <file>` 或直接打开 `?repro=...` 链接时，强制校验规范化 JSON 载荷的 **FIPS 180-4 SHA-256** 摘要（拒绝任何损坏或被篡改的现场包），随后先展示目标板卡/App、涉及文件列表与 `+增/-删` 行数 Diff 摘要弹窗，经开发者明确确认后才应用补丁与切换上下文，绝不静默覆盖本地代码。

### 2.12 桌面本地 VS Code 协同与 VSIX 安装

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

### 2.13 三端 Agent MCP 接入配置与 35 工具完整契约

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

#### 6 大域 35 个 MCP 工具完整契约表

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
| 12 | `editor` | `mambo_lsp_query` | 通过内置 Tree-sitter/Wasm LSP 查询定义/声明/实现/Hover/补全/签名/文档与工作区符号/引用（`action: "definition"\|"declaration"\|"implementation"\|"hover"\|"completion"\|"signatureHelp"\|"documentSymbols"\|"workspaceSymbols"\|"references"`, `path?`, `line?` [0-based], `column?` [0-based], `query?`, `limit?`） | Level 0 |
| 13 | `build` | `mambo_list_targets` | 列出支持板卡、烧录器与应用目录 | Level 0 |
| 14 | `build` | `mambo_west_build` | 终端回显并执行构建（`app?`, `board?`, `pristine?`, `debug?`, `optLevel?: "default"\|"Og"\|"O0"\|"O2"\|"Os"`, `optAll?`, `tracing?`, `verbose?`, `extraOverlay?`, `extraConf?`） | Level 0 |
| 15 | `build` | `mambo_terminal_run` | 在 `Mambo West` 交互终端执行命令并返回输出（`command`） | Level 0 |
| 16 | `build` | `mambo_build_analyze` | 分析最近构建的 `zephyr.elf` 内存占用：Flash/RAM 分区、段分布与 Top-N 体积符号排行（`board?`, `topN?`） | Level 0 |
| 17 | `build` | `mambo_kconfig_edit` | 浏览、搜索或修改应用 Kconfig（`prj.conf`）配置项，并按需触发浏览器热重生成（`action: "list"\|"search"\|"apply"`, `app?`, `query?`, `edits?`, `regenerate?`） | Level 0 |
| 18 | `hw` | `mambo_hw_status` | 查询探针锁状态、授权模式、示波器连接与最近烧录结果 | Level 0 |
| 19 | `hw` | `mambo_west_flash` | 原子化烧录：`suspend` -> 擦写校验复位 -> `loadElf` -> `resume`（`board?`, `runner?`, `swdSpeedKhz?`, `verify?=true`, `reset?=true`） | **Level 1** |
| 20 | `hw` | `mambo_hw_control` | 硬件控制（`action: "reset"\|"halt"\|"resume"\|"custom"`, `powerDisconnectedConfirmed?`, `params?`） | **Level 2** |
| 21 | `hw` | `mambo_elf_query_symbols` | 查询 `zephyr.elf` 符号表（`filter?`, `limit?=100`） | Level 0 |
| 22 | `hw` | `mambo_swd_access_symbol` | SWD 读写目标 SRAM 符号（`mode: "read"\|"write"`, `address`, `size`, `type?`, `value?`, `powerDisconnectedConfirmed?`） | read: L0 / **write: L2** |
| 23 | `hw` | `mambo_target_io` | 读写目标板 UART/RTT 控制台 IO（`action: "read"\|"write"`, `payload?`, `powerDisconnectedConfirmed?`） | read: L0 / **write: L2** |
| 24 | `hw` | `mambo_dts_pinout` | 查询目标板 DeviceTree 引脚复用映射、外设分类、DMA 分配与冲突检测结果（`board?`, `category?`, `conflictsOnly?`） | Level 0 |
| 25 | `hw` | `mambo_live_watch` | 非停核 SWD Live Watch 变量监视管理：列表/增删/采样只读，在线改写目标变量值受物理安全强门禁保护（`action: "list"\|"add"\|"remove"\|"sample"\|"write"`, `expression?`, `type?: "u8"\|"i8"\|"u16"\|"i16"\|"u32"\|"i32"\|"f32"\|"f64"\|"bool"\|"hex32"`, `value?`, `runner?`, `board?`, `powerDisconnectedConfirmed?`） | list/add/remove/sample: L0 / **write: L2** |
| 26 | `hw` | `mambo_probe_manage` | 枚举、按序列号/ID 切换或别名标记已授权的 ST-Link / CMSIS-DAP 多探针（`action: "list"\|"select"\|"alias"`, `kind?: "stlink"\|"cmsis-dap"`, `probeId?`, `alias?`） | Level 0 |
| 27 | `plotter` | `mambo_plotter_session` | 会话控制（`action: "open"\|"status"\|"suspend"\|"resume"`, `mode?: "rtt"\|"serial"\|"swd"`, `board?`, `baudRate?`） | Level 0 |
| 28 | `plotter` | `mambo_plotter_configure_math_views` | 配置虚拟数学轴与波形视图（`config`） | Level 0 |
| 29 | `plotter` | `mambo_plotter_get_channel_stats` | 读取通道统计（均值、极值、RMS、抖动）（`channels?`） | Level 0 |
| 30 | `plotter` | `mambo_plotter_get_fft_report` | 读取通道双时基 FFT 频谱报告（`channel`, `options?`） | Level 0 |
| 31 | `workflow` | `mambo_diagnose_fault` | 读取并解码 `CFSR`/`HFSR`/`MMFAR`/`BFAR` 输出排障建议 | Level 0 |
| 32 | `workflow` | `mambo_trace_capture` | 非停核采集 Cortex-M 实时追踪并注入 Perfetto UI，返回结构化诊断摘要（`app` [必填], `mode?: "swd-kernel"\|"mambo-ring"\|"sysview-rtt"`, `durationMs?=3000` [500~30000], `watchSymbols?`） | Level 0 |
| 33 | `workflow` | `mambo_run_precommit` | 运行内置静态规范检查（SPDX、LF、尾随空白）（`allFiles?`） | Level 0 |
| 34 | `workflow` | `mambo_git_create_pr` | 基于 SecretStorage PAT 直调 GitHub REST API 创建 PR（`title`, `repo?`, `base?`, `branch?`, `body?`） | Level 0 |
| 35 | `workflow` | `mambo_repro_bundle` | 导出或校验解析一键可复现现场分享包，含补丁、构建与诊断摘要及可选追踪数据（`action: "export"\|"inspect"`, `title?`, `notes?`, `includeTrace?`, `bundleJson?`） | Level 0 |

---

## 3. 实现原理

### 3.1 Wasm Clang/LLVM Unified `llvm-driver` 与 WASI Preview 1 内存运行时

- **为何选择 Unified `llvm-driver`**：独立编译 `clang.wasm` + `ld.lld.wasm` + `llvm-objcopy.wasm` + `llvm-size.wasm` + `llvm-nm.wasm` 会重复打包 LLVM 后端与 IR 基础设施，体积成倍膨胀。通过 `LLVM_TOOL_LLVM_DRIVER_BUILD=ON`（`non-LTO`、`-Os`、`-ffunction-sections -fdata-sections`、`-Wl,--gc-sections -Wl,--strip-all`、仅保留 `ARM` 目标后端）将所有工具合入单一 `llvm-arm.wasm`，在严格压缩到 `< 25 MB` 静态托管限制内的同时，支持浏览器端多 Worker 共享同一个 `WebAssembly.Module`。
- **WASI Preview 1 内存运行时（`wasi-llvm-app.ts`）**：
  - 零 Node/DOM 专有依赖，同一份运行时兼容浏览器 WebWorker、VS Code Web Extension 与 Node.js 22+。
  - **规避 32-bit WASI `lseek >64KB EINVAL` 与 `wasi-libc fchmod() ENOSYS`**：`rewriteArgsForStdoutCapture()` 自动拦截 `clang -cc1 ... -emit-obj ... -o <file>` 与 `llvm-objcopy ... <out>`，透明重定向输出到 `stdout ('-')` 内存缓冲流，在退出码为 `0` 后再整体写回虚拟文件系统目标路径。
  - **`clang-res` 头隔离**：Clang 内置资源头（`stddef.h`、`stdint.h`、`arm_acle.h` 等）独立打包为 `clang-res-bundle.json.gz`，作为只读 `baseFilesystem` 注入每次 `run()`，与用户工作区写时复制隔离，避免污染或跨任务串扰。

### 3.2 三层透明 Board SDK 与增量编译边界

三块板卡（`robomaster_board_c`、`robomaster_board_a`、`dm_mc02`）各自导出 **标准变体** 与 **`-tracing` SystemView 变体**（共 **6 套 SDK** = 3 板卡 × 标准/SystemView，`-tracing` 变体由 [`tools/mambo-ide/configs/tracing.conf`](../../tools/mambo-ide/configs/tracing.conf) 附加 `CONFIG_SEGGER_SYSTEMVIEW=y` 导出），并在 `assets/sdk/index.json` 中声明可用变体矩阵。运行时按变体隔离 `ObjectCache`（标准库与 `mambo-ide-object-cache-tracing` 分库）及配置指纹，避免交叉污染。每套 SDK 均由独立的 `MSDK` 二进制容器与元数据组成：

| 层级 | 文件 | 内容 | 典型用户可修改性与边界 |
| :--- | :--- | :--- | :--- |
| 元数据 | `manifest.json` | 板卡信息、MCU、`flashBase`、`compile_commands.json` 公共参数与编译规则 | 描述固定板卡配置与生成数据库基线 |
| **Tier-1** | `isa-runtime.bin.gz` | Cortex-M ABI 静态库（`picolibc/libc.a`、`libm.a`、`libgcc.a`） | 架构级只读运行库，随指令集固定 |
| **Tier-2** | `sdk-sources.json.gz` | 全透明头文件、生成头（`autoconf.h`/`devicetree_generated.h`）、`linker.cmd` 与底层 `.c/.S` 源码 | 用户可透明覆写任意驱动/库/应用源文件（`sdkOverrides`）；启用 `--opt-all` 时按指定优化等级全源码重编 |
| **Tier-3** | `prewarmed-objs.bin.gz` | 由 CI 使用同一份 `llvm-arm.wasm` 现场预编译的底层 `.o` 缓存包 | 默认通过 `ObjectCache` 按 `prewarm:*` / SHA-256 命中复用；仅重编变更文件 |

- **`--opt-all` Tier-2 全源码重编缓存机制**：常规指定 `--opt <Og|O0|O2|Os>` 仅重编用户与覆写源码；当同时启用 `--opt-all` 时，管线自动跳过 Tier-3 `prewarm:*` 基线命中，将 Tier-2 全部 Zephyr / HAL / Mambo 底层源码一并按指定优化等级重新编译，并以包含 `optLevel` 与 `optAll` 的 SHA-256 缓存键写入浏览器持久化 IndexedDB `ObjectCache`（首次约 1.5~2.5 分钟，后续修改业务代码仍命中缓存实现秒级增量构建）。
- **并发策略**：由于 WASI `llvm-arm.wasm` 为单线程编译模块，静态托管无 COOP/COEP 响应头时默认采用单 Worker（`maxWorkers: 1`）编译管线，避免多余 Worker 重复克隆 20+ MB Wasm 线性内存；配合 Tier-3 预热 `.o` 缓存与 IndexedDB SHA-256 增量复用，实现亚秒级至秒级构建。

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

1. **无刷新首屏直开与零 COI 篡改离线 PWA 壳**：WASI `llvm-arm.wasm` 与 JSPI `gdb.wasm` 均不依赖 `SharedArrayBuffer`，已彻底移除易导致首屏二次 reload 与 Webview `ERR_BLOCKED_BY_RESPONSE` 的 `coi-serviceworker.js`（旧浏览器残留自动注销）；改为注册纯离线同源 **`sw-offline.js`** 与标准 **`manifest.webmanifest`**，严格保留原始 HTTP 响应头，兼顾零刷新首屏直开与断网赛场全功能离线运行。
2. **顶层硬件、多探针、URL 与 PWA 授权桥接（`mambo-hw-bridge.js`）**：VS Code Web 的 Extension Host 运行在 Web Worker 中，无法直接访问顶层地址栏与需用户手势的硬件/目录 API。`mambo-hw-bridge.js` 通过 `BroadcastChannel('mambo-hw-bridge')` 在宿主页顶部弹出轻量授权栏完成 `navigator.usb.requestDevice()`、`navigator.hid` 与 `window.showDirectoryPicker()` 授权，透明代理 WebHID 64B 报文与 `FileSystemDirectoryHandle`，并新增多探针枚举与防盲连选择（`usb.list` / `hid.list` / `hid.open`）、顶层 URL 查询参数透传（`host.getUrlSearch`，支撑 `?repro=` / `?repo=` 深链）以及 PWA 离线状态查询与进度预缓存桥接（`host.pwaStatus` / `host.pwaPrecache`）。
3. **`pre/index.html` 同源补丁与 CSP `sha256` 动态重算**：对 `vscode-web` 内置的 `webview/browser/pre/index.html` 注入 `|| window.location.origin === parentOrigin` 放行严格同源托管（GitHub Pages / `localhost`），随后**动态计算内联 `<script>` 的 SHA-256 摘要并回写 `<meta>` CSP `script-src 'sha256-...'`**，保证对任意 `vscode-web` 版本均开箱即用。

### 3.6 100% GitHub Actions 零二进制可重现供应链

```mermaid
flowchart LR
  PUSH["push master / workflow_dispatch"] --> CHK["check-releases 探测 web-sdk-latest"]
  CHK -->|"首次缺失 (冷启动)"| BOOT["release-wasm-sdk.yml (workflow_call)"]
  BOOT --> WASM["拉取锁清单 LLVM/GDB Wasm + Perfetto UI (镜像归档)"]
  WASM --> SDK["矩阵并发导出 6 套 Board SDK (3 板卡 x 标准/-tracing)"]
  SDK --> REL["发布 wasm-toolchain-v1 与 web-sdk-latest"]
  REL --> PAGES["Build & Deploy GitHub Pages"]
  CHK -->|"资产已存在 (日常快路径 1~2 min)"| PAGES
  PAGES --> VER["verify_clean_provenance 硬门禁 + build_gh_pages.mjs"]
```

仓库源码绝不提交任何预编译二进制（`.wasm`、`.a`、`.o`、`.elf`、`.bin`、`.flm`、`.gz`、`.vsix`）或本机路径，全部上游预编译工具链与前端静态依赖统一锁定在 **[`tools/mambo-ide/upstream-pins.json`](../../tools/mambo-ide/upstream-pins.json)**（含逐文件 SHA-256 摘要）：

| 锁清单条目 | 上游包 / 仓库 | 锁定版本 / Commit | 校验方式 |
| :--- | :--- | :--- | :--- |
| `llvmArm` | npm `microbit-clang-wasm` | `21.11.0-alpha.1` | 校验 `gen/llvm.core.wasm`、`gen/llvm-resources.tar` SHA-256 + Cortex-M4F/M7DP 冒烟 |
| `gdbWasm` | npm `arm-none-eabi-gdb-wasm` | `17.2.0-alpha.3` | 校验 `dist/gdb.wasm`、`dist/gdb.js` SHA-256 |
| `perfettoUi` | GitHub `google/perfetto` | `v60.0` (`perfetto-ui.zip`) | 校验压缩包 SHA-256、`trace_processor.wasm` 与 `< 25 MB` 限制 |
| `webTreeSitter` | GitHub `tree-sitter/tree-sitter` | `v0.27.3` (`web-tree-sitter.tar.gz`) | 校验压缩包 SHA-256、`tree-sitter.wasm` 魔数与 `WebAssembly.validate()` |
| `treeSitterC` | GitHub `tree-sitter/tree-sitter-c` | `v0.24.2` (`tree-sitter-c.wasm`) | 校验 Wasm SHA-256 与 `WebAssembly.validate()` |
| `clangFormatWasm` | GitHub `wasm-fmt/clang-format` | `v23.1.7` (`clang-format-cli.wasm`) | 校验 WASI Wasm SHA-256 与 `WebAssembly.validate()` |
| `vscodeWeb` | 微软官方 `web-standalone/stable` | `1.151.1` (`5333c1dd67`) | 校验发布包 SHA-256 |
| `plotter` | GitHub `CaptainKAZ/web-serial-plotter` | `refactor/v3` (`0cf09307a2`) | 锁定完整 Commit 现场源码构建 |

三条协同工作流保障零断源与高安全可重现构建：

- **[`.github/workflows/release-wasm-sdk.yml`](../../.github/workflows/release-wasm-sdk.yml)**
  - `prepare-wasm-toolchain`：默认快路径调用 `fetch_upstream_toolchains.mjs` 拉取并校验 `upstream-pins.json` 中的 ARM LLVM Wasm、GDB 17 Wasm 与 Perfetto UI 静态包，并同步镜像归档至本仓 `wasm-toolchain-v1` Release（同时保留 `workflow_dispatch` 手动触发 `build_wasm_toolchain.sh` / `build_gdb_wasm.sh` 从权威上游源码从零复现的兜底能力）。
  - `build-board-sdk` & `build-board-sdk-tracing`：按矩阵 `[robomaster_board_c, robomaster_board_a, dm_mc02]` 并发执行标准构建与附加 `tools/mambo-ide/configs/tracing.conf` 的 SystemView 构建，调用 `export_board_sdk.mjs` 导出 **6 套三层 SDK** 发布至 `web-sdk-latest` Release。
  - `publish-vsix-release`：现场构建并打包 `mambo-vscode.vsix`、`serial-plotter-vscode.vsix` 与 `SHA256SUMS.txt` 发布至 `vscode-ext-latest` Release。
- **[`.github/workflows/deploy-web-ide.yml`](../../.github/workflows/deploy-web-ide.yml)**
  - **Release 镜像优先防断源**：部署前先尝试下载本仓 `wasm-toolchain-v1` Release 缓存，传给 `fetch_upstream_toolchains.mjs --release-cache-dir --smoke-test`；脚本严格校验解压/原始字节与 `upstream-pins.json` SHA-256 一致后直接复用（免疫 npm/上游临时故障），仅当缺失或锁清单升级时自动回源上游并跑通冒烟测试；下载 `web-sdk-latest` 时同步强制 `sha256sum -c`。
  - **智能冷启动与硬门禁**：若 `web-sdk-latest` 缺失则经 `workflow_call` 自动冷启动 `release-wasm-sdk.yml`；随后执行 `verify_clean_provenance.mjs` 硬门禁，现场源码构建双扩展、发布 VSIX，并调用 `build_gh_pages.mjs` 组装同源 `pages-dist/`（含 `/perfetto/`、`toolchain/`、`svd/` 与 `assets-manifest.json`）部署 GitHub Pages。
- **[`.github/workflows/roll-upstream-deps.yml`](../../.github/workflows/roll-upstream-deps.yml)（上游滚动巡检与第三方 alpha Wasm 双防线）**
  - 每周一 02:00 UTC 执行 `check_upstream_updates.mjs` 探测 8 个上游新版本并重算 SHA-256。
  - **第一道防线（4 关自动验证）**：依次通过洁净度门禁与扩展全量构建 → 上游 SHA-256 校验与 Cortex-M4F/M7DP + Perfetto 冒烟 → Node 24 全量单元测试（含实时 GDB 17 JSPI 集成测试）→ 完整 `vscode-web` + `web-serial-plotter` + 同源 `/perfetto/` 静态站点干跑。
  - **第二道防线（第三方 alpha Wasm 禁止自动合并）**：一旦检测到第三方社区 Wasm 工具链（`microbit-clang-wasm` 或 `arm-none-eabi-gdb-wasm`）版本变更，即标记 `has_third_party_wasm_updates=true`，工作流仅创建带警示说明的 PR 而**绝不自动合并**，必须由维护者人工审阅上游 release notes 后合并；仅微软 `vscode-web` / `web-serial-plotter` / 官方 `google/perfetto` 变更且 4 关全绿时才自动 squash 合并并触发 Pages 重部署。
- **供应链洁净度硬门禁（`verify_clean_provenance.mjs`）**：强制检查单文件 `<= 1024 KB`（白名单仅保留历史 SVD/手册 PDF）、禁止二进制扩展名、扫描禁止本机路径与私有镜像 URL，并校验 `upstream-pins.json` 与工作流锁定完整性。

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

# 组装同源静态站点（可选附加同源 Perfetto UI）
node tools/mambo-ide/scripts/build_gh_pages.mjs \
  --vscode-web-dir <vscode-web> \
  --mambo-ext-dir tools/mambo-ide/packages/vscode-ext \
  --plotter-ext-dir <serial-plotter-vscode> \
  --assets-dir <assets> \
  --perfetto-dir <perfetto-ui> \
  --repo-root . \
  --out-dir tools/mambo-ide/.pages-dist
```
