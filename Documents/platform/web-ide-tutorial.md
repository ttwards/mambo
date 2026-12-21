# Mambo Web IDE 零基础实战教程：从打开网页到提交第一个 PR

> **适用人群**：首次接触 Mambo / Zephyr RTOS 嵌入式开发的新队员，以及希望在赛场/实验室零安装快速调车、查 Bug、提 PR 的电控同学。
> **全程耗时**：约 20~30 分钟（无需在本地安装 Zephyr SDK、`west`、OpenOCD 或交叉编译工具链）。
> **配套技术参考**：如需查阅完整架构设计、底层原理、全部命令行参数与 35 工具 MCP 契约，请配合阅读 [Mambo Web IDE 使用手册与架构参考](web-ide.md)。

---

## 全程学习路线总览

本教程沿着一名新同学拿到开发板的完整研发旅程，分 **7 个站点** 串联起 Mambo Web IDE 的全部核心能力：

```mermaid
flowchart LR
  S1["1. 开箱与硬件准备<br/>多探针绑定 / 离线 PWA"] --> S2["2. 创建 App 与仓库<br/>新建 App / west import / 本地目录"]
  S2 --> S3["3. 读底层与写代码<br/>Zephyr 树 / 7 大 LSP / Menuconfig / Pinout"]
  S3 --> S4["4. 编译与安全烧录<br/>Wasm 编译 / Build Analyzer / 24V 门禁"]
  S4 --> S5["5. 全栈真机调试<br/>Plotter / Live Watch / Web GDB / Perfetto"]
  S5 --> S6["6. 协同与 AI 副驾驶<br/>Repro 现场包 / 35 工具 MCP"]
  S6 --> S7["7. 规范自检与提 PR<br/>format / pre-commit / gh pr create"]
```

---

## 第 1 站：0 秒开箱与硬件准备

### 1.1 打开工作台与浏览器要求

1. 使用桌面端 **Chrome** 或 **Edge**（推荐 Chromium 137+，完整支持 WebUSB、WebHID、File System Access 与 Web GDB 所需 JSPI）。
2. 直接访问 **[Mambo Web IDE](https://captainkaz.github.io/hajimi/)**。站点采用无 COI 首屏直开架构，无需反复刷新即可进入标准 VS Code Web 工作台。

<p align="center">
  <img src="../../assets/web-ide/workbench-overview.png" width="920" alt="Mambo Web IDE 开箱工作台总览实拍">
</p>

花 10 秒认识工作台的 4 个核心区域：

- **最左侧活动栏**：包含资源管理器、搜索、运行与调试（Web GDB + CMSIS-SVD）、**Mambo IDE**（`Mambo Control` 快捷面板 + `Live Watch (SWD)` 实时变量监视）以及 **ARES Plotter** 示波器侧边栏。
- **中间编辑区**：既可以编辑 C / Kconfig / DeviceTree 源码，也可以同屏并排打开示波器、Perfetto 追踪器、Build Analyzer、Pinout 引脚图、Hex Memory、Menuconfig 等原生工具标签页。
- **底部 `Mambo West` 终端**：在快捷面板点击任何构建/烧录/诊断按钮，都会在这里回显真实的 `west` 命令并执行，方便新手边点按钮边学会标准命令行。
- **左下角 `USB 状态栏`**：实时显示调试探针是否被 Web GDB / Plotter 占用，随时可一键点击 **「立即释放全部 USB 调试探针」** 防止设备被锁死。

### 1.2 连接探针与驱动准备

将开发板（如大疆 RoboMaster C 板 `robomaster_board_c`、A 板 `robomaster_board_a` 或达妙 `dm_mc02`）通过 ST-Link 或 CMSIS-DAP（DAP-Link）连接到电脑 USB 口：

| 操作系统 | ST-Link (WebUSB) | CMSIS-DAP / DAP-Link (WebHID) |
| :--- | :--- | :--- |
| **Windows** | 使用 [Zadig](https://zadig.akeo.ie/) 将 ST-Link 调试接口绑定为 **WinUSB**（绑定一次即可） | **免驱即插即用** |
| **macOS** | **免驱即插即用** | **免驱即插即用** |
| **Linux** | 按需配置 ST-Link `udev` 规则赋予当前用户读写权限 | 按需配置 HIDRAW `udev` 规则 |

> **提示**：首次在网页中访问 USB 探针时，若浏览器弹出权限提示条，点击授权并选择对应探针即可。

### 1.3 多探针序列号绑定（双板调车防误刷）

当你的机器人同时插着**云台板 + 底盘板**两台调试器时，千万不要靠运气盲刷！

1. 在左侧 `Mambo Control` 展开 **「诊断分析与赛场工具」**，点击 **`多探针切换`**（或在终端执行 `west probe`）。
2. Web IDE 会自动读取每台 ST-Link（WebUSB 序列号）与 CMSIS-DAP（`DAP_Info(0x03)` 硬件序列号）的唯一标识。
3. 给两台探针分别绑定易记别名，例如 `云台-STLink`、`底盘-DAP`，并选中当前要操作的探针；别名会持久化保存，底部状态栏会实时显示当前锁定探针名称（如 `探针: 云台-STLink`），彻底杜绝把云台固件刷进底盘板。

### 1.4 开启纯离线赛场模式（PWA 预缓存）

准备去没有外网的比赛检录区或调试区前，提前做一步 **30 秒准备**：

1. 在 `Mambo Control` → **「诊断分析与赛场工具」** 中点击 **`离线 PWA 预缓存`**（或命令面板执行 `Mambo: 预缓存纯离线赛场模式 (PWA)`）。
2. 后台 `sw-offline.js` 会把同源静态工作台与当前板卡工具链/SDK 资产完整缓存到本机（不篡改 COOP/COEP 响应头，兼容浏览器原生直开）。
3. 看到侧边栏底部显示 **`离线 PWA: 已就绪`** 后，即使彻底断网，刷新页面依然可以全功能编译、烧录、Web GDB 调试、Perfetto 追踪和示波器调参。

---

## 第 2 站：创建你的第一个 App 与对接仓库

Mambo Web IDE 支持 **三种工作模式**，按你的使用场景任选其一即可：

### 方式 A：一键新建 App 并可选自动创建 GitHub 仓库（推荐新手）

在左侧 `Mambo Control` 顶部 `App` 下方的一级快捷按钮区直接点击 **`新建 App`**（或在终端执行 `west new my_first_motor`）：

1. 输入应用名（如 `my_first_motor`），向导会自动在 `apps/my_first_motor/` 生成开箱即可编译且满足仓库规范（带 SPDX 头与 `west.yml`）的标准六件套：`CMakeLists.txt`、`prj.conf`、`app.overlay`、`src/main.c`、`west.yml`、`README.md`；
2. 可一键选择 **「同时在 GitHub 自动新建公开/私有独立仓库」**（会自动初始化并推送模板，且生成一条队友点开即用的 `?repo=<你的账号>/<仓库名>` Web IDE 直达链接，后续 `Commit & PR` 会自动路由回你的独立仓）或 **「仅在本地工作区新建」**。

> 如果你偏好纯命令行手动复制模板，也依然可以直接执行：
> ```shell
> cp -r template apps/my_first_motor
> ls -la apps/my_first_motor
> ```

展开左侧资源管理器的 `apps/my_first_motor/`，你会看到标准的 Mambo / Zephyr 应用四件套：

- `CMakeLists.txt`：声明应用名和要编译的 `.c` 源码文件（`target_sources(app PRIVATE src/main.c)`）。
- `prj.conf`：开启所需功能模块的 Kconfig 开关（如电机、日志、RTT、数学库等）。
- `app.overlay`（及 `boards/<board>.overlay`）：配置本应用挂接的电机、传感器、CAN/SPI/UART 引脚与参数。
- `src/main.c`：应用主逻辑入口。

打开 `apps/my_first_motor/src/main.c`，在顶部补充标准许可证头并写一段简单的心跳计数逻辑（稍后我们将用它演练编译、Live Watch 与提 PR）：

```c
/* SPDX-License-Identifier: Apache-2.0 */
#include <zephyr/kernel.h>

static volatile int32_t g_loop_cnt = 0;

int main(void)
{
	while (1) {
		g_loop_cnt++;
		k_msleep(2);
	}
	return 0;
}
```

保存后，在左侧 `Mambo Control` 显式选择 **`App = apps/my_first_motor`**、**`Board = robomaster_board_c`**（Web IDE 始终要求显式指定目标 App，绝不静默猜错），并在终端或侧边栏试跑一次构建：

```shell
west build -b robomaster_board_c apps/my_first_motor
```

<p align="center">
  <img src="../../assets/web-ide/tutorial-new-app-workspace.png" width="920" alt="新建第一个 Mambo App 并通过 Wasm 首次编译成功实拍">
</p>

### 方式 B：导入自己或战队的独立兵种 GitHub 仓库（开放式多仓开发）

实际备赛时，每个兵种（步兵、英雄、哨兵、工程）通常有独立的 GitHub 仓库。你不需要把代码强行塞进 Mambo 主仓：

1. **私有仓先登录一次 GitHub**：点击左侧 `Mambo Control` 顶部 GitHub 状态条右侧的 **`登录`**（或运行 `gh auth login`），选择 **「前往 GitHub 生成完整仓库 PAT（自动勾选 repo）」**，打开预填好的 GitHub 页面点底部 `Generate token` 复制粘贴即可（仅加密保存在本地 `SecretStorage`，不经过任何第三方服务器；桌面版 VS Code 优先支持原生 OAuth 一键登录）。公开仓可跳过此步。
2. **一行命令导入兵种仓**：
   ```shell
   west import <你的用户名或组织>/<兵种仓库名> --ref main
   ```
   也可以直接把带深链参数的网址发给队友，点开即自动挂载对应仓库与板卡：
   ```text
   https://captainkaz.github.io/hajimi/?repo=<owner>/<robot-repo>&ref=main&board=robomaster_board_c
   ```
3. 导入的仓库会自动挂载到 `/apps/<robot-repo>/`，并保留底层 Mambo 与 Zephyr 源码树供随时跳转查阅。执行 `west status` 可按仓库分组查看每个仓的改动；后续提 PR 时会自动路由回对应的兵种仓库。
4. 如果你的独立仓带有 `west.yml` 声明了外部驱动模块，还可以运行 `west update` 拉取依赖并自动核对与预编译 SDK 的版本差异。

### 方式 C：直挂电脑本地文件夹（零克隆双向同步）

如果你电脑硬盘上已经有一份本地仓库，点击 `Mambo Control` 中的 **`打开本地文件夹`**（支持完整 Mambo 仓，也支持根目录只有 `CMakeLists.txt` 的纯独立兵种仓），通过浏览器 File System Access API 直接读写本地磁盘，零克隆即可享受浏览器秒级 Wasm 编译与全套诊断视图。

---

## 第 3 站：像老手一样读底层、写代码与配硬件

### 3.1 看穿 Zephyr / STM32 HAL 底层源码（两级懒加载树 + 教学角标）

传统嵌入式初学者最大的痛点是「调用了 `k_msleep()` 或 `motor_set_speed()`，却看不到底层怎么实现」。在 Mambo Web IDE 的资源管理器顶层，你可以直接展开三棵只读底层目录树：

- **`zephyr/`**：Zephyr RTOS 内核、线程调度器、外设驱动与子系统；
- **`modules/`**：STM32 HAL (`hal_stm32`)、CMSIS、CMSIS-DSP、SEGGER RTT/SystemView 等模块；
- **`sdk/generated/`**：当前板卡编译生成的 `autoconf.h`、`devicetree_generated.h`、`zephyr.dts`、`.config`。

每个文件右侧带有直观的 **2 字符教学角标**（鼠标悬停可看完整说明）：

- 蓝色 **`SD`**（`[SDK]`）：当前板卡**实际参与编译**的离线源码/头文件与生成配置，离线秒开；
- 灰色 **`RO`**（`[RO]`）：来自 `west.yml` 锁定 commit 的上游完整 Zephyr 仓库参考文件，点击时按需懒拉取并自动缓存；
- 琥珀色 **`OV`**（`[OVR]`）：已由你主动解锁覆写的底层文件（见 3.4 节）。

### 3.2 用满 7 大 C/Zephyr 语言服务（Tree-sitter + `compile_commands.json`）

在编辑 `apps/my_first_motor/src/main.c` 时，IDE 基于同源 `web-tree-sitter` + `tree-sitter-c` 与 `build/compile_commands.json`（真实 `-I` / `-isystem` / `-D` 标志）提供完整的 7 大标准 C/Zephyr LSP 能力：

1. **精准跳转（`F12` / `Ctrl+Click`）**：
   - 点 `#include <zephyr/kernel.h>` 按当前板卡真实头文件搜索路径直达；
   - 点任意 `CONFIG_XXX` 宏直跳 `.config` / `autoconf.h` 精确定义行；
   - 点 `DT_NODELABEL(motor1)` / `DT_ALIAS(led0)` 直跳 `zephyr.dts` 对应硬件节点；
   - 点函数名时优先跳入当前板卡实际参编的 `.c` 实现，杜绝跳到错误芯片架构。
2. **富文本悬停文档（Hover）**：鼠标停留在符号上即可查看多行完整签名、上方 Doxygen 注释，以及 `[Mambo]` / `[Zephyr 内核]` / `[STM32 HAL]` / `[Board SDK 生成]` 来源层级标签。
3. **智能补全（Completion）**：输入 `#include <`、`CONFIG_`、`DT_` 或结构体变量后的 `.` / `->`，自动联想对应路径、宏与结构体成员字段。
4. **函数签名提示（Signature Help）**：键入 `(` 或 `,` 实时高亮当前正在填写的形参。
5. **大纲与面包屑（Outline）**：顶部面包屑与左侧大纲树快速定位当前文件的函数、结构体与宏。
6. **跨仓全局符号搜索（`Ctrl+T`）**：横跨 Mambo 与 Zephyr/HAL 源码瞬间检索任意函数或类型。
7. **全工程引用查找（`Shift+F12`）** + **保存即 Clang 真实语义检查**：每次保存都会自动运行 Wasm Clang `-fsyntax-only` 并把精确行列报错写入底部 `Problems` 面板。

<p align="center">
  <img src="../../assets/web-ide/zephyr-tree-lsp-override.png" width="920" alt="Zephyr 懒加载树、SD/RO/OV 教学角标、LSP Hover 与 SDK Override 实拍">
</p>

### 3.3 可视化修改 Kconfig 与排查引脚/DMA 冲突

写驱动和调外设时，不必死记几千个配置名和引脚复用表：

1. **可视化 Kconfig 编辑器（`Menuconfig`）**：
   - 在 `Mambo Control` → **「诊断分析与赛场工具」** 点击 **`Menuconfig`**（或执行 `west menuconfig`）。
   - 在顶部搜索框输入关键字（如 `LOG`、`CAN`、`MOTOR`、`SEGGER`），按左侧子系统分类浏览选项、查看 `depends on` 依赖和 `help` 说明。
   - 勾选修改后点击 **「应用到 prj.conf 并热重生成」**，即可自动更新当前 App 的 `prj.conf` 并触发浏览器端热重生成 `autoconf.h` 与 `devicetree_generated.h`（同步刷新 LSP 索引）。
2. **交互式引脚与 DeviceTree 检视器（`Pinout & DTS`）**：
   - 点击 **`Pinout & DTS`**（或执行 `west pinout`），自动解析 `zephyr.dts` 绘制交互式 **LQFP 芯片封装图** 与 **`PA..PI` 端口矩阵**。
   - 右侧一眼看清所有启用的外设详情（如 `SPI1 -> bmi08x (8 MHz, PC4 EXTI4)`、`CAN1`、`USART1 DMA2`），**物理引脚复用冲突与 DMA Stream 冲突会直接标红预警**；点击任意引脚或外设卡片即可直跳 `zephyr.dts` 对应源码行。

<p align="center">
  <img src="../../assets/web-ide/menuconfig-console-pwa.png" width="920" alt="Kconfig Menuconfig、Target Console 与 Mambo Control 侧边栏实拍">
</p>

### 3.4 进阶：怀疑底层驱动有 Bug？一键解锁 SDK Override 验证

如果排查时怀疑某个 Zephyr 或 STM32 HAL 底层文件有问题：

1. 直接在资源管理器打开 `zephyr/...` 或 `modules/...` 下对应文件（默认受只读保护，防新手误改）。
2. 点击编辑器右上角 **「解锁覆写 (SDK Override)」** 图标（或右键文件选择该项）。
3. 此时文件变为可编辑且角标切换为琥珀色 **`OV`**，修改保存后直接点 `West Build`，编译器会自动把你的改动送入 `sdkOverrides` 几百毫秒局部重编验证！
4. 验证完毕后，点击顶栏 **「导出 SDK 覆写独立补丁 (.patch)」** 保存补丁提给上游，或点击 **「还原上游 SDK 原版」** 恢复干净状态——**这些底层覆写严格隔离，绝不会意外混入你的 Mambo 主仓 PR**。

### 3.5 一键代码格式化（`.clang-format`）

写完代码后，按 `Shift+Alt+F`（或在终端执行 `west format apps/my_first_motor/src/main.c`），内置 `@wasm-fmt/clang-format` WASI 引擎会严格读取仓库根目录的 `.clang-format` 帮你自动排版（Linux 大括号、Tab 缩进、行宽与尾随空白清理），提前规避 CI 格式检查失败。

---

## 第 4 站：编译、内存体检与安全烧录

### 4.1 Wasm 增量编译与常用选项

点击侧边栏 **`West Build`**，或在终端执行：

```shell
# 标准增量编译（通常 1~2 秒完成）
west build -b robomaster_board_c apps/my_first_motor

# 准备 Web GDB 单步调试时加上 --debug（启用 -Og -g）
west build -b robomaster_board_c --debug apps/my_first_motor

# 准备 Mode C SEGGER SystemView 硬件中断追踪时加上 --tracing
west build -b robomaster_board_c --tracing apps/my_first_motor

# 只想核对 CMake 展开了哪些文件与编译宏，可秒级干跑
west build -b robomaster_board_c --dry-run apps/my_first_motor
```

> **提示**：展开侧边栏 **「高级构建与硬件设置」** 还可以按需切换优化等级（`默认` / `-Og` / `-O0` / `-O2` / `-Os`）、开启 `--opt-all`（连同底层 Zephyr/HAL 全源码按新优化等级重编并缓存）、指定额外 `.overlay` / `.conf` 文件，或清理本地资产缓存。

### 4.2 构建体积体检（Build Analyzer + ARM `binutils`）

编译通过后，养成看一眼内存占用的好习惯：

1. **可视化内存分析（`Build Analyzer`）**：点击侧边栏 **`Build Analyzer`**（或运行 `west analyze`），直观查看当前板卡 `FLASH`、`SRAM`、`CCM` / `DTCM` 进度条、彩色交互式 **Squarified Treemap**、Top 符号体积排行以及相对上次构建的 `+Δ / -Δ` 增量变化，快速揪出吃光 RAM 的大数组或 `printf` 浮点格式化代码。

<p align="center">
  <img src="../../assets/web-ide/build-analyzer-pinout-dts.png" width="920" alt="Build Analyzer 内存 Treemap 与 Pinout & DTS 冲突检测并排实拍">
</p>

2. **命令行深度排障（ARM `binutils` + POSIX 管道）**：`Mambo West` 终端内置全套 `objdump`、`readelf`、`nm`、`size`、`addr2line`、`xxd` 与 60+ BusyBox 管道工具：
   ```shell
   # 找出体积最大的前 15 个全局符号或函数
   nm -S --size-sort build/zephyr/zephyr.elf | tail -n 15

   # 查看生成的向量表前 64 字节（初始 MSP + Reset_Handler）
   xxd -l 64 build/zephyr/zephyr.bin
   ```

<p align="center">
  <img src="../../assets/web-ide/west-build-binutils.png" width="920" alt="west build 增量编译与 ARM binutils 终端管道实拍">
</p>

### 4.3 安全烧录（24V 断电二次确认门禁）

确认开发板已断开 24V 电机动力电（或机器人已安全架空）后，点击 **`West Flash`**（或 **`Build & Flash`** / 终端 `west flash --speed 4M`）：

1. 网页会强制弹出 **24V 断电物理安全确认模态框**，防止电机在烧录复位瞬间失控飞车。
2. 确认后，`HardwareArbiter` 会自动暂停示波器探针 → 擦除并烧录 Flash → 100% 回读校验 → 复位运行 → 自动把新 `zephyr.elf` 符号表同步给 ARES Plotter → 恢复探针连接。

---

## 第 5 站：全栈真机调试与性能排障（由浅入深五件套）

固件跑起来后，按问题复杂度从「不停核实时看」到「停核单步查」再到「纳秒级/中断级追踪」，逐层排障：

### 5.1 第一层：实时看数据、调 PID 与交互日志（绝不停核）

#### ① ARES Plotter 6 窗示波器与虚拟数学轴
点击侧边栏 **`RTT Plotter`** 打开示波器工作台：
- **实时波形（`ARES: Waveform Scope`）**：WebGL 高速绘出电机转速、电流、姿态曲线；导入 `zephyr.elf` 后可直接按变量名搜索监视或在线改参。
- **RPN 虚拟数学轴（免重编派生通道）**：无需改固件，直接写逆波兰表达式实时算出跟踪误差（`target_vel actual_vel -`）或合成加速度幅值（`ch2 dup * ch3 dup * + ch4 dup * + sqrt`）。
- **双时基 FFT 频谱（`ARES: FFT Spectrum`）**：定位电机机械共振或风扇谐波频率。
- **3D 姿态 / 6D 位姿轨迹（`ARES: 3D Attitude`）**：绑定四元数/欧拉角看云台姿态，追加位置轴原地升级为 6D 空间轨迹。
- **数据流终端（`ARES: Stream Terminal`）**：支持 UTF-8 / HEX 原始数据与解析文本切换。

<p align="center">
  <img src="../../assets/web-ide/plotter-waveform-fft.png" width="920" alt="ARES Plotter 实时波形、RPN 数学轴与 FFT 频谱实拍">
</p>
<p align="center">
  <img src="../../assets/web-ide/plotter-6d-pose.png" width="920" alt="ARES Plotter 3D 姿态与 6D 空间轨迹实拍">
</p>

#### ② Target Console（彩色日志 & Zephyr Shell，与 Plotter 零抢占协同）
点击 **`Target Console`**（或执行 `west console`）：
- 如果 ARES Plotter 已连接，会展示零抢占提示并可一键聚焦 `ARES: Stream Terminal`，绝不抢第二份 USB 句柄；
- 若 Plotter 未连，可直连非停核 SWD RTT 查看带 ANSI 颜色的 Zephyr 日志、按 `ERR`/`WRN`/`INF`/`DBG` 级别和模块名筛选、导出 `.log`，并用底部快捷芯片发送 `help`、`kernel threads`、`kernel stacks`、`device list` 等 Zephyr Shell 命令。

#### ③ Live Watch (SWD) 与 Hex Memory View
- **Live Watch (SWD)**：按 F5 后在「运行和调试」展开 **`Live Watch (SWD)`**，输入 `g_loop_cnt` 或点 **「从 ELF 选择符号」** 添加变量，选 1 至 200 Hz 或 Max 启动轮询——MCU 全速运行不中断，实时看变量数值脉冲跳动与微型趋势折线；如需在线微调标定参数（如 PID `kp`），点击编辑按钮并经 Level 2 安全门禁确认即可写回 SRAM。
- **Hex Memory View**：点击 **`Hex Memory`**，输入 `0x20000000` 或任意符号名（或点 `SRAM`/`CCM`/`FLASH`/`CAN1` 快捷段），以 16B/行网格查看内存并逐字节高亮变化，点击任意字节在右侧实时解码 `u8/i8/u16/i16/u32/i32/f32/bin/ASCII`（底层硬件写保护自动拒绝修改 `FLASH_OPTCR` / Option Bytes / `GPIOA` SWD 引脚，防变砖）。

<p align="center">
  <img src="../../assets/web-ide/live-watch-hex-crash.png" width="920" alt="大疆 C 板非停核 Live Watch 实时跳数与 Hex Memory 多类型解码实拍">
</p>

---

### 5.2 第二层：死机现场还原与 Web GDB 硬件单步调试

#### ① 一键崩溃现场还原（Crash Inspector）
如果板子跑着跑着进了 HardFault 死机，先别急着按复位键！点击 **`Crash Inspector`**（或执行 `west fault-dump`）：
- 一键读取 `CFSR`/`HFSR`/`DFSR`/`MMFAR`/`BFAR`/`SHCSR` 与 Cortex-M 异常压栈帧（自动识别 MSP/PSP 与 FPU 扩展栈帧），结合 `zephyr.elf` 反解多帧可点击源码调用栈，并直接给出中文病因与修复建议（如空指针解引用、栈溢出、除零、非法指令）。

#### ② 浏览器原生 Web GDB 17.2 + CMSIS-SVD + Zephyr RTOS 多线程视图
需要设断点单步跟代码、查外设寄存器或看哪个线程卡死时：

1. 在 `Mambo Control` 勾选 **`--debug`**，点击 **`Debug (F5)`**（或在终端执行 `west debug`），确认 24V 断电安全弹窗。
2. 停核期间自动冻结 STM32 `DBGMCU` 定时器与看门狗，防止 PWM 输出锁死飞车。
3. 体验完整桌面级硬件调试：
   - **硬件断点 / DWT 数据观察点 / 复杂 C 悬停**：在编辑器行号左侧打红点，鼠标浮在 `motors[i]->pid.out` 等复杂表达式上直接看真实值；
   - **Zephyr RTOS 多线程视图**：左侧 `CALL STACK` 列出所有 Zephyr 线程的名称、状态（`RUNNING`/`READY`/`PENDING`/`SLEEPING`）、优先级与实时栈使用率；**直接点击任意休眠线程（如 `main`）即可还原寄存器并展开它的完整 C 调用栈**！在 `Debug Console` 中还能输入 `monitor threads` 打印完整线程表；
   - **CMSIS-SVD 外设寄存器树**：在 `Run and Debug` 侧边栏展开 **`Mambo: Peripherals (SVD)`**，直接解码 TIM / CAN / SPI / DMA / GPIO 每一位域枚举，单步变化自动高亮；
   - **自动追入 Zephyr 内核源码**：暂停在内核或中断函数时自动打开 `mambo-fs:/zephyr/...` 并带完整彩色语法高亮。
4. **退出必做**：按 `Shift+F5` 结束调试后，看一眼左下角 `USB 状态栏`，确认回到 `USB: 探针空闲` 或点击释放确认 `0 个打开句柄`。

<p align="center">
  <img src="../../assets/web-ide/web-gdb-svd-paused.png" width="920" alt="Web GDB 硬件断点单步与 CMSIS-SVD 外设寄存器树实拍">
</p>
<p align="center">
  <img src="../../assets/web-ide/web-gdb-rtos-threads.png" width="920" alt="Web GDB Zephyr RTOS 多线程视图、真实栈水位与休眠线程调用栈展开实拍">
</p>

---

### 5.3 第三层：Google Perfetto + SEGGER SystemView 实时性能追踪

当控制周期偶尔抖动、怀疑某个线程栈快爆了、或者想看清微秒级硬件中断如何唤醒控制线程时，点击 **`Perfetto Trace`**（或运行 `west trace`）——全程非停核采集，不打断控制环路：

- **Mode A（零改动 SWD 剖析，`west trace --mode swd`）**：无需改一行代码，直接看所有线程 CPU 占比、0xAA 峰值栈水位（≥80% 标红告警）、热点函数 Top 榜与活跃中断统计。
- **Mode B（纳秒级硬件埋点，`west trace --mode ring`）**：只需 `#include <ares/trace/mambo_trace.h>`，用 `MAMBO_TRACE_SCOPE("ctrl_loop")` / `MAMBO_TRACE_BEGIN` / `MAMBO_TRACE_COUNTER_F` 测出 6 ns 精度的算法火焰图、直方图与自定义曲线。
- **Mode C（SEGGER SystemView RTT，`west build --tracing` + `west trace --mode sysview`）**：勾选 `Tracing (SystemView SDK)` 编译烧录，无遗漏抓下每次微秒级硬件中断（`SysTick`/CAN/SPI/DMA）与 RTOS 调度切换，点击任意线程切片沿着**橙色原生 `Flow` 箭头**一眼看清「是谁唤醒了它、调度延迟了多少微秒」！还支持一键 **「叠加 Plotter CSV」** 把电机波形和 RTOS 调度火焰图同轴对照。

<p align="center">
  <img src="../../assets/web-ide/perfetto-mode-a-swd-live.png" width="920" alt="Perfetto Mode A 零改动 SWD 线程 CPU 与栈水位追踪实拍">
</p>
<p align="center">
  <img src="../../assets/web-ide/perfetto-mode-b-mambo-trace.png" width="920" alt="Perfetto Mode B mambo_trace.h 纳秒级火焰图与直方图实拍">
</p>
<p align="center">
  <img src="../../assets/web-ide/perfetto-mode-c-sysview-flow.png" width="920" alt="Perfetto Mode C SystemView RTT 硬件中断到线程橙色 Flow 唤醒因果链实拍">
</p>

---

## 第 6 站：遇坑求助与 AI 副驾驶协同

### 6.1 一键「可复现现场」分享包（告别“在我电脑上是好的”）

遇到疑难 Bug 需要请老队员或学长远程帮忙看时：

1. 在 `Mambo Control` → **「诊断分析与赛场工具」** 点击 **`分享现场包`**（或运行 `west repro export`）。
2. Web IDE 会把你当前的工作区代码 Diff、目标板卡与 App、构建选项以及最近一次崩溃/追踪快照打包成带 SHA-256 完整性校验的 `.mambo-repro.json`（小改动还会自动生成 ≤6 KB 的 `?repro=...` 短链）。
3. 把链接或文件发给队友，对方点开后先看到清晰的 Diff 文件与增删行数预览，点击确认即可 100% 还原你的代码和故障现场。

### 6.2 接入 AI 副驾驶（35 个受控 MCP 工具）

如果你使用支持 MCP 的本地编程 Agent（如 Claude Code、Cursor、Gemini CLI 等），只需在本机启动一行回环桥接命令：

```shell
npx @mambo/cli mcp --host 127.0.0.1 --port 17890
```

浏览器工作台会自动连上该本地桥接（页内亦暴露 `navigator.modelContext` WebMCP 与桌面端 `vscode.lm`），向 Agent 开放 **6 大域 35 个标准化工具**（代码读写与 `mambo_lsp_query`、编译与 `mambo_build_analyze`、`mambo_dts_pinout`、`mambo_kconfig_edit`、非停核 `mambo_live_watch` / `mambo_trace_capture` / `mambo_diagnose_fault`、示波器 FFT 统计、多探针与现场包管理等）。

> **安全边界**：所有写入目标板、烧录、停核或复位动作均强制经过 `HardwareArbiter` Level 1 / Level 2 浏览器原生模态确认，AI 永远无法在未经你点头的情况下偷偷驱动硬件。
> - **给 AI 直接阅读的纯文本直连接入与排障手册**（可直接复制或投喂给任意 Agent）：[web-ide-ai-connect.txt](web-ide-ai-connect.txt)
> - **完整 35 工具 MCP 契约与示例**：[skills/mambo/references/web-ide-mcp.md](../../skills/mambo/references/web-ide-mcp.md)

---

## 第 7 站：规范自检、Commit 与提交你的第一个 PR

功能在板子上验证通过后，最后一步就是干净规范地把代码提交进仓库。

### 7.1 提交前 3 步自检

在底部 `Mambo West` 终端依次执行：

```shell
# 1. 按仓库 .clang-format 自动排版修改过的 C/H 文件
west format apps/my_first_motor/src/main.c

# 2. 运行内置 pre-commit 静态检查（校验 SPDX 许可证头、纯 LF 换行、零尾随空白、无构建产物）
pre-commit run

# 3. 核对按仓库分组的改动清单与精确代码差异
west status
git status
git diff
```

确认以下两件事：
- `pre-commit run` 全部通过（若提示缺少 SPDX 头，在文件首行补上 `/* SPDX-License-Identifier: Apache-2.0 */` 后重跑）；
- `build/`、只读 `zephyr/` / `modules/` / `sdk/generated/` 与任何 SDK Override 补丁都会自动被排除在改动列表之外，不会污染主仓 PR。

<p align="center">
  <img src="../../assets/web-ide/tutorial-precommit-git-pr.png" width="920" alt="west format、pre-commit 自检、west status 与 git status 提交前检查实拍">
</p>

### 7.2 配置 GitHub 令牌并一键提交 Commit & PR

1. **首次登录 GitHub**（纯静态零后端，Token 仅加密保存在本地 `SecretStorage`，绝不上传第三方服务器）：
   - 点击左侧 `Mambo Control` 顶部 GitHub 状态条右侧的 **`登录`**，或在终端运行 `gh auth login`；
   - **网页端（GitHub Pages）**：按弹窗向导点 **「前往 GitHub 生成公开仓 PAT（推荐 · 自动勾选 `public_repo`）」**（如需导入/创建私有仓则选自动勾选 `repo`）→ 浏览器自动打开已填好名称与权限的 GitHub 创建页 → 滑到底部点绿色 `Generate token` → 复制并粘贴回输入框，IDE 会立即联网校验并显示 `@你的用户名`；
   - **桌面端（VS Code VSIX）**：向导首选项支持直接调用 **VS Code 原生 GitHub 账号一键 OAuth 登录**，免手填 Token；
   - > 提示：由于 GitHub 限制 Fine-grained PAT 跨仓 Fork 外部公开仓或自动建仓，向 `ttwards/mambo` 提 PR 或一键自动建仓请优先选择向导自动预填的 Classic PAT（`public_repo` / `repo`）。

2. **一键完成远端 Commit 并创建 PR**（二选一）：
   - **图形界面**：点击左侧 `Mambo Control` 的 **`Commit & PR`** 按钮，按弹窗填写 Conventional Commit 风格的 PR 标题（如 `feat(apps): add my_first_motor demo`）与说明。
   - **命令行**：
     ```shell
     gh pr create --title "feat(apps): add my_first_motor demo" --body "## 概要
     新增 my_first_motor 示例应用。

     ## 测试
     - Web IDE Wasm 编译通过（robomaster_board_c）
     - pre-commit run 与 west format 检查通过

     ## 硬件
     已在 robomaster_board_c (STM32F407) 上烧录并通过 Live Watch 验证循环计数正常。"
     ```
   Web IDE 会直接调用 GitHub REST API 自动完成 **Fork（如需要）→ 构建 Git Tree → 创建 Commit → 推送特性分支 → 开启 PR**，并在终端输出可点击的 PR 链接！
   - 如果你修改的是通过 `west import` 挂载到 `/apps/<robot-repo>/` 的独立兵种仓，工具会自动剥离前缀并把 PR 精准路由到那个兵种仓库（也可加 `--repo owner/name --base main` 显式指定）。

> **重要避坑提示（浏览器虚拟工作区中 `git commit` 与 `gh pr create` 的分工）**：
> - **`gh pr create` / 侧边栏 `Commit & PR`** 读取的是当前工作区所有**未提交改动（`Dirty` 文件）**，直接一次性在远端创建真实 Git Commit 与 PR——因此准备发 PR 时，请在 `pre-commit run` 通过后**直接执行 `gh pr create` 或点击 `Commit & PR`**。
> - 终端里的 **`git commit -m "..."`** 是浏览器虚拟工作区的**本地会话检查点**（会将当前改动标为已提交并清空 `Dirty` 列表，记入当前会话 `git log`）。如果先执行了 `git commit -m`，再执行 `gh pr create` 会提示“工作区尚无未提交修改”。需要分次提交复杂历史时，推荐使用「打开本地文件夹」配合本机 Git，或点击命令面板 `Mambo: Export Unified Patch` 导出 `.patch` 归档。

### 7.3 PR 提交后的 CI 跟进

打开终端返回的 PR 链接，等待 GitHub Actions 自动完成 `代码格式检查`、`静态代码分析`、`native_sim 测试` 与全板卡示例编译；全部变绿后即可邀请维护者 Review 并合入！

---

## 附录：常见场景速查小抄

| 你想做什么 | 快捷面板入口 | `Mambo West` 终端命令 |
| :--- | :--- | :--- |
| 从模板新建 App（可选自动建 GitHub 仓） | 顶部 **`新建 App`** | `west new <name> [--public\|--private\|--local]` |
| 导入外部兵种 GitHub 仓 | 顶部 **`导入 GitHub`** | `west import <owner/repo> [--ref <branch>]` |
| 直挂本地文件夹 | 顶部 **`本地目录`** | — |
| GitHub 登录与令牌管理 | 顶部 GitHub 条 **`登录` / `管理`** | `gh auth login\|status\|logout` |
| 增量编译 / 带调试 / 带追踪 | `West Build` + 复选框 | `west build -b <board> [--debug\|--tracing] <app>` |
| 看 Flash/RAM 占用与大符号 | `Build Analyzer` | `west analyze` / `nm -S --size-sort build/zephyr/zephyr.elf` |
| 查芯片引脚与 DMA 冲突 | `Pinout & DTS` | `west pinout` |
| 搜改 Kconfig 并热重生成 | `Menuconfig` | `west menuconfig` |
| 安全烧录（带 24V 确认） | `West Flash` | `west flash --speed 4M` |
| 看波形 / FFT / 6D 姿态 | `RTT Plotter` | `west rtt` |
| 看彩色日志 / 发 Shell 命令 | `Target Console` | `west console` |
| 非停核实时看变量 / 改参数 | 侧边栏 `Live Watch (SWD)` | — |
| 查内存十六进制与浮点解码 | `Hex Memory` | — |
| 死机 HardFault 一键诊断 | `Crash Inspector` / `Fault 诊断` | `west fault-dump` |
| 硬件断点单步 / SVD / 线程栈 | `Debug (F5)` | `west debug` |
| 非停核火焰图 / 中断唤醒链 | `Perfetto Trace` | `west trace --mode swd\|ring\|sysview --duration 3s` |
| 解锁修改 Zephyr/HAL 源码 | 编辑器顶栏「解锁覆写」 | `west override list\|export-patch` |
| 格式化 / 规范自检 | `Pre-commit` | `west format <file>` / `pre-commit run` |
| 管理多台探针别名与切换 | `多探针切换` | `west probe` |
| 导出 / 还原可复现现场包 | `分享现场包` / `导入现场包` | `west repro export\|import` |
| 赛场无网离线准备 | `离线 PWA 预缓存` | 命令面板 `Mambo: 预缓存纯离线赛场模式 (PWA)` |
| 一键提交远端 Commit & PR | `Commit & PR` | `gh auth login` → `gh pr create --title "..."` |
| 释放被占用的 USB 探针 | 点击左下角 `USB 状态栏` | — |
