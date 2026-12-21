<p align="right">
  <a href="README.md.eng">English</a>
</p>

<p align="center">
  <img src="assets/logo.svg" width="620" alt="Mambo">
</p>

<p align="center">
  <a href="https://github.com/ttwards/mambo/actions/workflows/ci.yml"><img src="https://img.shields.io/github/actions/workflow/status/ttwards/mambo/ci.yml?branch=master&style=for-the-badge&label=CI&logo=githubactions&logoColor=white" alt="CI"></a>
  <a href="https://captainkaz.github.io/hajimi/"><img src="https://img.shields.io/badge/HAJIMI_Web_IDE-Online-007ACC?style=for-the-badge&logo=visualstudiocode&logoColor=white" alt="HAJIMI Web IDE"></a>
  <a href="https://opensource.org/license/mit/"><img src="https://img.shields.io/badge/license-MIT-blue?style=for-the-badge" alt="MIT License"></a>
  <a href="https://github.com/ttwards/mambo/stargazers"><img src="https://img.shields.io/github/stars/ttwards/mambo?style=for-the-badge&logo=github&label=Stars" alt="Stars"></a>
  <a href="https://github.com/ttwards/mambo/forks"><img src="https://img.shields.io/github/forks/ttwards/mambo?style=for-the-badge&logo=github&label=Forks" alt="Forks"></a>
</p>

Mambo 是一个面向机器人下位机开发的 Zephyr RTOS 模块。项目通过设备树描述电机、底盘、传感器、通信接口等硬件关系，并提供对应的驱动、协议库和样例程序。

## 项目结构

- `boards/`: 自定义开发板定义。
- `dts/bindings/`: 驱动和模块使用的设备树绑定。
- `drivers/`: 电机、底盘、传感器、VCAN、SBUS 等 Zephyr 驱动。
- `lib/ares/`: ARES 通信、协议、IMU 算法和板级辅助库。
- `samples/`: 可直接构建的示例应用。
- `template/`: 新应用模板。
- `Documents/`: 设计说明和专项文档。
- **独立 Web IDE 仓库**：[CaptainKAZ/hajimi](https://github.com/CaptainKAZ/hajimi)（**HAJIMI** — *Hostless AI-native JTAG & Inspection Mambo IDE*）。

整体结构可参考 `structure.png`，设备树描述示例可参考 `example.dts`。

## 环境准备

### 方式一：零安装浏览器端 Web IDE — HAJIMI（快速上手）

Mambo 的零安装浏览器端开发环境已独立维护于 **[CaptainKAZ/hajimi](https://github.com/CaptainKAZ/hajimi)**（**HAJIMI** — **`H`ostless `A`I-native `J`TAG & `I`nspection `M`ambo `I`DE**）。

直接打开 **[HAJIMI Web IDE](https://captainkaz.github.io/hajimi/)**，无需在本地安装 Zephyr SDK、`west` 或交叉编译工具链，即可在浏览器中完成代码编辑、Wasm 增量编译（支持 `robomaster_board_c`、`robomaster_board_a`、`dm_mc02`）、WebUSB/WebHID 烧录、Web GDB 真机调试、Perfetto 追踪与 ARES Plotter 实时波形/FFT 调试。

<p align="center">
  <img src="assets/web-ide/workbench-overview.png" width="920" alt="HAJIMI Web IDE 实机工作台截图">
</p>
<p align="center"><sub>HAJIMI Web IDE 实机运行截图（16:9）：左侧一键新建 App / 导入 GitHub / 本地目录 / 构建烧录面板、右侧标准 Zephyr 源码编辑器、底部 Mambo West 交互终端</sub></p>

- **独立源码与 Issue 仓库**：[https://github.com/CaptainKAZ/hajimi](https://github.com/CaptainKAZ/hajimi)
- **推荐浏览器**：桌面端 Chrome / Edge（HTTPS 或 `http://localhost`）。
- **探针驱动**：Windows 使用 ST-Link 需用 Zadig 将调试接口绑定为 WinUSB，CMSIS-DAP（WebHID）免驱；macOS 免驱；Linux 按需配置 ST-Link/CMSIS-DAP `udev` 规则。
- **新手零基础实战教程**：见 [HAJIMI Tutorial](https://github.com/CaptainKAZ/hajimi/blob/main/docs/web-ide-tutorial.md)（本仓存档：[Documents/platform/web-ide-tutorial.md](Documents/platform/web-ide-tutorial.md)）。
- **AI Agent 纯文本直连手册**：见 [HAJIMI AI Connect](https://github.com/CaptainKAZ/hajimi/blob/main/docs/web-ide-ai-connect.txt)。
- **完整架构与使用参考**：见 [HAJIMI Docs](https://github.com/CaptainKAZ/hajimi/blob/main/docs/web-ide.md)。

### 方式二：本地原生 Linux / WSL 开发环境（完整 Zephyr/West 工作流）

当需要修改三层 Board SDK 之外的 Kconfig/设备树、构建其他目标板或运行完整 CI/测试套件时，使用本地原生环境。

以下命令以 Ubuntu 22.04/24.04 为例：

```shell
sudo apt update
sudo apt install --no-install-recommends git cmake ninja-build gperf \
  ccache dfu-util device-tree-compiler wget \
  python3-dev python3-pip python3-setuptools python3-tk python3-wheel \
  xz-utils file make gcc gcc-multilib g++-multilib libsdl2-dev libmagic1
```

建议在虚拟环境中安装 West 和 Zephyr 的 Python 依赖：

```shell
python3 -m venv .venv
source .venv/bin/activate
python3 -m pip install --upgrade pip wheel
python3 -m pip install west
```

如果本机已有受管理的 Python 环境，也可以使用等价的 venv、pipx 或系统包管理方案；建议避免把 Zephyr 构建依赖混入全局 Python 环境。

## 初始化工作区

```shell
west init -m https://github.com/ttwards/mambo --mr master my-workspace
cd my-workspace
west update
python3 -m pip install -r zephyr/scripts/requirements.txt
west zephyr-export
west sdk install -t arm-zephyr-eabi
```

初始化完成后，工作区根目录包含以下项目目录：

- `mambo/`: 当前 manifest repository。
- `zephyr/`: `west.yml` 固定的 Zephyr 源码。
- `modules/hal/cmsis/`
- `modules/hal/cmsis_6/`
- `modules/lib/cmsis-dsp/`
- `modules/hal/st/`
- `modules/hal/stm32/`
- `modules/debug/segger/`
- `bootloader/mcuboot/`

`west sdk install -t arm-zephyr-eabi` 只安装当前 ARM Cortex-M 目标所需的 GNU 工具链。需要构建其他架构时，再按 Zephyr SDK 文档补充对应 toolchain。

## 构建与烧录

构建 Robomaster Board C 上的 DJI M3508 示例：

```shell
cd mambo
west build -b robomaster_board_c samples/motor/dji_m3508_demo
```

烧录：

```shell
west flash
```

默认 runner 取决于开发板配置。需要指定调试器时可使用：

```shell
west flash --runner stlink
west flash --runner jlink
```

其他样例可按相同方式构建，例如：

```shell
west build -b dm_mc02 samples/motor/dm_demo
west build -b robomaster_board_c samples/vcan/vcan_host_demo
```

## 开发工具

项目提供 pre-commit 配置和 GitHub Actions CI。首次开发前建议安装 hooks：

```shell
./setup-precommit.sh
```

手动运行检查：

```shell
pre-commit run --all-files
```

VS Code 示例配置位于 `VSC_sample_configs/`（含推荐扩展 `extensions.json`），零安装浏览器端环境见 [Mambo Web IDE](https://ttwards.github.io/mambo/) 与 [Documents/platform/web-ide.md](Documents/platform/web-ide.md)。贡献流程和提交规范见 [CONTRIBUTING.md](CONTRIBUTING.md)。

## Codex Skill

仓库在 [`skills/mambo`](skills/mambo/SKILL.md) 内置了面向 Mambo 的 Agentic Embedded Skill，用于指导 AI Agent 配置 Mambo/Zephyr 环境、编写最小可验证程序，并协同 `robomaster_board_c`、`robomaster_board_a`、`dm_mc02`、Mambo Web IDE（27 个 MCP 工具）、CMSIS-DAP/ST-Link、AresPlot / ARES Plotter 和串口采集工具进行安全调试。

从仓库根目录将 Skill 链接到个人 Codex 技能目录：

```shell
mkdir -p "${CODEX_HOME:-$HOME/.codex}/skills"
ln -s "$PWD/skills/mambo" "${CODEX_HOME:-$HOME/.codex}/skills/mambo"
```

安装后可通过 `$mambo` 调用。默认使用新生模式，以简单中文逐步解释并核对构建、接线和运行证据；明确说“专家模式”或“老手模式”后，才会切换为更精简的批量诊断。两种模式都不会在未授权时烧录固件、写目标内存、连接调试探针或启用执行器电源。

Skill 同时提供 Web IDE MCP 速查表、只读 AresPlot CSV 采集、按时间区间绘图、JSON 配置示例和 DM-MC02 V1.1 使用说明书，详见 [`skills/mambo/references`](skills/mambo/references) 与 [`skills/mambo/scripts`](skills/mambo/scripts)。

## 文档

- 文档入口：[Documents/README.md](Documents/README.md)
- 模块参考：[Documents/modules.md](Documents/modules.md)
- 公共 API 参考：[Documents/api-reference.md](Documents/api-reference.md)
- 设备树参考：[Documents/devicetree-reference.md](Documents/devicetree-reference.md)
- Web IDE（零安装浏览器端）：[Documents/platform/web-ide.md](Documents/platform/web-ide.md)
- CI 与测试：[Documents/tests/README.md](Documents/tests/README.md)
- Motor 架构：[Documents/motor/architecture.md](Documents/motor/architecture.md)
- 样例使用说明：各 `samples/**/README.*`
