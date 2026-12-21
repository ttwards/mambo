<!-- SPDX-License-Identifier: Apache-2.0 -->

# 四舵轮正运动学

本例用四组模拟轮速和舵角还原底盘的平移速度与偏航角速度。右侧走轮的轴向与左侧相反，
所以右轮向前滚动时读数为负。应用通过 `MAMBO_URDF` 取到轴向、轮位和正解矩阵。

## 运行

在已配置 Zephyr 4.5.1、RISC-V 工具链与 QEMU 的工作区，从 Mambo 仓库根目录执行。

```sh
python -m pip install -r scripts/urdf/requirements.txt
west build -b qemu_riscv32 -d build/swerve_fk samples/urdf/swerve_fk
west build -d build/swerve_fk -t run
```

本例无需电机、CAN 总线或开发板。打印结果后可按 Ctrl+A，再按 X 退出 QEMU。
也可用 `west twister -T samples/urdf/swerve_fk -p qemu_riscv32 --inline-logs` 自动校验输出。

```text
fl  xy=(0.30, 0.20) m  axle_y=1
fr  xy=(0.30, -0.20) m  axle_y=-1
rl  xy=(-0.30, 0.20) m  axle_y=1
rr  xy=(-0.30, -0.20) m  axle_y=-1
vx=0.600 m/s  vy=0.300 m/s  wz=1.000 rad/s
Swerve FK PASS
```

## 数据从哪里来

1. [robot.urdf](robot.urdf) 定义四个舵轴位置和走轮轴向。车体系 X 向前，Y 向左，Z 向上。
2. [app.overlay](app.overlay) 将 DJI 舵向电机和 VESC 走轮电机通过 `urdf-joint` 绑定到关节。
   `wheels` 的顺序为左前、右前、左后、右后。占位总线、PID、硬件参数和旧版 offset cell 仅用于仿真。
3. [src/main.c](src/main.c) 按 `wheels` 顺序取得各轮的 `position` 和走轮的 `axis`。
   零位正滚动方向等于轮轴与 +Z 的叉积。按实测舵角旋转该方向，再乘带符号的线速度，得到每轮的速度分量。
   将四对分量依次排列，左乘 `MAMBO_URDF(BASE, fk)` 给出的 3×8 矩阵。

例如右前轮的轴向为 −Y，零位正滚动方向为 −X。读数为 −1 m/s、舵角为 0.6435 rad，
换算到车体系得到 (0.8, 0.6) m/s。输入已经过零位校准，带符号线速度保留轮轴的旋转方向。

## 修改示例

只把 `fr_drive` 的轴向改为 `0 1 0`，保持模拟读数不变，重新构建并运行。
右前轮的速度会反向，自检输出 `Swerve FK FAIL`。恢复轴向后应重新通过。

接入实际读数时，按 `wheels` 顺序向 `forward_kinematics()` 传入同一时刻的轮速（m/s）与舵角（rad）。
若上游已修正左右轮方向，需统一符号约定，避免重复反转。示例不启动硬件驱动，不可直接用作实车配置。
