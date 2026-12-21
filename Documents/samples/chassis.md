<!-- SPDX-License-Identifier: Apache-2.0 -->

# RoboMaster Board C 三舵轮底盘

[样例](../../samples/chassis)通过 SBUS 控制底盘，使用 BMI088 更新姿态，并从 CAN2 读取六台 DJI 电机的反馈。
应用每 500 ms 调用 `chassis_get_status(chassis)`，打印机体系 `vx`、`vy`（m/s）和 `wz`（rad/s）。
首帧前或任一轮离线时显示 `Waiting for wheel feedback`。

## 构建

在配置好 Zephyr 工作区后，从 Mambo 根目录运行以下命令。

```sh
python -m pip install -r scripts/urdf/requirements.txt
west build -b robomaster_board_c -d build/chassis samples/chassis
```

Twister 的 `sample.drivers.chassis` 只编译目标板固件。运行需要实际电机、SBUS 和 IMU。

## 设备与模型

[overlay](../../samples/chassis/boards/robomaster_board_c.overlay) 只在电机节点声明 `urdf-joint`。
[robot.urdf](../../samples/chassis/robot.urdf) 以 X 向前、Y 向左、Z 向上建立模型。
舵角零位朝前，正角顺时针，舵轴指向 −Z，走轮轴在零位指向 +Y。

| DTS 轮序 | 位置 (x, y) m | M3508 走轮 | GM6020 舵向 | 舵角零偏 |
| --- | --- | --- | --- | --- |
| `steerwheel3` 前 | (0.2973, 0) | `motor_wheel2` ID 3 | `motor_steer2` ID 7 | 180° |
| `steerwheel1` 右后 | (−0.1487, −0.2575) | `motor_wheel0` ID 1 | `motor_steer0` ID 5 | 100.31° |
| `steerwheel2` 左后 | (−0.1487, 0.2575) | `motor_wheel1` ID 2 | `motor_steer1` ID 6 | 259.69° |

[正解](../urdf.md)按 `wheels` 顺序生成 3×6 矩阵。逆解沿用 DTS 的右向、前向偏移量，
换算到 URDF 为 `(offset_y, -offset_x) / 10000` 米。改动机械尺寸时需同步两处。

## 单位与控制

轮半径 5.55 cm 在 DTS 中写为 `0.0555` m。原样例直接将 `5.55` 用作转速换算的分母。
为保留原遥控输入对应的理论轮速，通道 3、1 的平移比例设为 0.07 m/s，通道 0 的偏航比例为 −0.02 rad/s，
平移加速度上限设为 0.064 m/s²。仅修改半径会使同一速度指令对应的限幅前 RPM 放大 100 倍。
上车前需核对实际舵向、轮轴方向、零偏和机械限速。
