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

`wheels` 用 `URDF_WHEEL(label)` 指定轮序。只需在 `robot.urdf` 修改舵轴位置，
构建时会同步生成逆解偏移和 3×6 正解矩阵。
若关闭 URDF，需将宏替换为[带实际偏移的 DTS 引用](../urdf.md)，如前轮 `<&steerwheel3 0 2973>`。

## 单位与控制

样例采用 R1 的轮半径、遥控倍率和加速度上限，保留 Board C 样例的 CAN2 接线、轮位、舵角零偏和摇杆方向。
轮半径为 `0.0555` m（5.55 cm），平移加速度上限为 6 m/s²。
SBUS 通道 3、1 分别控制 X、Y，单轴满杆目标为 2 m/s。通道 0 的偏航倍率为 −3.5 rad/s。
单轴满杆直行时，理论走轮转速约为 344 RPM，按减速比 15.7647 折算的电机转速约为 5425 RPM。
上车前需核对实际舵向、轮轴方向、零偏和机械限速。
