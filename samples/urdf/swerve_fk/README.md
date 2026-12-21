<!-- SPDX-License-Identifier: Apache-2.0 -->

# 四舵轮正运动学

本例只模拟电机反馈，运行真实的舵轮和底盘驱动。应用调用 `chassis_get_status()` 读取机体速度。

## 运行

在已配置 Zephyr 4.5.1、CMSIS-DSP、RISC-V 工具链与 QEMU 的工作区，从 Mambo 仓库根目录执行。

```sh
python -m pip install -r scripts/urdf/requirements.txt
west build -b qemu_riscv32 -d build/swerve_fk samples/urdf/swerve_fk
west build -d build/swerve_fk -t run
```

本例无需电机、CAN 总线或开发板。打印结果后可按 Ctrl+A，再按 X 退出 QEMU。
也可用 `west twister -T samples/urdf/swerve_fk -p qemu_riscv32 --inline-logs` 自动校验输出。

```text
vx=0.600 m/s  vy=0.300 m/s  wz=1.000 rad/s
Swerve FK PASS
```

## 数据从哪里来

1. [robot.urdf](robot.urdf) 定义四个舵轴位置和走轮轴向。车体系 X 向前，Y 向左，Z 向上。
2. [app.overlay](app.overlay) 用 `urdf-joint` 绑定电机。`wheels` 决定轮序，offset cells 供原有逆解使用。
3. 构建时，[底盘生成器](../../../dts/bindings/chassis/ares,chassis.gen.py)将轮轴方向和舵轴符号合入正解矩阵。
   `CHASSIS_INIT` 将矩阵绑定到设备的只读配置。
4. [模拟电机](src/mock_motors.c)提供固定的角度和 RPM。舵轮驱动扣除左前轮 10° 的零偏，并保留右侧走轮的负速度。
5. 底盘线程每 8 ms 用实测值做正解。[应用](src/main.c)等待首个有效结果并检查 `speedX`、`speedY`、`gyro`。

右前轮的轮轴指向 −Y，舵轴指向 −Z。轮速 −1 m/s、舵角 323.13° 对应车体系速度 (0.8, 0.6) m/s。
只将 `fr_drive` 的轴向改成 `0 1 0`，保持模拟读数不变，重新构建应输出 `Swerve FK FAIL`。

本例使用占位 CAN 配置，不能直接驱动实车。接入真实电机时，将 `wheel-radius` 设为米，
校准零偏和编码器方向，使正读数与关节轴的正转方向一致。轴向已由模型处理，避免二次反转。
