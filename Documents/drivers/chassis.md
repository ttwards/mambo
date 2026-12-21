# 底盘

## 概览

底盘子系统是在 `wheel` API 之上实现的整车体运动层。它接收平面速度、偏航角速度目标或目标偏航角，再将这些请求解析为每个轮子的转速与转向角命令。

实现位置：

- `include/zephyr/drivers/chassis.h`
- `drivers/chassis/chassis.c`
- `drivers/chassis/chassis.h`
- `dts/bindings/chassis/ares,chassis.yaml`

当前底盘驱动本身不直接处理 CAN、UART 或任何电机协议。它将所有执行输出委托给 `wheel` 设备。

## 设备模型

公共类型为 `struct chassis_driver_api`，对外暴露为一个 Zephyr 设备。

每个实例的运行时状态保存在 `chassis_data_t` 中：

- 当前与上一次时间戳
- 目标状态请求
- 斜坡限制后的目标状态
- 上报的底盘状态
- 从编译期轮位派生的静止对齐角和距离
- 传感器快照（`struct pos_data`）
- 使能、角度控制、跟踪角度和静态角度标志

静态配置保存在 `chassis_cfg_t` 中：

- `angle_pid`
- `wheels[]`
- 轮子位置偏移
- `max_lin_accel`
- `max_gyro`

`CHASSIS_WHEEL_COUNT` 来自实例 0 的 `wheels` 属性长度。当前实现实际仅假设存在单个底盘实例。

## 公共接口

导出的 API 声明在 `include/zephyr/drivers/chassis.h`。

### 命令接口

- `chassis_set_speed(dev, speedX, speedY)`
- `chassis_set_angle(dev, angle)`
- `chassis_set_gyro(dev, gyro)`
- `chassis_set_static(dev, static_angle)`

`chassis_set_speed()` 使用应用侧惯例的机体坐标系：

- `+X` 向前
- `+Y` 向左

`drivers/chassis/chassis.c` 中的求解器会在进入轮速解析前，将该坐标系内部旋转到自身定义的前进/右向坐标系。

`chassis_set_angle()` 启用基于配置 PID 的闭环偏航控制。
`chassis_set_gyro()` 关闭角度控制并直接下发角速度。

`chassis_set_static()` 请求静态轮对齐。其会清除平移目标，并在内部设定速度未降到硬编码阈值前返回 `-EBUSY`。

### 状态接口

- `chassis_get_status(dev)`

返回值指向驱动维护的 `chassis_status_t`。底盘线程会更新它，指针不提供跨周期的原子快照。

所有舵轮同轴时，`CHASSIS_INIT` 静态绑定逆解偏移和 `rolling_fk`，每个使能周期使用 `wheel_get_speed()` 的有符号轮速和校准舵角。
存在偏置舵轮时，驱动在下发指令前读取各轮状态，正逆解共用该周期的舵角和舵速。
两种路径均输出机体速度，X 向前、Y 向左、Z 向上。

- `speedX` 和 `speedY` 为 m/s，`gyro` 为绕 +Z 的角速度（rad/s）。`angle` 不由正解积分。
- 首次反馈前、任一轮离线或读数无效时，这三个字段为 `NaN`，反馈恢复后自动重算。底盘禁用时停止更新。
- 偏置模式下，轮子离线、读数无效或偏置轮的舵速非有限值时，本周期向全部走轮下发零速。
  轮心重合导致偏航不可观测时，速度反馈为 `NaN`，仍允许转舵恢复可观测性。
- 麦轮等没有舵轮正解模型的设备仍使用 DTS 偏移做逆解，三个速度字段保持为零。

参见[三舵轮样例](../samples/chassis.md)和[坐标约定](../urdf.md)。

### 公共头文件中的辅助例程

该头文件还对仓内应用暴露了两个静态助手函数：

- `chassis_update_sensor(dev, pos_data)`
- `chassis_set_enabled(dev, enabled)`

它们不是系统调用接口，但因现有应用直接调用，属于实际集成面的一部分。

`chassis_update_sensor()` 会将偏航、加速度和陀螺数据写入设备状态，并通过加 360 度的方式规范化负偏航值。

`chassis_set_enabled()` 用于切换输出生成。关闭底盘时，会对每个已配置轮子调用一次 `wheel_disable()`。

## Devicetree 绑定

绑定文件：`dts/bindings/chassis/ares,chassis.yaml`

兼容字符串：

- `ares,chassis`

属性：

- `wheels`（必需，`phandle-array`）
- `angle-pid`（必需，`phandle`）
- `speed-limit`（可选，`string`）
- `track_angle`（可选，`boolean`）
- `max_gyro`（可选，`string`）
- `max_linear_accel`（可选，`string`）

`wheels` 属性使用轮子绑定定义的 `wheel-cells`：

- `offset_x`
- `offset_y`

默认使用 DTS 中向右、向前的有符号偏移量（0.1 mm），编译期换算为米。
启用 `CONFIG_MAMBO_URDF` 且整套电机已绑定时，正解和逆解都采用 URDF 轮位。
此时可用 `URDF_WHEEL(label)` 仅指定轮序。详见[两种写法](../urdf.md)。

当前代码消费的字段：

- `wheels`
- `angle-pid`
- `track_angle`
- `max_gyro`
- `max_linear_accel`

`speed-limit` 在绑定中定义，但当前驱动未使用。

## 构建与配置入口

Kconfig：

- `drivers/Kconfig`
- `drivers/chassis/Kconfig`

相关符号：

- `CONFIG_CHASSIS`
- `CONFIG_CHASSIS_INIT_PRIORITY`
- `CONFIG_CHASSIS_LOG_LEVEL`
- `CONFIG_CHASSIS_LATENCY_TRACE`
- `CONFIG_CHASSIS_LATENCY_TRACE_LOG_INTERVAL_MS`

`CONFIG_CHASSIS` 会选择 `CONFIG_WHEEL`。

构建入口：

- `drivers/CMakeLists.txt`
- `drivers/chassis/CMakeLists.txt`

当 `CONFIG_CHASSIS=y` 时，`drivers/chassis/` 会参与编译。

## 运行时行为

### 初始化

`cchassis_init()`：

- 计算每个轮子相对底盘中心的角度
- 计算每个轮子到底盘中心的距离
- 初始化时间戳
- 启动初始延时 100 ms、周期 8 ms 的全局定时器

定时器仅在底盘使能时才向信号量发布。

### 工作线程

求解器运行在静态定义的 `chassis_thread` 中。

当前实现要点如下：

- 线程按 `DT_DRV_INST(0)` 定义
- 在 `enabled` 变为 `true` 前持续旋转等待
- 禁用时重复发送 `wheel_set_static(..., 90.0f)`
- 激活后等待 `chassis_sem`

每个周期执行：

1. 更新时间戳
2. 若角度控制开启且传感器偏航有效，计算偏航误差
3. 按 `max_lin_accel` 进行平移设定值斜坡限制
4. 直接计算或通过 `pid_calc_in()` 计算偏航速率设定值
5. 将偏航速率限制到 `max_gyro`
6. 使用 `cchassis_resolve()` 解析轮子命令。含偏置轮的底盘在此步骤先用当前轮心和转舵速度计算实测速度
7. 全同轴舵轮底盘通过固定矩阵更新机体速度

### 轮子解析

对每个轮子求解时，流程为：

- 根据轮子偏移与底盘陀螺输入计算旋转速度分量
- 当开启 `track_angle` 时，可选地将平移指令按当前偏航旋转
- 计算速度幅值与转向角
- 同轴模式调用 `wheel_set_speed()`。偏置模式由底盘选定物理解后直接下发对应舵角和有符号轮速，详见[偏置舵轮](../urdf.md#偏置舵轮)

在开启 `static_angle` 且平移速度接近 0 时，先尝试 `wheel_set_static()`。若返回错误，则回退到 `wheel_set_speed(..., 0, angle_to_center)`。

## 错误处理与边界条件

- 若驱动未实现，`chassis_get_status()` 返回 `NULL`。
- 若驱动 API 缺失，`chassis_set_static()` 返回 `-ENOSYS`。
- `cchassis_set_static()` 若底盘未足够减速返回 `-EBUSY`。
- 当传感器偏航为 `NaN` 时跳过偏航控制。
- 偏航误差低于 `0.8` 度时按 0 处理。
- 平移动作包含加速度限制；当 `track_angle` 关闭时会叠加向心项。
- 实现采用单一全局定时器与信号量，这是对多实例扩展的现实约束。

## 集成点

- 轮子设备必须实现 `wheel_set_speed()`
- 当轮子驱动实现 `wheel_set_static()` 时，静态定位效果更好
- 偏航控制要求有效 PID 实例，并通过 `chassis_update_sensor()` 提供稳定的传感器更新

## 示例与验证

主要示例：

- `samples/chassis`

关键文件：

- `samples/chassis/src/main.c`
- `samples/chassis/boards/robomaster_board_c.overlay`

示例展示内容：

- 使用 `chassis_set_speed()` 映射 SBUS 输入
- 使用 `chassis_set_gyro()` 映射 SBUS 偏航命令
- 使用 `chassis_set_enabled()` 显式使能/去使能
- 使用 `chassis_get_status()` 读取三舵轮正解反馈

`tests/native_sim/wheel_chassis` 覆盖命令和逆解，`tests/native_sim/urdf` 覆盖同轴正解及离线恢复，`tests/native_sim/urdf_offset` 覆盖混合轮组的正逆解与退化情况。
