<!-- SPDX-License-Identifier: Apache-2.0 -->

# 从 URDF 和设备树导出设备常量

设备 binding 旁的 `.gen.py` 决定计算模型和导出字段。应用无需 Python 脚本或逐设备注册。
驱动或应用可用 `MAMBO_URDF_HAS(node_id, field)` 判断字段是否存在，再用 `MAMBO_URDF(node_id, field)` 取初始化器。

## 启用

在 Zephyr 构建使用的 Python 环境中，从 Mambo 根目录安装可选依赖。

```sh
python -m pip install -r scripts/urdf/requirements.txt
```

在应用的 `prj.conf` 中设置 `CONFIG_MAMBO_URDF=y`，将展开后的 `robot.urdf` 放在应用根目录。
可通过 CMake 变量 `MAMBO_URDF_FILE` 覆盖模型路径。默认关闭时，`CONFIG_CHASSIS=y` 仍会运行生成器，
直接从 DTS 读取轮位，无需 URDF 文件、urchin 或 NumPy。

构建机上的 [urchin](https://pypi.org/project/urchin/) 负责 URDF 解析、刚体树校验与零位正运动学。
`ctx.frames.robot` 是上游 URDF 对象，`ctx.frames.poses[link_name]` 为根坐标系下的 4×4 零位变换。
资产按需加载，求解无需渲染。请使用符合 URDF 规范的关节、非零轴向和单位。长度为米，角度为弧度。

## 在 C 中使用

在 DTS 的电机节点添加 `urdf-joint`，取值为模型中的关节名，例如 `&motor_wheel2 { urdf-joint = "front_drive"; };`。
构建时，每个启用的设备实例从自己的生成规则获得字段。电机和舵轮的坐标和轴向均使用 URDF 根坐标系。

| 设备 | 宏字段 | 初始化器 |
| --- | --- | --- |
| 已绑定电机 | `position`、`axis` | 各为 3 个 float，表示关节零位位置和轴向 |
| `ares,steerwheel` | `position` | 舵轴平面位置，2 个 float |
| 偏置舵轮 | `wheel_offset` | 从舵轴到轮心沿滚动方向、左向的偏移 `(a, b)`，单位 m |
| `ares,chassis` | `offset_x`、`offset_y` | 逆解使用的右向、前向偏移数组，单位为米 |
| 含偏置轮的底盘 | `offset_geometry` | 每轮一行 `(a, b, tx₀, ty₀, σ)`，含零位滚动方向及舵轴符号 |
| 全同轴舵轮底盘 | `fk`、`rolling_fk` | 分别接收车体系速度分量和舵轮局部速度分量，均为 3 × (2 × 轮数) |

```c
#include <mambo/urdf.h>

static const float axis[3] = MAMBO_URDF(DT_NODELABEL(motor_wheel2), axis);
static const float xy[2] = MAMBO_URDF(DT_NODELABEL(steerwheel3), position);

#define BASE DT_NODELABEL(chassis)
#if MAMBO_URDF_HAS(BASE, fk)
static const float fk[3][2 * DT_PROP_LEN(BASE, wheels)] = MAMBO_URDF(BASE, fk);
#endif
```

生成头文件只包含宏。未引用的字段不会在固件中分配数组。启用的设备在构建阶段完成校验，
即使 C 代码未引用相关字段。未绑定的电机和舵轮不导出关节信息。

## 舵轮正逆解共用轮位

`wheels` 同时决定逆解数组的下标和正解矩阵的列序。每个舵轮保留 `#wheel-cells = <2>;`。
整套舵轮都绑定时，构建器从 URDF 读取舵轴零位 `(x, y)`，为逆解生成 `(-y, x)`，
并忽略旧 DTS 中的偏移量。新配置可用宏省略数值。

```dts
#include <mambo/dt-bindings/chassis.h>

&chassis {
    wheels = URDF_WHEEL(fl), URDF_WHEEL(fr), URDF_WHEEL(rl), URDF_WHEEL(rr);
};
```

关闭 URDF 或整套电机都未绑定时，直接使用原有的 DTS。两个有符号 cell 表示向右、向前的距离，
单位 0.1 mm。换算到车体系为 `(offset_y, -offset_x) / 10000` 米。此时零舵角朝前，正舵角向右。

```dts
&chassis {
    wheels = <&fl (-2000) 2500>, <&fr 2000 2500>,
             <&rl (-2000) (-2500)>, <&rr 2000 (-2500)>;
};
```

`URDF_WHEEL` 预留两个 `INT32_MIN` 作为占位。缺少模型时构建失败，真实的 `0 0` 仍表示原点。
启用 URDF 后，部分绑定、未知关节和禁用的依赖都会报错。同轴轮组的轮位全部重合时构建失败。

`ares,chassis` 的 `wheels` 决定轮序。`ares,steerwheel` 依次解析 `steer-motor` 和 `wheel-motor`，
检查转向轴竖直、轮轴水平。**走轮关节原点约定为轮心**，不要只在 `visual` 或 `collision` 中偏移网格。
从根到轮心仅允许这两个独立活动关节，允许中间有固定安装座。两种模型都假设平面纯滚动，不适用于麦轮。

### 同轴舵轮

所有轮心与舵轴的平面距离均不超过 `1e-7 m` 时，直接使用固定矩阵。仅有高度差也属于这种情况。
每轮的两行平面约束为 `[1, 0, -y]` 和 `[0, 1, x]`。
生成器以轮位均值为中心求角速度，再将平移速度换回底盘原点。两种配置共用同一个等权伪逆闭式解，
[测试](../tests/urdf/test_models.py)使用 NumPy 的 `pinv` 独立校验。

示例根坐标系 `base_link` 的 X 向前、Y 向左、Z 向上。两个矩阵都输出 `[vx, vy, ωz]`。

- `fk` 直接左乘根坐标系下各轮的 `[vx₀, vy₀, …]`。
- `rolling_fk` 将零位滚动方向（轮轴 × +Z）和舵轴正方向预先并入 `fk`。输入为各轮的
  `[s₀ cos δ₀, s₀ sin δ₀, …]`，s 是有符号轮速（m/s），δ 是绕 URDF 舵轴的校准舵角，计算时换为弧度。

[底盘驱动](drivers/chassis.md)通过设备实例宏静态绑定两组偏移和 `rolling_fk`。逆解下发的舵角仍约定零位朝前、正向朝右。
[三舵轮样例](samples/chassis.md)通过 `chassis_get_status()` 读取 CAN2 上六台 DJI 电机的正解结果。另见[四舵轮回归测试](../tests/native_sim/urdf)。

### 偏置舵轮

[混合轮组示例](../tests/native_sim/urdf_offset/robot.urdf)的左前轮在舵轴下经过一个旋转 90° 的固定安装座。
构建器用零位变换求出轮心与舵轴之差，投影到滚动方向及其左向。该轮得到 `a = 0.04 m`、`b = 0.03 m`。
不需要新 DTS 属性。只要一轮有偏置，整车就用 `offset_geometry` 替代固定正解矩阵。
纯 DTS 模式保留同轴假设。两种求解器在编译期选择。

以 +Z 逆时针为正，`J(x, y) = (-y, x)`。舵轴位置为 `p`，滚动单位向量为 `t`，
轮心偏移为 `d = a t + b Jt`。由零位方向绕 +Z 旋转 `σδ` 得到 `t`，其中 `σ` 是 URDF 舵轴符号，
`δ` 是经过方向和零偏校正的舵角。偏置舵轮必须提供舵轴输出端的实测转速，驱动将其转成相对底盘的角速度 `r`（rad/s，含 `σ`）。

- **正解**用当帧轮心 `p + d` 和速度 `s t − r Jd` 等权拟合车体速度，`s` 为有符号轮速。
  通过在线更新均值、离差平方和与叉积求解，无需逐帧做矩阵求逆。
- **逆解**用目标偏航角速度 `ω` 和当帧舵速得到 `h = ω + r`。给定目标舵轴速度 `u = v + ω Jp`，
  目标滚动方向满足 `u = q t − h a Jt`，走轮速度为 `q − h b`。
  两个候选根 `q = ±√(|u|² − (h a)²)` 对应不同轮心，选择更接近当前舵向的解，走轮驱动不再二次翻转。
- 当 `|h a| > |u|` 时当前舵速下没有精确纯滚动解。驱动取 `q = 0`，选择使横向误差最小的舵向。
  舵轴目标速度接近零时保持当前舵向，并保留 `−h b` 的走轮补偿。显式静止锁轮仍执行锁轮命令。
  这是按实测舵速计算的瞬时目标，未模拟舵电机跟踪延迟或轮胎打滑。

## 构建和扩展

Zephyr 负责合并 DTS、匹配 binding。Mambo 从本次构建的 `edt.pickle` 获取节点。
`ctx.resolve(node)` 优先加载 `node.binding_path` 同名的 `.gen.py`，其次匹配直接包含的共享 binding。
匹配到多个共享规则时应提供具体 binding 的规则。设备规则可以定义两个函数。

- `generate(ctx, node)` 返回 Python 模型。通过 `ctx.resolve(other_node)` 获取依赖，结果按节点缓存，
  循环依赖会报告节点路径。返回 `None` 表示该设备未绑定模型。传入 `optional=True` 可将没有生成规则的依赖视为未绑定，禁用设备和模型错误仍会报错。
- 可选的 `emit(ctx, node, model)` 按需产出 `(字段名, 数值)`。没有 `emit` 的规则只供其他设备依赖。
  字段名须为 C 标识符，同一设备上不可重复。生成器统一将有限标量、向量和矩阵转换为单精度初始化器。

例如 [底盘规则](../dts/bindings/chassis/ares,chassis.gen.py) 中导出逆解偏移的部分。

```python
def emit(ctx, node, model):
    yield "offset_x", [-y for x, y in model.positions]
    yield "offset_y", [x for x, y in model.positions]
```

使用可信的模块规则与构建目录。CMake 跟踪 EDT、URDF 和生成规则。
`node.dep_ordinal` 与 `DT_DEP_ORD` 在同一构建中配对，不能持久化。升级 Zephyr 时需复测 EDT 接口。

## 校验

在安装上述依赖及 Zephyr 测试依赖后，从模块根目录执行。native_sim 需要 Linux。

```sh
python -B -m unittest discover -s tests/urdf
west twister -T tests/native_sim/urdf -T tests/native_sim/urdf_offset --platform native_sim/native/64 --inline-logs
```
