<!-- SPDX-License-Identifier: Apache-2.0 -->

# 从 URDF 和设备树生成舵轮正解

在应用的 `prj.conf` 中开启 `CONFIG_MAMBO_URDF=y`。默认关闭，关闭时不读取模型。
模型默认为应用目录的 `robot.urdf`，可通过 CMake 变量 `MAMBO_URDF_FILE` 指定另一份展开后的 URDF。
使用仓库指定的 Zephyr 4.5.1 和 Python 3.12 以上版本，无需额外的数值计算包。

## 绑定

在转向和走轮电机节点上各指定一个关节名。以下片段假定已有电机节点和轮组。

```dts
&sfl { urdf-joint = "fl_steer"; };
&dfl { urdf-joint = "fl_drive"; };
```

`ares,chassis` 的 `wheels` 顺序决定输入顺序。每个 `ares,steerwheel` 的 `steer-motor` 和
`wheel-motor` 分别指向这两个电机。无需给 URDF 增加设备属性，也无需逐个设备注册 CMake 规则。
示例见 [app.overlay](../tests/native_sim/urdf/app.overlay) 和 [robot.urdf](../tests/native_sim/urdf/robot.urdf)。

## 使用生成的常量

```c
#include <mambo/urdf.h>

#define BASE DT_NODELABEL(chassis)
static const float fk[3][2 * DT_PROP_LEN(BASE, wheels)] = MAMBO_CHASSIS_FK(BASE);
```

`MAMBO_CHASSIS_FK` 接受设备树节点标识符，也可在驱动中传 `DT_DRV_INST(i)`。
矩阵乘以按轮序排列的车体系速度向量 `[s₀ cos θ₀, s₀ sin θ₀, …]`，得到
`[vx, vy, ωz]`。s 是带符号的滚动线速度，单位 m/s。θ 是实际滚动方向相对 +X 的角度。
`base_link` 采用 X 向前、Y 向左、Z 向上，正偏航为逆时针，角速度单位 rad/s。

假设底盘平面运动、纯滚动、各轮等权。转向轴固连在底盘上，走轮关节原点约定在轮心。
从 `base_link` 到轮心仅允许转向和走轮两个独立活动关节，中间可插入固定关节。
舵轴竖直并穿过轮心，走轮轴水平。模型使用零位关节变换，长度为米，角度为弧度。
启用时，每个可用的 `ares,chassis` 都必须满足这些条件。麦轮、动态偏置或缺失关节会导致构建失败。

仅正解初始化器使用 URDF。现有控制驱动仍使用 `wheels` 的两个 offset cell，仍须按原驱动坐标系正确填写。
测试中的零值只用于未启动驱动的夹具。该选项不会自动接入里程计、改变控制指令或启用多底盘线程。

## 扩展生成规则

Zephyr 合并 DTS、匹配 binding 后，Mambo 读取本次可信构建的 `edt.pickle`。
生成器优先使用 `node.binding_path` 对应的同名 `.gen.py`，其次查找 binding 直接包含的共享文件。
只执行本模块 `dts/bindings` 内的脚本。若多个共享规则同时匹配，需用具体 binding 的规则消除歧义。

- `generate(ctx, node)` 通过 `ctx.resolve(other_node)` 取得依赖的 Python 模型。
  按节点路径缓存成功结果，循环依赖会报告路径。电机返回关节，舵轮返回关节名和舵轴坐标。
- 可选的 `emit(ctx, node, model)` 返回 C 声明或宏。带有该函数的启用节点是输出入口。
  所有入口求值完成后才统一输出。当前只有底盘输出伪逆矩阵，电机和舵轮留在构建端。
- 构建将 `node.dep_ordinal` 与同一构建的 `DT_DEP_ORD` 配对。序号可能随设备树改变，不能持久化。
  新增或修改规则、模型或 EDT 会触发重新生成。升级 Zephyr 后须复测 EDT 接口。

## 校验

在模块根目录执行以下命令。native_sim 需要 Linux。

```sh
python3 -B -m unittest discover -s tests/urdf
west twister -T tests/native_sim/urdf --platform native_sim/native/64 --inline-logs
```
