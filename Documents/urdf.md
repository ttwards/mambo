<!-- SPDX-License-Identifier: Apache-2.0 -->

# 从 URDF 和设备树导出应用常量

应用通过 `urdf.py` 选择节点、字段名和数据。设备 binding 旁的 `.gen.py` 提供可复用的计算规则。
`<mambo/urdf.h>` 只提供 `MAMBO_URDF(node_id, field)`，由应用声明 C 类型和存储位置。

## 启用

在 Zephyr 构建使用的 Python 环境中，从 Mambo 根目录安装可选依赖。

```sh
python -m pip install -r scripts/urdf/requirements.txt
```

在应用的 `prj.conf` 中设置 `CONFIG_MAMBO_URDF=y`，将 `urdf.py` 和展开后的 `robot.urdf` 放在应用根目录。
可通过 CMake 变量 `MAMBO_URDF_FILE` 覆盖模型路径。默认关闭时不运行生成器，无需这些文件和 Python 包。

构建机上的 [urchin](https://pypi.org/project/urchin/) 负责 URDF 解析、刚体树校验与零位正运动学。
`ctx.frames.robot` 是上游 URDF 对象，`ctx.frames.poses[link_name]` 为根坐标系下的 4×4 零位变换。
资产按需加载，求解无需渲染。请使用符合 URDF 规范的关节、非零轴向和单位。长度为米，角度为弧度。

## 应用选择导出内容

在 DTS 的电机节点添加 `urdf-joint`，取值为模型中的关节名。例如应用只需要一个走轮电机的轴向时，
可在 overlay 中设置 `&dfl { urdf-joint = "fl_drive"; };`，并提供以下 `urdf.py`。

```python
def emit(ctx):
    motor = ctx.edt.label2node["dfl"]
    yield motor, "axis", ctx.frames.axis(ctx.resolve(motor))
```

```c
#include <mambo/urdf.h>

static const float axis[3] = MAMBO_URDF(DT_NODELABEL(dfl), axis);
```

每项输出为 `(节点, 字段名, 数值)`。字段名须是 C 标识符，同一节点上不可重复。
生成器将有限标量、向量和矩阵编码为单精度 C 初始化器。此例无需解析任何底盘。
`ctx.resolve()` 只计算请求节点及其依赖。多次请求共享成功结果，循环依赖会报告节点路径。

## 四舵轮示例

在同一个 `emit(ctx)` 中可以按 compatible 遍历启用的节点。应用也可以限定为其中一个实例。

```python
def emit(ctx):
    for node in ctx.edt.compat2okay.get("ares,chassis", ()):
        yield node, "fk", ctx.resolve(node)
```

```c
#include <mambo/urdf.h>

#define BASE DT_NODELABEL(chassis)
static const float fk[3][2 * DT_PROP_LEN(BASE, wheels)] = MAMBO_URDF(BASE, fk);
```

`ares,chassis` 的 `wheels` 决定轮序。`ares,steerwheel` 依次解析 `steer-motor` 和 `wheel-motor`，
检查转向轴竖直、轮轴水平、轮心位于舵轴上。走轮关节原点约定为轮心。从根到轮心仅允许这两个
独立活动关节，可以有固定安装座。每轮提供两行平面运动约束，底盘检查矩阵列秩并调用
[NumPy 伪逆](https://numpy.org/doc/stable/reference/generated/numpy.linalg.pinv.html) 计算等权正解。
此规则假设纯滚动，暂不支持麦轮与偏置舵轮。

示例根坐标系 `base_link` 的 X 向前、Y 向左、Z 向上。将各轮速度按
`[s₀ cos θ₀, s₀ sin θ₀, …]` 排列，左乘 `fk` 得到 `[vx, vy, ωz]`。
s 为带符号滚动线速度（m/s），θ 为相对 +X 的实测滚动方向，正偏航为逆时针（rad/s）。
现有控制驱动仍使用 `wheels` 的两个 offset cell。测试中的零值只适用于未启动驱动的夹具。
示例见 [测试应用](../tests/native_sim/urdf)。

## 构建和扩展

Zephyr 负责合并 DTS、匹配 binding。Mambo 从本次构建的 `edt.pickle` 获取节点。
`ctx.resolve(node)` 优先加载 `node.binding_path` 同名的 `.gen.py`，其次匹配直接包含的共享 binding。
匹配到多个共享规则时应提供具体 binding 的规则。规则实现 `generate(ctx, node)`，返回 Python 模型。
例如电机返回上游 Joint 对象。仅应用 `emit(ctx)` 选中的字段进入头文件。

使用可信的应用脚本、模块规则和构建目录。CMake 跟踪 EDT、URDF、应用脚本与生成规则。
`node.dep_ordinal` 与 `DT_DEP_ORD` 在同一构建中配对，不能持久化。升级 Zephyr 时需复测 EDT 接口。

## 校验

在安装上述依赖及 Zephyr 测试依赖后，从模块根目录执行。native_sim 需要 Linux。

```sh
python -B -m unittest discover -s tests/urdf
west twister -T tests/native_sim/urdf --platform native_sim/native/64 --inline-logs
```
