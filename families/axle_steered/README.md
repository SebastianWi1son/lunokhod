# 车轴转向家族

axle_steered 是项目内组织 Bicycle、Ackermann 等车轴转向几何模型的家族名称，不是全部可转向轮的集合，也不自动覆盖所有多轴转向结构。

目前已有：

- `shared/request.hpp`：`lunokhod::axle_steered::CurvatureRequest`，后轴中点的 speed + curvature 请求；零速仍保留曲率意图。
- `shared/request_finite_status.hpp` 与 `shared/check_request_finite.hpp`：家族请求的有限性状态与检查，先报告速度非有限，再报告曲率非有限；允许倒车和零速携带非零曲率，不表示请求可达。
- `models/ackermann/solver/contracts/feedback.hpp`：`lunokhod::axle_steered::ackermann::AckermannFeedback`，左右前轮独立转向位置、左右后轮独立驱动速度。
- `models/ackermann/kinematics/contracts/geometry.hpp`：后轴中点参考系下的完整轴距、前后完整轮距与共同后轮半径；假设理想平面无滑移、对称轮位和无转向轴接地点偏置。
- `models/ackermann/solver/check/geometry.hpp`：四个尺寸的有限且严格正值检查，复用全库正长度规则；`solver/contracts/report/geometry_status.hpp` 提供状态别名，不表示请求可达或公式数值有效。
- `models/ackermann/kinematics/contracts/inverse_output.hpp`：轮级理想逆解输出，包含两前轮转角（rad）和两后轮角速度（rad/s）；不是单个联动舵机的命令接口。
- `models/ackermann/solver/check/inverse_output.hpp` 与 `solver/contracts/report/inverse_output_status.hpp`（相对模型目录）：仅检查输出有限性，按前左、前右、后左、后右顺序报告首个非有限字段；允许有限负数与零，不检查机械范围或转向一致性。

另有 `models/ackermann/solver/check/steering_domain.hpp` 与对应状态契约：在有限请求、合法尺寸的前提下，要求 `abs(curvature) * front_track_width / 2 < 1`。这是从直行连续进入、两前轮同向且转角严格位于 ±90° 内的普通转向分支选择，不是所有 Ackermann 车辆的绝对物理极限，也不是舵机可达性检查。零速不跳过该检查。

`models/ackermann/kinematics/kinematics.hpp` 提供保存尺寸的 `Kinematics`，其 `inverse_kinematics(CurvatureRequest)` 返回两前轮转角和两后轮角速度。它是不检查输入、公式中间量或执行器范围的纯数学入口；转向只依赖曲率，倒车不翻转轮向，停车仍保留转向意图。

`Kinematics::forward_kinematics(ForwardInput)` 从两后轮的无滑移约束计算后轴中点候选 Twist，同时原样保留两前轮测量角度，返回 `ForwardOutput`。固定后轮使该参考点的 `vy` 为零，这是模型约束而非清洗横移输入；前轮构型与后轮运动是否一致须另行检查。停车时不丢掉转向构型，也不通过 `wz/vx` 恢复曲率。

`models/ackermann/solver/solve/inverse.hpp` 编排请求有限性、尺寸、转向域、当前 float 公式数值条件和输出有限性检查。`solver/contracts/result/inverse.hpp` 逐阶段报告，未到达阶段为空，失败不交付轮端目标。数值检查避免非有限中间量被 atan2 隐藏为有限角度，以及非零曲率的转角下溢为零或舍入至域外；不保证任意极小量的相对精度，也不限制后轮速度正负。

转向域与纯正逆解由 `test_ackermann_kinematics` 验证，覆盖精确边界及相邻浮点数、尺寸极值、有理数锚点、独立刚体轮点速度复算、倒车与左右镜像性质。`test_ackermann_solver` 验证阶段顺序、数值异常、冲突诊断、分支独立性、配置持有和通用控制入口。没有执行器约束或 Bicycle 占位模型，现有反馈不代表所有 Ackermann 机械结构。

尺寸检查已接入现有 `test_positive_lengths`，覆盖四尺寸的 6,561 组边界组合、非有限优先级和输入不变性；测试期望来自预先分类的输入，不由被测检查生成。
请求检查已接入现有 `test_twist_finite`，覆盖两字段的 81 组边界组合、报告优先级和输入不变性。请求规则归属 axle_steered 家族，不合并到全库 Twist 检查。
逆解输出检查同样接入 `test_twist_finite`，覆盖四字段的 6,561 组边界组合、首项报告优先级和输入不变性；库层验证不代替实车执行器接入。

`models/ackermann/solver/check/feedback.hpp` 分别检查两个转向位置和两个驱动速度，`solver/contracts/report/feedback.hpp` 保留全部四轴状态。位置与速度的单轴检查都是全库职责；任意一轴缺失或非有限时，完整反馈不成立。这不判断传感器可信度，也不意味着转向构型或运动彼此一致。

`models/ackermann/solver/kinematics_solver.hpp` 提供 `KinematicsSolver(Geometry, ConsistencyTolerance)`，持有一份算法与配置，构造时检查几何和容差；`solve(CurvatureRequest, AckermannFeedback, dt)` 独立执行两条分支，结果分支的 output 仅在该分支通过全部检查时存在。dt 当前不使用或校验。可直接由既有 ControllerCore 持有，不依赖 fixed_wheel；纯数学直接包含本模型的 `kinematics/kinematics.hpp`，不提供家族聚合头。

这些头文件可通过 `lunokhod::core` 使用。完整接口、报告顺序、示例与未实现范围见[Ackermann 契约](../../docs/public/components/ackermann.md)。家族平级只表达组织，不构成支持承诺；见[架构](../../docs/public/ARCHITECTURE.md)。

## 反馈转向域与一致性

`solver/check/steering_feedback_domain.hpp`（相对 Ackermann 模型目录）逐前轮报告转角是否严格位于 ±90° 内，以及单轮推得的曲率是否属于普通转向分支。它不做角度包裹、限幅或舵机范围检查。

`solver/check/consistency.hpp` 在有限输入/输出、合法尺寸与转向域的前提下，独立推得两前轮曲率，并计算各前轮点的带符号侧向速度残差。报告保留两个曲率、两个残差及三个比较结果：前轮曲率一致性、前左/前右滚动一致性。停车时残差为零，但仍比较前轮曲率，不把不一致角度平均掉。

`ConsistencyTolerance` 由调用方显式提供四个有限非负值，无默认可信度选择：曲率绝对容差（1/m）、相对容差，以及侧向残差绝对容差（m/s）、相对容差。曲率差门槛为 `absolute + relative * max(abs(k_fl), abs(k_fr))`；各侧向残差门槛为 `absolute + relative * hypot(qx, qy)`，边界包含等号。零容差表示精确比较，不保证浮点运算后仍能通过。宽容差只改变比较结果，不修正测量或隐藏原始残差，也不证明无打滑或传感器可信。

`solver/solve/forward.hpp` 编排完整反馈、尺寸、容差、逐轮转向域、公式数值条件、完整输出有限性与一致性检查。`solver/contracts/result/forward.hpp` 的未到达阶段为空；候选运动不符合配置比较容差时保留残差报告，但不交付完整状态，不做平均融合或缺轮降级。数值检查覆盖后轮线速度乘积、和差的溢出，以及非零速度/角速度被当前公式完全下溢为零；常规舍入误差仍由显式容差比较。车体 Twist 有限性实际复用全库检查，转向构型的检查留在模型内。

逆解同样报告后轮非零目标因相消或乘除下溢而完全丢失的数值失败；数学上确实应为零的单轮目标、零速停车和合法反转不会被拒绝或改写。
