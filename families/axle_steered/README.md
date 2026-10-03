# 车轴转向家族

axle_steered 是项目内组织 Bicycle、Ackermann 等车轴转向几何模型的家族名称，不是全部可转向轮的集合，也不自动覆盖所有多轴转向结构。

目前已有：

- `shared/request.hpp`：`lunokhod::axle_steered::CurvatureRequest`，后轴中点的 speed + curvature 请求；零速仍保留曲率意图。
- `shared/request_finite_status.hpp` 与 `shared/check_request_finite.hpp`：家族请求的有限性状态与检查，先报告速度非有限，再报告曲率非有限；允许倒车和零速携带非零曲率，不表示请求可达。
- `models/ackermann/contracts/feedback.hpp`：`lunokhod::axle_steered::ackermann::AckermannFeedback`，左右前轮独立转向位置、左右后轮独立驱动速度。
- `models/ackermann/contracts/geometry.hpp`：后轴中点参考系下的完整轴距、前后完整轮距与共同后轮半径；假设理想平面无滑移、对称轮位和无转向轴接地点偏置。
- `models/ackermann/check/geometry.hpp`：四个尺寸的有限且严格正值检查，复用全库正长度规则；`contracts/report/geometry_status.hpp` 提供状态别名，不表示请求可达或公式数值有效。
- `models/ackermann/contracts/inverse_output.hpp`：轮级理想逆解输出，包含两前轮转角（rad）和两后轮角速度（rad/s）；不是单个联动舵机的命令接口。
- `models/ackermann/check/inverse_output.hpp` 与 `contracts/report/inverse_output_status.hpp`（相对模型目录）：仅检查输出有限性，按前左、前右、后左、后右顺序报告首个非有限字段；允许有限负数与零，不检查机械范围或转向一致性。

另有 `models/ackermann/check/steering_domain.hpp` 与对应状态契约：在有限请求、合法尺寸的前提下，要求 `abs(curvature) * front_track_width / 2 < 1`。这是从直行连续进入、两前轮同向且转角严格位于 ±90° 内的普通转向分支选择，不是所有 Ackermann 车辆的绝对物理极限，也不是舵机可达性检查。零速不跳过该检查。

`models/ackermann/kinematic.hpp` 提供保存尺寸的 `Kinematic`，其 `inverse(CurvatureRequest)` 返回两前轮转角和两后轮角速度。它是不检查输入、公式中间量或执行器范围的纯数学入口；转向只依赖曲率，倒车不翻转轮向，停车仍保留转向意图。

`Kinematic::forward(ForwardInput)` 从两后轮的无滑移约束计算后轴中点候选 Twist，同时原样保留两前轮测量角度，返回 `ForwardOutput`。固定后轮使该参考点的 `vy` 为零，这是模型约束而非清洗横移输入；前轮构型与后轮运动是否一致须另行检查。停车时不丢掉转向构型，也不通过 `wz/vx` 恢复曲率。

`models/ackermann/solve/inverse.hpp` 编排请求有限性、尺寸、转向域、当前 float 公式数值条件和输出有限性检查。`contracts/result/inverse.hpp` 逐阶段报告，未到达阶段为空，失败不交付轮端目标。数值检查避免非有限中间量被 atan2 隐藏为有限角度，以及非零曲率的转角下溢为零或舍入至域外；不保证任意极小量的相对精度，也不限制后轮速度正负。

转向域与纯逆解由 `test_ackermann_kinematics` 验证，覆盖精确边界及相邻浮点数、尺寸极值、有理数锚点、独立刚体轮点速度复算、倒车与左右镜像性质。逆解检查链路由 `test_ackermann_solver` 验证阶段顺序、异常与可选载荷。尚无完整 Solver 或执行器约束实现，也没有 Bicycle 占位模型。现有反馈不代表所有 Ackermann 机械结构。

尺寸检查已接入现有 `test_positive_lengths`，覆盖四尺寸的 6,561 组边界组合、非有限优先级和输入不变性；测试期望来自预先分类的输入，不由被测检查生成。
请求检查已接入现有 `test_twist_finite`，覆盖两字段的 81 组边界组合、报告优先级和输入不变性。请求规则归属 axle_steered 家族，不合并到全库 Twist 检查。
逆解输出检查同样接入 `test_twist_finite`，覆盖四字段的 6,561 组边界组合、首项报告优先级和输入不变性。输出契约与检查已验证，不表示逆解算法或实车执行器接入已实现。

`models/ackermann/check/feedback.hpp` 分别检查两个转向位置和两个驱动速度，`contracts/report/feedback.hpp` 保留全部四轴状态。位置与速度的单轴检查都是全库职责；任意一轴缺失或非有限时，完整反馈不成立。这不判断传感器可信度，也不意味着转向构型或运动彼此一致。

这些头文件可通过 `lunokhod::core` 使用。家族平级只表达组织，不构成支持承诺；见[架构](../../docs/public/ARCHITECTURE.md)。
