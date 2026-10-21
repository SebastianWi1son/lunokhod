# 固定轮数学与 KinematicsSolver 契约

通过 `lunokhod::core` 选择头文件。纯算法分别是 `lunokhod::fixed_wheel::diff::Kinematics`、`mecanum::Kinematics` 与 `omni::Kinematics<N>`，均提供 `inverse_kinematics()` 与 `forward_kinematics()`。下文 `diff::`、`mecanum::`、`omni::` 均是 `lunokhod::fixed_wheel` 下的模型作用域；相对模型路径从 `families/fixed_wheel/models/` 起算。

- 长度单位为米，线速度为米每秒，角速度和轮速为弧度每秒。
- `lunokhod::fixed_wheel::diff::Kinematics(track_width, wheel_radius)` 输出左、右轮，尺寸分别是轮距和共同轮半径；输入的 `vy` 不参与纯数学映射。
- `mecanum::Kinematics(lx, ly, radius)` 的 `lx` 为半轴距、`ly` 为半轮距、`radius` 为共同轮半径；轮序为前左、前右、后左、后右。
- `omni::Kinematics<N>(center_radius, angle_offset, wheel_radius)` 的 `N` 在编译期限定为 3 至 6。
- 结果通过 `WheelSpeeds::count_` 表示有效轮数，数组容量固定为 6。

纯数学映射不保存控制状态，也不负责限速、故障策略或执行器输出。

## V2 两轮差速求解入口

`diff/solver/kinematics_solver.hpp` 提供 `lunokhod::fixed_wheel::diff::KinematicsSolver(diff::Geometry)`：

- `solve(TwistRequest, fixed_wheel::FixedWheelFeedback<2>, dt)` 独立运行请求逆解与反馈正解，返回 `diff::SolveResult`。
- 请求和观测的参考点均为轮轴中点，反馈轮序为左、右。
- 逆解依次检查请求、几何、当前公式的浮点系数及输出；横移请求会被报告，不会被静默投影成零横移。
- 正解依次检查两轮反馈、几何及输出；任一轮缺失或非有限时，不交付完整车体速度。
- 各阶段失败保留具体报告，后续未到达阶段的报告保持为空。无有效结果时，不用零轮速或零车体速度代替。
- 当前 solver 无动态控制状态，`dt` 不使用也不校验；反馈推算的运动不保证等于真实运动。
- 理想轮速尚未处理执行器约束。几何在构造时检查一次并保存状态，两条分支到达几何阶段时复用。

纯数学 Geometry 位于 `diff/kinematics/contracts/`；检查契约位于 `diff/solver/contracts/`，不包含算法。报告按 report/configuration.hpp、inverse.hpp、forward.hpp 分组，分支及整拍结果统一在 result.hpp。内部检查位于 `diff/solver/check/`，正逆解编排位于 `diff/solver/solve/`，不属于稳定公共入口。

Diff 的正、逆解不再各自构造算法对象：`KinematicsSolver` 持有由其几何配置构造的一份 `Kinematics`，两条链路通过只读引用借用，分别检查并计算。该收敛归属 Diff 模型内部，不是固定轮家族或全库共享算法；Mecanum 采用同样的组织方式，但不共用算法类型或实例。纯数学对象构造只保存参数；KinematicsSolver 另外检查并保存几何状态，错误配置不会被洗成合法值。公开求解接口、分支报告的阶段优先级、分支独立性和结果交付条件不变；内部正逆解函数需传入同一配置的几何状态和 `const Kinematics&`，逆解还接收 Geometry，正解不再接收它。

## V2 四轮麦轮求解入口

`mecanum/solver/kinematics_solver.hpp` 提供 `lunokhod::fixed_wheel::mecanum::KinematicsSolver(mecanum::Geometry)`，通过 `solve(TwistRequest, fixed_wheel::FixedWheelFeedback<4>, dt)` 独立运行请求逆解与反馈正解，返回 `mecanum::SolveResult`。

模型与输入约定：

- 对称矩形四轮、相同轮半径；`half_wheelbase_`、`half_track_width_`、`wheel_radius_` 均须有限且严格为正。
- 请求与反馈推算速度的参考点均为轮组矩形中心，不承诺等于车体质心。
- 车体 `+x` 向前、`+y` 向左、`+wz` 逆时针；轮序为前左、前右、后左、后右，轮速正方向为向前驱动。硬件适配层须统一电机与测量方向。
- 滚子轴在车体平面的投影：前左、后右平行于 `(1, 1)`，前右、后左平行于 `(1, -1)`。当前不覆盖任意轮位、滚子角度或不同轮半径。

逆解接受有限的 `vx`、`vy`、`wz`，依次检查请求、几何、当前公式的数值条件及四轮输出；结果是尚未处理执行器约束的理想轮速。

正解首先完整报告四轮是否提供测量、测量是否有限；任一轮不满足条件时不交付完整车体速度。随后检查几何、当前公式的数值条件及输出，不做缺轮降级，也不判定打滑或测量可信度。

数值检查包含半间距之和、逆解系数与正解角速度分母，避免非有限中间量被除法掩盖成有限零值。输出检查报告首个失败项，反馈检查保留全部四轮状态。阶段报告为空表示本分支未到达对应阶段；载荷仅在该分支成功时存在，失败不以零值替代。

当前 solver 无动态控制状态，`dt` 不使用也不校验，可按相同接口由 `ControllerCore` 消费。几何在 KinematicsSolver 构造时检查一次并保存状态，两条分支到达几何阶段时复用。

Mecanum 的 `KinematicsSolver` 持有由其几何配置构造的一份 `mecanum::Kinematics`，替代正、逆解原先各自构造的局部对象。两条独立链路通过只读引用借用，仍独立推进报告阶段并计算；纯数学对象构造只保存参数，KinematicsSolver 另行检查并保存几何状态。该收敛仅归属 Mecanum 模型内部，与 Diff 统一持有方式而不共享算法。公开求解接口、每拍报告的阶段优先级、结果交付条件和公式不变；内部正逆解函数需传入同一配置的 Geometry、保存的几何状态和 `const mecanum::Kinematics&`。当前无重新配置接口，测试覆盖 KinematicsSolver 复制、赋值和外部几何修改后配置的一致性。

几何检查复用的来源是各模型两条编排中的重复 `check_geometry()`，分别归属 Diff、Mecanum 模型内部，不统一 Geometry。构造时已经检查配置，但若请求或反馈先失败，分支几何报告仍为空；其含义是未到达几何阶段，而不是配置从未检查。请求、反馈、公式数值条件和输出仍逐拍检查；当前不缓存公式数值条件，也不提供重新配置接口。

纯数学 Geometry 位于 `mecanum/kinematics/contracts/`；检查契约位于 `mecanum/solver/contracts/`，不包含算法。报告按 report/configuration.hpp、inverse.hpp、forward.hpp 分组，分支及整拍结果统一在 result.hpp。内部检查位于 `mecanum/solver/check/`，正逆解编排位于 `mecanum/solver/solve/`，不属于稳定公共入口。当前测试覆盖库层行为，不代替实车验收。

项目重组与命名整理改变头文件路径、模型类型名及构建入口；公式和求解行为不变，不保留旧路径或旧名称转发。每个模型的契约和算法放在一起，数学入口为各模型的 `kinematics/kinematics.hpp`，直接包含所需模型，不提供家族聚合头。迁移对照见[集成指南](../INTEGRATION.md)。

## V2 等角间隔全向轮求解入口

`omni/solver/kinematics_solver.hpp` 提供 `omni::KinematicsSolver<N>(omni::Geometry)`，N 在编译期限定为 3～6。配置字段按顺序是 `center_radius_`、`angle_offset_`、`wheel_radius_`：两种半径单位 m，有限且严格为正；角偏移单位 rad，须有限，允许负值。配置非有限优先于非正长度报告，不包裹或修正角度。

模型为等角间隔、同一安装圆、共同轮半径的理想全向轮组。参考点为安装圆中心，车体 +x 向前、+y 向左、+wz 逆时针。第 i 轮（从 0 起）的径向位置角 `theta_i = 2*pi*i/N + angle_offset`，由 +x 向 +y 增大；位置为 `R*(cos(theta_i), sin(theta_i))`，正滚动方向为切向 `(-sin(theta_i), cos(theta_i))`。轮序随 i 增大，不采用 Mecanum 的前左/前右命名。硬件层须统一轮序、符号、单位和本拍反馈归属；不覆盖任意轮位、不同半径或不同安装间隔。

既有纯数学保持以下 float 公式：

```text
omega_i = (-sin(theta_i)*vx + cos(theta_i)*vy + R*wz) / r
u_i = r * measured_omega_i
vx = 2/N * sum(-sin(theta_i)*u_i)
vy = 2/N * sum( cos(theta_i)*u_i)
wz = sum(u_i) / (N*R)
```

`solve(TwistRequest, FixedWheelFeedback<N>, dt)` 返回 `SolveResult<N>`，两条分支独立执行，反馈无需等于新请求。逆解依次保留 `request_status_ → geometry_status_ → numerics_status_ → output_report_ → wheel_speeds_`；正解为 `feedback_report_ → geometry_status_ → numerics_status_ → output_status_ → twist_`。未到达的阶段为空，载荷仅在本分支全部检查通过后存在，失败不交付零替代值。dt 当前不使用也不校验。配置、构造时检查的几何状态和一份 Kinematics 由 solver 自身持有，无重新配置接口，支持复制和赋值。

反馈报告 `FeedbackReport<N>::wheel_[i]` 保留全部 N 轮的缺测/非有限状态；任一轮失败就不继续完整正解，不做缺轮降级。逆解的 `InverseOutputReport` 先检查轮数，再报告首个非有限活动轮及 `wheel_index_`；成功或轮数错误时该索引为空。未使用容量位置不参与输出检查。正解输出有限性复用全库 Twist 检查。

数值阶段针对当前 float 实现：两分支均拒绝角偏移加法使相邻轮位角重合或不再递增；逆解检查切向系数溢出或非零系数完全下溢，以及角速度系数溢出或完全下溢；正解检查 `N*R` 分母、轮线速度乘积的溢出/完全下溢和累加溢出。最终运算产生的非有限输出另外报告。它不保证任意极端值的精度，也不检测所有舍入或下溢；角偏移仍宜用能表达机械安装方向的数值，纯数学调用本身不执行这些检查。

N 大于 3 时，完整但不符合刚体运动的轮速仍按既有等权伪逆得到候选 Twist；当前不提供残差、一致性、打滑或可信度判断。逆解输出是尚未应用执行器约束的理想 rad/s 目标，正解不是地面真值或安全许可。`ControllerCore<omni::KinematicsSolver<N>>` 可直接消费，不引入执行器或控制循环。

`test_omni_checks` 和 `test_omni_solver` 覆盖 3、4、5、6 轮、角偏移、完整反馈状态组合、分支独立性、配置持有、数值极值及失败恢复。预期值由轮点切向约束、独立 double 最小二乘消元和手算锚点生成，不由被测正逆解互相生成。

## 共享速度轴反馈检查

`common/check_vel_axis_feedback.hpp` 提供 `lunokhod::check::check_vel_axis_feedback(const VelAxisFeedback&)`：

- 未提供测量时返回 `missing_measurement`，不解释保存的速度值。
- 已提供 NaN 或 Inf 时返回 `non_finite`；已提供有限值时返回 `finite_measurement`。
- 不判断测量是否可信、是否属于本拍、是否越过机械范围；本拍归属仍由调用方保证。`not_checked` 仅供尚未检查的报告初始化。

实现来自 Diff 与 Mecanum 原先重复的单轮反馈检查；两种模型仍分别组装左右轮或四轮报告，Omni 按 N 轮索引组装报告，各模型保留自己的正解继续条件。检查不依赖车型，未来的驱动轴也可复用，但不覆盖位置轴的检查。

状态定义来自 `common/vel_axis_feedback_status.hpp` 中的 `lunokhod::VelAxisFeedbackStatus`。`diff::WheelFeedbackStatus` 和 `mecanum::WheelFeedbackStatus` 是该类型的别名，不再是两个不同的枚举；使用两者区分重载或特化的消费方需要迁移。

## 固定轮家族反馈打包

`families/fixed_wheel/shared/wheel_speeds.hpp` 的 `lunokhod::fixed_wheel::feedback::copy_wheel_speeds()` 按 `fixed_wheel::FixedWheelFeedback<N>` 的数组顺序生成 `WheelSpeeds`，轮数为 N，未使用容量位置为零；N 必须为正且不超过输出容量。它仅复制速度，不检查测量是否提供或有限，不修改输入，不将 NaN/Inf 清成零。

来源是 Diff/Mecanum 正解中的重复打包，归属固定轮家族，实际消费者为 Diff、Mecanum 和 Omni 的正解。它们只有通过前置检查才调用此函数，之后仍调用各自算法与输出检查；报告、轮序及分支独立性不变。直接调用者必须先检查反馈，才能将打包数值解释为测量。该函数不是全库反馈检查或完整车体状态转换器。

## 跨家族共享正长度检查

`common/check_positive_lengths.hpp` 提供 `lunokhod::check::check_positive_lengths(const std::array<float, N>&)`，要求 `N > 0`，返回全库共享契约 `PositiveLengthsStatus`。全部长度有限且严格为正时返回 `valid`；任何非有限项优先于非正项报告，不修改输入，不检查公式中间量或机械范围。

来源是 Diff 与 Mecanum 的重复几何检查规则；实际消费者现为 Diff、Mecanum、Omni 和 Ackermann 的 `check_geometry()`，分别选择各自尺寸字段。四种 KinematicsSolver 均在构造时保存几何检查状态；Omni 另外检查角偏移有限性，并映射为自己的 GeometryStatus。实现是跨家族正长度职责，不是统一的车辆几何验证器；不同 Geometry 和模型公式保持独立。

`diff::GeometryStatus` 与 `mecanum::GeometryStatus` 保留为共享状态别名，依赖原来不同枚举类型区分重载或特化的代码须调整。检查优先级、阶段报告与结果交付条件不变。

`axle_steered::ackermann::GeometryStatus` 同样是 `PositiveLengthsStatus` 的别名；其尺寸检查要求完整轴距、前后完整轮距及共同后轮半径均有限且严格为正。不检查请求曲率、转角限制或公式中间量；家族当前范围见[车轴转向家族](../../../families/axle_steered/README.md)。

## 跨家族共享 Twist 有限性检查

`common/check_twist_finite.hpp` 提供 `lunokhod::check::check_twist_finite(const Twist&)`，返回 `common/twist_finite_status.hpp` 定义的 `lunokhod::TwistFiniteStatus`：

- 按 `vx_`、`vy_`、`wz_` 顺序返回首个非有限分量对应的状态；NaN 与正负 Inf 均不通过。
- 三个分量均有限时返回 `valid`，不修改输入，也不判断车型兼容、机械可达或观测可信。

状态是全库共享契约，实现是全库跨家族共享职责；来源是 Diff 与 Mecanum 原先重复的正解输出状态与检查。Diff、Mecanum 和 Omni 的 `check_forward_output()` 已委托给共享函数，正解公式、编排与结果交付条件不变。Ackermann 的完整输出检查也实际复用该 Twist 检查，但另外检查两前角，不合并不同形状的输出契约；行为见[Ackermann 契约](ackermann.md)。Swerve 尚未接入，不能将可复用性视为已完成实现或验收。

请求端也复用该检查，替代两份 `check/request.hpp` 重复的有限性判断。检查失败仍映射为各模型原有的 `RequestStatus::non_finite`，不新增具体分量报告；全部有限后，Diff 仍拒绝非零横移，Mecanum 仍接受有限横移，新增 Omni 同样接受有限横移。非有限检查先于模型兼容性检查，`RequestStatus` 仍由各模型独立定义，请求检查行为与接口不变。

三个固定轮模型的 `ForwardOutputStatus` 均为共享类型的别名；依赖 Diff/Mecanum 原有枚举类型差异来区分重载或特化的代码须迁移。`Twist` 只描述车体坐标系下、模型约定参考点的平面瞬时运动，不包含转向构型或位姿；有限性检查不能替代模型自己的反馈与求解检查。
