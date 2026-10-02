# kinematics

`kinematics` 在车体速度 `Twist` 与轮角速度 `WheelSpeeds` 之间做无状态转换：

- `lunokhod::diff::Kinematic`：两轮差速底盘。
- `MecanumKinematic`：四轮 Mecanum 底盘。
- `OmniKinematic<N>`：三至六轮全向底盘，轮数在编译期检查。

公共聚合入口是 `chassis.hpp`；具体底盘类型分别在 `diff/kinematic.hpp`、`mecanum/kinematic.hpp`、`kinematic_omni.hpp`。差速使用 `lunokhod::diff`；麦轮与全向轮的纯数学算法暂时保留 `lunokhod::kinematics`，麦轮 solver 使用 `lunokhod::mecanum`。CMake target 是 `kinematics`，唯一依赖是 `contracts`。

所有底盘都提供：

```cpp
WheelSpeeds inverse_kinematics(const Twist& cmd) const;
Twist forward_kinematics(const WheelSpeeds& measured) const;
```

尺寸以米表示，车体线速度以米每秒表示，角速度与轮速以弧度每秒表示。构造参数和轮序见[运动学组件说明](../docs/public/components/kinematics.md)。

## 差速 solver

`diff/solver.hpp` 提供 `lunokhod::diff::Solver`，接收 `TwistRequest`、`FixedWheelFeedback<2>` 和 `dt`，返回 `diff::SolveResult`。它持有一份 `diff::Geometry` 和由同一配置构造的 `diff::Kinematic`，独立运行带检查的正、逆解，不访问硬件，也不替调用方决定停止或降级。

检查函数位于 `diff/check/` 与 `lunokhod::diff::check`；正、逆解编排位于 `diff/solve/` 与 `lunokhod::diff::solve`。`check/` 返回状态或报告，`solve/` 编排检查、调用纯数学算法并组装分支结果，`Solver` 持有配置与算法对象并汇总两条独立链路。内部函数不属于稳定公共入口。几何在 Solver 构造时检查一次并保存状态，分支到达几何阶段时复用。

算法对象的收敛来源是正、逆解编排原先各自构造的相同配置对象，归属仅为 Diff 模型内部：两条链路通过 `const Kinematic&` 借用 Solver 的同一对象，仍分别进行检查和计算，一条失败不阻止另一条执行。纯数学对象构造只保存参数；Solver 另外检查并保存几何状态，失败状态也会保留。当前无重新配置接口。内部正逆解函数需传入与同一配置一致的几何状态和算法对象；Diff 正解不再接收未使用的 Geometry。公开 `Solver::solve()` 接口、分支报告阶段与数学公式不变；Mecanum 采用同样的对象持有方式，但不共用算法类型或实例。

差速专属契约来自 `contracts/diff/`。`TwistRequest`、轴反馈和固定轮反馈仍使用共享契约；“固定轮”不意味着不能横移，见[领域术语](../GLOSSARY.md)。

## 麦轮 solver

`mecanum/solver.hpp` 提供 `lunokhod::mecanum::Solver`，持有一份 `mecanum::Geometry` 和由同一配置构造的 `MecanumKinematic`，接收 `TwistRequest`、`FixedWheelFeedback<4>` 和 `dt`，返回 `mecanum::SolveResult`。请求逆解与反馈正解独立运行，可由 `ControllerCore` 按同一接口消费。

几何参数为半轴距、半轮距、共同轮半径，参考点为轮组矩形中心；轮序为前左、前右、后左、后右。仅覆盖约定滚子方向的对称矩形四轮模型，详细方向约定见[运动学组件说明](../docs/public/components/kinematics.md)。

逆解接受有限横移，检查请求、几何、当前公式的数值条件及输出。正解逐轮报告反馈状态，只有四轮都提供有限测量才继续检查几何、公式数值条件及车体速度输出。失败不交付零值替代结果，也不做缺轮降级、限速或可信度判断；当前无状态实现不使用也不校验 `dt`。

契约位于 `contracts/mecanum/`；检查与正逆解编排分别位于 `mecanum/check/`、`mecanum/solve/`，作用域分别是 `lunokhod::mecanum::check`、`lunokhod::mecanum::solve`，不属于稳定公共入口。纯数学算法位于 `mecanum/kinematic.hpp`，仍使用 `lunokhod::kinematics::MecanumKinematic`。几何在 Solver 构造时检查一次并保存状态。回归测试使用独立运动学复算，覆盖脏数据、数值边界、分支独立性、Solver 复制赋值和 `ControllerCore` 接入；尚未进行实车验收。

麦轮正、逆解编排原先各自构造相同配置的算法对象，现在通过 `const MecanumKinematic&` 借用 Solver 的同一对象。这项收敛仅在 Mecanum 模型内部，统一的是与 Diff 相同的持有方式，不是固定轮家族或全库共享算法。纯数学对象构造只保存参数；Solver 另行检查并保存几何状态，分支到达原有几何阶段时报告该状态。请求、反馈、公式数值条件及输出仍逐拍检查，公式和公开求解接口不变。内部正逆解函数需传入同一配置的几何、保存的状态和算法对象；当前无重新配置接口。

几何检查的复用分别收敛于 Diff 和 Mecanum 模型内部，来源是每种模型正逆解编排中重复的 `check_geometry()` 调用，不统一两种 Geometry。空阶段报告表示本分支未到达对应阶段，而非配置从未检查过；构造时检查可能早于请求或反馈检查，但每拍报告的阶段优先级保持不变。公式数值条件尚未缓存。

本次职责整理改变了直接包含的头文件路径；旧 `detail/`、平铺分支结果和检查状态头文件需迁移至新路径。`diff/solver.hpp`、`mecanum/solver.hpp`、`chassis.hpp` 入口及公共类型名称不变，没有添加旧路径转发头。契约目录的 `report/` 与 `result/` 不引入新的公共类型命名空间。

## 共享速度轴反馈检查

`check/vel_axis_feedback.hpp` 提供 `lunokhod::kinematics::check::check_vel_axis_feedback(const VelAxisFeedback&)`，返回共享契约 `VelAxisFeedbackStatus`。它先检查是否提供测量，再检查速度是否有限；缺测时不把保存的数值解释为本拍测量。检查本身不会返回 `not_checked`，该状态用于尚未检查的报告。

这份实现来自 Diff 与 Mecanum 原先完全相同的 `check_wheel_feedback()`。两种模型的 `check/feedback.hpp` 仅按轮序调用共享函数并组装各自报告；`solve/` 继续决定是否推进正解，行为不变。共享函数不依赖轮数或车型，也不检查位置轴、机械范围、时间戳或传感器可信度。

两种模型的 `WheelFeedbackStatus` 名称保留为共享枚举的别名，原来依赖不同枚举类型区分重载或特化的代码需要调整。独立共享检查测试与两种模型的 solver 测试共同覆盖这一职责。

## 固定轮家族反馈打包

`fixed_wheel/feedback/wheel_speeds.hpp` 提供 `lunokhod::kinematics::fixed_wheel::copy_wheel_speeds(const FixedWheelFeedback<N>&)`。它按输入数组顺序复制速度，设置轮数并将未使用的容量位置初始化为零，编译期拒绝超出 `WheelSpeeds` 容量的轮数。不检查 `has_meas_`、有限性或可信度，也不清洗脏数值。

来源是 Diff 和 Mecanum 正解中重复的轮数及速度数组填充，归属固定轮家族，实际消费者仅为这两条正解链路。它们仍在原有反馈、几何及公式数值阶段通过后才调用该函数；各模型轮序、逐轮报告、阶段优先级、缺轮处理和算法不变。该函数不把 Swerve 转向反馈或 Ackermann 构型打包为完整车体状态。

## 跨家族共享正长度检查

`check/positive_lengths.hpp` 提供 `lunokhod::kinematics::check::check_positive_lengths(std::array<float, N>)`，返回共享契约 `PositiveLengthsStatus`。它先检查整组长度是否有限，再检查是否严格为正；不修改输入，不检查公式中间量。实现来自 Diff 两项与 Mecanum 三项几何检查中重复的规则；各模型的 `check_geometry()` 仍负责选择自己的字段，供 Solver 构造时检查配置。

共享归属是跨家族正长度检查，实际消费者仅为 Diff 和 Mecanum，不统一整个 Geometry，也不要求转向角等其他几何字段为正。两个 `GeometryStatus` 名称现在是共享枚举的别名；依赖原来不同类型的重载或特化需迁移。独立测试覆盖正负零、极小值、非有限优先级和两个模型的接入。

## 跨家族共享 Twist 有限性检查

`check/twist_finite.hpp` 提供 `lunokhod::kinematics::check::check_twist_finite(const Twist&)`，返回全库共享契约 `TwistFiniteStatus`。实现归属是 `kinematics` 内的跨家族共享职责，而不是固定轮家族专用检查；目前接入 Diff 与 Mecanum 的正解输出和请求检查，其他家族尚未接入。

状态与实现分别来自两种模型原先重复的 `ForwardOutputStatus` 和 `check_forward_output()`。检查按 `vx_`、`vy_`、`wz_` 顺序报告首个非有限分量，全部有限时返回 `valid`；不判断运动可达性、转向构型、位姿或观测可信度，也不修改输入。

模型的 `check_forward_output()` 保留为共享函数的阶段命名入口；`solve/forward.hpp`、正解公式和结果结构未修改。两个 `ForwardOutputStatus` 名称现在是共享枚举的别名，依赖原类型差异的重载或特化需迁移。

请求端的复用来源是两份 `check/request.hpp` 原先重复的三分量有限性判断。它们将共享检查的失败映射回各自的 `RequestStatus::non_finite`，仍不报告具体失败分量；通过后，Diff 继续拒绝非零横移，Mecanum 接受有限横移。`RequestStatus` 保持两个独立类型，检查顺序与请求兼容性行为不变。共享检查测试覆盖数值分类、首个失败分量及请求映射（包含正负零、微小横移和非有限优先级），solver 回归测试继续覆盖整条链路。

```cmake
add_subdirectory(path/to/lunokhod/kinematics)
target_link_libraries(your_target PRIVATE kinematics)
```

单独构建和测试：

```bash
cmake -S kinematics -B build/kinematics
cmake --build build/kinematics -j
ctest --test-dir build/kinematics --output-on-failure
```
