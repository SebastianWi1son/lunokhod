# contracts

`contracts` 是 lunokhod 的共享数据契约层，不依赖仓内其他组件。通用运动类型包括：

- `lunokhod::Twist`：车体坐标系速度 `vx_`、`vy_`、`wz_`。
- `lunokhod::WheelSpeeds`：有效轮数 `count_` 与最多六轮的速度数组。
- `lunokhod::Pose`：世界坐标系二维位姿 `x_`、`y_`、`yaw_`。

`request.hpp` 提供 `TwistRequest` 与 `CurvatureRequest`；`feedback/` 提供轴反馈、固定轮反馈、Swerve 与 Ackermann 反馈。

`report/vel_axis_feedback_status.hpp` 提供共享的 `lunokhod::VelAxisFeedbackStatus`：`not_checked`、`missing_measurement`、`non_finite`、`finite_measurement`。它只描述速度轴测量是否提供及数值是否有限，不表示传感器可信度或机械范围合规。

Diff 与 Mecanum 原有的两份 `WheelFeedbackStatus` 已提取为该共享类型；`diff::WheelFeedbackStatus` 与 `mecanum::WheelFeedbackStatus` 保留为类型别名。它们现在是同一类型，依赖原来两个不同枚举类型的重载或特化须调整；各自的 `FeedbackReport` 字段和默认状态保持不变。

`report/twist_finite_status.hpp` 提供全库共享契约 `lunokhod::TwistFiniteStatus`，来源是 Diff 与 Mecanum 原先重复的 `ForwardOutputStatus`。`valid` 仅表示 `vx_`、`vy_`、`wz_` 均有限；其余状态标记首个非有限分量，不表示车型兼容、机械可达或观测可信。

`diff::ForwardOutputStatus` 与 `mecanum::ForwardOutputStatus` 保留为共享类型的别名，不再是两个不同的枚举；依赖不同类型区分重载或特化的代码须调整。该类型提取不改变正解结果字段或载荷交付条件。`Twist` 描述平面车体瞬时运动，不包含转向构型或位姿。

`report/positive_lengths_status.hpp` 提供共享契约 `PositiveLengthsStatus`，仅描述一组长度是否全部有限且严格为正。来源是 Diff 与 Mecanum 相同的几何检查状态；两个模型的 `GeometryStatus` 保留为该类型的别名，不再是两个不同枚举，依赖原类型区分重载或特化的代码须调整。两种 Geometry 的字段与参考点仍各自定义；该状态不表示公式数值条件或任意车辆几何已通过检查。

模型契约按职责组织：`geometry.hpp` 定义配置，`report/` 定义检查结论，`result/` 定义分支结果，`result.hpp` 汇总正逆解。`Status` 是单项检查结论，`FeedbackReport` 汇集逐轮结论，因此目录统一命名为 `report/`，但保留两种类型名称。各类型仍位于原模型命名空间，契约层不包含检查或求解实现。

差速专属的几何、状态和结果位于 `diff/`，命名空间是 `lunokhod::diff`：

- `diff/geometry.hpp`：几何配置 `Geometry`；检查状态位于 `diff/report/geometry_status.hpp`。
- `diff/report/feedback.hpp`：左右轮反馈的 `FeedbackReport` 与相关状态。
- `diff/result.hpp`：组合正、逆解报告的 `SolveResult`；分别的结果位于 `diff/result/inverse.hpp` 与 `diff/result/forward.hpp`。
- `diff/report/request_status.hpp` 与 `diff/report/inverse_numerics_status.hpp`：差速请求检查、当前逆解公式的数值检查状态。

通用类型仍位于 `lunokhod`，不会因差速 namespace 整理而复制一份。差速的 `FeedbackReport` 不是所有固定轮或 Swerve 模型的通用报告。

麦轮专属契约位于 `mecanum/`，命名空间是 `lunokhod::mecanum`：

- `mecanum/geometry.hpp`：对称矩形四轮、等轮半径的 `Geometry`；参考点为轮组矩形中心，检查状态位于 `mecanum/report/geometry_status.hpp`。
- `mecanum/report/feedback.hpp`：前左、前右、后左、后右的四轮 `FeedbackReport`。
- `mecanum/result.hpp`：组合正、逆解的 `SolveResult`；分支结果分别位于 `mecanum/result/inverse.hpp` 与 `mecanum/result/forward.hpp`。
- 请求、公式数值和输出检查状态分别位于 `mecanum/report/` 中对应的 `*_status.hpp`。

麦轮仍消费共享的 `TwistRequest` 与 `FixedWheelFeedback<4>`，允许有限横移请求。阶段报告中的空 `optional` 表示本分支未到达对应阶段；结果载荷仅在该分支成功时提供。输出检查报告首个失败项，反馈检查则报告全部四轮。有限测量不代表测量可信或真实运动已知。

Diff 和 Mecanum 的 Solver 在构造时检查并保存几何状态，各分支只有到达几何阶段时才报告该状态。空几何报告不代表配置从未检查过；错误配置仍保留失败状态，不会被洗成合法值。结果结构没有新增字段。

基础公共头文件是 `contracts.hpp`，CMake target 是 `contracts`。这是纯头文件组件，没有独立测试程序；共享检查与差速、麦轮契约行为由 `kinematics` 的共享检查测试及 solver 测试覆盖。

```cmake
add_subdirectory(path/to/lunokhod/contracts)
target_link_libraries(your_target PRIVATE contracts)
```

单独验证配置与构建：

```bash
cmake -S contracts -B build/contracts
cmake --build build/contracts
```
