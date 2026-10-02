# contracts

`contracts` 是 lunokhod 的共享数据契约层，不依赖仓内其他组件。通用运动类型包括：

- `lunokhod::Twist`：车体坐标系速度 `vx_`、`vy_`、`wz_`。
- `lunokhod::WheelSpeeds`：有效轮数 `count_` 与最多六轮的速度数组。
- `lunokhod::Pose`：世界坐标系二维位姿 `x_`、`y_`、`yaw_`。

`request.hpp` 提供 `TwistRequest` 与 `CurvatureRequest`；`feedback/` 提供轴反馈、固定轮反馈、Swerve 与 Ackermann 反馈。

差速专属的几何、状态和结果位于 `diff/`，命名空间是 `lunokhod::diff`：

- `diff/geometry.hpp`：`Geometry` 与 `GeometryStatus`。
- `diff/feedback.hpp`：左右轮反馈的 `FeedbackReport` 与相关状态。
- `diff/result.hpp`：组合正、逆解报告的 `SolveResult`；分别的结果位于 `diff/inverse_result.hpp` 与 `diff/forward_result.hpp`。
- `diff/request_status.hpp` 与 `diff/inverse_numerics_status.hpp`：差速请求检查、当前逆解公式的数值检查状态。

通用类型仍位于 `lunokhod`，不会因差速 namespace 整理而复制一份。差速的 `FeedbackReport` 不是所有固定轮或 Swerve 模型的通用报告。

基础公共头文件是 `contracts.hpp`，CMake target 是 `contracts`。这是纯头文件组件，没有独立测试程序；差速契约行为由 `kinematics` 的 solver 测试覆盖。

```cmake
add_subdirectory(path/to/lunokhod/contracts)
target_link_libraries(your_target PRIVATE contracts)
```

单独验证配置与构建：

```bash
cmake -S contracts -B build/contracts
cmake --build build/contracts
```
