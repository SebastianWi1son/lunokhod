# kinematics 组件契约

`kinematics` target 提供无状态的正、逆运动学。差速类型为 `lunokhod::diff::Kinematic`；`MecanumKinematic` 和 `OmniKinematic<N>` 仍位于 `lunokhod::kinematics`。三者都暴露 `inverse_kinematics()` 与 `forward_kinematics()`。

- 长度单位为米，线速度为米每秒，角速度和轮速为弧度每秒。
- `lunokhod::diff::Kinematic(track_width, wheel_radius)` 输出左、右轮，尺寸分别是轮距和共同轮半径；输入的 `vy` 不参与纯数学映射。
- `MecanumKinematic(lx, ly, radius)` 按四轮固定顺序计算；调用方必须保持同一轮序。
- `OmniKinematic<N>(center_radius, angle_offset, wheel_radius)` 的 `N` 在编译期限定为 3 至 6。
- 结果通过 `WheelSpeeds::count_` 表示有效轮数，数组容量固定为 6。

纯数学映射不保存控制状态，也不负责限速、故障策略或执行器输出。

## V2 两轮差速求解入口

`diff/solver.hpp` 提供 `lunokhod::diff::Solver(diff::Geometry)`：

- `solve(TwistRequest, FixedWheelFeedback<2>, dt)` 独立运行请求逆解与反馈正解，返回 `diff::SolveResult`。
- 请求和观测的参考点均为轮轴中点，反馈轮序为左、右。
- 逆解依次检查请求、几何、当前公式的浮点系数及输出；横移请求会被报告，不会被静默投影成零横移。
- 正解依次检查两轮反馈、几何及输出；任一轮缺失或非有限时，不交付完整车体速度。
- 各阶段失败保留具体报告，后续未执行检查保持为空。无有效结果时，不用零轮速或零车体速度代替。
- 当前 solver 无动态控制状态，`dt` 不使用也不校验；反馈推算的运动不保证等于真实运动。
- 理想轮速尚未处理执行器约束。构造算法对象和几何检查的共享收敛尚未实施。

契约定义位于 `contracts/diff/`，不依赖 solver。内部检查位于 `diff/detail/`，不属于稳定公共入口。
