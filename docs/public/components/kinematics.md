# kinematics 组件契约

`lunokhod::kinematics` 提供无状态的正、逆运动学。`DiffKinematic`、`MecanumKinematic` 和 `OmniKinematic<N>` 都暴露 `inverse_kinematics()` 与 `forward_kinematics()`。

- 长度单位为米，线速度为米每秒，角速度和轮速为弧度每秒。
- `DiffKinematic(wheelbase, wheel_radius)` 输出左、右轮，输入的 `vy` 不参与差速模型。
- `MecanumKinematic(lx, ly, radius)` 按四轮固定顺序计算；调用方必须保持同一轮序。
- `OmniKinematic<N>(center_radius, angle_offset, wheel_radius)` 的 `N` 在编译期限定为 3 至 6。
- 结果通过 `WheelSpeeds::count_` 表示有效轮数，数组容量固定为 6。

组件不保存控制状态，也不负责限速、故障判定或执行器输出。
