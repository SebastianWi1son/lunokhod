# chassis_loop

保留现有固定轮装配工具，不归为 legacy。本次只整理路径与构建依赖，不改变 tick 的顺序：

```text
限幅 → 逆运动学 → apply → measure → 正运动学 → 里程计
```

公共头文件为 `<chassis_loop/chassis_loop.hpp>`；`wheel_set.hpp` 提供 WheelSet 与 WheelLoop。namespace 仍为 `lunokhod::chassis_loop`。

使用 `WheelSet<Model>` 时须另行包含所选模型的 `kinematics.hpp`；WheelSet 不再间接引入固定轮家族的全部数学模型。

`WheelSetConfig` 只有 `pid_`，直接使用外部 ctlkit 的 `ctl::pid::Config`；不提供旧 `wheel::PIDConfig` 或 `ctl::PIDConfig` 别名。V2 删除了 `WheelSetConfig::planner_`（破坏性变更）：轮级不再整形，限制器是唯一的整形层，起步斜率只由 `acc_vx_` / `acc_vy_` / `acc_wz_` 决定，其中平移按矢量统一限速并保持方向，见[限制器](../command/twist_acc_limiter/README.md)。原轮级两级 LPF 改为 `ChassisLoopConfig::filter_tf_`（默认 0.02 s，与原默认相同，0 关闭），在限速后对 Twist 平滑；固定轮逆解是线性的且三分量共用一个时间常数，所以与原先逐轮滤波等价（测试 12 独立复算）。原轮级 1500/s 斜坡不再存在。`cmd()` 与 `limit_result().out_` 现在是平滑后的值，`is_*_lim_` 仍只表示限速是否改动了该分量。

循环本身没有制动或滑行入口。宿主在循环外让车轮停下或改变实际速度后，须调用 `set_limiter_state(twist)` 把限制器全部状态同步到当前实际 Twist（停稳即零），否则下一拍会从旧状态继续，可能重新加速；这项协调由宿主负责。循环仍消费 VelocityAxisController 的速度与 effort，尚未传播 ctlkit 的本拍受检错误。

启用 `LUNOKHOD_BUILD_CHASSIS_LOOP` 后链接 `lunokhod::chassis_loop`；该完整工具需要 core、velocity_axis 与 twist_acc_limiter。只使用 KinematicsSolver + ControllerCore 则链接 core，不需要启用本工具。

应用提供执行器适配并驱动 tick，库不拥有线程、定时器或 HAL。未来可演进为反馈先行的可选宿主编排，但当前仍是旧固定轮顺序，不声称已经实现新流程。

当前行为见[装配契约](../docs/public/components/chassis_loop.md)，接入见[集成指南](../docs/public/INTEGRATION.md)。根工程开发构建后，独立验证使用 `ctest --test-dir build -L chassis_loop --output-on-failure`。
