# chassis_loop 组件契约

`lunokhod::chassis_loop::ChassisLoop<ActuatorSet>` 是装配层。每次 `tick(dt, now)` 固定执行：

```text
set_cmd → 加速度限幅 → 逆运动学 → apply → measure → 正运动学 → 里程计积分
```

限幅与可选平滑（`ChassisLoopConfig::filter_tf_`，默认 0.02 s）都在 Twist 上完成，是循环里唯一的整形层；`WheelSet` 的速度轴只跟踪轮目标，不再自行斜坡或滤波。宿主在循环外让车轮停下后，须用 `set_limiter_state()` 把限制器同步到实际 Twist。

`ActuatorSet` 需要提供 `inverse(Twist)`、`apply(WheelSpeeds, dt)`、`measure(WheelSpeeds)`、`forward(WheelSpeeds)` 和 `effort(index)`。仓内的 `WheelSet<Chassis>` 是一个可直接使用的实现，并通过 `WheelLoop` 别名接入。

循环提供最近一拍的命令、实测速度、位姿、限幅标志、轮目标和 effort。它不决定安全策略、故障响应或传感器可信度；这些决定属于应用层。

`WheelSet<Chassis>` 不包含具体模型；消费者须显式包含所选模型的 `kinematics.hpp`。模型方法为 `inverse_kinematics()` 与 `forward_kinematics()`，不同于 ActuatorSet 的五个装配方法，后者名称和行为保持不变。

入口已迁至 `chassis_loop/`，链接可选目标 `lunokhod::chassis_loop`。当前实现不归为 legacy，但仍保留上述顺序，不代表未来反馈先行的通用宿主已经实现。轻量的 `ControllerCore` 独立位于 `interfaces/`，只转发注入 KinematicsSolver 的调用，使用它不需要启用完整控制循环。
