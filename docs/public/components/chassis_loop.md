# chassis_loop 组件契约

`lunokhod::chassis_loop::ChassisLoop<ActuatorSet>` 是装配层。每次 `tick(dt, now)` 固定执行：

```text
set_cmd → 加速度限幅 → 逆运动学 → apply → measure → 正运动学 → 里程计积分
```

`ActuatorSet` 需要提供 `inverse(Twist)`、`apply(WheelSpeeds, dt)`、`measure(WheelSpeeds)`、`forward(WheelSpeeds)` 和 `effort(index)`。仓内的 `WheelSet<Chassis>` 是一个可直接使用的实现，并通过 `WheelLoop` 别名接入。

循环提供最近一拍的命令、实测速度、位姿、限幅标志、轮目标和 effort。它不决定安全策略、故障响应或传感器可信度；这些决定属于应用层。
