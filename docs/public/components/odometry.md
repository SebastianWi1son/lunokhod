# odometry 组件契约

`lunokhod::odometry::Odometry` 接收车体坐标系 `Twist` 和时间步长，积分得到二维 `Pose`。它不读取编码器，也不包含底盘几何；调用方负责先用运动学得到车体速度。

- `update(body_twist, dt, tick, cmd, ws)` 先更新连续航向，再用该航向折算世界坐标位移。
- `pose()` 返回航向折返到 `[-π, π)` 的位姿；`yaw_continuous()` / `yaw_ref()` 返回未折返航向。
- 构造参数 `twist_scale` 对三个速度通道统一缩放。
- 传入 `SampleSink` 且同时提供 `WheelSpeeds` 时，每次更新输出一条 `OdometrySample`；组件不负责缓存和文件 I/O。

`reset()` 可回到原点，也可用指定 `Pose` 重新设定状态。
