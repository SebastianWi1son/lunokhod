# odometry

`odometry` 把车体坐标系中的 `Twist` 积分为二维 `Pose`。它不读取编码器，也不知道底盘类型；调用方先用运动学正解得到实测 `Twist`，再交给它积分。

公共入口是 `inc/odometry.hpp`，命名空间是 `lunokhod::odometry`，CMake target 是 `odometry`，唯一依赖是 `contracts`。

除 `pose()` 与连续角 `yaw_continuous()` 外，组件还提供可选的 `SampleSink`。每次更新后可输出同一拍的时间、命令、实测轮速、实测车体速度和位姿，但不负责缓存或文件 I/O。

积分顺序、标定系数和记录边界见[里程计组件说明](../docs/public/components/odometry.md)。

```cmake
add_subdirectory(path/to/lunokhod/odometry)
target_link_libraries(your_target PRIVATE odometry)
```

单独构建和测试：

```bash
cmake -S odometry -B build/odometry
cmake --build build/odometry -j
ctest --test-dir build/odometry --output-on-failure
```
