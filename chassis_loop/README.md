# chassis_loop

`chassis_loop` 是底盘装配层。它不实现新的控制算法，而是在同一份 `dt` 与时间戳下固定执行：

```text
限幅 → 逆运动学 → 轮控输出 → 轮速测量 → 正运动学 → 位姿积分
```

公共入口是 `inc/chassis_loop.hpp`；`inc/wheel_set.hpp` 提供现成的 `WheelSet<Chassis>` 和 `WheelLoop<Chassis>`。命名空间是 `lunokhod::chassis_loop`，CMake target 是 `chassis_loop`，它传递依赖其余五个组件。

应用通过 `set_cmd()` 写入期望车体速度，每拍调用一次 `tick(dt, now)`，再从只读接口取得限幅后命令、实测速度、位姿和单轮状态。完整契约见[装配层组件说明](../docs/public/components/chassis_loop.md)。

```cmake
add_subdirectory(path/to/lunokhod/chassis_loop)
target_link_libraries(your_target PRIVATE chassis_loop)
```

单独构建和测试：

```bash
cmake -S chassis_loop -B build/chassis_loop
cmake --build build/chassis_loop -j
ctest --test-dir build/chassis_loop --output-on-failure
```
