# twist_acc_limiter

`twist_acc_limiter` 在车体 `Twist` 空间分别限制 `vx`、`vy`、`wz` 的每秒变化量。它输出限幅后的命令，并报告三个通道是否发生限幅；它不替调用方决定如何响应饱和。

公共入口是 `inc/twist_acc_limiter.hpp`，命名空间是 `lunokhod::twist_acc_limiter`，CMake target 是静态库 `twist_acc_limiter`，唯一库依赖是 `contracts`。

限幅应发生在逆运动学之前，使车体命令保持为一个整体。`limit(cmd, dt)` 持有上一拍状态，`reset()` 清空该状态。

```cmake
add_subdirectory(path/to/lunokhod/command/twist_acc_limiter)
target_link_libraries(your_target PRIVATE twist_acc_limiter)
```

单独构建和测试：

```bash
cmake -S command/twist_acc_limiter -B build/twist_acc_limiter
cmake --build build/twist_acc_limiter -j
ctest --test-dir build/twist_acc_limiter --output-on-failure
```
