# contracts

`contracts` 是 lunokhod 的共享数据契约层，只提供三种固定容量的普通数据结构：

- `lunokhod::Twist`：车体坐标系速度 `vx_`、`vy_`、`wz_`。
- `lunokhod::WheelSpeeds`：有效轮数 `count_` 与最多六轮的速度数组。
- `lunokhod::Pose`：世界坐标系二维位姿 `x_`、`y_`、`yaw_`。

公共头文件是 `inc/contracts.hpp`，CMake target 是 `contracts`。它是纯头文件组件，不依赖仓内其他组件，也没有独立测试程序。

```cmake
add_subdirectory(path/to/lunokhod/contracts)
target_link_libraries(your_target PRIVATE contracts)
```

单独验证配置与构建：

```bash
cmake -S contracts -B build/contracts
cmake --build build/contracts
```
