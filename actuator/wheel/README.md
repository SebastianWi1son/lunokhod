# wheel

`wheel` 是单轮执行层：接收轮速目标，经平滑规划和 PID 计算后，通过回调读取实测转速并写出 effort。

公共入口是 `inc/wheel.hpp`，命名空间是 `lunokhod::wheel`，CMake target 是静态库 `wheel`。算法原语来自仓内 vendored `ctlkit`，消费方只需链接 `wheel`。

平台需要提供两个函数：

```cpp
float measure_speed(uint8_t motor_id, float dt);
void set_effort(uint8_t motor_id, int16_t effort);
```

`measure_speed` 返回轮角速度；`set_effort` 接收 PID 配置所定义量程内的有符号输出。`Wheel::update(dt)` 每拍各调用一次。

```cmake
add_subdirectory(path/to/lunokhod/actuator/wheel)
target_link_libraries(your_target PRIVATE wheel)
```

单独构建和测试：

```bash
cmake -S actuator/wheel -B build/wheel
cmake --build build/wheel -j
ctest --test-dir build/wheel --output-on-failure
```
