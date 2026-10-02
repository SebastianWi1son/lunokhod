# kinematics

`kinematics` 在车体速度 `Twist` 与轮角速度 `WheelSpeeds` 之间做无状态转换：

- `DiffKinematic`：两轮差速底盘。
- `MecanumKinematic`：四轮 Mecanum 底盘。
- `OmniKinematic<N>`：三至六轮全向底盘，轮数在编译期检查。

公共入口是 `inc/kinematics.hpp`；具体底盘类型分别在 `kinematic_diff.hpp`、`kinematic_mecanum.hpp`、`kinematic_omni.hpp`。命名空间是 `lunokhod::kinematics`，CMake target 是 `kinematics`，唯一依赖是 `contracts`。

所有底盘都提供：

```cpp
WheelSpeeds inverse_kinematics(const Twist& cmd) const;
Twist forward_kinematics(const WheelSpeeds& measured) const;
```

尺寸以米表示，车体线速度以米每秒表示，角速度与轮速以弧度每秒表示。构造参数和轮序见[运动学组件说明](../docs/public/components/kinematics.md)。

```cmake
add_subdirectory(path/to/lunokhod/kinematics)
target_link_libraries(your_target PRIVATE kinematics)
```

单独构建和测试：

```bash
cmake -S kinematics -B build/kinematics
cmake --build build/kinematics -j
ctest --test-dir build/kinematics --output-on-failure
```
