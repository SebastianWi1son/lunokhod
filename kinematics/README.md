# kinematics

`kinematics` 在车体速度 `Twist` 与轮角速度 `WheelSpeeds` 之间做无状态转换：

- `lunokhod::diff::Kinematic`：两轮差速底盘。
- `MecanumKinematic`：四轮 Mecanum 底盘。
- `OmniKinematic<N>`：三至六轮全向底盘，轮数在编译期检查。

公共聚合入口是 `chassis.hpp`；具体底盘类型分别在 `diff/kinematic.hpp`、`kinematic_mecanum.hpp`、`kinematic_omni.hpp`。差速使用 `lunokhod::diff`，麦轮与全向轮暂时保留 `lunokhod::kinematics`。CMake target 是 `kinematics`，唯一依赖是 `contracts`。

所有底盘都提供：

```cpp
WheelSpeeds inverse_kinematics(const Twist& cmd) const;
Twist forward_kinematics(const WheelSpeeds& measured) const;
```

尺寸以米表示，车体线速度以米每秒表示，角速度与轮速以弧度每秒表示。构造参数和轮序见[运动学组件说明](../docs/public/components/kinematics.md)。

## 差速 solver

`diff/solver.hpp` 提供 `lunokhod::diff::Solver`，接收 `TwistRequest`、`FixedWheelFeedback<2>` 和 `dt`，返回 `diff::SolveResult`。它持有一份 `diff::Geometry`，独立运行带检查的正、逆解，不访问硬件，也不替调用方决定停止或降级。

内部函数位于 `diff/detail/` 与 `lunokhod::diff::detail`。这次整理只改变归属和引用；检查顺序、几何重复检查和局部算法对象构造尚未收敛。

差速专属契约来自 `contracts/diff/`。`TwistRequest`、轴反馈和固定轮反馈仍使用共享契约；“固定轮”不意味着不能横移，见[领域术语](../GLOSSARY.md)。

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
