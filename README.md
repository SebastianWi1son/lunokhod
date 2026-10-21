# lunokhod

lunokhod 是面向单刚体、平面轮式底盘的 C++17 库，内部提供可按需组合的运动学、KinematicsSolver、执行器控制和里程计工具。统一维护、版本、文档与构建入口，不要求使用者接入完整控制框架。

可以只调用纯运动学，选择带检查和事实报告的 KinematicsSolver，或自行组合控制工具。必要依赖保持单向，不连带引入无关算法、执行器或宿主；核心不要求操作系统、ROS、动态分配、异常或 RTTI。单轮控制链接外部 [ctlkit](https://github.com/SebastianWi1son/ctlkit)，仓内不保存其算法副本；仅消费 core 不拉取它。固件、硬件驱动与上层故障响应不属于本仓库。

1.0 源码冻结基线为 `4433775595113233bda16d892a03eecc0c0eef33`，冻结快照为 `v1.0.0`。2.x 在 `develop/2.x` 与对应 topic 开发，验收后晋级 `main`；标签及远端状态以 Git refs 为准，见[贡献指南](CONTRIBUTING.md)。

## 组织与能力

源码职责目录直接位于仓库根，模型契约和算法就近维护。家族与具体模型不是同一层；目录存在不等于已支持整个家族。

- [全库共享内容](common/README.md)：Twist、Pose、轴反馈、共享状态与检查。
- [固定轮家族](families/fixed_wheel/README.md)：Diff、Mecanum、Omni 纯运动学；三种模型均有检查求解（Omni 支持 3～6 轮）。
- [车轴转向家族](families/axle_steered/README.md)：Ackermann 纯正逆解与检查 KinematicsSolver，报告转向域及反馈一致性；不含执行器约束或实车联动适配。
- [舵驱家族](families/swerve/README.md)：目前仅反馈契约与 KinematicsSolver 声明，没有算法。
- [泛型消费入口](interfaces/README.md)、[里程计](odometry/README.md)：头文件工具。
- [速度轴控制](actuator/axis/velocity/README.md)、[加速度限制器](command/twist_acc_limiter/README.md)：可选编译工具。
- [现有控制循环](chassis_loop/README.md)：保留固定轮装配流程，不归为 legacy，不是 V2 通用宿主的已实现版本。

## 接入

根 CMake 同时是消费入口和开发入口，要求 CMake 3.28 及 C++17 编译器。消费方默认不生成测试、示例、工具或可选编译实现：

```cmake
add_subdirectory(path/to/lunokhod external/lunokhod)
target_link_libraries(your_target PRIVATE lunokhod::core)
```

```cpp
#include <families/fixed_wheel/models/diff/kinematics/kinematics.hpp>
```

`core` 提供头文件路径和 C++17 要求，不自动包含或实例化全部模型。可选目标的启用方式及 2.x 路径、namespace 迁移见[集成指南](docs/public/INTEGRATION.md)。

## 开发验证

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Debug
cmake --build build -j
ctest --test-dir build --output-on-failure
python3 scripts/ci_local.py
```

顶层开发模式默认验证全部工具。测试、示例、分析工具分别位于 `tests/`、`examples/`、`tools/`；具体架构见[公开架构](docs/public/ARCHITECTURE.md)，文档入口见[docs/public](docs/public/README.md)。

本项目按 MIT 许可证发布，见 [LICENSE](LICENSE)。
