# 集成

## 统一消费入口

需要 CMake 3.28 和 C++17。使用根工程，不再逐个添加原组件目录：

```cmake
add_subdirectory(path/to/lunokhod external/lunokhod)
target_link_libraries(fw PRIVATE lunokhod::core)
```

被其他工程引入时，`LUNOKHOD_DEV_BUILD` 默认 OFF，不生成测试、示例和分析工具。core 只有头文件路径和语言要求，不产生二进制或自动包含其他模型。

```cpp
#include <families/fixed_wheel/models/diff/kinematic.hpp>
// Or select the checked solving interface:
// #include <families/fixed_wheel/models/diff/solver.hpp>
```

源码职责目录直接位于仓库根，include 不带 `lunokhod/` 前缀；C++ namespace 和 CMake target 仍带 `lunokhod`。纯头文件消费也可自行添加仓库根 include 路径并启用 C++17。不要将每个子目录都添加为裸头文件搜索路径。

## 可选编译工具

在 add_subdirectory 前显式启用所需工具：

```cmake
set(LUNOKHOD_BUILD_WHEEL ON CACHE BOOL "" FORCE)
add_subdirectory(path/to/lunokhod external/lunokhod)
target_link_libraries(fw PRIVATE lunokhod::wheel)
```

开关与目标分别为：

- `LUNOKHOD_BUILD_WHEEL` → `lunokhod::wheel`，传递 vendored ctlkit 的必要依赖。
- `LUNOKHOD_BUILD_TWIST_ACC_LIMITER` → `lunokhod::twist_acc_limiter`。
- `LUNOKHOD_BUILD_CHASSIS_LOOP` → `lunokhod::chassis_loop`，会启用前两项必要依赖。

可选编译工具在消费模式默认 OFF，在顶层开发模式默认 ON；显式设置会覆盖默认值。只使用 ControllerCore 和模型 Solver 时链接 core，不需要打开完整 chassis_loop。

本次提供 add_subdirectory 消费入口，不提供已完成的安装包或 find_package 接口。嵌入式与其他宿主仍须使用自身工具链验证。

## 2.x 迁移

本次重组改变 include 路径、模型 namespace 和构建目标；不提供旧路径或旧名称兼容转发。下游应固定旧 SHA，或一起更新到新接口，不能混用两套搜索路径。

| 原入口或类型 | 新入口或类型 |
|---|---|
| `chassis.hpp` | `families/fixed_wheel/kinematics.hpp` |
| `diff/solver.hpp` | `families/fixed_wheel/models/diff/solver.hpp` |
| `mecanum/solver.hpp` | `families/fixed_wheel/models/mecanum/solver.hpp` |
| `lunokhod::diff::Kinematic` / `Solver` | `lunokhod::fixed_wheel::diff::Kinematic` / `Solver` |
| `lunokhod::kinematics::MecanumKinematic` | `lunokhod::fixed_wheel::mecanum::Kinematic` |
| `lunokhod::kinematics::OmniKinematic<N>` | `lunokhod::fixed_wheel::omni::Kinematic<N>` |
| `lunokhod::mecanum::Solver` | `lunokhod::fixed_wheel::mecanum::Solver` |
| `lunokhod::FixedWheelFeedback<N>` | `lunokhod::fixed_wheel::FixedWheelFeedback<N>` |
| `lunokhod::CurvatureRequest` | `lunokhod::axle_steered::CurvatureRequest` |
| `lunokhod::AckermannFeedback` | `lunokhod::axle_steered::ackermann::AckermannFeedback` |
| `lunokhod::SwerveFeedback<N>` / `SwerveModuleFeedback` | 相同类型名移入 `lunokhod::swerve` |
| `lunokhod::SwerveSolver<N>` | `lunokhod::swerve::independent_modules::Solver<N>` |
| `controller_core.hpp` | `control/controller_core.hpp` |
| 原模块 CMake target | core 或所需的 `lunokhod::*` 可选目标 |

模型的契约均位于模型目录自己的 contracts/。内部状态、检查与编排的直接包含路径也需更新；报告字段、阶段优先级、公式、默认测量状态与当前循环顺序不变。

消费模式测试覆盖纯数学入口、Solver + ControllerCore、单轮控制、限制器和完整旧循环，并检查无关目标与开发产物未泄漏。它不代替真实固件或硬件验收。
