# kinematics

`kinematics` 在车体速度 `Twist` 与轮角速度 `WheelSpeeds` 之间做无状态转换：

- `lunokhod::diff::Kinematic`：两轮差速底盘。
- `MecanumKinematic`：四轮 Mecanum 底盘。
- `OmniKinematic<N>`：三至六轮全向底盘，轮数在编译期检查。

公共聚合入口是 `chassis.hpp`；具体底盘类型分别在 `diff/kinematic.hpp`、`mecanum/kinematic.hpp`、`kinematic_omni.hpp`。差速使用 `lunokhod::diff`；麦轮与全向轮的纯数学算法暂时保留 `lunokhod::kinematics`，麦轮 solver 使用 `lunokhod::mecanum`。CMake target 是 `kinematics`，唯一依赖是 `contracts`。

所有底盘都提供：

```cpp
WheelSpeeds inverse_kinematics(const Twist& cmd) const;
Twist forward_kinematics(const WheelSpeeds& measured) const;
```

尺寸以米表示，车体线速度以米每秒表示，角速度与轮速以弧度每秒表示。构造参数和轮序见[运动学组件说明](../docs/public/components/kinematics.md)。

## 差速 solver

`diff/solver.hpp` 提供 `lunokhod::diff::Solver`，接收 `TwistRequest`、`FixedWheelFeedback<2>` 和 `dt`，返回 `diff::SolveResult`。它持有一份 `diff::Geometry`，独立运行带检查的正、逆解，不访问硬件，也不替调用方决定停止或降级。

检查函数位于 `diff/check/` 与 `lunokhod::diff::check`；正、逆解编排位于 `diff/solve/` 与 `lunokhod::diff::solve`。`check/` 返回状态或报告，`solve/` 编排检查、调用纯数学算法并组装分支结果，`Solver` 持有配置并汇总两条独立链路。内部函数不属于稳定公共入口；检查顺序、几何重复检查和局部算法对象构造尚未收敛。

差速专属契约来自 `contracts/diff/`。`TwistRequest`、轴反馈和固定轮反馈仍使用共享契约；“固定轮”不意味着不能横移，见[领域术语](../GLOSSARY.md)。

## 麦轮 solver

`mecanum/solver.hpp` 提供 `lunokhod::mecanum::Solver`，持有一份 `mecanum::Geometry`，接收 `TwistRequest`、`FixedWheelFeedback<4>` 和 `dt`，返回 `mecanum::SolveResult`。请求逆解与反馈正解独立运行，可由 `ControllerCore` 按同一接口消费。

几何参数为半轴距、半轮距、共同轮半径，参考点为轮组矩形中心；轮序为前左、前右、后左、后右。仅覆盖约定滚子方向的对称矩形四轮模型，详细方向约定见[运动学组件说明](../docs/public/components/kinematics.md)。

逆解接受有限横移，检查请求、几何、当前公式的数值条件及输出。正解逐轮报告反馈状态，只有四轮都提供有限测量才继续检查几何、公式数值条件及车体速度输出。失败不交付零值替代结果，也不做缺轮降级、限速或可信度判断；当前无状态实现不使用也不校验 `dt`。

契约位于 `contracts/mecanum/`；检查与正逆解编排分别位于 `mecanum/check/`、`mecanum/solve/`，作用域分别是 `lunokhod::mecanum::check`、`lunokhod::mecanum::solve`，不属于稳定公共入口。纯数学算法位于 `mecanum/kinematic.hpp`，仍使用 `lunokhod::kinematics::MecanumKinematic`。几何重复检查和局部算法对象构造尚未收敛。回归测试使用独立运动学复算，覆盖脏数据、数值边界、分支独立性和 `ControllerCore` 接入；尚未进行实车验收。

本次职责整理改变了直接包含的头文件路径；旧 `detail/`、平铺分支结果和检查状态头文件需迁移至新路径。`diff/solver.hpp`、`mecanum/solver.hpp`、`chassis.hpp` 入口及公共类型名称不变，没有添加旧路径转发头。契约目录的 `report/` 与 `result/` 不引入新的公共类型命名空间。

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
