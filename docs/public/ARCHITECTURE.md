# 架构

## 产品定位

lunokhod 是面向单刚体、平面轮式底盘的一个 C++17 库，工具按需组合，统一维护、版本、文档和构建入口。多个构建目标不意味着多个独立发布产品，也不要求接入完整控制框架。

调用方可以直接使用纯运动学、使用带检查和事实报告的 KinematicsSolver，或选择控制编排、执行器控制和里程计工具。使用深度可选，不是必须逐层接入的流水线。当前 KinematicsSolver 输出理想轮端目标；完整执行器约束、更多车型和宿主适配仍须逐项实现与验收。

消费分为纯数学、检查求解、宿主循环三种能力深度；每种深度既可使用具体模型，也可通过泛型接口编写可替换模型的代码。外层依赖必要的内层，内层不反依赖外层，不要求包含内层所有车型。默认获取整库、按需编译；极小消费可以按集成指南摘取完整头文件依赖集合，不重新拆成多个独立发布库。

核心不要求硬件访问、操作系统、ROS、动态分配、异常或 RTTI。库只交事实，不替调用方决定数据可信度、故障响应或安全策略。速度轴控制链接外部 ctlkit，仓内不保存其算法副本；不能把整个库称为没有第三方实现的“零依赖库”。

## 源码归属

以下为仓库根目录，不再另设内层 `lunokhod/`。include 路径相对仓库根，namespace 仍使用 `lunokhod`。

```text
仓库根/
├── common/                     全库共享类型、状态与检查
├── families/
│   ├── fixed_wheel/
│   │   ├── shared/             固定轮反馈、轮速打包与共享数学设施
│   │   │   └── jacobian.hpp
│   │   └── models/
│   │       ├── diff/
│   │       ├── mecanum/
│   │       └── omni/
│   ├── axle_steered/
│   │   ├── shared/             曲率请求与有限性检查
│   │   └── models/ackermann/   契约、纯数学、检查与 KinematicsSolver
│   └── swerve/
│       ├── shared/             舵驱反馈
│       └── models/independent_modules/ 现有 KinematicsSolver 声明
├── interfaces/                 泛型数学接口与轻量计算编排
│   ├── kinematics_interface.hpp
│   └── kinematics_solver_interface.hpp
├── chassis_loop/               保留现有固定轮循环
├── command/
├── actuator/
│   ├── axis/velocity/          速度轴控制、请求与可选制动轨迹
│   │   ├── velocity_axis_controller.hpp
│   │   ├── velocity_axis_controller.cpp
│   │   ├── shared/
│   │   └── braking/
│   ├── module/swerve/           目前仅设计 README，模块实现待开发
│   └── observation/            独立停稳条件观察与数据
└── odometry/
```

每个模型集中维护，不按全库三层拆散。模型内部 `kinematics/` 保存纯数学与必要的 Geometry、数学输入输出契约；`solver/` 保存测量契约、检查报告、结果、check、solve 和 KinematicsSolver，单向依赖前者。两处 contracts 都只保存数据，不包含算法。Omni 同样实现两种使用深度（3～6 轮），Swerve 当前只有后者的求解器声明。家族共享内容进入家族 `shared/`，全库共享内容进入根 `common/`，不在这两层再复制 contracts/check/report 目录。

已实现求解器的 `solver/contracts/report/` 按 configuration、inverse、forward 三种使用场景合并小状态与报告定义，枚举仍保持原有类型和粒度；`solver/contracts/result.hpp` 保存两条分支及整拍结果。短检查同样按配置、逆解和正解分组，数值检查及 Ackermann 一致性检查仍独立；`solver/solve/` 继续负责阶段编排。文件合并不改变检查顺序、optional 阶段含义、算法或失败行为，不为某模型补不存在的检查以追求对称。

`axle_steered` 是本项目的车轴转向家族组织名称，不是所有转向轮的全集；Swerve 同样具有转向轮。家族依据机械组织、运动约束与求解原理，而不是只凭请求相同。术语见[领域词表](../../GLOSSARY.md)。

namespace 表达家族和模型，不复制纯组织目录 `families/models`：

- `lunokhod::fixed_wheel::diff`、`mecanum`、`omni` 提供各自的 `Kinematics`；Diff/Mecanum 各自提供 `KinematicsSolver`，Omni 提供 `KinematicsSolver<N>`（3～6 轮）。
- `lunokhod::KinematicsBase` 保存全库静态数学转发接口；`lunokhod::fixed_wheel::kinematics` 只保存固定轮共享 Jacobian 等数学设施。
- `lunokhod::check` 保存全库共享检查；`fixed_wheel::feedback` 保存家族打包函数。
- `lunokhod::axle_steered::ackermann` 提供 Ackermann 契约、Kinematics 与 KinematicsSolver；`ackermann::check` 提供模型检查；`lunokhod::swerve::independent_modules` 保存当前舵驱 KinematicsSolver 声明。
- `lunokhod::axle_steered::check` 提供曲率请求有限性检查；该事实与模型机械可达性分开报告，不包含请求限幅。

`common/`、`shared/`、`interfaces/` 只是目录归属，不增设对应 namespace。模型纯数学入口为 `kinematics/kinematics.hpp` / `Kinematics`，正逆解方法统一为 `inverse_kinematics()` 与 `forward_kinematics()`；检查求解入口为 `solver/kinematics_solver.hpp` / `KinematicsSolver`。现有数学模型接入通用 CRTP 转发器，四种输入输出关联类型仍由模型定义，不共享不同物理模型的公式，也不保证互逆；原公式、报告、检查顺序与模型 namespace 保持不变。

泛型接口集中在 interfaces，不自动包含具体模型。用户直接包含所选模型；可见的内部 `solver/check/`、`solver/solve/` 不因此成为稳定公共接口。现有 chassis_loop 仍在原目录，不通过空壳入口宣称新循环已适配。

`actuator/` 按轴控制、机械模块编排与独立观察划分职责。轴按控制量区分速度轴和位置轴，不按有刷、无刷或步进电机划分；控制算法与硬件驱动是另外两个维度。当前只实现速度轴的 SmoothPlanner + PID 控制器 `VelocityAxisController`，位于 `axis/velocity/velocity_axis_controller.hpp` 与 `.cpp`，namespace 为 `lunokhod::actuator::velocity`。不另设 src、Wheel 转发壳或运行期万能执行器基类。请求、检查、输出模式和逐拍报告在同级 `shared/`，不因此成为所有轴共有契约。

速度轴可选制动位于 `axis/velocity/braking/`：`trajectory_types.hpp` 保存规划与参考数据，`trajectory.hpp` 实现规划、求值和播放，联合执行及其报告独立保留。普通控制器不依赖轨迹或停稳观察，只有联合执行组合控制器与播放。`observation/standstill.hpp` 与 `standstill_types.hpp` 使用 `lunokhod::actuator::observation`，仅消费样本和时间，不引入 ctlkit 或操作输出；数据头不包含检查或算法实现。详见[速度轴控制](../../actuator/axis/velocity/README.md)。

机械模块负责轴的组合、耦合映射及约束报告：舵驱模块组合驱动速度轴与转向位置轴；Ackermann 独立前转向可使用两个位置轴，单舵机连杆则需要 SteeringLinkage 将理想左右轮角映射为一个舵机目标。舵机命令不等于测量，连杆推算的轮角也不等于两份独立轮角测量。位置轴零目标不是保持当前位置，位置保持不能照搬速度轴零速制动。本库尚未实现位置轴控制器、SwerveModule 或 SteeringLinkage，暂不创建空目录或类。电机驱动、换相与总线访问仍由下游提供；现有 WheelSet 保留真实轮组语义，仅改用速度轴控制器。

独立舵驱模块的预计文件与分批范围见[模块设计入口](../../actuator/module/swerve/README.md)。目前仅创建说明文档：共用轮端目标与反馈归 Swerve 家族 shared，模块特有配置、报告、目标解析与双轴编排归 actuator/module/swerve；家族契约及运动学不反依赖执行模块。模块计划组合轴对象，不绑定具体电机种类，位置轴接入方式待确定；不提前建立未实现的头文件或 target。

## 单向依赖与构建目标

契约只依赖标准库和必要的更通用契约，不依赖算法；模型纯算法不依赖 KinematicsSolver；检查消费契约，正逆解编排组合检查和算法，KinematicsSolver 持有本模型配置与算法对象。KinematicsSolver 不引入执行器、控制循环或里程计。

类型与状态头即使和检查实现同在 common/shared，也不包含检查或算法头。独立头文件门禁同时识别模型 contracts/、common 中的数据头与 shared 中的家族契约，继续验证依赖方向；common 不依赖 families，家族共享契约不依赖具体 models。

当前构建目标：

| target | 内容 | target 依赖 |
|---|---|---|
| `lunokhod::core` | 全库头文件的路径与 C++17 要求 | 无仓内编译目标 |
| `lunokhod::velocity_axis` | 当前速度轴控制编译实现 | 外部 `ctlkit::pid` / `ctlkit::smooth_planner` |
| `lunokhod::twist_acc_limiter` | 指令限制器编译实现 | core 中的必要契约，外部 `ctlkit::ramp` / `ctlkit::lpf` |
| `lunokhod::chassis_loop` | 现有装配工具 | core / velocity_axis / twist_acc_limiter |

`core` 是 INTERFACE 目标，不会包含或编译全部头文件。消费方按实际需要 include。选择完整控制循环会启用两个必要的编译工具；选择 core 不会注册它们。消费方默认无开发产物，详情见[集成指南](INTEGRATION.md)。

## 当前链路与未实现范围

Diff/Mecanum/Omni/Ackermann KinematicsSolver 接收调用方已取得的请求与反馈，独立求解请求逆解与反馈正解。几何构造时检查一次；逐拍检查请求、反馈、公式数值条件和输出，失败报告不以合法零值代替。一条分支失败不阻止另一条执行。Ackermann 使用家族曲率请求，完整正解输出还保留两前角，并按显式容差报告转向与滚动一致性；容差配置也在构造时检查，不隐含可信度或故障策略。

四个已实现模型遵循共同职责骨架：请求经过前置检查、逆解数学和后置检查，返回报告与可选轮端目标；反馈经过前置检查、正解数学和后置检查，返回报告与可选观测。具体检查阶段及结果形状由模型决定，不要求物理契约相同；报告沿途保留，分支失败不静默交付零答案。

`ControllerCore<KinematicsSolver>` 持有任意满足求解接口的求解器，模板参数名不绑定具体车型；它只转发 `step()`，不是已实现的完整 V2 控制内核，也没有硬件副作用。它的头文件不引入具体模型、轮控或里程计。

现有 `chassis_loop` 保留限幅、逆解、apply、measure、正解、里程计的顺序及行为，不降级为 legacy。未来可作为可选宿主编排工具演进为先取反馈、再求解并下发；该新顺序尚未实现，不在本次目录整理中改变。

Swerve 当前只有契约和声明；Ackermann 已有理想模型的纯数学与检查 KinematicsSolver，不含执行器约束、单舵机联动适配或实车验收。家族结构不表示更多车型或宿主已验收。具体行为见[固定轮契约](components/kinematics.md)与[Ackermann 契约](components/ackermann.md)，其余 V2 设计输入见[共享草案](../shared/V2_WORK.md)。目录与 namespace 迁移不改变冻结的 v1.0.0。
