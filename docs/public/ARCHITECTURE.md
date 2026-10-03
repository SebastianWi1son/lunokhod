# 架构

## 产品定位

lunokhod 是面向单刚体、平面轮式底盘的一个 C++17 库，工具按需组合，统一维护、版本、文档和构建入口。多个构建目标不意味着多个独立发布产品，也不要求接入完整控制框架。

调用方可以直接使用纯运动学、使用带检查和事实报告的 KinematicsSolver，或选择控制编排、执行器控制和里程计工具。使用深度可选，不是必须逐层接入的流水线。当前 KinematicsSolver 输出理想轮端目标；完整执行器约束、更多车型和宿主适配仍须逐项实现与验收。

核心不要求硬件访问、操作系统、ROS、动态分配、异常或 RTTI。库只交事实，不替调用方决定数据可信度、故障响应或安全策略。单轮控制使用 vendored ctlkit，不能把整个库称为没有第三方实现的“零依赖库”。

## 源码归属

以下为仓库根目录，不再另设内层 `lunokhod/`。include 路径相对仓库根，namespace 仍使用 `lunokhod`。

```text
仓库根/
├── common/                     全库共享类型、状态与检查
├── families/
│   ├── fixed_wheel/
│   │   ├── shared/             固定轮反馈、轮速打包与共享数学设施
│   │   │   └── kinematics_base.hpp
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
├── control/                    轻量纯计算编排
├── chassis_loop/               保留现有固定轮循环
├── command/
├── actuator/
└── odometry/
```

模型专属 Geometry、Report、Result、算法、检查和 KinematicsSolver 放在同一模型目录，保留 `contracts/`、`check/`、`solve/` 的职责组织；Omni 当前只有数学实现。家族共享内容进入家族 `shared/`，全库共享内容进入根 `common/`，不在这两层再复制 contracts/check/report 目录。共享类型、状态与检查分别由文件名表达，例如 `axis_feedback.hpp`、`positive_lengths_status.hpp`、`check_positive_lengths.hpp`。家族可以仅有一个模型，不提前建立虚构模型、空目录或通用算法基类。

`axle_steered` 是本项目的车轴转向家族组织名称，不是所有转向轮的全集；Swerve 同样具有转向轮。家族依据机械组织、运动约束与求解原理，而不是只凭请求相同。术语见[领域词表](../../GLOSSARY.md)。

namespace 表达家族和模型，不复制纯组织目录 `families/models`：

- `lunokhod::fixed_wheel::diff`、`mecanum`、`omni` 提供各自的 `Kinematics`；Diff/Mecanum 各自提供 `KinematicsSolver`。
- `lunokhod::fixed_wheel::kinematics` 保存当前固定轮共享 Base 与数学设施。
- `lunokhod::check` 保存全库共享检查；`fixed_wheel::feedback` 保存家族打包函数。
- `lunokhod::axle_steered::ackermann` 提供 Ackermann 契约、Kinematics 与 KinematicsSolver；`ackermann::check` 提供模型检查；`lunokhod::swerve::independent_modules` 保存当前舵驱 KinematicsSolver 声明。
- `lunokhod::axle_steered::check` 提供曲率请求有限性检查；该事实与模型机械可达性分开报告，不包含请求限幅。

`common/` 与 `shared/` 只是目录归属，不增设对应 namespace。模型纯数学入口为 `kinematics.hpp` / `Kinematics`，正逆解方法统一为 `inverse_kinematics()` 与 `forward_kinematics()`；检查求解入口为 `kinematics_solver.hpp` / `KinematicsSolver`。不同模型保留自己的输入输出契约。命名整理不改变 namespace、公式、报告或检查编排，不增加跨家族基类。

`kinematics.hpp` 只表示具体模型的纯数学入口，不再提供家族聚合头；调用方直接包含所需模型。可见的内部 `check/`、`solve/` 不因此成为稳定公共接口。

## 单向依赖与构建目标

契约只依赖标准库和必要的更通用契约，不依赖算法；模型纯算法不依赖 KinematicsSolver；检查消费契约，正逆解编排组合检查和算法，KinematicsSolver 持有本模型配置与算法对象。KinematicsSolver 不引入执行器、控制循环或里程计。

类型与状态头即使和检查实现同在 common/shared，也不包含检查或算法头。独立头文件门禁同时识别模型 contracts/、common 中的数据头与 shared 中的家族契约，继续验证依赖方向；common 不依赖 families，家族共享契约不依赖具体 models。

当前构建目标：

| target | 内容 | target 依赖 |
|---|---|---|
| `lunokhod::core` | 全库头文件的路径与 C++17 要求 | 无仓内编译目标 |
| `lunokhod::wheel` | 单轮编译实现 | vendored ctlkit |
| `lunokhod::twist_acc_limiter` | 指令限制器编译实现 | core 中的必要契约 |
| `lunokhod::chassis_loop` | 现有装配工具 | core / wheel / twist_acc_limiter |

`core` 是 INTERFACE 目标，不会包含或编译全部头文件。消费方按实际需要 include。选择完整控制循环会启用两个必要的编译工具；选择 core 不会注册它们。消费方默认无开发产物，详情见[集成指南](INTEGRATION.md)。

## 当前链路与未实现范围

Diff/Mecanum/Ackermann KinematicsSolver 接收调用方已取得的请求与反馈，独立求解请求逆解与反馈正解。几何构造时检查一次；逐拍检查请求、反馈、公式数值条件和输出，失败报告不以合法零值代替。一条分支失败不阻止另一条执行。Ackermann 使用家族曲率请求，完整正解输出还保留两前角，并按显式容差报告转向与滚动一致性；容差配置也在构造时检查，不隐含可信度或故障策略。

三个已实现模型遵循共同职责骨架：请求经过前置检查、逆解数学和后置检查，返回报告与可选轮端目标；反馈经过前置检查、正解数学和后置检查，返回报告与可选观测。具体检查阶段及结果形状由模型决定，不要求物理契约相同；报告沿途保留，分支失败不静默交付零答案。

`ControllerCore<Solver>` 持有任意满足求解接口的 Solver，现有模型提供的具体类型为 KinematicsSolver；它只转发 `step()`，不是已实现的完整 V2 控制内核，也没有硬件副作用。它的头文件不引入具体模型、轮控或里程计。

现有 `chassis_loop` 保留限幅、逆解、apply、measure、正解、里程计的顺序及行为，不降级为 legacy。未来可作为可选宿主编排工具演进为先取反馈、再求解并下发；该新顺序尚未实现，不在本次目录整理中改变。

Swerve 当前只有契约和声明；Ackermann 已有理想模型的纯数学与检查 KinematicsSolver，不含执行器约束、单舵机联动适配或实车验收。家族结构不表示更多车型或宿主已验收。具体行为见[固定轮契约](components/kinematics.md)与[Ackermann 契约](components/ackermann.md)，其余 V2 设计输入见[共享草案](../shared/V2_WORK.md)。目录与 namespace 迁移不改变冻结的 v1.0.0。
