# 泛型消费入口

本目录集中放置可替换模型的计算接口，不聚合或自动包含全部模型。默认获取整个库，再按实际使用深度包含头文件；磁盘上保留其他模型不意味着它们参与编译。只用具体模型也可以直接包含它的入口。

## 纯数学

`<interfaces/kinematics_interface.hpp>` 提供 `lunokhod::KinematicsBase<Derived, InverseInputT, InverseOutputT, ForwardInputT, ForwardOutputT>`，公开四种关联类型和 `inverse_kinematics()` / `forward_kinematics()`。只向具体模型的 `inverse_impl()` / `forward_impl()` 静态转发，不检查数据，不选择运行时车型，不保证两条映射互逆。

Diff、Mecanum、Omni 和 Ackermann 已接入同一转发器；不同输入输出类型仍由模型决定，固定轮 Jacobian 设施仍属于固定轮家族。Swerve 尚无数学实现，不由通用接口存在推断其已获支持。

具体数学入口位于 `families/<family>/models/<model>/kinematics/kinematics.hpp`；必需数据契约位于该目录的 `contracts/`。纯数学不包含模型 `solver/`、执行器或宿主循环。

## 检查求解

`<interfaces/kinematics_solver_interface.hpp>` 提供 `lunokhod::ControllerCore<KinematicsSolver>`，持有调用方注入的求解器，关联 Request、Feedback、Result，并将 step(request, feedback, dt) 转发给 solve。

KinematicsSolver 是泛型模板参数，不绑定某个具体模型类；Diff、Mecanum 和 Ackermann 的具体类型也统一命名为 `KinematicsSolver`，Omni 为 `KinematicsSolver<N>`（3～6 轮），入口为模型目录的 `solver/kinematics_solver.hpp`。ControllerCore 只依赖标准库；检查与报告来自注入的求解器，不由 Core 自己完成。与所选模型求解器一起链接 `lunokhod::core` 即可。

现有测试已验证 Diff、Mecanum、Omni 和 Ackermann 的注入；Ackermann 使用家族 CurvatureRequest 与自己的反馈/结果类型，无须把请求统一成 Twist。配置容差由其 KinematicsSolver 显式接收，详见[Ackermann 契约](../docs/public/components/ackermann.md)。

当前实现不是完整 V2 控制内核，不处理硬件、线程、定时器、请求整形、可信度判断或故障响应。完整可选装配另见[chassis_loop](../chassis_loop/README.md)。

第三套宿主循环能力仍由现有 chassis_loop 提供，其旧固定轮顺序尚未适配新的计算接口；本目录不建立未实现循环的空入口。三种使用深度是能力分类，不是三套必须全部接入的目录或独立发布库。

手工摘取最小文件时，不能只复制一个 family 而遗漏 common、家族 shared 或泛型接口。已验证的摘取方法见[集成指南](../docs/public/INTEGRATION.md)。
