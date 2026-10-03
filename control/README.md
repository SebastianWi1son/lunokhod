# 轻量纯计算编排

`<control/controller_core.hpp>` 提供 `lunokhod::ControllerCore<KinematicsSolver>`，持有调用方注入的求解器，关联 Request、Feedback、Result，并将 step(request, feedback, dt) 转发给 solve。

KinematicsSolver 是泛型模板参数，不绑定某个具体模型类；Diff、Mecanum 和 Ackermann 的具体类型也统一命名为 `KinematicsSolver`，入口为模型目录的 `kinematics_solver.hpp`。该头文件只依赖标准库，不引入具体车型、轮控、限制器或里程计。与所选模型求解器一起链接 `lunokhod::core` 即可。

现有测试已验证 Diff、Mecanum 和 Ackermann 的注入；Ackermann 使用家族 CurvatureRequest 与自己的反馈/结果类型，无须把请求统一成 Twist。配置容差由其 KinematicsSolver 显式接收，详见[Ackermann 契约](../docs/public/components/ackermann.md)。

当前实现不是完整 V2 控制内核，不处理硬件、线程、定时器、请求整形、可信度判断或故障响应。完整可选装配另见[chassis_loop](../chassis_loop/README.md)。
