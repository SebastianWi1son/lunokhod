# 舵驱家族

Swerve 按驱动与转向自由度组合的舵驱模块组织，不把一个标量轮速视为模块完整状态。

当前 `shared/feedback.hpp` 提供 `lunokhod::swerve::SwerveModuleFeedback` 和 `SwerveFeedback<N>`。反馈数组按模型约定模块顺序排列，每个模块保存驱动速度和转向位置测量及其是否提供。

`models/independent_modules/solver/kinematics_solver.hpp` 保存迁移后的 `lunokhod::swerve::independent_modules::KinematicsSolver<N>` 声明，关联 TwistRequest、SwerveFeedback 和前置声明的 SolveResult；independent_modules 表达现有独立舵驱模块形态。没有 solve 实现或完整结果定义，不可把声明当作可运行的 KinematicsSolver。

没有家族数学基类或空聚合入口；共享实现等待实际需要。链接 `lunokhod::core` 可使用现有契约，设计与未实现范围见[架构](../../docs/public/ARCHITECTURE.md)。

单模块执行器的预计文件与开发顺序见[舵驱模块设计](../../actuator/module/swerve/README.md)。该目录目前只有说明文档，不是已实现的 actuator。后续共用轮端目标计划放入本家族 shared，执行编排留在 actuator；本家族契约与运动学不依赖执行模块。
