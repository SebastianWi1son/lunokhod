# 正式对外文档

本区面向使用者与后续开发者，保存稳定的产品说明和开发入口。

- [项目总览](../../README.md)
- [架构与依赖](ARCHITECTURE.md)
- [接入与 2.x 迁移](INTEGRATION.md)
- [领域术语](../../GLOSSARY.md)
- [全库共享内容](../../common/README.md)
- [固定轮家族](../../families/fixed_wheel/README.md)
- [车轴转向家族](../../families/axle_steered/README.md)
- [舵驱家族](../../families/swerve/README.md)
- [轻量编排](../../interfaces/README.md)
- [里程计](../../odometry/README.md)
- [速度轴控制](../../actuator/axis/velocity/README.md)
- [Twist 整形器](../../command/twist_shaper/README.md)
- [场地坐标换算](../../command/field_frame/README.md)
- [现有控制循环](../../chassis_loop/README.md)

详细行为契约：

- [固定轮数学与 KinematicsSolver](components/kinematics.md)
- [Ackermann 数学与 KinematicsSolver](components/ackermann.md)
- [里程计](components/odometry.md)
- [现有控制循环](components/chassis_loop.md)

长期验证记录（按日期保存试验范围、证据与未验收项，不替代产品契约）：

- [Mecanum 下游接入与低速实车验证报告（2026-10-10—11）](validation/mecanum_knd_trial_20261011.md)

协作流程见[贡献指南](../../CONTRIBUTING.md)。
