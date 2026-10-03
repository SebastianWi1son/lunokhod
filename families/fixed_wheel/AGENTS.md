---
class: fact
generated: false
---
# fixed_wheel 家族规则

- 模型 `kinematics/kinematics.hpp` 只做 `Twist` 与 `WheelSpeeds` 的无状态数学映射；检查和事实报告由模型 `solver/check/`、`solver/solve/` 与 KinematicsSolver 承担，不引入执行器控制或故障响应。
- `omni::Kinematics<N>` 的 `N` 必须保持编译期约束（3～6），并与 `WheelSpeeds` 容量一致；修改时保留非法轮数编译失败测试。
- 轮序、几何参数和单位是公共契约，改动必须同步本家族 README 与 `docs/public/components/kinematics.md`。
