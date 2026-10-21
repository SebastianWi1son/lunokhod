# 固定轮家族

本家族按轮组安装朝向不随转向关节变化组织，不表示成员的运动约束完全相同。Diff 不接受横移，Mecanum/Omni 的理想映射支持横移，见[领域术语](../../GLOSSARY.md)。

## 入口

纯数学分别位于 models/diff、models/mecanum、models/omni 的 `kinematics/kinematics.hpp`，类型分别为 `lunokhod::fixed_wheel::diff::Kinematics`、`mecanum::Kinematics` 和 `omni::Kinematics<N>`。

直接包含所需模型的 `kinematics/kinematics.hpp`；不提供家族聚合头，也不要求引入其他模型。全库 CRTP 转发接口位于 `interfaces/kinematics_interface.hpp`，类型为 `lunokhod::KinematicsBase`；`shared/jacobian.hpp` 仅保留固定轮矩阵计算与常量，namespace 仍为 `lunokhod::fixed_wheel::kinematics`。

当前 Diff/Mecanum/Omni 在各自 `solver/kinematics_solver.hpp` 提供 KinematicsSolver（Omni 为 `KinematicsSolver<N>`，N 为 3～6），接收 TwistRequest、`fixed_wheel::FixedWheelFeedback<2/4/N>` 与 dt，返回各自 SolveResult。KinematicsSolver 持有同一份几何、构造时检查的几何状态和算法对象，两条正逆解链路只读借用并独立求解；当前 dt 不使用也不校验。输出仍是理想轮速，尚未处理完整执行器约束。

## 归属与职责

- 家族 `shared/feedback.hpp` 保存固定轮反馈；`shared/wheel_speeds.hpp` 只按顺序复制原始速度，不检查或清洗 NaN/Inf。
- 各模型 `kinematics/contracts/` 保存 Geometry 等纯数学契约；`solver/contracts/` 保存状态、逐轮报告与结果，不包含算法。
- 各模型 `solver/check/` 检查，`solver/solve/` 编排检查与数学，KinematicsSolver 汇总。内部函数不是稳定公共入口。
- 报告按 `solver/contracts/report/configuration.hpp`、`inverse.hpp`、`forward.hpp` 组织，结果统一在 `solver/contracts/result.hpp`。短检查按相同场景分组，公式数值检查仍独立，不合并不同模型的错误类型或规则。
- 跨家族有限性与正长度检查位于全库 `common/check_*.hpp`，各模型继续保留自身兼容性、数值条件和轮序。

公式、单位、参考点、报告优先级与结果交付条件见[固定轮模型契约](../../docs/public/components/kinematics.md)。统一链接 `lunokhod::core`；路径和 namespace 迁移见[集成指南](../../docs/public/INTEGRATION.md)。Omni 支持等角间隔、同一安装圆和共同轮半径的理想模型；库内测试不等于实车验收。
