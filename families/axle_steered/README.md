# 车轴转向家族

axle_steered 是项目内组织 Bicycle、Ackermann 等车轴转向几何模型的家族名称，不是全部可转向轮的集合，也不自动覆盖所有多轴转向结构。

目前只有：

- `contracts/request.hpp`：`lunokhod::axle_steered::CurvatureRequest`，后轴中点的 speed + curvature 请求；零速仍保留曲率意图。
- `models/ackermann/contracts/feedback.hpp`：`lunokhod::axle_steered::ackermann::AckermannFeedback`，左右前轮独立转向位置、左右后轮独立驱动速度。

没有运动学、Solver 或执行器约束实现，也没有 Bicycle 占位模型。现有反馈不代表所有 Ackermann 机械结构。

这些头文件可通过 `lunokhod::core` 使用。家族平级只表达组织，不构成支持承诺；见[架构](../../docs/public/ARCHITECTURE.md)。
