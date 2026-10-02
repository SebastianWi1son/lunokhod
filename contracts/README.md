# 全库共享契约

本目录保存不绑定具体模型的公共数据类型，不包含检查或算法实现：

- `contracts.hpp`：`lunokhod::Twist`、`WheelSpeeds`、`Pose`。
- `request.hpp`：`lunokhod::TwistRequest`。
- `feedback/axis_feedback.hpp`：速度轴与位置轴反馈。has_meas_ 仅表示提供测量，不保证本拍归属、数值合法或传感器可信。
- `report/`：共享速度轴反馈状态、Twist 有限性状态与正长度状态，均只表达对应检查事实。

WheelSpeeds 仍是最多六轮的旧固定轮数值载荷，暂时保留在此处供现有数学与记录接口使用，不把它扩展为万能执行器状态。

模型专属 Geometry、Report、Result 位于各模型自己的 contracts/；固定轮反馈、舵驱反馈、曲率请求分别属于其家族。物理位置改变不允许契约反向依赖算法。

Diff/Mecanum 的 WheelFeedbackStatus、ForwardOutputStatus、GeometryStatus 是对应共享状态的别名，不是不同 C++ 类型；两种模型的请求兼容性状态与逐轮报告仍不同。阶段 optional 为空表示本分支未到达该阶段，载荷只在该分支成功时交付。

消费入口是 `<contracts/contracts.hpp>`，链接 `lunokhod::core`。详细行为见[固定轮模型契约](../docs/public/components/kinematics.md)，统一接入见[集成指南](../docs/public/INTEGRATION.md)。
