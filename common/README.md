# 全库共享基础内容

本目录保存全库共享的数据类型、检查状态与检查函数。文件名表达职责，不再分别建立 contracts/ 和 check/ 目录：

- `types.hpp`：`lunokhod::Twist`、`WheelSpeeds`、`Pose`。
- `twist_request.hpp`：`lunokhod::TwistRequest`。
- `axis_feedback.hpp`：速度轴与位置轴反馈。has_meas_ 仅表示提供测量，不保证本拍归属、数值合法或传感器可信。
- `*_status.hpp`：共享速度轴/位置轴反馈状态、Twist 有限性状态与正长度状态，均只表达对应检查事实。
- `check_*.hpp`：相应检查实现，namespace 仍为 `lunokhod::check`。

数据类型与状态头不包含检查实现。检查依赖数据契约，不能反向依赖家族或模型；独立头文件与依赖检查继续验证这条规则。目录相邻不意味着头文件会自动包含彼此。

`check_pos_axis_feedback.hpp` 与速度轴检查采用相同规则：未提供测量优先于非有限值，有限位置不等于位于车型转角域或执行器范围。位置与速度状态保持不同类型；Ackermann 的两个转向位置实际消费位置检查，两个驱动速度复用原有速度检查。这是全库职责，不是仅车轴转向家族的规则。

WheelSpeeds 仍是最多六轮的旧固定轮数值载荷，暂时保留在此处供现有数学与记录接口使用，不把它扩展为万能执行器状态。

模型 Geometry 位于各模型的 kinematics/contracts/，Report、Result 位于 solver/contracts/；固定轮反馈、舵驱反馈、曲率请求分别位于其家族 shared/。common/shared 只表达目录归属，不增加 C++ namespace 层级，也不将所有车型类型合并。

Diff/Mecanum 的 WheelFeedbackStatus、ForwardOutputStatus、GeometryStatus 是对应共享状态的别名，不是不同 C++ 类型；两种模型的请求兼容性状态与逐轮报告仍不同。阶段 optional 为空表示本分支未到达该阶段，载荷只在该分支成功时交付。

基础类型入口是 `<common/types.hpp>`，其余头文件按需包含，链接 `lunokhod::core`。详细行为见[固定轮模型契约](../docs/public/components/kinematics.md)，统一接入见[集成指南](../docs/public/INTEGRATION.md)。
