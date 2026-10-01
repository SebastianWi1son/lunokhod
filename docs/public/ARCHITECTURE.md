# 架构

lunokhod 是一组可独立消费的 C++17 底盘控制库。公共数据类型位于 `contracts`，其余组件按职责组合：

```text
contracts ← kinematics
contracts ← odometry
contracts ← twist_acc_limiter
contracts ← wheel（独立执行器层）
chassis_loop ← contracts / kinematics / odometry / wheel / twist_acc_limiter
```

根 CMake 工程是开发期聚合器，不是消费方入口。固件或其他项目应按需引入具体组件。

典型数据流是：`Twist` 命令经限幅后进入逆运动学，得到 `WheelSpeeds`；执行器输出并测量轮速，再经正运动学得到实测 `Twist`，最后由里程计积分为 `Pose`。`chassis_loop` 提供这一编排，但不替应用决定故障策略或数据可信度。

各组件 README 说明独立接入方式；实际行为以源码和测试为准。
