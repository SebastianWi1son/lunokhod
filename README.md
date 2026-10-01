# lunokhod

lunokhod 是一组面向嵌入式底盘的 C++17 组件。它把车体速度指令转换为轮速与执行器输出，并从实测轮速恢复车体运动和二维位姿。

库本体不依赖操作系统、动态分配或异常机制；各组件可以单独拖入 STM32 工程。固件、硬件驱动和上层任务逻辑不属于本仓库。

1.0 源码已冻结在 `4433775595113233bda16d892a03eecc0c0eef33`，整理后的冻结快照标识为 `v1.0.0`。后续功能开发在 `develop/2.x` 及其 `feature/2.x/*`、`fix/2.x/*` topic 分支进行，验收后晋级 `main`；急停历史归档在 `archive/estop-emergency`，留作 V2 参考。标签及远端发布状态以 Git refs 为准，维护边界见[共享入口](docs/shared/README.md)。

## 组件

| 组件 | 职责 | CMake target |
|---|---|---|
| [`contracts`](contracts/README.md) | 跨组件共享的 `Twist`、`WheelSpeeds`、`Pose` | `contracts` |
| [`kinematics`](kinematics/README.md) | 差速、Mecanum、全向底盘的正逆运动学 | `kinematics` |
| [`odometry`](odometry/README.md) | 车体速度积分与逐拍样本出口 | `odometry` |
| [`wheel`](actuator/wheel/README.md) | 单轮目标规划、PID 与 effort 输出 | `wheel` |
| [`twist_acc_limiter`](command/twist_acc_limiter/README.md) | 车体三通道加速度限制 | `twist_acc_limiter` |
| [`chassis_loop`](chassis_loop/README.md) | 把上述组件编排成一拍底盘控制链 | `chassis_loop` |

依赖方向与数据流见[架构说明](docs/public/ARCHITECTURE.md)。

## 构建与测试

需要 CMake 3.28 或更新版本，以及支持 C++17 的编译器。

```bash
cmake -S . -B build
cmake --build build -j
ctest --test-dir build --output-on-failure
```

根工程是开发期聚合器，会构建全部组件、测试和示例。固件工程应按需引入具体组件；完整做法见[接入指南](docs/public/INTEGRATION.md)。

参与开发前请读[贡献指南](CONTRIBUTING.md)。项目公开文档的入口在 [`docs/public/`](docs/public/README.md)。

本项目按 MIT 许可证发布，见 [LICENSE](LICENSE)。
