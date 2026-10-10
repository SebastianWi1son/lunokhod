---
class: work
generated: false
accepted: false
---
# Lunokhod V2 产品与架构草案

> 本文件保存 V2 设计输入，尚未验收，不构成当前产品契约或源码修改授权。
> 当前架构事实见[公开架构](../public/ARCHITECTURE.md)。验收后将稳定事实并入组件 README 和 `docs/public/`，删除已消费的任务材料。

## 开发起点与急停事项

- 1.0 源码冻结基线为 `4433775595113233bda16d892a03eecc0c0eef33`，整理后的冻结快照标识为 `v1.0.0`；冻结范围见[共享维护入口](README.md)。V2 使用 `develop/2.x` 与 `feature/2.x/*`、`fix/2.x/*` topic，遵循[长期分支规则](../../CONTRIBUTING.md)。
- `archive/estop-emergency` 的 `77576b1`（代码）和 `e184987`（下游适配说明）保留为 V2 参考，不要求并入 1.0。
- 下游已完成当前任务，不再要求上游及时交付；可作为 V2 接入和试验场。本文不声称已核验下游仓库或硬件状态。
- V2 需重新审查输出限制、规划器状态注入、停止和保持的组合语义；保留源码与测试经验，不预先承诺沿用 hotfix 接口。
- 验收应覆盖停止时各真实轮的输出、状态注入后的下一拍、解除输出限制后的积分行为，以及库输出与宿主硬件断路的职责边界。

## 0. 产品定位

Lunokhod 是面向**单刚体轮式底盘**的跨 MCU / ROS 2 控制内核：以一份零依赖核心统一嵌入式、
Linux 与仿真的底盘行为，并显式表达车辆构型、执行器约束和实际可实现的运动。

```text
                         Lunokhod Core
              纯算法 · 零硬件访问 · 零 ROS 依赖
                         ▲          ▲
                         │          │
MCU / RTOS Host ─────────┘          └──────── ros2_control Host
chassis_loop + HAL                         Controller Plugin
```

- **单内核**：运动学、目标可执行化、正解、结果报告与里程计数学只实现一次。
- **双宿主**：MCU 的 `chassis_loop` 与 Linux 的 ros2_control Controller 是并列适配器。
- **生态兼容**：ROS 侧复用生命周期、资源管理、URDF、标准消息、TF 和仿真，不复制 ros2_control。
- **领域差异**：重点解决 Swerve 等价解、Ackermann 构型语义、执行器限制、不可达与观测退化；
  不以重写官方固定轮控制器为目标。

目标用户是需要 MCU / ROS 共用算法、复杂转向底盘或显式可执行性报告的开发者。
普通 ROS 固定轮项目若官方控制器已经满足需求，应直接使用官方实现。

## 1. 覆盖边界

V2 面向**单刚体、平面、轮式移动底盘**。

- 首版实现：固定轮、四模块 Swerve、前轮独立转向且后轮独立驱动的四轮 Ackermann。
- 架构可扩展：四轮转向、多轴转向、动力脚轮、机械耦合转向。
- 明确排除：中央铰接、多刚体挂车、腿轮混合、平衡车，以及轮胎动力学与力矩分配。

## 2. 三个正交概念

| 概念 | 含义 | 例子 |
|---|---|---|
| `Geometry` | 不随运行改变的机械结构 | 轴距、轮距、轮半径、模块位置、关节拓扑 |
| `KinematicState` | 运行中变化的车辆构型 | Swerve 舵角、Ackermann 左右前轮角度 |
| `Motion` | 车体瞬时运动 | `Twist{vx_, vy_, wz_}` |

`Twist` 统一描述车体运动，但不描述车辆构型。固定轮只是 `KinematicState` 恒定，因而可在接口中消去。

`KinematicState` 不单独保存真值；它是 `ActuatorFeedback` 的只读投影，避免两份状态失步。

## 3. 执行器分层

```text
Axis Control
├── VelocityAxisController
└── PositionAxisController   (planned)

Mechanical Unit
├── SwerveModule             = drive velocity axis + steer position axis (planned)
└── SteeringLinkage          = coupled wheel angles <-> servo position (planned)

Vehicle Actuator Set
├── WheelSet
├── SwerveModuleSet
└── AckermannActuatorSet
```

轴按控制量区分，不按有刷、无刷或步进分类；控制方式与硬件驱动独立选择。当前 `actuator/axis/velocity/` 只实现 SmoothPlanner + PID 速度轴控制，独立停稳观察位于 `actuator/observation/`。不为单速度轴再包 Wheel 壳，也不提前创建位置轴或机械模块空实现。

Ackermann 理想模型的左右轮角不是电机数量：独立转向可用两个位置轴，单舵机连杆则需映射为一个位置轴目标并报告可达性。舵机命令不能冒充反馈；连杆推算轮角与直接测量应区分。位置轴保持当前位置不是零角目标，也不直接复用速度轴的零速制动策略。

反馈可以同时包含位置与速度；命令必须按物理轴强类型表达，不设万能的
`{position, velocity}` 命令，也不建立运行期 `Actuator` 基类。

```cpp
struct VelocityAxisSetpoint { float velocity_; };
struct PositionAxisSetpoint { float position_; };

struct SwerveModuleSetpoint {
    VelocityAxisSetpoint drive_;
    PositionAxisSetpoint steer_;
};

struct AckermannSetpoints {
    PositionAxisSetpoint front_left_steer_;
    PositionAxisSetpoint front_right_steer_;
    VelocityAxisSetpoint rear_left_drive_;
    VelocityAxisSetpoint rear_right_drive_;
};
```

## 4. 模型关联类型

不同底盘共享处理阶段，不强求相同数据形状。C++17 用模板关联类型和静态多态：

```text
Model::Request
Model::Geometry
Model::RawTarget
ActuatorSet::Setpoint
ActuatorSet::Feedback
```

| 模型 | 原生请求 | 理想运动学输出 |
|---|---|---|
| 固定轮 | `Twist` | 标量轮速 |
| Swerve | `Twist` | 各模块二维速度向量 |
| Ackermann | `speed + curvature` | 左右前轮理想舵角 + 左右后轮理想速度 |

Ackermann 提供两种入口：原生的车辆构型请求，以及面向 ROS 通用运动链的 `Twist` 适配器。
适配器只转换 `Twist` 可表达的子集，并报告信息丢失、横移、原地旋转、奇点和机械边界；
不得静默丢弃或夹成合法输入。零速预转向只能通过原生入口表达。

## 5. 纯运动学与目标可执行化

```text
Request + Geometry
        │
        ▼
Pure Kinematics
        │
        ▼
RawTarget
        │
        │  + ActuatorFeedback / KinematicState / Limits / Policy
        ▼
Setpoint Realizer
        │
        ▼
Executable Setpoint + RealizationReport
```

`Pure Kinematics` 只计算理想几何关系。`Setpoint Realizer` 负责：

- 输入合法性与可达性；
- Swerve 等价解选择与零速方向策略；
- 转角、转向速率、驱动速度等执行器约束；
- 报告实际可实现的运动，不替应用决定报警、降级或停车。

固定轮的 realizer 可以是恒等映射。Swerve 的模块优化属于 realizer，不属于纯运动学。

## 6. 正解与事实输出

逆解与正解都不得只交一个裸结果：

```cpp
enum class SolveStatus {
    exact,
    equivalent_solution,
    limited,
    unreachable,
    invalid_input,
    singular,
};

template <typename Setpoints>
struct RealizationResult {
    Setpoints setpoints_;
    Twist realized_twist_;
    float residual_;
    SolveStatus status_;
};

struct MotionObservation {
    Twist twist_;
    float residual_;
    uint8_t rank_;
    SolveStatus status_;
};
```

`residual_` 与 `rank_` 暴露轮间不一致、打滑、传感缺失和观测退化；处置策略留在库外。

## 7. 控制内核与双宿主

```text
ControllerCore::step(Request, ActuatorFeedback, dt)
    ① 校验并整形请求
    ② Pure Kinematics → RawTarget
    ③ Setpoint Realizer → RealizationResult
    ④ Forward Kinematics → MotionObservation
```

核心不读取硬件、不发布 ROS 消息、不拥有线程或定时器，也不直接调用执行器。
宿主负责取得本拍反馈、调用核心并下发 `setpoints_`：

```text
MCU Host:          HAL.measure → core.step → HAL.apply
ros2_control Host: state interfaces → core.step → command interfaces
```

宿主必须先取得反馈再求本拍目标：Swerve 优化和转向速率约束都依赖本拍舵角。

`odometry` 只积分 `MotionObservation::twist_`，不再记录固定的 `WheelSpeeds`；模型特有数据由
telemetry/sink 记录，避免里程计依赖执行器类型。ROS 宿主同时暴露标准生态接口和 Lunokhod
增强报告，既不破坏互操作，也不抹掉差异化信息。

## 8. 三类底盘的数据流

```text
固定轮
Twist → FixedWheelKinematics → WheelSpeeds → WheelSet

Swerve
Twist → SwerveKinematics → ModuleVelocityVectors
      → SwerveRealizer → SwerveModuleSetpoints → SwerveModuleSet

Ackermann
AckermannRequest → AckermannKinematics → AckermannRawTarget
                 → AckermannRealizer → AckermannSetpoints → AckermannActuatorSet
```

三类反馈都经各自正解收敛到 `MotionObservation`，再统一进入里程计与融合层。

## 9. V1 迁移原则

- 保留已验收的固定轮公式与 oracle，只用适配器接入 V2 协议。
- `WheelSpeeds` 不扩成万能执行器状态。
- 现有 `Kinematics<Derived>` 只代表固定轮族，不再冒充所有底盘的公共基类。
- 不使用虚函数、RTTI、动态分配或运行期类型标签。
- 新公共契约必须通过四轮转向与动力脚轮的纸面扩展：只新增模型与执行器组，不修改既有公共协议。

## 10. 架构验收

V2 公共契约只有同时满足以下条件才可冻结：

- 固定轮、Swerve、Ackermann 三条链可独立构建和测试；
- 不可达、受限、多解、奇点、反馈不一致均可检出；
- 零速 Ackermann 曲率和零速 Swerve 朝向不会被 `Twist{}` 抹掉；
- 四轮转向与动力脚轮可通过新增强类型模型接入，不改公共处理阶段；
- 同一核心测试向量在 MCU 与 Linux 构建中得到等价结果；
- ros2_control 宿主可替换真实与仿真硬件，不复制核心算法；
- MCU 构建继续满足 C++17、零动态分配、`-fno-exceptions -fno-rtti`。
