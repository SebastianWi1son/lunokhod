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

轴按控制量区分，不按有刷、无刷或步进分类；控制方式与硬件驱动独立选择。当前 `actuator/axis/velocity/` 只实现 PID 速度轴跟踪控制（不对命令整形），独立停稳观察位于 `actuator/observation/`。不为单速度轴再包 Wheel 壳，也不提前创建位置轴或机械模块空实现。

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

## 5. 请求整形与单层整形

目标：全链路只有一层主动整形。指令与逆解执行之间的处理按坐标空间分为两层，夹在纯运动学两侧；策略留在宿主。

```text
上层请求
  │  宿主：指令源仲裁、超时、急停与降级策略（不进核心）
  ▼
Request Shaper      模型原生请求空间：校验、限速、平滑；有状态，支持 reset / 状态注入
  ▼
Pure Kinematics
  ▼
Setpoint Realizer   执行器空间：可达性、舵角与转向速率、饱和；依赖本拍反馈，只约束并报告
  ▼
Axis Control        只跟踪参考，不整形
```

- **单层整形**：正常运动路径上，限速与平滑只在 Request Shaper 做一次。Realizer 的物理约束只做检查与饱和并报告 `limited`，正常工况下不应起作用，也不得再做一层斜坡。轴层 PID 的 effort 上限属于执行器饱和，不算起步整形；V1 的轮级规划制动轨迹实为第二层整形，V2 的归属见下文“停止与保持的职责划分”。
- **通用的是协议，不是内容**：阶段接口（请求、本拍反馈、`dt` → 整形后请求 + 报告，以及 `reset` / `set_state`）和 ctlkit 原语（Ramp、LPF）全库共用；在哪些坐标上限速、分量之间如何耦合，由模型家族随共享请求类型一起定义。
- **在原生请求坐标上整形**：
  - 固定轮：在 `Twist` 上整形；平移部分按矢量模长统一限速以保持方向，不对 vx、vy 各自独立限速。
  - Swerve：在 `Twist` 上整形；线性滤波等价于对各模块速度矢量滤波，并避开舵角 ±π 跳变。
  - Ackermann：在 `speed + curvature` 上整形，每拍目标都满足同一转向中心；逐轮整形会在过渡中破坏 Ackermann 几何。
- **LPF 上移的等价性**：
  - Ramp 是非线性的；逐轮 Ramp 使各轮到达目标的时刻不同，过渡中破坏轮间运动学一致性。
  - ctlkit LPF 每拍取输入与上拍输出的凸组合，是线性的，不放大上游的变化率上限。
  - 固定轮逆解是线性矩阵：各轮 Tf 相同、重置时机一致时，LPF 放在 `Twist` 上与放在轮速上严格等价。
  - Ackermann 逆解非线性，上移后不等价，但每拍目标仍满足 Ackermann 几何，物理上更正确。
- **执行器速率约束**：舵机转速依赖本拍舵角，属于 Realizer。Request Shaper 可用曲率变化率限制近似它，但换算依赖当前曲率与速度；近似不足时由 Realizer 报告 `limited`，不静默改写请求。
- **状态与模式切换**：进入或离开制动、滑行、急停后，Request Shaper 由 `MotionObservation` 注入状态再继续，不从过期指令或零状态跳变；注入由谁触发，与 V2 停止和保持语义一起定义。
- **V1 迁移**：
  - `twist_shaper` 是固定轮 Request Shaper 的初版：只认 `Twist`，平移按椭圆模长统一限速（限值相等即矢量模长），wz 用 ctlkit 的 Ramp，加速与减速可分别设限（过零时在零点切换），可选两级 LPF 并支持 `set_state`；尚无逐拍输入检查，不把它扩展成万能层。
  - VelocityAxisController 已移除 SmoothPlanner，轮层只剩 PID；chassis_loop 中原轮级两级 LPF 由整形器的 `filter_tf`（默认 0.02 s）在 `Twist` 上承担，并有独立复算的等价测试。宿主在循环外停轮后经 `set_shaper_state()` 注入状态；V2 停止语义确定后再决定是否由库触发。

### 停止与保持的职责划分

> 设计方向，尚未验收；不授权删除 V1 制动接口或修改下游。

**来源。** V1 的多种制动大多是在补偿对称限速：PID 输出 ramp 或对称整形同样限制减速，松手后零速参考迟迟到不了闭环，于是下游先加了普通停车制动（`wheel_brake`）。后来又陆续加了轮级规划减速、航向保持制动和驻坡。

**下游证据。** 下游落地实测，松手后四轮各自减速、步调不一：约 0.6 s 时左侧约 4 rad/s，右侧仍约 8 rad/s，额外航向偏差约 15.7°。

**现状。** 现在 ctlkit PID 输出 ramp 与轴层 SmoothPlanner 已删除，根因只剩 Request Shaper 的对称限速。

**结论。** 这些"制动"不是同一类东西，应按职责拆到各层，不在速度轴里保留一族制动模式：

| V1 行为 | 本质 | V2 归属 |
| --- | --- | --- |
| 普通松手停车 | 零速参考 + 跟踪 | 执行层：Request Shaper 不再对称限制减速后，零速命令即普通停车，不需要单独模式 |
| 急刹 effort 上限、方向反馈 | 输出饱和与抗积分饱和 | 执行层：作为跟踪时的限幅参数，不作为独立模式 |
| 轮级规划减速（`plan_brake` / `BrakePlayback` / `execute_brake`、`track_brake`） | 第二层整形 | Request Shaper：在原生请求空间定义减速行为，各轮按运动学同步减速 |
| 航向保持制动 | 减速 + 航向修正 | 拆开：同步减速归 Request Shaper；保持航向的 wz 修正归 Request Shaper 之上的航向闭环（宿主或应用层） |
| 驻坡 | 抵消重力 + 守住位置 | 不归 Request Shaper：坡度来自姿态估计；重力补偿作为前馈进入执行层 effort；停稳后的保持是位置环 |
| 急停、失联、退使能 | 安全策略 | 宿主：库只提供滑行、零输出原语和 Request Shaper 状态注入 |

由此得出的 V2 待定义项：

- **Request Shaper 分开起步、换向和回零三种行为。** 固定轮 `twist_shaper` 已提供分离的加速/减速限值与过零切换；`chassis_loop` 配置与下游接入尚未跟进。
  - 起步加速受限。
  - 换向时过零前按减速处理。
  - 松手回零不受限，或使用独立的减速度。
  - 固定轮在 `Twist` 上实现，Ackermann 在 `speed + curvature` 上实现，减速过程中各轮保持运动学一致。
- **起步不再单独处理；`acc` 在任何车速下都从当前整形值起算。**
  - 现状：`twist_shaper` 只按"离零 / 回零"分段，从静止起步和换向过零后的加速共用 `acc`。只看请求序列分不出两者：车还在动时指令回零再给（摇杆回中后反推），与停稳后重新给油，请求完全相同。
  - 下游证据（KND A 板，`docs/plans/dji-a-braking.md`，2026-12-05 记录；仅软件、主机测试与仿真回放，尚未实车验证）：
    - 宿主原有的 `StartupRamp` 只在实测静止后起坡，减速途中再给油时目标一步跳到请求值，现场表现为暴冲，已删除。
    - 起步改由整形器 `acc` 承担（平移 0.96 m/s²），从当前整形速度起算，覆盖起步、减速中再给油和换向过零后的回升；减速另用 `dec`（平移 4.0 m/s²）。正常运动路径只剩整形器一层。
    - 下游另加了"转向阶段"：请求速度不低于当前速度时，平移改用 `steer_vx/vy` 而不是 `dec`；由两个整形器切换并重新播种实现，库内没有对应能力。
  - 待定：
    - 主流库（ros2_controllers、Nav2、ArduPilot）只把加速/减速限值当作物理包络，没有按实测静止起步的做法。待下游对比 `acc = dec`、vx/vy 同值的单一陡斜坡后，再决定转向阶段与下一条的实测回落是否仍需要。
    - "已停稳但尚未确认（如驻车解除前）时保持零输出"属于宿主策略，不进库。
- **减速跟随实测目前由下游自行实现。**
  - 现状：库只提供 `set_state()`；何时注入、注入多少由调用方决定。`twist_shaper` 不接收本拍反馈。
  - 下游证据（同上）：
    - KND 的 `ChassisController` 在某分量回零时，把整形器状态压到实测车体速度；由参数 `shaping_follow_measurement` 开启，默认关闭。
    - 只收小幅值、不改符号；实测超过 100 ms 就不用。
    - 不这样做的话，车还没追上指令就松手时，整形器从指令值开始减速，PID 会先继续推一段，停车反而变晚。
  - 待定：这条规则对各家族通用，是否随本拍反馈输入收进 Request Shaper。Nav2 `velocity_smoother` 的 CLOSED_LOOP 是同类做法（全程用里程计作当前状态），其文档提醒反馈延迟会导致振荡或加速变慢。
- **速度轴契约收敛为"跟踪 + 限幅 + 滑行"。**
  - 普通停车只依赖跟踪零速命令。
  - 是否保留急刹作为参数化的输出限幅，与 V2 急停契约一起定（见[当前缺口](GAPS.md)）。
- **执行层需要前馈输入口。** 当前 VelocityAxisController 没有前馈输入，承接不了重力补偿。坡度估计属于姿态或融合层，不进入 Request Shaper。
- **停稳后的位置保持归位置环。** 它不复用速度轴零速制动，与位置轴的"保持当前位置不是零目标"同一原则。
- **模式切换策略留在宿主。** 何时进入驻坡、何时急停由宿主决定，库只报告事实。

## 6. 纯运动学与目标可执行化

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

## 7. 正解与事实输出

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

## 8. 控制内核与双宿主

```text
ControllerCore::step(Request, ActuatorFeedback, dt)
    ① 校验并整形请求（Request Shaper，见第 5 节）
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

## 9. 三类底盘的数据流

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

## 10. V1 迁移原则

- 保留已验收的固定轮公式与 oracle，只用适配器接入 V2 协议。
- `WheelSpeeds` 不扩成万能执行器状态。
- 现有 `Kinematics<Derived>` 只代表固定轮族，不再冒充所有底盘的公共基类。
- 不使用虚函数、RTTI、动态分配或运行期类型标签。
- 新公共契约必须通过四轮转向与动力脚轮的纸面扩展：只新增模型与执行器组，不修改既有公共协议。

## 11. 架构验收

V2 公共契约只有同时满足以下条件才可冻结：

- 固定轮、Swerve、Ackermann 三条链可独立构建和测试；
- 不可达、受限、多解、奇点、反馈不一致均可检出；
- 正常运动路径只有 Request Shaper 一层主动整形，测试可证明起步斜率只由其参数决定；
- 普通松手停车只靠跟踪零速命令，不依赖专门的制动模式；减速行为由 Request Shaper 参数决定，各轮减速过程保持运动学一致；
- 零速 Ackermann 曲率和零速 Swerve 朝向不会被 `Twist{}` 抹掉；
- 四轮转向与动力脚轮可通过新增强类型模型接入，不改公共处理阶段；
- 同一核心测试向量在 MCU 与 Linux 构建中得到等价结果；
- ros2_control 宿主可替换真实与仿真硬件，不复制核心算法；
- MCU 构建继续满足 C++17、零动态分配、`-fno-exceptions -fno-rtti`。
