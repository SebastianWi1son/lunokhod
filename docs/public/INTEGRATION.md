# 集成

## 统一消费入口

需要 CMake 3.28 和 C++17。使用根工程，不再逐个添加原组件目录：

```cmake
add_subdirectory(path/to/lunokhod external/lunokhod)
target_link_libraries(fw PRIVATE lunokhod::core)
```

被其他工程引入时，`LUNOKHOD_DEV_BUILD` 默认 OFF，不生成测试、示例和分析工具。core 只有头文件路径和语言要求，不产生二进制或自动包含其他模型。

```cpp
#include <families/fixed_wheel/models/diff/kinematics/kinematics.hpp>
// Or select the checked solving interface:
// #include <families/fixed_wheel/models/diff/solver/kinematics_solver.hpp>
```

源码职责目录直接位于仓库根，include 不带 `lunokhod/` 前缀；C++ namespace 和 CMake target 仍带 `lunokhod`。纯头文件消费也可自行添加仓库根 include 路径并启用 C++17。不要将每个子目录都添加为裸头文件搜索路径。

Ackermann 也只需 core：纯数学包含 `families/axle_steered/models/ackermann/kinematics/kinematics.hpp`，检查入口包含 `families/axle_steered/models/ackermann/solver/kinematics_solver.hpp`。其 KinematicsSolver 使用 CurvatureRequest 与 AckermannFeedback，并显式接收 ConsistencyTolerance，可直接由 ControllerCore 持有；不依赖 fixed_wheel 或可选编译工具。详见[Ackermann 契约](components/ackermann.md)。

Omni 的检查入口为 `families/fixed_wheel/models/omni/solver/kinematics_solver.hpp`，同样只需 core：

```cpp
#include <families/fixed_wheel/models/omni/solver/kinematics_solver.hpp>
namespace omni = lunokhod::fixed_wheel::omni;
omni::KinematicsSolver<3> solver{{0.5f, 0.0f, 0.125f}};
// Geometry fields: center radius (m), angle offset (rad), wheel radius (m).
// Supply all three measured wheel velocities in model index order.
```

`Request = TwistRequest`、`Feedback = fixed_wheel::FixedWheelFeedback<N>`、`Result = omni::SolveResult<N>`，N 在编译期限定为 3～6；可由 `ControllerCore<omni::KinematicsSolver<N>>` 持有。轮序、报告和数值边界见[固定轮契约](components/kinematics.md)。

## 三种使用深度与最小摘取

默认获取整个库，再只包含所选模型的入口。纯数学不引入 solver，检查求解不引入宿主循环；无关文件占用磁盘不等于参与编译。泛型数学接口为 `interfaces/kinematics_interface.hpp`，检查求解的泛型消费入口为 `interfaces/kinematics_solver_interface.hpp`；两者不聚合所有模型。具体模型的关联类型不同，替换模型也须提供对应请求与反馈，这不是运行时万能车型对象。

每个模型内部以 `kinematics/` 与 `solver/` 分开不带检查和带检查能力。Geometry 与原始数学输入输出位于 `kinematics/contracts/`；报告、结果与测量契约位于 `solver/contracts/`，数据头不包含实现。循环仍使用现有 chassis_loop，不宣称新计算接口的宿主适配已完成。

极小集成可以手工摘取，而不是为每种模型建立独立发布库。先在完整仓库列出并验证所需依赖，例如：

```bash
python3 scripts/check_minimal_consumption.py --model diff --level math --list-files
python3 scripts/check_minimal_consumption.py --model ackermann --level checked --list-files
python3 scripts/check_minimal_consumption.py --model omni --level checked --list-files
```

将打印的头文件按原相对路径复制到一个空目录，使用该目录作为 include 根并启用 C++17。不能只复制 family 而遗漏 common、shared 或 interfaces。脚本会先将同一文件集合摘到临时目录，再不使用原仓库 include 路径独立编译；列表随实际依赖产生，避免手写清单漂移。它验证头文件消费，不代替固件或硬件验收。Omni 支持 math 与 checked，摘取示例使用 3 轮实例；Swerve 未实现求解，不提供可运行摘取方案。

## 可选编译工具

在 add_subdirectory 前显式启用所需工具：

```cmake
set(LUNOKHOD_BUILD_VELOCITY_AXIS ON CACHE BOOL "" FORCE)
add_subdirectory(path/to/lunokhod external/lunokhod)
target_link_libraries(fw PRIVATE lunokhod::velocity_axis)
```

开关与目标分别为：

- `LUNOKHOD_BUILD_VELOCITY_AXIS` → `lunokhod::velocity_axis`，传递外部 `ctlkit::pid` 的必要依赖。
- `LUNOKHOD_BUILD_TWIST_SHAPER` → `lunokhod::twist_shaper`，传递外部 `ctlkit::ramp` 与 `ctlkit::lpf`。V2 由 `LUNOKHOD_BUILD_TWIST_ACC_LIMITER` / `lunokhod::twist_acc_limiter` 改名，不保留别名，旧开关被设置时配置失败；类型与方法改名见[Twist 整形器](../../command/twist_shaper/README.md)。
- `LUNOKHOD_BUILD_CHASSIS_LOOP` → `lunokhod::chassis_loop`，会启用前两项必要依赖。

可选编译工具在消费模式默认 OFF，在顶层开发模式默认 ON；显式设置会覆盖默认值。只使用 ControllerCore 和模型 KinematicsSolver 时链接 core，不需要打开完整 chassis_loop。

### VelocityAxisController 的文件入口

`actuator/axis/velocity/velocity_axis_controller.hpp` 与 `velocity_axis_controller.cpp` 直接提供速度轴控制接口及实现，namespace 为 `lunokhod::actuator::velocity`。共同消费的请求、检查、输出模式与逐拍报告在同级 `shared/`；制动轨迹、播放和联合执行在 `braking/`。轨迹统一包含 `<actuator/axis/velocity/braking/trajectory.hpp>`，只消费数据时包含 `trajectory_types.hpp`。停稳观察独立位于 `actuator/observation/`，namespace 为 `lunokhod::actuator::observation`，不引入控制器或 ctlkit。原 Wheel 的 include、类型、namespace、开关与 target 均须迁移；算法、检查顺序及依赖选择不变，不提供兼容转发。完整职责见[速度轴控制](../../actuator/axis/velocity/README.md)。

### VelocityAxisController 的外部算法依赖

lunokhod 不再包含 ctlkit 的算法副本或 `lunokhod_ctlkit` 编译目标。只有启用 VelocityAxisController、twist_shaper 或完整 chassis_loop 时才需要外部 [ctlkit](https://github.com/SebastianWi1son/ctlkit)。默认通过 CMake FetchContent 拉取未发布的 1.0.0 开发基线，固定提交 `d23a42c52b395dd3102107d0a47aaaf3ffcdb0a7`，而不是跟随分支。首次获取需要网络及 Git；下载位于构建目录的 `_deps/`，不是产品源码，可用 `FETCHCONTENT_BASE_DIR` 指向库外缓存。FetchContent 使用 `EXCLUDE_FROM_ALL`，VelocityAxisController 只链接 PID；必要的 LPF/common 自动传递，默认消费构建不编译无关梯形模块。只启用 twist_shaper 时只注册上游 `signal/` 下的原语，不注册 PID 或规划器。

已有库外 checkout 时可离线配置：

```bash
cmake -S . -B build -DFETCHCONTENT_SOURCE_DIR_CTLKIT=/absolute/path/to/ctlkit
python3 scripts/check_headers.py --ctlkit-source /absolute/path/to/ctlkit
```

这两个入口使用指定目录的当前内容，不自动切换版本；调用方应检出上述固定提交，或自行验证其他版本的兼容性。

宿主已管理上游时，也可先注册 target，再接入 lunokhod：

```cmake
add_subdirectory(path/to/ctlkit external/ctlkit EXCLUDE_FROM_ALL)
set(LUNOKHOD_BUILD_VELOCITY_AXIS ON CACHE BOOL "" FORCE)
add_subdirectory(path/to/lunokhod external/lunokhod)
target_link_libraries(fw PRIVATE lunokhod::velocity_axis)
```

已有 `ctlkit::pid` 时不会重复拉取或定义上游 target；也可只 add_subdirectory 上游的 pid 目录。若宿主只提供旧聚合目标，配置会明确失败，宿主须补齐同一新版基线的组件。宿主自行注册时，twist_shaper 需要 `ctlkit::ramp` 与 `ctlkit::lpf` 同时存在，只提供其一会明确失败。纯数学与检查求解不引入 ctlkit；VelocityAxisController 直接使用上游类型，不保留转发头或算法别名。当前库不提供 ctlkit 的安装包，手工编译者须自行提供上游根 include 路径及 PID 的 core/pid.cpp、solver/pid_solver.cpp，并对这两个实现文件加 `-ffp-contract=off -fsigned-zeros`（上游 CMake 目标自动添加；不得启用 fast-math）。

原 Wheel 算法转发头与 ctlkit 的 `<ctl/*.hpp>` 入口均已移除，调用方使用实际定义：

| 类型 | 包含头 |
|---|---|
| `ctl::pid::Config` | `<pid/core/contracts/configuration.hpp>` |
| `ctl::pid::PID` | `<pid/solver/pid_solver.hpp>` |
| `ctl::signal::lpf::LPF` | `<signal/lpf/core/lpf.hpp>` |
| `ctl::signal::ramp::Ramp` | `<signal/ramp/core/ramp.hpp>` |
| `ctl::planning::smooth_planner::SmoothPlanner`（宿主自行整形时） | `<planning/smooth_planner/core/smooth_planner.hpp>` |

VelocityAxisController 构造参数与 `WheelSetConfig::pid_` 直接声明为 `ctl::pid::Config`。正值 `limit_out(m)` / `limit_i(m)` 改为 `out_range(m)` / `i_range(m)`；旧零/负值关闭限幅改为对应的 `range(ctl::pid::LimitMode::unlimited)`，新版数字零表示钳死到零。直接字段配置须改用 gains_/limits_/tunings_ 分组和 LimitRange，消费方需重编译。

VelocityAxisController 直接使用 PID 的受检 `solve()`，并以速度命令本身为参考，不再内置 SmoothPlanner。V2 删除了 `SmoothPlannerConfig` 构造参数、`WheelSetConfig::planner_`、`UpdateStatus::planning_failed` 与 `UpdateReport::planning_error_`，新增 `UpdateStatus::command_non_finite`；整形改由请求层负责：chassis_loop 用 `ChassisLoopConfig::filter_tf_`（默认 0.02 s）在限速后对 Twist 做两级 LPF，单独使用控制器的宿主在 `set_cmd()` 前自行整形，例如链接 `ctlkit::smooth_planner` 后每拍调用 `SmoothPlanner::calc()`。迁移须重编译；原轮级 1500/s 斜坡不再存在，经 chassis_loop 的起步斜率只由整形器加速度决定。宿主在循环外停轮后用 `ChassisLoop::set_shaper_state()` 同步整形器状态。`VelocityAxisController::update(dt)` 从 void 改为返回 `UpdateReport`；普通调用可以继续忽略结果，但调用方应读取错误、成功试算的 PID 状态和输出回调调用事实。保存旧成员函数指针类型等调用方须适配并重编译。`dt` 必须有限且在 `[1e-9, 0.5]` 秒内，不沿用 PID 的周期替换。失败不提交算法历史或写出 effort，既不自动输出零，也不表示断电；硬件可能继续保持上一条输出。完整 chassis_loop 尚未传播报告，不应由其正常输入回归推断已处理这些故障。

`UpdateReport::speed_reference_` 为 optional，本拍得到有效参考并交给 PID 时有值：普通控制是本拍速度命令，急刹是零。得到参考前失败时为空；PID 或后续输出检查失败仍保留本拍参考，不证明执行成功。单位与 VelocityAxisController 的速度命令、测量一致，无自动换算；读取前须确认有值。报告布局已增加字段，消费者须重编译。

VelocityAxisController 已接入 `ImmediateBrakeRequest`：保持请求期间以零速度为 PID 目标，将有限结果限制在请求的 effort 上限内，再检查整数转换范围。VelocityAxisController 将上一成功制动拍的方向限制反馈给 PID；须由调用方显式配置 `conditional_integration(true)` 才参与条件积分，默认不启用。该反馈有一成功拍延迟，不回算已有过量积分，也不覆盖硬件限幅。规划制动参考轨迹可独立生成，再通过 `execute_brake()` 联合执行；滑行使用独立回调。物理停稳判定由调用方负责，实车尚未验收。请求 valid、报告 completed 或回调被调用都不能证明轮子已经停止，详见 [VelocityAxisController](../../actuator/axis/velocity/README.md)。

外部参考使用 `VelocityAxisController::track_brake(BrakeReferenceRequest{speed_reference, limit_effort})`，检查通过后由 `update(dt)` 跟随，替代速度命令并复用制动 effort 上限与方向反馈；普通 VelocityAxisController 不新增梯形依赖。参考须有限且与 VelocityAxisController 命令和测量同单位，没有自动 rad/s 与 rpm 转换，也不验证轨迹约束。请求先检查 effort 再检查参考，失败保留旧请求；同一模式刷新参考不重置 PID，急刹与外部参考跟随之间显式切换会重置。请求接收本身不写输出，执行失败也不撤销已接受的请求或模式重置；未刷新时保持最后参考，须由调用方按分别返回的报告处理故障，不能把旧参考当作新求值。`stop()` 保留制动但把参考归零，释放制动后恢复普通零目标。`UpdateReport::braking_` 现在覆盖两种主动制动来源，`speed_reference_` 仍记录本拍交给 PID 的有效参考。VelocityAxisController 布局有变化，消费者须重编译并核对新增请求状态，完整语义见 [VelocityAxisController](../../actuator/axis/velocity/README.md)。

滑行在构造末尾注入可选 `SetCoastFn`，然后调用 `coast()` 接收模式、`update(dt)` 执行；没有回调则明确返回 `CoastRequestStatus::output_unavailable`，不将零 effort 伪装为滑行。平台须实现自由滑行语义，并在后续 effort 输出时恢复驱动。滑行不运行 PID 或读测速；`get_speed()` 与 `effort()` 保留历史值，不是本拍反馈。`release_coast()` 恢复普通零目标，但不立即写硬件；`set_cmd()` 与 `release_brake()` 不解除滑行，有效制动请求可显式切换。报告 `mode_` 区分四种模式，`coast_callback_called_` 与 effort 的 `output_callback_called_` 分开；均不确认硬件动作。`stop()` 在滑行下保持滑行并调用其回调，其他模式保留一次写零行为。VelocityAxisController 和报告布局改变，消费者须重编译。

独立规划制动使用 `<actuator/axis/velocity/braking/trajectory.hpp>`，消费者须提供同一 ctlkit 基线的梯形组件，不要求启用 VelocityAxisController：

```cmake
add_subdirectory(path/to/ctlkit external/ctlkit EXCLUDE_FROM_ALL)
add_subdirectory(path/to/lunokhod external/lunokhod)
target_link_libraries(fw PRIVATE lunokhod::core ctlkit::trapezoid)
```

`lunokhod::actuator::velocity::plan_brake(request, initial_speed, initial_acceleration)` 显式接收参考轨迹的初始角速度和角加速度，单位分别为 rad/s、rad/s²；不自动换算 VelocityAxisController 或硬件的速度单位。返回 `BrakePlanResult`，包含轨迹可用状态、请求状态、上游错误及零速穿越问题。`ready` 可能同时带有 `insufficient_braking_span`，不是安全许可；调用方须审阅报告。该接口没有执行器输出或停稳判定，普通 VelocityAxisController 不新增梯形依赖。

`BrakePlanResult::request_` 为原请求快照：默认构造时为空，调用规划后无论成功或失败均保留输入，包括脏参数与 effort 上限。它不是已验证请求或执行许可；公开结果被修改后也不能用该字段证明轨迹与请求一致。该新增字段改变结果布局，消费者须重编译；字段本身不触发 VelocityAxisController 执行。

逐时刻求值也使用 `<actuator/axis/velocity/braking/trajectory.hpp>`，调用 `lunokhod::actuator::velocity::evaluate_brake(plan, elapsed)`，同样链接 core 与梯形组件。时间为从轨迹开始累计的有限非负秒数，不是本拍 `dt`，由调用方管理；函数不持有计时或推进状态。读取 `BrakeReferenceResult::reference_` 前须确认有值，才能得到角速度、角加速度及角 jerk。求值会检查规划可用性、时间、轨迹结构和数值，不自动拒绝规划的零速穿越问题，也不证明修改后的轨迹仍满足原约束。`profile_finished_` 只表示成功求值时已到达轨迹末尾，不是实车停稳；独立求值本身不执行 VelocityAxisController。

本次提供 add_subdirectory 消费入口，不提供已完成的安装包或 find_package 接口。嵌入式与其他宿主仍须使用自身工具链验证。

需要独立按拍推进参考轨迹时使用同一 `<actuator/axis/velocity/braking/trajectory.hpp>` 中的 `lunokhod::actuator::velocity::BrakePlayback`，同样链接 core 与 `ctlkit::trapezoid`，无需启用 VelocityAxisController。调用方先审阅并接受规划（包括零速穿越问题），再 `start(plan)`；成功的 start 从零时刻重启，失败不覆盖现有播放。`advance(dt)` 只在求值成功时提交参考时间，非法步长、时间不可表示或求值失败不推进；`elapsed()` 不是墙上时钟。`request()` 返回原请求副本而非执行许可。复制对象试算并丢弃副本可以不提交进度，但不能推断硬件或现实时间暂停。`reset()` 不操作硬件，轨迹结束也不自动释放制动。

联合执行包含 `<actuator/axis/velocity/braking/execute_brake.hpp>`，链接 `lunokhod::velocity_axis ctlkit::trapezoid`，调用 `execute_brake(playback, axis, dt, axis_speed_per_rad_s)`。比例有限正值，rad/s 使用 `1`，rpm 使用 `60/(2π)`；不自动判断单位或符号。该入口重新检查存储请求，试算下一参考，换算并交给 VelocityAxisController 跟随，只有轴控制本拍成功时提交播放时间。报告 `axis_report_` 保留执行事实，`axis_failed` 表示轴控制失败，不保证硬件确认；失败不提交播放进度，但已接收的参考和模式重置不回滚。不要同拍另调 `advance()`/`update()`，也不要在失败后无条件执行已保持的参考。轨迹结束继续零参考制动，不自动释放；切换急刹/滑行时停止调用联合执行，否则下一调用显式切回参考跟随。具体语义见[速度轴控制](../../actuator/axis/velocity/README.md)。

停稳条件观察包含 `<actuator/observation/standstill.hpp>`，只需 core。构造 `lunokhod::actuator::observation::StandstillMonitor({speed_tolerance, minimum_duration})`，显式提供同单位的速度容差和秒制持续时间，不采用库内安全阈值；每次用新鲜样本和距上次观察的 dt 调用 `observe()`。第一笔带内样本建立起点，后续连续带内样本间的 dt 记到要求时长；缺测、脏数据、非法时间或带外样本会中断观察。`duration_condition_met_` 只表示配置条件达到，不保证物理停稳，不自动释放制动。VelocityAxisController 的 `UpdateReport::measured_speed_` 有值说明本拍读取过原始测量（含被拒绝的 NaN/Inf）；没有读取时为空，滑行也为空。平台仍须保证测量新鲜，不能用缓存 `get_speed()` 填补缺测，详见[速度轴控制](../../actuator/axis/velocity/README.md)。

## 2.x 迁移

本次重组改变 include 路径、模型 namespace 和构建目标；不提供旧路径或旧名称兼容转发。下游应固定旧 SHA，或一起更新到新接口，不能混用两套搜索路径。

| 原入口或类型 | 新入口或类型 |
|---|---|
| `actuator/wheel/wheel.hpp` / `lunokhod::wheel::Wheel` | `actuator/axis/velocity/velocity_axis_controller.hpp` / `lunokhod::actuator::velocity::VelocityAxisController` |
| `actuator/wheel/shared/`、`braking/` 与其中的 `lunokhod::wheel` 类型 | `actuator/axis/velocity/shared/`、`braking/` 与 `lunokhod::actuator::velocity` 类型 |
| `actuator/wheel/standstill/observe_standstill.hpp` / `lunokhod::wheel::StandstillMonitor` | `actuator/observation/standstill.hpp` / `lunokhod::actuator::observation::StandstillMonitor` |
| `actuator/wheel/standstill/standstill_report.hpp` | `actuator/observation/standstill_types.hpp` |
| `LUNOKHOD_BUILD_WHEEL` / `lunokhod::wheel` | `LUNOKHOD_BUILD_VELOCITY_AXIS` / `lunokhod::velocity_axis` |
| `BrakeExecutionReport::wheel_report_` / `BrakeExecutionStatus::wheel_failed` | `axis_report_` / `axis_failed` |
| `chassis.hpp` | 直接包含所需模型的 `families/fixed_wheel/models/<model>/kinematics/kinematics.hpp` |
| `diff/solver.hpp` | `families/fixed_wheel/models/diff/solver/kinematics_solver.hpp` |
| `mecanum/solver.hpp` | `families/fixed_wheel/models/mecanum/solver/kinematics_solver.hpp` |
| `lunokhod::diff::Kinematic` / `Solver` | `lunokhod::fixed_wheel::diff::Kinematics` / `KinematicsSolver` |
| `lunokhod::kinematics::MecanumKinematic` | `lunokhod::fixed_wheel::mecanum::Kinematics` |
| `lunokhod::kinematics::OmniKinematic<N>` | `lunokhod::fixed_wheel::omni::Kinematics<N>` |
| `lunokhod::mecanum::Solver` | `lunokhod::fixed_wheel::mecanum::KinematicsSolver` |
| `lunokhod::FixedWheelFeedback<N>` | `lunokhod::fixed_wheel::FixedWheelFeedback<N>` |
| `lunokhod::CurvatureRequest` | `lunokhod::axle_steered::CurvatureRequest` |
| `lunokhod::AckermannFeedback` | `lunokhod::axle_steered::ackermann::AckermannFeedback` |
| `lunokhod::SwerveFeedback<N>` / `SwerveModuleFeedback` | 相同类型名移入 `lunokhod::swerve` |
| `lunokhod::SwerveSolver<N>` | `lunokhod::swerve::independent_modules::KinematicsSolver<N>` |
| `controller_core.hpp` | `interfaces/kinematics_solver_interface.hpp` |
| 原模块 CMake target | core 或所需的 `lunokhod::*` 可选目标 |

模型契约按数学和求解归属分别位于模型的 kinematics/contracts/ 与 solver/contracts/。内部状态、检查与编排的直接包含路径也需更新；报告字段、阶段优先级、公式、默认测量状态与当前循环顺序不变。

### 模型数学与求解器命名迁移

模型目录中的 `kinematic.hpp` 改为 `kinematics.hpp`，`Kinematic` 改为 `Kinematics`（Omni 保留模板参数）。Ackermann 的 `inverse()` / `forward()` 改为 `inverse_kinematics()` / `forward_kinematics()`；Fixed wheel 已有同名方法，数学公式不变。

Diff、Mecanum、Ackermann 与 Swerve independent_modules 的 `solver.hpp` 改为 `kinematics_solver.hpp`，`Solver` 改为 `KinematicsSolver`。配置、Request/Feedback/Result 别名及 `solve(request, feedback, dt)` 不变；ControllerCore 的模板参数改名为 KinematicsSolver，泛型调用行为不变。Swerve 仍只有声明；Omni 另有新增的 `KinematicsSolver<N>`（3～6 轮），不提供旧求解器路径转发。

原 `families/fixed_wheel/kinematics.hpp` 与 `families/axle_steered/kinematics.hpp` 聚合头已移除。单模型消费者直接包含对应模型，多模型测试或工具分别包含所用模型。原固定轮 Base 已泛化为 `lunokhod::KinematicsBase`，位于 `interfaces/kinematics_interface.hpp`；固定轮 Jacobian 与常量留在 `families/fixed_wheel/shared/jacobian.hpp`。不提供旧名字兼容别名或转发头。

消费整理进一步将原模型根 `kinematics.hpp` 移到 `kinematics/kinematics.hpp`，`kinematics_solver.hpp` 移到 `solver/kinematics_solver.hpp`；原模型 check/、solve/ 和检查契约均移入 solver/。`control/controller_core.hpp` 移到 `interfaces/kinematics_solver_interface.hpp`，调用行为不变。Ackermann 原公开数学方法改由 Base 转发到 inverse_impl/forward_impl；数学公式未改。

求解契约的小状态头进一步合为 `solver/contracts/report/configuration.hpp`、`inverse.hpp`、`forward.hpp`，原枚举和报告类型名不变；两条分支结果与整拍结果合在 `solver/contracts/result.hpp`。原短检查并入 `solver/check/configuration.hpp`、`inverse.hpp`、`forward.hpp`，数值检查和 Ackermann consistency.hpp 独立保留；使用公开模型入口的调用方不需逐项包含这些内部检查。直接包含旧内部文件的代码须更新路径；不保留旧头文件壳。

共享目录现按归属整理为全库 `common/` 与各家族的 `shared/`，仅模型内部继续使用 contracts/check/solve。这一步不改变 namespace、类型名、CMake target 或行为；旧共享路径不提供转发头。

| 原共享头文件 | 当前头文件 |
|---|---|
| `contracts/contracts.hpp` | `common/types.hpp` |
| `contracts/request.hpp` | `common/twist_request.hpp` |
| `contracts/feedback/axis_feedback.hpp` | `common/axis_feedback.hpp` |
| `contracts/report/positive_lengths_status.hpp` | `common/positive_lengths_status.hpp` |
| `contracts/report/twist_finite_status.hpp` | `common/twist_finite_status.hpp` |
| `contracts/report/vel_axis_feedback_status.hpp` | `common/vel_axis_feedback_status.hpp` |
| `check/positive_lengths.hpp` | `common/check_positive_lengths.hpp` |
| `check/twist_finite.hpp` | `common/check_twist_finite.hpp` |
| `check/vel_axis_feedback.hpp` | `common/check_vel_axis_feedback.hpp` |
| `families/fixed_wheel/contracts/feedback.hpp` | `families/fixed_wheel/shared/feedback.hpp` |
| `families/fixed_wheel/feedback/wheel_speeds.hpp` | `families/fixed_wheel/shared/wheel_speeds.hpp` |
| `families/fixed_wheel/kinematics/base.hpp` | `families/fixed_wheel/shared/jacobian.hpp` |
| `families/axle_steered/contracts/request.hpp` | `families/axle_steered/shared/request.hpp` |
| `families/swerve/contracts/feedback.hpp` | `families/swerve/shared/feedback.hpp` |

消费模式测试覆盖纯数学入口、KinematicsSolver + ControllerCore、速度轴控制、可选规划制动、整形器和完整旧循环，并检查无关目标与开发产物未泄漏。普通 VelocityAxisController 仍不编译梯形组件；只有 `velocity_axis_brake` 消费组合额外链接它。它不代替真实固件或硬件验收。

当前外部固定提交可用本地源码验证整个 CI：`python3 scripts/ci_local.py --ctlkit-source /absolute/path/to/ctlkit`。该选项只指定依赖内容，不自动切换版本，不把上游未发布提交变成远端可获取；不带选项时仍验证默认 FetchContent。VelocityAxisController 上车前的速度/effort 符号、驱动器制动与滑行、电流/回生、模式切换及整车协调验收清单见 [VelocityAxisController](../../actuator/axis/velocity/README.md)。
