# 速度轴控制

当前速度轴控制器接收速度目标，通过回调读取实测速度，直接以该目标为 PID 参考计算并写出 `int16_t` effort；它只跟踪，不对目标做斜坡或滤波，请求整形属于上游（chassis_loop 中为 twist_acc_limiter）。它不依赖轮半径或底盘模型，也不实现电机驱动、换相或总线访问；不同电机是否能接入取决于下游回调与控制契约，不是改名后自动支持所有硬件。

公共头文件为 `<actuator/axis/velocity/velocity_axis_controller.hpp>`，namespace 为 `lunokhod::actuator::velocity`。启用 `LUNOKHOD_BUILD_VELOCITY_AXIS` 后链接 `lunokhod::velocity_axis`，target 通过外部 `ctlkit::pid` 传递必要头文件和编译依赖，不链接 SmoothPlanner，不引入模型 Solver 或里程计。VelocityAxisController 直接使用 `ctl::pid::PID` 与 `ctl::pid::Config`，不提供 ctlkit 转发头或算法别名。

默认通过 CMake FetchContent 获取 [ctlkit](https://github.com/SebastianWi1son/ctlkit) 未发布的 1.0.0 开发基线，固定提交 `d23a42c52b395dd3102107d0a47aaaf3ffcdb0a7`；源码作为构建依赖下载，不存入 lunokhod 的产品源码。离线可用 `FETCHCONTENT_SOURCE_DIR_CTLKIT` 指向库外 checkout；宿主也可先提供上述两个组件目标，VelocityAxisController 不再重复拉取。替换上游版本时由调用方确认兼容性。

平台提供：

```cpp
float measure_speed(uint8_t motor_id, float dt);
void set_effort(uint8_t motor_id, int16_t effort);
```

VelocityAxisController、Playback 和观察器由调用方串行访问；回调须同步返回，不重入这些对象或并发切换其模式。库不提供锁、硬件确认或异常恢复协议。

`VelocityAxisController::update(dt)` 返回 `UpdateReport`。普通模式每拍按测量、速度命令有限性检查、受检 PID、输出回调的顺序执行，非有限命令以 `command_non_finite` 拒绝；急刹模式以零速度为 PID 目标，外部参考跟随以已接受的参考为 PID 目标。构造参数为 `(motor_id, ctl::pid::Config, measure, set_effort, set_coast)`。输出须有限且落在 `int16_t` 可表示范围后才收窄；普通模式的越界输出被拒绝，不静默限幅。整数转换向零截断，小于 1 的 effort 幅值可能写为零。

此前的 ctlkit 迁移更新了上游头路径、实际类型和限幅设置器；正值 `limit_out(m)` / `limit_i(m)` 改为 `out_range(m)` / `i_range(m)`。旧零/负值关闭限幅须显式使用 `ctl::pid::LimitMode::unlimited`，新版数字零表示钳死到零。错误输入行为以固定上游契约为准。ctlkit 1.0 基线移除了 PID 内置输出斜坡 `max_rate_out`：原先设为 0 的配置删除该设置即可，逐拍结果不变；依赖它抑制输出跳变的整定须重新验证。

V2 移除了控制器内的 SmoothPlanner（破坏性变更）：构造函数去掉 `SmoothPlannerConfig` 参数，该类型删除；`UpdateStatus::planning_failed` 与 `UpdateReport::planning_error_` 删除，新增 `UpdateStatus::command_non_finite`。速度命令阶跃现在直接成为 PID 参考，起步斜率只由上游决定。经 chassis_loop 使用时，原轮级两级 LPF 由 `ChassisLoopConfig::filter_tf_`（默认 0.02 s）在 Twist 上承担，原轮级 1500/s 斜坡不再存在；单独使用本控制器的宿主若需要平滑参考，须自行在 `set_cmd()` 之前整形，例如每拍调用 ctlkit `SmoothPlanner`，示例 `example_velocity_axis` 即如此，逐拍结果与迁移前一致。消费者须重编译。

VelocityAxisController 直接消费上游 `solve()` 结果并返回本拍错误。`dt` 必须有限且在 `[1e-9, 0.5]` 秒内；超范围时拒绝本拍，不使用 PID 的 1 ms 周期替换，避免上游整形与 PID 采用不同的时间步长。新头路径与类型映射见[集成指南](../../../docs/public/INTEGRATION.md)。

## 源码组织

`velocity_axis_controller.hpp` 与 `velocity_axis_controller.cpp` 直接位于本目录根，分别提供接口与编译实现，不另设 src 或转发门面。其余文件按职责组织：

- `shared/`：VelocityAxisController 内部共同消费的制动请求、请求检查、输出模式和逐拍报告；不提升为全库共享内容。
- `braking/`：`trajectory_types.hpp` 保存轨迹规划与参考结果；`trajectory.hpp` 一处实现规划、无状态求值和按拍播放；联合执行及其报告继续独立，只有联合执行入口进一步依赖 VelocityAxisController。
- 库根 `actuator/observation/`：独立停稳条件观察与报告，不操作执行器，也不属于某个速度轴控制算法。

原 Wheel 改名为 VelocityAxisController，请求与制动类型移入 `lunokhod::actuator::velocity`，观察器移入 `lunokhod::actuator::observation`；构建开关与目标也改名，不保留旧名字转发壳。控制算法、检查顺序与失败语义不变。控制器门面不聚合可选轨迹或停稳观察；数据头不包含实现。位置轴及机械模块的职责见[架构](../../../docs/public/ARCHITECTURE.md)，尚无实现，本目录的制动请求不作为所有轴通用契约。

## 制动请求参数

`shared/brake_request.hpp` 定义急刹请求 `ImmediateBrakeRequest`、规划制动请求 `PlannedBrakeRequest`、外部制动参考请求 `BrakeReferenceRequest` 和参数检查状态；`shared/check_brake_request.hpp` 提供 `lunokhod::actuator::velocity::check::check_brake_request()` 的三个重载，并共用 `check_effort_limit()`。这些头文件不依赖 ctlkit。

effort 限制须有限、严格为正且不超过 `32767`，这是当前 `int16_t` 输出的对称表示范围，不是硬件能力判断。规划请求还要求减速度、jerk 上限有限且严格为正；多项错误按 effort、减速度、jerk 顺序返回第一项，不修改或限幅请求。`valid` 仅说明这些参数通过检查，既不保证规划数值可计算，也不保证硬件可实现；默认零值请求不能通过。

VelocityAxisController 提供 `brake(ImmediateBrakeRequest)`、`track_brake(BrakeReferenceRequest)`、`has_brake_request()` 与 `release_brake()`。有效请求首次进入，或急刹与外部参考跟随之间显式切换时，清除旧速度命令并重置 PID；同一模式重复有效请求更新参数而不重置控制历史，无效请求不改变现有命令或请求。保持请求期间的 `set_cmd()` 被丢弃；释放时恢复零速度目标，运动需要新的速度命令。查询只表示请求存在，不表示车轮已经停止；请求接收和释放本身不写硬件输出，释放也不代表滑行。非滑行模式下 `stop()` 仍一次写出零并重置控制历史，不解除已保持的请求，同时把持有的参考归零以免恢复旧非零参考；下一拍 PID 仍可能产生非零 effort。滑行模式的 stop 行为见下述独立滑行说明。

`BrakeReferenceRequest::speed_reference_` 要求有限，允许正数、负数和零，非有限值上报 `speed_reference_non_finite`；先检查 effort，再检查参考。单位必须与 VelocityAxisController 命令和测量一致，没有自动 rad/s 或 rpm 转换。`track_brake()` 只接受并保持参考与 effort 上限，随后由 `update()` 跟随；未刷新时保持最后接受的参考。VelocityAxisController 不验证参考轨迹的零速目标、减速度或 jerk，有限参考也可能要求加速；请求有效不证明物理减速。该入口复用已有 PID、制动限幅和方向反馈，不引入梯形依赖，也不持有或推进 Playback。

持有急刹请求时，`update()` 使用零速度目标，外部参考跟随使用持有的参考；两者均将有限的 PID 结果限制在请求的 `±limit_effort_` 内，再检查整数表示范围。VelocityAxisController 将上一成功制动拍到达上限的方向送入 PID 的 `Ports::limit_pos_` / `limit_neg_`；调用方须显式启用 `Config::conditional_integration(true)` 才会阻止继续向受限方向积累积分。默认关闭时保留原积分行为，不自动改写用户配置。PID 不提供输出斜坡；不保证每拍 effort 都与转速反向，也不保证物理瞬时停止。VelocityAxisController 不直接持有 `PlannedBrakeRequest`，规划执行通过下述 `execute_brake()` 编排；滑行通过独立回调执行，不提供物理停稳结论，库内测试不替代实车验收。参数检查可以在不开启 `LUNOKHOD_BUILD_VELOCITY_AXIS` 时独立消费和测试。

方向反馈只描述软件制动上限，不是车轮方向或驱动器测量，且在整数转换前产生。恰好到达边界也会提供反馈，但不一定触发 `brake_effort_limited_`。反馈只在成功拍提交，错误拍和无效请求保留原反馈；首次进入、模式切换、上限改变、释放或 `stop()` 时清除，同一模式、同一上限的参考刷新不清除。上限改变仅清除旧方向事实，不额外重置 PID 历史。

该反馈有一成功拍延迟，首次跨界或上限变化后的一拍仍可能接受积分增量；条件积分不回算已有过量积分，也不覆盖整数截断或硬件限幅。`pid_status_->i_blocked_` 表示本拍增量被条件积分阻止，是内部限制和外部反馈的综合结果，不单独标识触发来源；读取前须确认 `pid_status_` 有值。

## 独立规划制动轨迹

轨迹统一入口为 `<actuator/axis/velocity/braking/trajectory.hpp>`，包含 `plan_brake()`、`evaluate_brake()` 与 `BrakePlayback`；只消费数据时包含 `braking/trajectory_types.hpp`。原 `brake_plan.hpp`、`brake_reference.hpp`、`plan_brake.hpp`、`evaluate_brake.hpp` 与 `brake_playback.hpp` 不再保留。函数、类型、检查顺序和播放提交规则不变，不新增转发层。

`braking/trajectory_types.hpp` 定义 `BrakePlanResult`，`braking/trajectory.hpp` 提供 `plan_brake(request, initial_speed, initial_acceleration)`，独立生成减速到零的参考轨迹，不接入 `VelocityAxisController::update()`，也不持有运行计时或写出 effort。它直接使用外部 ctlkit 的梯形规划数学与检查；消费者额外链接 `ctlkit::trapezoid`，普通 VelocityAxisController 的必要依赖仍只有 PID。

输入初始角速度为 rad/s、初始角加速度为 rad/s²；请求的减速度上限为 rad/s²，jerk 上限为 rad/s³。初始条件描述参考轨迹，不自动取自 VelocityAxisController 测量，也不隐含初始加速度为零。上游轨迹中的 `value_`、`rate_`、`accel_` 在这里分别表示角速度、角加速度和角 jerk；`limit_effort_` 参与请求检查，不参与轨迹计算。

`BrakePlanResult::request_` 保存本次传入的原请求副本，包括被拒绝的 NaN、Inf 或越界参数；默认构造、尚未规划时为空，调用 `plan_brake()` 后无论成功或失败均有值。修改外部原请求不改变副本。有值仅表示输入留痕，不代表参数有效、轨迹可信或允许执行；公开结果仍可修改，消费者不能用该字段代替检查。保存的 effort 上限不参与轨迹计算，也不会自动应用到 VelocityAxisController。结果布局有新增字段，消费者须重编译。

报告区分未规划、请求被拒绝、规划失败与轨迹可用，并保留请求状态及原始上游规划错误。对应阶段未执行时，optional 字段为空。`ready` 仅表示已生成并检查轨迹，不表示调用方接受、硬件可跟随或已经停稳。初始加速度可能使轨迹穿越零速；这时保留轨迹并上报 `TargetIssue::insufficient_braking_span`，由调用方决定是否使用，不静默钳到零速。`plan_brake()` 本身不进行运行期的逐拍求值。

`braking/trajectory_types.hpp` 同时定义 `BrakeReferenceResult`，`braking/trajectory.hpp` 中的 `evaluate_brake(plan, elapsed)` 受检读取一个时刻的参考值，依赖同一外部 `ctlkit::trapezoid`。`elapsed` 是从轨迹开始累计的秒数，不是本拍 `dt`；必须有限且非负，零秒合法。函数没有内部计时，允许重复查询或先查后面的时刻再查前面，不推进或修改轨迹。

求值按规划可用性、时间、轨迹结构、该时刻算术、参考值有限性顺序检查。只有成功时 `reference_` 才有值；计划不可用或时间被拒绝时 `evaluation_error_` 为空，其余阶段保留上游错误或 `none`。结构检查不证明轨迹连续、来源可信或仍满足原请求限制；调用方修改公开轨迹字段后，不能沿用原规划的保证。到达或超过末尾时返回存储的末端目标与零加速度、零 jerk，并标记 `profile_finished_`，不是实车停稳。该接口不替调用方拒绝零速穿越问题，不接入 VelocityAxisController、PID 或硬件输出。

同一 `braking/trajectory.hpp` 中的 `BrakePlayback` 独立持有已由调用方审阅并接受的规划副本及参考时间，不接入 VelocityAxisController 执行。`start(plan)` 检查零时刻参考，成功后替换轨迹并将进度归零，失败保留原轨迹和进度；它不替调用方判定零速穿越是否可接受，也不重新证明整个轨迹满足原始约束。重复成功的 start 是显式重新开始，不是无状态参数刷新；外部修改原 plan 不改变持有的副本。

`advance(dt)` 要求有限正步长，成功求值才提交进度；`elapsed()` 返回已提交的参考时间，不是墙上时钟或硬件测量。无规划、非法步长、累计时间溢出或加法精度不足、求值失败均不推进。时间错误分别上报 `dt_rejected`、`elapsed_unrepresentable`，不伪装为合法零参考；未执行上游检查时 `evaluation_error_` 为空。参考已到末尾后仍检查 dt，合法时保持末端参考且不继续累计时间，不自动解除制动或宣称实车停稳。这里不应用 PID 的周期范围；接入执行器时仍须检查执行器的周期要求。`reset()` 只清除播放状态，不操作硬件或释放 VelocityAxisController 制动。

播放对象可复制后试算，调用方可以在后续控制计算成功时才保存副本；丢弃副本就不提交该次进度，但这不意味着现实时间或硬件运动暂停。新增的 `BrakeReferenceStatus` 枚举成员要求依赖其数值或穷尽 switch 的消费者核对并重编译。普通 VelocityAxisController 的依赖与执行行为不变，独立播放仍链接 core 与外部梯形组件。

## 本拍报告与失败行为

`shared/update_report.hpp` 定义 `UpdateStatus` 与 `UpdateReport`，依赖 ctlkit 的数据类型，不依赖算法实现。报告区分周期、缺失回调、非有限测量、非有限速度命令、PID 错误和输出错误；保留原始上游错误及成功试算的 PID 状态，单独标记请求限幅和输出回调是否调用。`pid_status_` 为空表示本拍没有成功的 PID 试算，不读取上拍状态冒充本拍结果。`mode_` 和 `VelocityAxisController::mode()` 使用 `shared/output_mode.hpp` 的 `OutputMode`，区分普通控制、急刹、外部参考和滑行；`braking_` 只表示主动制动分支，包括急刹与外部参考。`output_callback_called_` 专指 effort 回调，`coast_callback_called_` 专指滑行回调；`completed` 只表示所选分支完成并调用对应回调，void 接口不能确认硬件已执行。

算法以副本试算，成功且输出可表示时才提交 PID 历史。失败不更新控制历史或 effort，不调用输出回调，也不自动清零、滑行或断电；硬件可能继续保持上一条输出，由调用方处理报告并决定故障响应。读取到的测量仍原样保留，包含非有限值。`effort()` 不是实测执行器输出。旧的普通调用可以忽略返回值继续编译，但会丢失这些事实；现有 chassis_loop 尚未传播报告。

请求接收与执行是两次独立调用；`update()` 失败不会撤销此前已接受的请求，也不撤销进入或切换模式时的重置。外部参考求值或请求检查失败后，继续调用 `update()` 跟随的是旧参考，不是新求值结果；故障响应由调用方决定。联合执行入口只对播放进度作成功提交，不保证 VelocityAxisController 请求接收或硬件副作用可回滚。`VelocityAxisController` 的私有布局已改变，消费者须重编译；新增的请求状态也须核对穷尽 switch。

`speed_reference_` 是本拍交给 PID 的有效速度参考，单位沿用 VelocityAxisController 的速度命令和测量，不自动转换。普通模式报告本拍使用的速度命令（不再经过整形），急刹报告有值的零，外部参考跟随报告持有的参考；周期、回调、测量或命令检查提前失败时为空，不沿用上拍参考。PID 或后续输出检查失败时仍保留本拍试算参考，不表示算法历史已提交或硬件已执行；它不是实测转速或 effort。`UpdateReport` 布局有新增字段，消费者须重编译。

`measured_speed_` 则是本拍测速回调返回的原值，与参考分开；只要确实读取就有值，包括导致拒绝的 NaN/Inf。未读测速（周期/回调提前失败或滑行）时为空，不使用缓存速度冒充本拍测量。回调被调用不证明其硬件数据新鲜或可信，平台仍须管理时间戳与测量来源。报告布局变化须重编译。

## 独立滑行模式

构造末尾可选传入 `SetCoastFn = void (*)(uint8_t motor_id)`，原五参数调用仍有效。该回调由平台实现驱动器的自由滑行/高阻/释放转矩操作；不能仅因为 effort 是零就宣称滑行，具体电路行为须实测确认。退出滑行后的 effort 回调须由平台恢复相应驱动模式，库没有隐藏的硬件使能步骤。

`coast()` 只接收并保持模式，存在回调时返回 `CoastRequestStatus::accepted`，没有回调则返回 `output_unavailable` 且保留原命令、请求及历史。首次进入清除旧速度命令、主动制动请求和控制历史；重复请求不反复重置。有效 `brake()` / `track_brake()` 显式退出滑行，无效制动请求不改变模式。没有自动的模式优先级：切换由调用方决定。

滑行期间 `update(dt)` 仍检查同一周期范围，合法后只调用滑行回调，不要求测速/effort 回调，不运行 PID，参考与 PID 状态为空。`get_speed()` 此时只是之前读到的测量，不是本拍反馈；`effort()` 也只是最近发出的 effort，滑行不会伪造零 effort 写出事实。滑行可以在测速故障时执行，但非法周期仍拒绝该拍；失败不会自动改变硬件输出。

`set_cmd()`、`release_brake()` 不解除滑行。`release_coast()` 只释放滑行模式，恢复普通零目标并重置控制历史，不立即写硬件；下一次成功的普通 update 才写 effort。新运动须提供新的命令。非滑行模式下调用 release_coast 不改变状态。`stop()` 在滑行模式保持滑行并立即调用滑行回调，不写零 effort；其他模式保留既有一次写零行为。不要把 release、stop 或任一回调调用当作物理停稳判定。构造函数类型、VelocityAxisController/报告布局有变化，消费者须重编译并适配保存的构造封装。

## 规划制动联合执行

`braking/execute_brake.hpp` 提供 `execute_brake(playback, axis, dt, axis_speed_per_rad_s)`，消费方链接 `lunokhod::velocity_axis` 与外部 `ctlkit::trapezoid`。普通 VelocityAxisController 不新增梯形依赖，独立规划/播放仍可不启用 VelocityAxisController。调用方先审阅规划问题并 `playback.start(plan)`，每拍由该入口推进参考、换算速度、接收请求、执行 VelocityAxisController，不要再对同一拍重复调用 `advance()` 或 `update()`。

比例必须有限且严格为正：VelocityAxisController 使用 rad/s 时为 `1`，rpm 时为 `60/(2π)`；它不反转方向，也不替代硬件符号映射。换算溢出或非零速度下溢成零均拒绝，不静默修补。`BrakePlayback::request()` 返回所存原请求副本，不是执行许可；入口重新检查该请求，元数据缺失或脏参数会拒绝执行，但仍不证明公开轨迹与请求一致。

`BrakeExecutionReport` 保留请求检查、试算参考、跟随接收和 `axis_report_`；未执行的请求/跟随/轴控制阶段 optional 为空。只有外层 `completed` 才提交播放时间并且已调用输出回调，不代表物理制动成功；试算的 `profile_finished_` 也不能单独当作进度已提交。`axis_failed` 保留旧播放进度，但已经接收的新参考与模式重置不回滚，读取到的测量也原样保留。不要在联合执行失败后无条件另调 `update()`，否则可能执行已接收的新参考；调用方明确处理错误并决定重试、急刹或其他动作。

每次调用均显式选择参考跟随模式，急刹或滑行切换后调用方须停止这条执行链，否则下一次联合执行会重新选择参考跟随。轨迹末尾仍以零参考运行 PID 并保持 effort 上限，不自动释放。失败拍不累计参考时间，因而可能延长现实停止时间；这里没有墙上时钟追赶或硬件停稳保证。

## 停稳条件观察

包含 `<actuator/observation/standstill.hpp>` 使用 `lunokhod::actuator::observation::StandstillMonitor`，`<actuator/observation/standstill_types.hpp>` 定义配置和报告；只需 core，不引入 ctlkit、VelocityAxisController 或输出操作。配置 `speed_tolerance_`（与测量同单位）和 `minimum_duration_`（秒）由调用方提供，均须有限且非负。默认零配置只表示单次速度精确为零的条件，不是推荐实车阈值。

`observe(optional_speed, dt)` 接收新鲜测量及距上次观察的有限正时间间隔。速度幅值不大于阈值时符合速度带条件；第一笔样本只建立起点，不计入此前未观察的时间，后续连续带内样本之间的 dt 累加到 `credited_duration_`，最多记到要求时长。零要求时长允许第一笔带内样本达标。带外样本、缺测、非有限测量、非法配置/时间或不可表示的累计时间均清除该段记录；未测量不能沿用先前达标事实。缺测/脏测量不静默转成合法零速，报告原样保留输入。`reset()` 只清除观察历史。

报告 `observed` 表示完成一次条件检查，不代表已经停稳；分别读取 `speed_condition_met_` 与 `duration_condition_met_`。这些条件仅描述收到的样本和调用方提供的时间，不证明采样间隙静止、测量可信或车辆安全，也不自动释放制动、切换滑行或报警。直接传入 `update_report.measured_speed_` 可以避免将缓存 getter 当作本拍测量；滑行下报告缺测，应另外提供平台的新鲜测量。故障拍虽可能读到有限速度，也不表示输出成功，调用方仍须同时处理执行报告。

接入见[集成指南](../../../docs/public/INTEGRATION.md)。根工程开发构建后，速度轴验证使用 `ctest --test-dir build -L velocity_axis --output-on-failure`，独立观察验证使用 `-L observation`。

## 消费与实车验收

三种停止意图对应不同入口，不使用零 effort 混合表达：急刹为 `brake({limit_effort})` 后逐拍 `update()`；规划减速为审阅 `plan_brake()` 结果、`BrakePlayback::start()` 后逐拍 `execute_brake()`；滑行为提供平台回调后 `coast()`、逐拍 `update()`。急刹由 effort 上限表达输出约束，规划减速额外使用减速度/jerk 限制；它们都不保证物理最短停止时间、无打滑或稳定性。调用方处理报告并决定模式切换、解除和故障响应，库没有自动优先级。

仓内 `tests/consumer/velocity_axis.cpp` 验证普通 VelocityAxisController 的三种非梯形入口，`velocity_axis_brake.cpp` 验证规划执行、参考已结束但测量仍在运动、滑行及停稳条件观察；它们是宿主消费测试，不是真实电机模型。完整本地验证可以使用同一固定 ctlkit 的外部源码：

```bash
python3 scripts/ci_local.py --ctlkit-source /absolute/path/to/ctlkit
```

这是显式离线覆盖，不切换该目录版本，不证明默认远端可下载。普通 VelocityAxisController 消费不编译 `ctlkit::trapezoid`；规划执行消费者额外链接它，消费构建不生成库内开发工具。

上车前由调用方核验并记录：

- 速度单位、轮向/effort 符号、编码器新鲜度、实际采样 dt，以及规划初始速度/加速度的来源；不能无依据将初始加速度设零。
- 驱动器是否能接受反向 effort 主动制动，零输出与自由滑行的电路区别，以及退出滑行后的重新使能；检查电流与回生限制。
- 正反转下的急刹、规划减速和滑行，低速整数截断、软件/硬件饱和、PID 积分、轨迹穿零问题；记录实际速度、电流和停止时间，不只观察目标值。
- 模式切换和解除不会恢复旧命令，停止执行联合规划后不会被旧 Playback 意外重新选回；参数/测量错误、回调缺失和超周期的宿主故障响应。
- 四轮停止动作的时间协调、底盘偏移/偏航、附着与载荷差异；单轮轨迹不证明整车运动稳定，未改造的 chassis_loop 也不会自动传播这些报告。

已完成的是 VelocityAxisController 软件能力与消费验证；实际滑行/主动制动效果、停稳阈值和整车一致性仍需下游实测。没有驱动器确认通道时，回调调用只能作为发出动作的事实。
