# wheel

单轮控制接收速度目标，通过回调读取实测转速，经规划与 PID 计算后写出 effort。

公共头文件为 `<actuator/wheel/wheel.hpp>`，namespace 为 `lunokhod::wheel`。启用 `LUNOKHOD_BUILD_WHEEL` 后链接 `lunokhod::wheel`，target 通过外部 `ctlkit::pid` 与 `ctlkit::smooth_planner` 传递必要头文件和编译依赖，不引入模型 Solver 或里程计。Wheel 直接使用 `ctl::pid::PID`、`ctl::pid::Config` 与 `ctl::planning::smooth_planner::SmoothPlanner`，不提供 ctlkit 转发头或 `wheel::` 算法别名。

默认通过 CMake FetchContent 获取 [ctlkit](https://github.com/SebastianWi1son/ctlkit) 未发布的 1.0.0 开发基线，固定提交 `2b42d6ee45c104a27854c310886c877d9349364d`；源码作为构建依赖下载，不存入 lunokhod 的产品源码。离线可用 `FETCHCONTENT_SOURCE_DIR_CTLKIT` 指向库外 checkout；宿主也可先提供上述两个组件目标，Wheel 不再重复拉取。替换上游版本时由调用方确认兼容性。

平台提供：

```cpp
float measure_speed(uint8_t motor_id, float dt);
void set_effort(uint8_t motor_id, int16_t effort);
```

Wheel::update(dt) 每拍按测量、规划、PID、输出回调的顺序执行。构造时传入 `ctl::pid::Config`，Wheel 自己的规划配置仍是 `lunokhod::wheel::SmoothPlannerConfig`。PID 输出区间须由调用方配置到 `int16_t` 可表示范围；当前 Wheel 仍直接收窄，不提供越界检查或静默限幅。

本轮迁移更新上游头路径、实际类型和限幅设置器；正值 `limit_out(m)` / `limit_i(m)` 改为 `out_range(m)` / `i_range(m)`。旧零/负值关闭限幅须显式使用 `ctl::pid::LimitMode::unlimited`，新版数字零表示钳死到零。规划器默认参数、正常输入回归与控制顺序保持；错误输入行为以固定上游契约为准。

Wheel 仍调用规划原语与 PID 的 `calc()`，尚未接入 SmoothPlanner 的受检 Solver 或对外传播 PID 的本拍错误和周期替换标志；不能由此次接口迁移推断已完成受检组合或故障响应。新头路径与类型映射见[集成指南](../../docs/public/INTEGRATION.md)。

## 制动请求参数

`brake_request.hpp` 定义急刹请求 `ImmediateBrakeRequest`、规划制动请求 `PlannedBrakeRequest` 和参数检查状态；`check_brake_request.hpp` 提供 `lunokhod::wheel::check::check_brake_request()` 的两个重载，并共用 `check_effort_limit()`。这些头文件不依赖 ctlkit。

effort 限制须有限、严格为正且不超过 `32767`，这是当前 `int16_t` 输出的对称表示范围，不是硬件能力判断。规划请求还要求减速度、jerk 上限有限且严格为正；多项错误按 effort、减速度、jerk 顺序返回第一项，不修改或限幅请求。`valid` 仅说明这些参数通过检查，既不保证规划数值可计算，也不保证硬件可实现；默认零值请求不能通过。

Wheel 已提供 `brake(ImmediateBrakeRequest)`、`has_brake_request()` 与 `release_brake()`，目前只完成请求保持与释放。有效请求首次进入时清除旧速度命令并重置规划器/PID；重复有效请求更新参数而不重置控制历史，无效请求不改变现有命令或请求。保持请求期间的 `set_cmd()` 被丢弃；释放时恢复零速度目标，运动需要新的速度命令。查询只表示请求存在，不表示车轮已经停止；请求接收和释放本身不写硬件输出，释放也不代表滑行。`stop()` 的一次性清零行为不变，不解除已保持的请求。

`update()` 尚未接入独立制动分支或请求的 effort 上限：清除速度命令后仍走原普通控制链路，本阶段不能用于硬件制动验收。`valid` 不代表制动已执行。参数检查可以在不开启 `LUNOKHOD_BUILD_WHEEL` 时独立消费和测试。

接入见[集成指南](../../docs/public/INTEGRATION.md)。根工程开发构建后，独立验证使用 `ctest --test-dir build -L wheel --output-on-failure`。
