# wheel

单轮控制接收速度目标，经规划与 PID 计算后，通过回调读取实测转速并写出 effort。

公共头文件为 `<actuator/wheel/wheel.hpp>`，namespace 为 `lunokhod::wheel`。启用 `LUNOKHOD_BUILD_WHEEL` 后链接 `lunokhod::wheel`，target 通过外部 `ctlkit::ctl` 传递必要头文件和编译依赖，不引入模型 Solver 或里程计。Wheel 直接使用 `ctl::PID`、`ctl::PIDConfig` 与 `ctl::SmoothPlanner`，不提供 ctlkit 转发头或 `wheel::` 算法别名。

默认通过 CMake FetchContent 获取 [ctlkit](https://github.com/SebastianWi1son/ctlkit) v0.1.1，固定提交 `db2d952763b80f3982c9c1dea6632bc1a957ce7f`；源码作为构建依赖下载，不存入 lunokhod 的产品源码。离线可用 `FETCHCONTENT_SOURCE_DIR_CTLKIT` 指向库外 checkout；宿主也可先提供 `ctlkit::ctl`，Wheel 不再重复拉取。替换上游版本时由调用方确认兼容性。

平台提供：

```cpp
float measure_speed(uint8_t motor_id, float dt);
void set_effort(uint8_t motor_id, int16_t effort);
```

Wheel::update(dt) 每拍调用测量与输出回调；effort 量程由 PID 配置定义。构造时传入 `ctl::PIDConfig`，Wheel 自己的规划配置仍是 `lunokhod::wheel::SmoothPlannerConfig`；控制周期与数值行为保持不变。原 `wheel::PIDConfig` 等算法名称须改用 `ctl::`，原 `actuator/wheel/{pid,lpf,ramp,smooth_planner}.hpp` 须改用 `<ctl/*.hpp>`。

## 制动请求参数

`brake_request.hpp` 定义急刹请求 `ImmediateBrakeRequest`、规划制动请求 `PlannedBrakeRequest` 和参数检查状态；`check_brake_request.hpp` 提供 `lunokhod::wheel::check::check_brake_request()` 的两个重载，并共用 `check_effort_limit()`。这些头文件不依赖 ctlkit。

effort 限制须有限、严格为正且不超过 `32767`，这是当前 `int16_t` 输出的对称表示范围，不是硬件能力判断。规划请求还要求减速度、jerk 上限有限且严格为正；多项错误按 effort、减速度、jerk 顺序返回第一项，不修改或限幅请求。`valid` 仅说明这些参数通过检查，既不保证规划数值可计算，也不保证硬件可实现；默认零值请求不能通过。

当前 Wheel 尚未接入这些请求，不提供主动制动执行入口；现有 `stop()` 行为不变。参数检查可以在不开启 `LUNOKHOD_BUILD_WHEEL` 时独立消费和测试。

接入见[集成指南](../../docs/public/INTEGRATION.md)。根工程开发构建后，独立验证使用 `ctest --test-dir build -L wheel --output-on-failure`。
