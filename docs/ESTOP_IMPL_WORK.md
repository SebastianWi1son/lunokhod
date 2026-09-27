---
class: work
generated: false
accepted: false
---
# ESTOP_IMPL_WORK.md — 施工单：急停 / 制动 / 保持（lunokhod 落地）

> **类：D 施工单** —— 一次性、验收后进 `trash/`。
> 需求来源：[`LUNOKHOD_ESTOP_WORK.md`](LUNOKHOD_ESTOP_WORK.md)（下游 KND_Trial，2026-09-19；回执写在那份文件末尾）。
> 落地后的待办条目：[`TODO.md`](TODO.md) 的 **P37 / P38 / P39 / P40**。
> 分工（[`../AGENTS.md`](../AGENTS.md) §2）：**测试已由 AI 交卷**，**源码你手写**。
> ⚠ **本批已先行交付一份应急实现给下游**：分支 `hotfix/estop-emergency`（代码 `77576b1` ·
> 配件指南 ⬜ `docs/ESTOP_MIGRATION_WORK.md`）。它是 **AI 写的参考实现**，只在那个分支上 ——
> **main 待你手写后打勾**（符号与语义以本单 §2 为准；下游从分支切回 main 不是破坏性变更）。
> 本单只回答三件事：**改哪几个文件、每个符号的契约是什么、怎么算合格**。

---

## 0. 一句话

给库开三个运行时原语（**力度夹钳** / **状态注入** / **停**）并扇出到装配层 ——
让"急刹 + 停住 + 坡上不溜"**全部经库的闭环完成**，应用层一行 PWM 都不写。

---

## 1. 目标（做完现场能干什么）

| 现场能力 | 现在 | 做完之后 |
|---|---|---|
| 从 1.2 m/s **急刹** | 只能等 1.17 m/s² 的斜坡（1.03 s / 0.62 m） | `loop.set_effort_limit_all(duty)` + `loop.set_state(Twist{})` ⇒ **力度受限**的急刹 |
| **停住**（编排层） | 够不着 `Wheel::stop()`（且就算够得着，下拍会被重写回去） | `loop.stop()`：清三层状态 + 逐轮写 0 |
| **坡上驻车** | 只能硬顶 `limit_i` | **不需要新 API**：目标 0 + **不调 `stop()`** ⇒ 积分自己顶住（`limit_i` 够不够是实测项） |
| **使能 / 切模式起跳** | 台架用 `set_state`，生产路径没有 | `loop.align_to_measured()` |
| **谁写 PWM** | 三处（库 / 应用层输出闸 / bsp 急停） | 两处（库经 `SetEffortFn` / bsp 的硬件断路）—— 应用层不再直写 |

---

## 2. 改动清单（按依赖序：§2.1 → §2.6）

> 每节：**文件** · **要加的符号** · **契约（尤其边界与脏数据）** · **参考实现**（AI 的答案，可照抄）。
> 硬约束（每次都查）：`-Wall -Wextra -Werror` 零告警 · 默认值下行为**逐位不变** · 零新依赖 · 不改 `third_party/ctlkit`。

### 2.1 轮数 = 编译期事实（`kinematics`）

**文件**：`kinematics/inc/drive_mecanum.hpp` · `kinematics/inc/drive_diff.hpp` · `kinematics/inc/drive_omni.hpp`

**要加的符号**：每个底盘类一个 `static constexpr uint8_t kWheelCount`（`MecanumDrive` = 4 · `DiffDrive` = 2 · `OmniDrive<N>` = `N`）。

**为什么**：`stop_all()` 要**逐真实轮子**扇出。没有它就只能按契约容量 6 个槽扇出 —— 那会往 4 轮底盘的 id 4 / 5 写 0
（库不该依赖消费方在 `set_pwm` 里写越界兜底）。顺带把"装配层容量 ≥ 契约容量"变成编译期断言。
`Kinematics<Derived>`（CRTP 基类）不动 —— 它只投递，不加知识。

**参考实现**（三个文件各一行，放在类体最前面）：

```cpp
class MecanumDrive : public Kinematics<MecanumDrive> {
public:
    static constexpr uint8_t kWheelCount = 4;   // 轮数 = 编译期事实（扇出 / 容量检查都靠它）
    MecanumDrive(float lx, float ly, float r)
```

### 2.2 限幅器的状态注入（`command/twist_acc_limiter`）

**文件**：`command/twist_acc_limiter/inc/twist_acc_limiter.hpp` · `command/twist_acc_limiter/src/twist_acc_limiter.cpp`

**要加的符号**：`void set_state(const Twist& t);`

**契约**：`prev_ = t`（**状态注入 / bumpless transfer**，与 ctlkit 的 `Ramp` / `LPF` / `SmoothPlanner::set_state` 同一词汇）；
`reset()` 语义不变（= `set_state({0,0,0})`，实现可改成委托）。**不加有限性闸** —— 理由：脏值经 `ramp()` 原样透传 → 逆解 → PID 的
`is_finite` 闸会置粘滞 `input_fault` 并保持上一次输出（**可检出**，且无 UB），这正是那套闸的设计用途（见铁律 5 的"传播或可检出"）。

**参考实现**：

```cpp
    void reset();                     // reset state
    void set_state(const Twist& t);   // 状态注入（bumpless transfer）：prev_ = t
```
```cpp
void TwistAccLimiter::reset() { set_state(Twist{0.0f, 0.0f, 0.0f}); }
void TwistAccLimiter::set_state(const Twist& t) { prev_ = t; }
```

### 2.3 两个运行时原语（`actuator/wheel`）★ 本批核心

**文件**：`actuator/wheel/inc/wheel.hpp` · `actuator/wheel/src/wheel.cpp`

**要加的符号**：

| 符号 | 契约 |
|---|---|
| `bool set_effort_limit(float limit)` | 本拍输出额外夹在 `±limit`（±1000 同口径，与 `SetEffortFn` / `PIDConfig::limit_out_` 一致）；`limit <= 0` = **不额外限幅**（默认 0 ⇒ 老行为逐位不变）；**非有限值返回 `false` 且不改值** |
| `float effort_limit() const` | 读回（诊断 / 测试 / 由调用方判断"我设成了什么"） |
| `bool set_state(float x)` | 转发 `planner_.set_state(x)`（规划器**三层**一起注入）；**非有限值返回 `false` 且不改状态** |

**三条必须写进注释的语义**（否则下一个读代码的人一定会踩）：

1. **夹钳在 PID 外面** ⇒ PID 不知道它：`PIDStatus::out_saturated_` 对它为 `false`，**积分不会为它回退**。
   解除夹钳时"积分怎么办"由**调用方**决定（库不替你做决定 —— `AGENTS.md` §5.3）。
2. 夹钳在 `static_cast<int16_t>` **之前**，且 `effort_` 记的是**夹过之后**的值
   —— 只读口 `effort()` 必须继续等于"真写下去的那一份"（否则观察者会看到指令里的谎话）。
3. **`stop()` 不受夹钳影响**（它写 0），**也不清夹钳**：夹钳是**参数**不是**模式**，谁设的谁清。

**为什么不要 `brake()` / `hold()` 动词**（需求单原案）：动词 = 模式，就必须配 release 语义（谁清、什么时候清）→ 那是策略；
而库内已有的 `stop()` 正是"清目标 + 复位 + 写 0"三件事绑死造成的两难（想"只停不重置"就够不着）。**别再复制这个错误**：
刹车 = （夹钳, 目标 0）两个正交事实的组合。

**参考实现**（`wheel.cpp` 里加一个文件级有限性判定；`update()` 只在算完之后多 4 行）：

```cpp
namespace {
bool is_finite(float x) {          // 与 ctl::PID::is_finite 同口径（NaN 的 `x == x` 为假）
    return (x == x) && (x <= 3.402823466e+38f) && (x >= -3.402823466e+38f);
}
}  // namespace

bool Wheel::set_effort_limit(float limit) {
    if (!is_finite(limit)) { return false; }     // 不静默吞错：拒绝，由返回值表达
    effort_limit_ = limit;
    return true;
}
float Wheel::effort_limit() const { return effort_limit_; }

bool Wheel::set_state(float x) {
    if (!is_finite(x)) { return false; }
    planner_.set_state(x);
    return true;
}

void Wheel::update(float dt) {
    if (measure_speed_) { speed_cur_ = measure_speed_(motor_id_, dt); }
    const float planned_cmd = planner_.calc(speed_cmd_, dt);
    float out_effort        = pid_.calc(planned_cmd, speed_cur_, dt);
    if (effort_limit_ > 0.0f) {                  // 执行器层额外夹钳
        if (out_effort >  effort_limit_) { out_effort =  effort_limit_; }
        if (out_effort < -effort_limit_) { out_effort = -effort_limit_; }
    }
    effort_ = static_cast<int16_t>(out_effort);
    if (set_effort_) { set_effort_(motor_id_, effort_); }
}
```
（构造初始化列表加 `effort_limit_(0.0f)`；成员声明加 `float effort_limit_;` —— 放在 `speed_cur_` 与 `effort_` 之间。）

### 2.4 执行器组的扇出（`chassis_loop/inc/wheel_set.hpp`）

**要加的符号**：

| 符号 | 契约 |
|---|---|
| `void stop_all()` | 对 `0 .. Chassis::kWheelCount-1` 逐轮 `Wheel::stop()`（清目标 + 复位 + **立刻写 0**）；返回后轮子已在硬件层被写 0 |
| `void set_effort_limit_all(float limit)` | 纯**属性**扇出（不碰硬件 ⇒ 契约容量里的空槽全趟也安全）；非有限值整体拒（一个轮都不改） |
| `void align(const WheelSpeeds& sp)` | 对 `i < sp.count_` 逐轮 `set_state(sp.values_[i])` —— **注入的是规划器状态，不是目标**（与 `apply` / `measure` 的活跃数口径对称） |

**外加一条编译期断言**：`static_assert(Chassis::kWheelCount <= 6, ...)` —— 把"装配层容量 ≥ 契约容量"（D10 / F1 那条血账）钉在编译期。

**参考实现**：

```cpp
    // --- 停：逐活跃轮清目标 + 复位 + 立刻写 0（扇出的是真实轮子，不是契约容量里的空槽）---
    void stop_all() {
        for (uint8_t i = 0; i < Chassis::kWheelCount; ++i) { wheels_[i].stop(); }
    }

    // --- 运行时原语扇出（纯属性写，不碰硬件）---
    void set_effort_limit_all(float limit) {
        for (uint8_t i = 0; i < Chassis::kWheelCount; ++i) { wheels_[i].set_effort_limit(limit); }
    }

    // --- 注入：把每轮**规划器状态**对齐到 sp（不是"设目标"）---
    void align(const WheelSpeeds& sp) {
        for (uint8_t i = 0; i < sp.count_; ++i) { wheels_[i].set_state(sp.values_[i]); }
    }
```

### 2.5 编排层的停 / 注入 / 无扰（`chassis_loop/inc/chassis_loop.hpp`）

**要加的符号**：

| 符号 | 契约 |
|---|---|
| `void stop()` | ① `t_cmd_in_` / `t_cmd_final_` / `ws_target_` 清零 ② `limiter_.reset()` ③ `actuators_.stop_all()`。**不碰里程计**（`ws_meas_` / `twist_meas_` / `pose()` 照旧 —— 那是事实）· **不带锁存**（"什么时候可以再动"归应用层） |
| `void set_state(const Twist& t)` | **三层同拍注入**：`t_cmd_in_ = t` → `t_cmd_final_ = t` → `limiter_.set_state(t)` → `ws_target_ = actuators_.inverse(t)` → `actuators_.align(ws_target_)`。**本拍不写硬件**（下一拍 `tick()` 才生效） |
| `void align_to_measured()` | `actuators_.align(actuators_.measure(ws_target_))` —— 对齐到**最近一次实测**（1 kHz 下 = 上一拍）；⚠ 第一次 `tick()` 之前无活跃轮数 ⇒ 什么也不做（要写进注释） |
| `void set_effort_limit_all(float limit)` | 透到执行器组（纯属性） |

**为什么"三层同拍"必须归库**（本批的核心知识，别写进应用层）：

> **只注一层会得到反效果。** 只注每轮规划器、不注限幅器 ⇒ 下一拍限幅器仍输出 1.2 m/s ⇒
> 规划器从 0 以 24.2 rad/s² **爬回去 = 重新加速**（夹钳只是把它变成"有上限的加速"）。
> 这正是 `chassis_loop` 存在的理由（`chassis_loop/docs/DESIGN.md` §1："每重写一遍就有一次写错的机会"）。

**参考实现**：

```cpp
    void stop() {
        t_cmd_in_    = Twist{0.0f, 0.0f, 0.0f};
        t_cmd_final_ = Twist{0.0f, 0.0f, 0.0f};
        limiter_.reset();
        ws_target_ = WheelSpeeds{};
        actuators_.stop_all();
    }

    void set_state(const Twist& t) {
        t_cmd_in_    = t;
        t_cmd_final_ = t;
        limiter_.set_state(t);
        ws_target_ = actuators_.inverse(t);
        actuators_.align(ws_target_);
    }

    void align_to_measured() { actuators_.align(actuators_.measure(ws_target_)); }

    void set_effort_limit_all(float limit) { actuators_.set_effort_limit_all(limit); }
```

### 2.6 接缝契约（`ActuatorSet`）—— 第 6~8 个动作

`chassis_loop/docs/DESIGN.md` §5.2 的接缝从 **5 个动作**变成 **8 个**：

```
① inverse(Twist) → WheelSpeeds      ② apply(WheelSpeeds, dt)      ③ measure(WheelSpeeds) → WheelSpeeds
④ forward(WheelSpeeds) → Twist      ⑤ effort(i) → int16_t         ⑥ stop_all()
⑦ align(WheelSpeeds)                ⑧ set_effort_limit_all(float)
```

**后果**（要说清）：任何库外的执行器组实现（将来 FOC / Swerve）都**必须**实现这三个动作，否则 `ChassisLoop` 编不过
—— 这是有意的：**急停能力是接缝的一部分，不是可选装饰**。测试里的假执行器组（`StubSet`）已同步实现。

---

## 3. 怎么跑

```bash
# 现状提醒：测试已交卷、源码未写 ⇒ **现在编译红是预期状态**（不是你的错）
cmake -S . -B build && cmake --build build -j          # 会报 "no member named set_effort_limit" 之类
ctest --test-dir build --output-on-failure             # 写完后应 9/9 全绿

# 严格档（本项目验收惯例：消毒器 + 收窄告警）—— 本批测试已在参考实现下跑过，零告警
cmake -S . -B bs -DCMAKE_BUILD_TYPE=Debug \
  -DCMAKE_CXX_FLAGS="-fsanitize=address,undefined -fno-omit-frame-pointer -Wconversion -Wshadow -pedantic"
cmake --build bs -j && ctest --test-dir bs

# 文档与本地 CI
python3 scripts/check_docs.py
python3 scripts/ci_local.py
```

---

## 4. 验收判据（逐条机器可判）

| # | 判据 | 对应测试 |
|---|---|---|
| 1 | **默认行为逐位不变**：`cap = 0` 时输出与旧实现一致；既有锚点全绿 | `test_wheel` 既有的 5 组 + `test_chassis_loop` 既有的 11 组 |
| 2 | **`|effort| <= cap` 恒成立**，且回调收到的值 == `effort()` | `test_effort_limit` |
| 3 | **非有限值一律拒**（NaN / Inf）：`set_effort_limit` / `set_state` 返回 `false` 且值不变 | `test_effort_limit` 6.5 · `test_planner_state_injection` 7.3 |
| 4 | **`set_state` 不动点**：注入 x 后命令与实测都是 x ⇒ `effort ≡ 0` | `test_planner_state_injection` 7.2 |
| 5 | **`stop_all()` 只写活跃轮**：4 轮底盘 id 0..3 各一次 0，**id 4 / 5 一次都不出现** | `test_stop_all_touches_only_active_wheels` |
| 6 | **`stop()` 下拍不滑回来**：调用后立刻写 0、`cmd()` / `wheel_target` / `effort` 全 0；再 tick 仍是 0 | `test_loop_stop_is_sticky_and_keeps_odom` |
| 7 | **`stop()` 不碰里程计**：位姿与实测通道照旧积分 | 同上 ④ |
| 8 | **三层同拍注入**：`set_state` 之后 `cmd()` 立刻是 0、轮目标 0、规划器无残余 | `test_loop_set_state_cuts_all_three_layers` · `test_loop_set_state_also_injects_wheel_planners` |
| 9 | **刹车是力度受限的**：同样场景 cap 200 ⇒ −200；不设 cap ⇒ −4000 | `test_brake_composition_is_force_limited` |
| 10 | **接缝动作真的被调用**（模板参数不是装饰品） | `test_seam_new_actions_really_called`（`StubSet` 计数） |
| 11 | **下游锚点不变**：KND 侧 `knd_sim` 的 md5 必须仍是 `9ab64f43200d263c8386490ae7d70c09` | 下游 `~/Develop/Workspace/KND_Trial/libs/VERSIONS.md` 里那三条（库外能编 / 数值不变 / 上板自检） |

---

## 5. 判别力（AI 已实测：11 条"改坏"全部被红抓住）

方法：在 `/tmp` 的隔离副本上按本单实现 → 全绿 → 逐条**故意改坏** → 看测试是否红（改完即还原）。

| 改坏 | 后果 | 抓到它的测试 |
|---|---|---|
| 删掉力度夹钳 | 输出不再受限 | `test_effort_limit` 6.2 · `test_brake...` |
| `cap = 0` 也照夹（**改了默认行为**） | 旧锚点全变 | **既有**的 `test_wheel` 5.2 / 5.4 |
| `set_effort_limit` 去掉脏数据闸 | `cap = NaN` 静默退化成"不限幅" | `test_effort_limit` 6.5 |
| `Wheel::set_state` 去掉脏数据闸 | NaN 污染规划器且无人知道 | `test_planner_state_injection` 7.3 |
| `ChassisLoop::stop` 不清限幅器 | 下一拍 `cmd()` 滑回去 | `test_loop_stop_is_sticky...` ③ |
| `ChassisLoop::stop` 不逐轮停 | 硬件层没被写 0 | 同上 ① + 接缝计数 |
| `stop_all` 按 6 个槽扇出 | 去碰 id 4 / 5 | `test_stop_all_touches_only_active_wheels` |
| `set_state` 不注限幅器 | 目标从旧值慢爬 | `test_loop_set_state_cuts...` |
| `set_state` 不注规划器（只注目标） | **重新加速** | `test_loop_set_state_also_injects...` |
| `WheelSet::align` 空实现 | 注入无效 | 同上 + `test_align_injects_planner_state_not_target` |
| `set_effort_limit_all` 不扇出 | 急刹无限力度 | `test_brake_composition_is_force_limited` |

---

## 6. 明确不做（划界）

1. **不改 `third_party/ctlkit`**（就地改 = 违 §6.3）。上游要改的只有两条（记 P39）：`PID::integral()` live getter、
   `set_integral` 的脏数据闸 —— 现在都**够不着**（`Wheel` 没透出积分），等真实用例。
2. **不做 `rate_up_ / rate_down_`**（需求单 P1-3）：减速的物理约束是**力 / 电流**，不是速率；"注入 + 夹钳"已覆盖现场需求；
   且改它要动 ctlkit，还会踩 `Ramp(0) = 冻结` 的 0 语义。
3. **不做 `Wheel::brake()` / `hold()` 动词**（理由见 §2.3）。
4. **不做真正的力矩环**：本板无电流采样，"限力度"的本体是**占空比夹钳** —— 这句话必须写进组件文档，
   免得下游把它当电流环用。
5. **应用层不再直写 PWM**：库经 `SetEffortFn` 写；**硬件级断路（Coast / 关桥）留在 bsp**。
6. **积分读写 API 本批不做**：保持力不需要（目标 0 + 不调 `stop()` 就是保持），
   而应用层够不着就必须配扇出 —— 扇出的真实用例已被 `align_to_measured()` / `stop()` 覆盖（不为没设计出来的东西留接口）。

---

## 7. 落地后要更新的文档（同一次改动内完成，规矩见 `README.md` §6 第 ⑥ 条）

- [`TODO.md`](TODO.md)：P37 / P38 改 ✅ 已办（带日期）；P22 补记（"停"那半已定案）。
- ⬜ 新建 `actuator/wheel/docs/DESIGN.md`（B 事实）：停 / 制动 / 保持的行为契约 + 力度口径（= P40），
  并在 [`README.md`](README.md) 的"事实归属表"里登记（否则 R6 判孤儿）。
- `chassis_loop/docs/DESIGN.md` §5.2：接缝 5 个动作 → **8 个动作**；`IMPL.md` 的公开口表补 4 行。
- ⬜ `actuator/wheel/docs/IMPL.md`（可选）：代码地图（本组件目前只有一份 log）。
- `docs/INTEGRATION.md`：补一段"急停 / 制动怎么接"（含"应用层不要直写 PWM"）。
