---
class: work
generated: false
accepted: false          # 上游还没改；改完（或被拒）由用户改成 true 并移进 trash/
---

# 上游建议：lunokhod（来源：knd_trial 下游试验场，2026-09-19）

> 写作规矩：**每一条都对应 knd_trial 里真实踩到的一次摩擦，附证据**。
> 没有证据的没写；文末单列"没有建议的部分"，以免读的人以为我在凑数。

## 1. `wheel::Wheel` / `WheelSet` 应暴露增益在线改参（`set_gains` / `gains`）

**证据**：台架（`bringup/wheel_bench`）要在上位机滑杆上**在线调** Kp/Ki。`Wheel` 不暴露 ⇒ 台架
只能**自己再写一份 PID**（`bringup` 里的 kp/ki 路径）。代价是真实发生过的：

- 同一套控制律存在**两份实现**，两边会悄悄分叉。本项目最后是把台架增益按 `CPR/2π` 换算到
  app 域才对上（`Kp 99.3 / Ki 149`，见 `~/Develop/Workspace/KND_Trial/` 的 `bsp_calib.hpp`）；
- 台架调好的行为**不代表**生产路径的行为 —— 这正是"台架上好好的、上车不对"这类疑虑的来源。

**建议**：`Wheel` 暴露

```cpp
void set_gains(float kp, float ki, float kd);   // 直接转发给内部 ctl::PID::set_gains
Gains gains() const;
```

`WheelSet` 上再给一个 `set_gains_all(...)`。**不需要新逻辑**，只是把已有的内部能力透出来。

**影响**：下游不必再复制控制律；台架与生产走同一条代码路径。

## 2. `ChassisLoop` 应暴露里程计的 reset / pose 注入

**证据**：本 session 做"手推车身时里程计航向不可信"的修复时，需要在动作结束后把 IMU 的航向零点
与里程计对齐。`odometry::Odometry::reset(Pose)` **存在**，但 `ChassisLoop` 没有往外透 ⇒ 我只能
**反向**用 `foucault::Estimator::reset(Quatf::from_euler(roll, pitch, yaw_odo))` 把 IMU 对齐到里程计。
能工作，但：① 语义是反的；② 会连带重置姿态（roll/pitch）。

**建议**：`ChassisLoop` 暴露

```cpp
void reset_odometry(const Pose& p = {});   // 或 set_pose()
Pose odometry_pose() const;                // 与 pose() 同义即可，名字对齐
```

**影响**：下游做"外部定位回灌"（视觉 / 磁力计 / 人工纠偏）时这是**必需**能力，现在只能绕。

## 3. 4 轮底盘不要实例化 6 个 `Wheel`（或至少把 id 契约写清）

**证据**：`WheelSet<MecanumDrive>` 是 `std::array<wheel::Wheel, 6>`；`MeasureSpeedFn` 回调拿到的
`wheel_id` 可以到 5 ⇒ 我的 `bsp` 里不得不写兜底：

```cpp
if (wheel_id >= knd::k_wheel_n) return 0.0f;    // 4 元数组，被 5 号轮调用就完了
```

**建议**（任选其一）：

- 把轮数变成模板参数（`WheelSet<Drive, N>`）或让 `Drive` 暴露 `kWheelCount`；
- 短期不改也行，但请在 `MeasureSpeedFn` 的注释里写明：**id 范围 = `0..N-1`，N 由 Drive 决定，
  可能大于你的物理轮数**。

**影响**：少一次越界风险，少一轮"为什么给我 5 号轮"的排查。

## 4. 单位契约写进头文件（counts/s ↔ rad/s ↔ m/s）

**证据**：本 session 里我**两次**把遥测通道的单位读错（`wheel_speed()` 是 rad/s，通道又 ×1000 变成
mrad/s），白花一轮分析；同一份代码里 `k_v_max`、轮目标、回调里的 `counts_per_s` 三种口径并存。

**建议**：公开 API 的参数/返回值旁直接标单位（`speed_rad_s`、`target_counts_per_s`…），
或在库文档里补一节"单位总表"（上游仓内建议新增，本仓没有这份文件）。

**影响**：纯下游对账成本，但会重复发生。

## 5. `MeasureSpeedFn` 的调用契约要显式（dt 恒 > 0？能否提前 return？）

**证据**：我第一版 `measure_speed` 把"计数基准的推进"放在 `dt <= 0` 的提前返回**之前** ⇒
`dt == 0` 的那一拍把计数吃掉、下一拍增量翻倍 ⇒ 轮速出现"**正好 1× / 2× / 3×**"的台阶
（用户报"一卡一卡"，见 `~/Develop/Workspace/KND_Trial/` 的 `FLASH_LOG.md` 同日条目）。库传的 dt 没问题，
**但接口没有写"回调必须满足什么不变量"**。

**建议**：在 `MeasureSpeedFn` 的注释里写死契约：

- `dt` 恒 `> 0`（调用方保证），且**每拍每个轮都会调用一次**；
- 若回调提前 return，**不得**推进任何"上次计数"基准；
- 回调里不要做阻塞操作（它在控制环里）。

**影响**：这类错误的现场表现是"偶发尖峰"，排查代价很高。

## 没有建议的部分（明确列出来）

- **运动学**（`MecanumDrive` 的 X 型辊子假设）：本仓实测三条判据（前进 / 俯视逆时针 / 向左平移）
  在 ±600 与 ±1200 counts/s 两轮里全对 ⇒ **没有问题**。
- **规划器与 PID 的 Config 形状**：`ctl::SmoothPlanner` + `ctl::PID` 的参数够用，本 session 的调参
  （rate 6000、ki 0.6、t90 0.60 s、超调 +2.5%、静差 0）全部在配置层完成 ⇒ **不需要新接口**。
- **`ctl::SmoothPlanner` 取代手搓斜坡**：效果有实测支撑（t50 从 0.20 s → 0.02 s）⇒ 保持现状。

---

## 上游回执（lunokhod 侧，2026-09-19）

**已逐条核实**（读代码 + 真跑探针），结论记在 lunokhod 的 `docs/TODO.md`
「2026-09-19 新增（下游试验场 knd_trial 的反馈）」一节。摘要：

| 反馈 | 判断 | 记入 |
|---|---|---|
| ① `Wheel` 暴露在线改增益 | **成立**（`ctl::PID::set_gains` 早就在，只是没透出来） | **P34** 🔴 高 |
| ② `ChassisLoop` 暴露里程计 reset / pose 注入 | **成立，且已在册**（= **P22** 那条"清零入口全够不着"）；本反馈是它的第一个真实用例 | 补记进 P22 |
| ③ 回调 id 可到 5 | **前提不成立** —— 实测 4 轮底盘只调 `id 0..3`（100 拍正好 400 次），那段兜底是死代码。结构上"备了 6 个槽"是真，但那是契约容量（D10），**暂不改** | 有效内核并入 **P35** |
| ④ 单位契约 | **成立**（补注释 + 补单位总表可以）；**但"改参数名带单位"不采纳** —— 撞 `AGENTS.md` §3 | **P36** 🟡 中低 |
| ⑤ 回调不变量要写死 | **成立**（最高性价比：零代码改动，挡的是排查代价最高的偶发台阶） | **P35** 🟡 中 |

**一句话**：五条里四条有效，一条前提不成立；两条（①②）价值最高。**不急改** ——
lunokhod 仍在冻结期，这些进 TODO 排队（`P34` / `P35` / `P36` + `P22` 补记）。

> 另：本文两处跨仓引用按 lunokhod 的文档规矩改成了裸路径（`docs/README.md`：跨仓的东西写裸路径或裸名字），
> 否则 lunokhod 的文档门禁 R5 会判"引用了本仓不存在的文件"。文义未动。
