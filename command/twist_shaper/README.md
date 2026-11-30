# twist_shaper

V2 由 `twist_acc_limiter` 改名而来，不提供别名：目录与头文件 `command/twist_shaper/twist_shaper.hpp`、namespace `lunokhod::twist_shaper`、类型 `TwistShaper` 与 `ShapeResult`、方法 `shape()`、开关 `LUNOKHOD_BUILD_TWIST_SHAPER`、目标 `lunokhod::twist_shaper`。旧开关被设置时配置明确失败。chassis_loop 同步改为 `shape_result()` 与 `set_shaper_state()`。

在车体 Twist 空间限制指令的每秒变化量：平移 (vx, vy) 作为一个矢量限速并保持方向，wz 单独限速，加速与减速可分别设限；可选在限速之后做两级一阶低通平滑，返回整形后的指令及各通道限幅事实，不替调用方决定响应策略。

公共头文件为 `<command/twist_shaper/twist_shaper.hpp>`，namespace 为 `lunokhod::twist_shaper`。启用 `LUNOKHOD_BUILD_TWIST_SHAPER` 后链接 `lunokhod::twist_shaper`，消费 core 中的必要契约及外部 ctlkit 的 `ctlkit::ramp` 与 `ctlkit::lpf`，不连带 PID、规划器或速度轴控制器。

- 平移每拍的变化量 (Δvx, Δvy) 限制在半轴为 `acc_vx·dt`、`acc_vy·dt` 的椭圆内，超出时沿请求方向等比缩短；两者相等时即限制加速度矢量的模长。这是 V2 的行为变更：此前 vx、vy 各自独立限速，斜向指令的合成加速度最多可达单轴的 √2 倍，且过渡中方向偏转。只有一个平移分量在变化时（例如差速车 vy 恒为 0），结果与原标量斜坡逐位一致。
- 加速与减速分开限速。`TwistShaper(acc, dec, filter_tf)` 以两个 `RateLimits {vx_, vy_, wz_}` 分别给出离开零速和驶向零速时的限值；原四参数构造等价于 `dec` 与 `acc` 相同，结果与此前的对称限速逐位一致。
  - 分量非零且请求位于其零速一侧（回零、减小或换向）时用 `dec`，其余情况用 `acc`。
  - 一拍内越过零速时先按 `dec` 减到零，剩余时间再按 `acc` 起步，换向不会在零点多停一拍。平移仍沿请求方向等比推进，某轴先过零时在该点切换限值，因此一拍最多分三段；只有该轴 `acc` 与 `dec` 不同时才分段。
  - 限值为 `+inf` 表示该阶段不限速，例如 `dec` 取 `+inf` 时松手一拍回零。平移中若只有一个分量不限速，它与受限分量同比例推进以保持方向，不会单独跳到请求值。
  - 限值为 0 冻结该阶段：`dec` 为 0 时无法回零，`acc` 为 0 时换向停在零点。
  - `chassis_loop` 的 `ChassisLoopConfig` 尚未暴露减速限值，仍为对称限速。
- 平移中某分量当前阶段限值为 0 时该分量冻结（同 ctlkit Ramp），不参与模长计算；NaN 分量按原样传出且不放开另一分量的限制；无穷大请求只保留方向，沿该方向走满一步。
- wz 的每一段直接使用 `ctl::signal::ramp::Ramp`（加速、减速各一个，共享同一状态），对称时与迁移前的内联实现逐位一致。`is_*_lim_` 只描述限速是否改变了该分量，不描述平滑；负的限值不做配置检查，结果无意义。
- 构造参数 `filter_tf` 默认 0，表示不平滑，行为与迁移前相同。非零时三个分量共用同一时间常数，在限速输出后串联两级 `ctl::signal::lpf::LPF`；平滑不会超过限速允许的变化率，但会带来约两个时间常数的滞后。只有精确的 0 表示关闭，其他值按原样使用，不做配置检查。
- limit 持有每个分量的限速与滤波状态；reset 将全部状态清零，set_state 将全部状态置为给定 Twist，下一拍从该值连续起步，不产生跳变。
- dt ≤ 0 时仍直通指令并同步全部状态，不报告限幅；NaN 指令按原样传出。逐拍输入检查尚未引入。

接入见[集成指南](../../docs/public/INTEGRATION.md)。根工程开发构建后，独立验证使用 `ctest --test-dir build -L twist_shaper --output-on-failure`。
