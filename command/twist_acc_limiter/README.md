# twist_acc_limiter

在车体 Twist 空间分别限制 vx、vy、wz 的每秒变化量，可选在限速之后做两级一阶低通平滑，返回整形后的指令及各通道限幅事实，不替调用方决定响应策略。

公共头文件为 `<command/twist_acc_limiter/twist_acc_limiter.hpp>`，namespace 为 `lunokhod::twist_acc_limiter`。启用 `LUNOKHOD_BUILD_TWIST_ACC_LIMITER` 后链接 `lunokhod::twist_acc_limiter`，消费 core 中的必要契约及外部 ctlkit 的 `ctlkit::ramp` 与 `ctlkit::lpf`，不连带 PID、规划器或速度轴控制器。

- 限速直接使用 `ctl::signal::ramp::Ramp`，与迁移前的内联实现逐位一致；`is_*_lim_` 只描述限速是否改变了该分量，不描述平滑。
- 构造参数 `filter_tf` 默认 0，表示不平滑，行为与迁移前相同。非零时三个分量共用同一时间常数，在限速输出后串联两级 `ctl::signal::lpf::LPF`；平滑不会超过限速允许的变化率，但会带来约两个时间常数的滞后。只有精确的 0 表示关闭，其他值按原样使用，不做配置检查。
- limit 持有每个分量的限速与滤波状态；reset 将全部状态清零，set_state 将全部状态置为给定 Twist，下一拍从该值连续起步，不产生跳变。
- dt ≤ 0 时仍直通指令并同步全部状态，不报告限幅；NaN 指令按原样传出。逐拍输入检查尚未引入。

接入见[集成指南](../../docs/public/INTEGRATION.md)。根工程开发构建后，独立验证使用 `ctest --test-dir build -L limiter --output-on-failure`。
