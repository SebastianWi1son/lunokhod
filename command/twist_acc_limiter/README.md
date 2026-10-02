# twist_acc_limiter

在车体 Twist 空间分别限制 vx、vy、wz 的每秒变化量，返回整形后的指令及各通道限幅事实，不替调用方决定响应策略。

公共头文件为 `<command/twist_acc_limiter/twist_acc_limiter.hpp>`，namespace 为 `lunokhod::twist_acc_limiter`。启用 `LUNOKHOD_BUILD_TWIST_ACC_LIMITER` 后链接 `lunokhod::twist_acc_limiter`，只消费 core 中的必要契约，不连带编译 wheel。

limit 持有上一拍状态，reset 清空状态。本次未更改公式、dt 行为或 Ramp 实现；尚未统一的 Ramp 见[开放缺口](../../docs/shared/GAPS.md)。

接入见[集成指南](../../docs/public/INTEGRATION.md)。根工程开发构建后，独立验证使用 `ctest --test-dir build -L limiter --output-on-failure`。
