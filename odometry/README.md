# odometry

odometry 将调用方提供的车体 Twist 积分为二维 Pose，不读取编码器，不依赖车型算法，也不判断测量可信度。

公共头文件为 `<odometry/odometry.hpp>`，namespace 为 `lunokhod::odometry`，通过 `lunokhod::core` 使用。必要的数据依赖来自全库 contracts。

SampleSink 仍保留当前逐拍时间、指令、轮速、车体速度和位姿记录形状，不负责缓存或文件 I/O。本次没有将其改为未来 MotionObservation 协议。

积分顺序、连续航向和记录条件见[里程计契约](../docs/public/components/odometry.md)。独立验证可在根工程构建后运行 `ctest --test-dir build -L odometry --output-on-failure`；金标在 tests/odometry，生成器在该目录的 tools/，分析工具在仓库 tools/odometry。
