---
class: fact
generated: false
---
# odometry 组件规则

- `Odometry::update()` 的时间顺序、连续航向和输出样本字段是同一契约；修改任一字段时检查整条 `SampleSink` 链。
- 组件只积分调用方提供的车体速度，不读取编码器、不做传感器可信度判定，也不负责文件 I/O。
- 行为变更必须同步 `odometry/README.md` 与 `docs/public/components/odometry.md`，并保留独立测试和金标复现。
