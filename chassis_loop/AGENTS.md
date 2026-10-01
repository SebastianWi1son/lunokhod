---
class: fact
generated: false
---
# chassis_loop 组件规则

- `tick()` 的顺序是限幅 → 逆解 → apply → measure → 正解 → 里程计；不要在装配层偷偷改变算法语义。
- `ActuatorSet` 的五个接缝（`inverse`、`apply`、`measure`、`forward`、`effort`）必须保持可替换；跨库传递优先使用公共标量/契约。
- 装配层只报告最近一拍事实，不替应用决定安全策略或故障响应；接口变更同步 `chassis_loop/README.md` 与公共契约文档。
