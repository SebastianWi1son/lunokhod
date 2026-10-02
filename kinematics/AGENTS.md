---
class: fact
generated: false
---
# kinematics 组件规则

- 组件只做 `Twist` 与 `WheelSpeeds` 的无状态正逆映射；不要把限速、执行器或故障判定塞进这里。
- `OmniKinematic<N>` 的 `N` 必须保持编译期约束（3～6），并与 `WheelSpeeds` 容量一致；修改时保留非法轮数编译失败测试。
- 轮序、几何参数和单位是公共契约，改动必须同步 `kinematics/README.md` 与 `docs/public/components/kinematics.md`。
