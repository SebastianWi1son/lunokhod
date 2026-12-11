# field_frame

> 状态：已实现并通过库内测试；在 KND 仿真中接入遥控层验证过，尚未实车验证。

把手动操作的平移指令从场地坐标换算到车体坐标，让操作手站定时"推右就是往右"，不随车头朝向改变。这是纯数学旋转，只消费调用方给出的航向角，不读取 IMU，不保存零点，不决定航向不可信时的回退策略。

## 坐标约定

- 场地坐标与车体坐标都使用 +x 向前、+y 向左、逆时针为正，与 `TwistRequest` 一致。场地坐标的"前"由调用方的零点决定，通常是操作手正对场地的方向。
- `heading` 是车体 +x 相对场地 +x 的角度，单位 rad，逆时针为正；调用方负责 `heading = 当前偏航 − 零点`，不要求先归一化到 (−π, π]。
- 换算为 body = R(−heading) · field：

  ```text
  vx_b =  cos(h)·vx_f + sin(h)·vy_f
  vy_b = −sin(h)·vx_f + cos(h)·vy_f
  wz_b =  wz_f
  ```

## 文件与契约

公共头文件 `<command/field_frame/field_frame.hpp>`，namespace `lunokhod::field_frame`，header-only，随 `lunokhod::core` 提供，不新增构建开关或目标。

`field_frame_types.hpp` 只保存数据，不包含检查或旋转实现：

| 名称 | 内容 |
|---|---|
| `enum class HeadingStatus` | `valid`、`non_finite` |
| `struct ToBodyResult` | `TwistFiniteStatus field_status_`：场地请求的有限性，按 vx、vy、wz 顺序报告第一个非有限分量 |
| | `HeadingStatus heading_status_`：航向角的有限性 |
| | `std::optional<TwistFiniteStatus> output_status_`：仅两项输入均有效时存在，报告旋转结果的有限性 |
| | `std::optional<Twist> body_`：仅输出也有效时存在 |

`field_frame.hpp` 包含上述数据头与 `common/check_twist_finite.hpp`，提供：

```cpp
ToBodyResult to_body(const Twist& field, float heading);
```

- 两项输入检查总是都执行，一项失败不掩盖另一项。
- 有限输入也可能旋转溢出（例如两个分量都接近 `FLT_MAX` 时转 45°），因此输出单独检查；溢出时 `body_` 缺省，不截断成合法值。
- 输入非法时不输出零速或原始请求；是否切回车体坐标、停车或保持上一拍由调用方决定。

## 暂不包含

以下各自作为后续小模块，由用户逐项决定：

- 零点保存与重新定零（含拒绝定零的条件）；
- 航向延迟补偿与拍内拖偏修正；
- 与 `twist_shaper` 的先后顺序；
- 车体坐标与场地坐标的切换。

## 验证

`tests/command/field_frame/test_field_frame.cpp` 的期望值来自旋转矩阵的手算值或旋转性质（模长不变、2π 周期、逆旋转还原、角度可加），不由被测实现生成。开发构建后运行：

```bash
ctest --test-dir build -L field_frame --output-on-failure
```
