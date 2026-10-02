# wheel

单轮控制接收速度目标，经规划与 PID 计算后，通过回调读取实测转速并写出 effort。

公共头文件为 `<actuator/wheel/wheel.hpp>`，namespace 为 `lunokhod::wheel`。启用 `LUNOKHOD_BUILD_WHEEL` 后链接 `lunokhod::wheel`，target 传递 vendored ctlkit 的必要头文件和编译依赖，不引入模型 Solver 或里程计。

平台提供：

```cpp
float measure_speed(uint8_t motor_id, float dt);
void set_effort(uint8_t motor_id, int16_t effort);
```

Wheel::update(dt) 每拍调用测量与输出回调；effort 量程由 PID 配置定义。现有接口和数值行为未在目录整理中改变。

接入见[集成指南](../../docs/public/INTEGRATION.md)。根工程开发构建后，独立验证使用 `ctest --test-dir build -L wheel --output-on-failure`。
