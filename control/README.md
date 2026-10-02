# 轻量纯计算编排

`<control/controller_core.hpp>` 提供 `lunokhod::ControllerCore<Solver>`，持有调用方注入的 Solver，关联 Request、Feedback、Result，并将 step(request, feedback, dt) 转发给 solve。

该头文件只依赖标准库，不引入具体车型、轮控、限制器或里程计。与所选模型 Solver 一起链接 `lunokhod::core` 即可。

当前实现不是完整 V2 控制内核，不处理硬件、线程、定时器、请求整形、可信度判断或故障响应。完整可选装配另见[chassis_loop](../chassis_loop/README.md)。
