---
class: fact
generated: false
---
# lunokhod 全局代理规则

## 先加载什么

1. 本文件；
2. `docs/shared/README.md` 与 `docs/shared/GAPS.md`；
3. `docs/user/README.md`（了解用户目标，不替用户做方向决定）；
4. `CONTRIBUTING.md`（长期分支工作流）；
5. 与任务直接相关的 `docs/public/` 和组件级 `AGENTS.md`。

## 不可越过的边界

- `common/`、`families/`、`interfaces/`、`chassis_loop/`、`command/`、`actuator/`、`odometry/` 与 `examples/` 是用户源码；`inc/`、`src/` 等历史源码目录也默认只读，除非用户明确授权。
- AI 可以写测试、文档、脚本、CMake 和 CI；测试期望值必须来自真值、性质或独立复算，不得由被测对象生成。
- 库只交事实，不替调用方决定可信度、故障响应或安全策略；依赖保持单向，公共类型分别来自全库 `common/`、家族 `shared/` 或模型 `contracts/`，数据契约不依赖检查或算法实现。
- NaN、Inf、越界等脏数据不得静默洗成合法值；发现文档与代码不一致，记录为开放缺口或在当前任务修正。

## 与用户协作的节奏

- 以用户能够理解的小模块为单位稳步推进；每个改动单元仅覆盖一个清晰职责，不一次铺开完整架构。
- 用户指令要求修改源码时直接写入，不必先展示草稿；写入后按文件说明新建或修改及要点，由用户审阅。用户只要求草稿、方案或评估时不写源码。
- 文件路径以仓库相对路径作为展示标签，例如 `families/axle_steered/models/ackermann/kinematics/contracts/inverse_output.hpp`；可点击文件链接的目标仍使用绝对路径。
- 源码写入只覆盖用户指令明确涉及的范围；代码注释使用英文。

## 工程与交付

- C++17；警告视为错误。改动后按任务范围构建和测试，推送前运行 `scripts/ci_local.py`。
- 任何覆盖、删除或移动前先确认可由 Git 回退；任何 Git 操作前先看 `git status`。
- commit、push 和用户方向由用户主导；AI 不自行提交。
- 用户授权按完整小模块提交时，以一个已确认职责为提交单位，审阅并测试通过后及时 commit，不等待整个 Solver 完成；不扩大源码修改范围，push 和 merge 仍需分别授权。
- 长期分支规则以 `CONTRIBUTING.md` 为准：在 `feature/<主版本>.x/*` 或 `fix/<主版本>.x/*` 完成并测试，再合入对应 `develop/<主版本>.x`；候选版本整批验收后才晋级 `main`。接手时核对实际基线与合并目标，不直接在稳定线或集成线施工；合并和发布须有用户授权。

## 文档生命周期

- `docs/public/` 是产品和后续开发者入口；`docs/shared/` 是 Agent 维护事实与开放缺口；`docs/user/` 是用户心智模型；`docs/agent/` 是当前任务耗材，默认不进 Git。
- 新建文档前先说明它与现有文件的变更频率为何不同；任务材料完成后删除或移入 dated legacy。
- `GAPS.md` 不等于授权；只有用户指令才授权执行。push 前按 diff 做受影响公共文档的语义审阅。
