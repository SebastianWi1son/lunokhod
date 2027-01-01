## 1. 输入调用统一，形式多态

- 使用静态多态
  ```cpp
  struct SwerveSolver {
      using Request  = Twist;
      using Feedback = SwerveFeedback;
      using Result   = SwerveSolveResult;
  
      Result solve(const Request&, const Feedback&, float dt);
  };
  
  struct AckermannSolver {
      using Request  = AckermannRequest;  // speed + curvature
      using Feedback = AckermannFeedback;
      using Result   = AckermannSolveResult;
  
      Result solve(const Request&, const Feedback&, float dt);
  };
  
  template<class Solver>
  class ControllerCore {
  public:
      using Request  = typename Solver::Request;
      using Feedback = typename Solver::Feedback;
      using Result   = typename Solver::Result;
  
      explicit ControllerCore(Solver solver);
  
      Result step(const Request& cmd,
                  const Feedback& feedback,
                  float dt);
  
  private:
      Solver solver_;
  };
  ```

## 2. GAP： "可达性判断" (v1.0没有, 2.0必须要)

### 2.1 两类问题需要上报

- 输入无效: NaN, Inf
- 输入合法，但机械不可达



## 3. 架构boostup(两个输入，注入到一个solver)

- 上层输入cmd (多态)
- 本拍执行器反馈(车体内部状态status)



## 4. Ackermann边界问题

- bicycle和ackermann很像，可以尝试统一成一个类
- 但ackerman存在两种前轮: 一个转向轮控制两个轮子，或者左右轮各自有转向轮(联动转向和独立转向)



## 5. 模型家族分类与求解边界

划分模型家族的依据是"数学模型和运动约束相同" == "求解原理相同" -->solver相似

> 模型家族组织具有共同原理的求解器
> 具体 solver 根据明确的机械结构与约束，接收请求和反馈，输出求解结果及报告
> 同一家族允许共享请求类型，但不强求反馈和结果完全相同。



## 6. 针对无效的轮数输入--static assert

使用静态断言static_assert在编译期判断模板参数N

```cpp
static_assert(N > 0, "Wheel count must be positive");
```



## 7. solver内部使用"类型别名"声明

```cpp
// solver_swerve.hpp
class SwerveSolver {
public:
    using Request = TwistRequest;
    using Feedback = SwerveFeedback<N>;
    using Result = SwerveSolveResult<N>;
};
```

```cpp
// controller_core.hpp
template<class Solver>  // 1.
class ControllerCore {
public:
    using Request = typename Solver::Request;
    using Feedback = typename Solver::Feedback;
    using Result = typename Solver::Result;
private:
    Solver solver_;
};
```



## 8. solver传入不用引用&

```cpp
explicit ControllerCore(Solver solver): solver_(std::move(solver)) {}
```

- std::move(s)不影响s
- Solver solver = std::move(s);影响s
- solver_(std::move(s))等价于上行 --> 不使用引用避免对作用域外变量造成影响



## 9. 当前各部门职责

- feedback
- solver: 组织成一次有明确输入、结果和错误语义的求解
- drive: 运动学计算内核



## 10. check_request

```cpp
inline DiffRequestStatus check_diff_request(const TwistRequest& request) {
    const Twist& t = request.twist_;
    // is_input_finite
    if (!std::isfinite(t.vx_)
        || !std::isfinite(t.vy_)
        || !std::isfinite(t.wz_)) {
        return DiffRequestStatus::non_finite;
    }
    // Do not silently discard lateral motion.
    if (t.vy_ != 0.0f) { return DiffRequestStatus::lateral_motion; }

    return DiffRequestStatus::compatible;
}
```

- NaN
- 运动学约束兼容性



## 11. 使用optional做静态分配

> 可能有也可能没有，不需要动态分配
> 要说清楚"有"和"没有"的含义

```cpp
struct DiffForwardResult {
    // Absent means that this check was not performed.
    std::optional<DiffFeedbackReport> feedback_report_;
    std::optional<DiffGeometryStatus> geometry_status_;
    std::optional<DiffForwardOutputStatus> output_status_;
    // Present only after successful forward solving and output validation.
    // Body motion inferred from wheel measurements under the model.
    // This is not guaranteed ground-truth motion.
    // Reference point: the midpoint of the wheel axle.
    std::optional<Twist> twist_;
};
```

赋值和取值(取值的前提是有值， 否则要做has_value判断)
```cpp
result.output_status_ = check_inverse_output_diff(ws);
if (*result.output_status_ != DiffInverseOutputStatus::valid) { return result; }
```

有问题后面的就不赋值，不赋值就没有，没有就要求必须要处理，不能跑

```cpp
    InverseResult result;
    result.request_status_ = check_request(request);
    if (*result.request_status_ != RequestStatus::compatible) { return result; }

    result.geometry_status_ = check_geometry(geometry);
    if (*result.geometry_status_ != GeometryStatus::valid) { return result; }

    result.numerics_status_ = check_inverse_numerics(geometry);
    if (*result.numerics_status_ != InverseNumericsStatus::valid) { return result; }

    const kinematics::MecanumKinematic kinematic(geometry.half_wheelbase_,
                                                 geometry.half_track_width_,
                                                 geometry.wheel_radius_);
    const WheelSpeeds ws = kinematic.inverse_kinematics(request.twist_);

    result.output_status_ = check_inverse_output(ws);
    if (*result.output_status_ != InverseOutputStatus::valid) { return result; }

    result.wheel_speeds_ = ws;
    return result;

```



## 12. check

### 12.1 check_request {

- NaN, Inf
- 运动学约束可达性

### 12.2 check_geometry {

- NaN, Inf
- positive

### 12.3 check_inverse_numeric {

- diameter - NaN, Inf
- linear coefficient - NaN, Inf, Positive
- angular coefficient - same

### 12.4 check_inverse_output {

- count expected
- left/right finite
- both non finite



## 13. 层级

1. 所有车型共用: ackerman, swerve, fixed wheel: 
2. 同类车型共用: fixed wheel: feedback_fixed_wheel.hpp
3. 车型独有: diff



## 14. request.hpp准备好所有类型

```cpp
// Requested body-frame motion at the reference point defined by the model.
// Linear velocity: m/s. Angular velocity: rad/s.
// +x points forward, +y points left, and +wz is counterclockwise.
struct TwistRequest {
    Twist twist_;
};

// Native request for the current front-steered vehicle model.
// Reference point: the midpoint of the rear axle.
// Curvature retains the steering intent even when speed is zero.
struct CurvatureRequest {
    float speed_;           // m/s
    float curvature_;       // 1/m; positive for left steering
};
```



## 15. solver架构

Request -> check -> kinematics_inverse -> check -> ws & report
Feedback -> check -> kinematics_forward -> check -> twist & report



## 16. fixed_wheel收敛

### 16.1 VelAxisFeedbackStatus(跨家族)

diff和mecanum重复内容

````cpp
enum class WheelFeedbackStatus {
    not_checked,
    missing_measurement,
    non_finite,
    finite_measurement,
};
````

修改后:

```cpp
#pragma once

namespace lunokhod {

// Numerical classification, not a sensor reliability judgment.
enum class VelAxisFeedbackStatus {
    not_checked,
    missing_measurement,
    non_finite,
    finite_measurement,
};

} // namespace lunokhod
```

```cpp
#pragma once

#include <cmath>

#include "feedback/axis_feedback.hpp"
#include "report/vel_axis_feedback_status.hpp"

namespace lunokhod::kinematics::check {

inline VelAxisFeedbackStatus check_vel_axis_feedback(
    const VelAxisFeedback& feedback) {
    if (!feedback.has_meas_) {
        return VelAxisFeedbackStatus::missing_measurement;
    }
    if (!std::isfinite(feedback.velocity_)) {
        return VelAxisFeedbackStatus::non_finite;
    }
    return VelAxisFeedbackStatus::finite_measurement;
}

} // namespace lunokhod::kinematics::check
```

消费:

```cpp
#pragma once

#include "report/vel_axis_feedback_status.hpp"

namespace lunokhod::mecanum {

using WheelFeedbackStatus = VelAxisFeedbackStatus;

struct FeedbackReport {
    // Same wheel order as FixedWheelFeedback<4>.
    WheelFeedbackStatus front_left_ = WheelFeedbackStatus::not_checked;
    WheelFeedbackStatus front_right_ = WheelFeedbackStatus::not_checked;
    WheelFeedbackStatus rear_left_ = WheelFeedbackStatus::not_checked;
    WheelFeedbackStatus rear_right_ = WheelFeedbackStatus::not_checked;
};

} // namespace lunokhod::mecanum
```

```cpp
#pragma once

#include "feedback/feedback_fixed_wheel.hpp"
#include "mecanum/report/feedback.hpp"
#include "check/vel_axis_feedback.hpp"

namespace lunokhod::mecanum::check {

inline FeedbackReport check_feedback(const FixedWheelFeedback<4>& feedback) {
    return {
        kinematics::check::check_vel_axis_feedback(feedback.wheel_[0]),
        kinematics::check::check_vel_axis_feedback(feedback.wheel_[1]),
        kinematics::check::check_vel_axis_feedback(feedback.wheel_[2]),
        kinematics::check::check_vel_axis_feedback(feedback.wheel_[3]),
    };
}

} // namespace lunokhod::mecanum::check
```

### 16.2 twist check(跨家族)

各家族正解都向统一的车体运动描述 `Twist` 收敛，但车辆构型仍由各自的反馈表达。
Fixed wheel 消去了“运行中变化的构型输入”，而不是让 `Twist` 承担了更多含义。

### 16.3 正逆解执行链路化，共同消费一个对象，避免各自创造对象

### 16.4 geometry是配置，不是实时更新的状态

```cpp
mecanum::Solver solver{geometry};  // B：在这里检查并保存几何状态

// 后续反复调用：
solver.solve(request1, feedback1, dt);
solver.solve(request2, feedback2, dt);
```



## 17. Lunokhod项目定位更新

Lunokhod 将转变为一个统一的库，内部提供可选、可组合的工具，而不只是多个独立库的壳目录。



## 18. Ackermann运动约束

- 前轮控制曲率，后轮控制速率
- 但前后轮控制并不独立
- 后轮差速必须按前轮对应的曲率进行分配

- 零速不等于零转角
- 同一曲率倒车，驱动轮速，车体角速度反向
- 同一转向轴不等于两个前轮转角相同

### 18.1 普通汽车转向

- 从直行到逐渐转弯
- 两个前轮都朝同侧，内侧轮转的更多
- 不进入90度旋转状态

> `check_steering_domain` 检查有没有要求当前模型不支持的极端转向；它不检查实车舵机的最大角度。



## 19. Contract

| 模型      | 轮端需要描述什么      | 主要数学特点                   |
| --------- | --------------------- | ------------------------------ |
| Diff      | 两轮速度              | 固定构型；二维运动映射         |
| Mecanum   | 四轮速度              | 固定构型；三维运动、冗余轮速   |
| Ackermann | 前轮角度 + 后轮速度   | 构型与运动必须相容             |
| Swerve    | 各模块角度 + 驱动速度 | 独立可变构型、等价解与冗余约束 |



所有模型共同遵循：

- 两条分支独立；请求失败不阻止反馈求解。
- 不拿请求值冒充测量值。
- 失败保留报告，不交付合法零值作为替代答案。
- 未到达的阶段报告为空。
- 不决定测量可信度、故障处理或硬件执行。



## 20. CRTP是一个继承转发层



## 21. 误区: fixed_wheel并非绝对可逆

> fixed_wheel 不保证任意轮速都能严格往返；
> 限定在模型允许的运动和轮速集合中，当前这些映射可以往返恢复
> 转向家族还必须考虑转向构型，以及等价表示等额外信息
>
> eg: diff: 二元对二元, mecanum: 三元对四元
>
> mecanum并不保证可逆，所以要求约束(前左 + 前右 = 后左 + 后右)

这也就是2.0最初设计中需要明确的: 逆解输入需要在什么定义域下有效



## 22. 单刚体运动事实 & 车辆构型

> twist是顺势的最本质表达，但不是"车辆状态"的完整表达
>
> eg: ackerman停车时候预打方向盘
