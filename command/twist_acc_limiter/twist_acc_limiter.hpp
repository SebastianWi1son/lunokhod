#pragma once

#include <common/types.hpp>  // Twist

#include <signal/lpf/core/lpf.hpp>
#include <signal/ramp/core/ramp.hpp>

namespace lunokhod::twist_acc_limiter {


// Twist acc limiter Result
struct LimitResult {
    // 默认成员初始化器（2026-09-17 补）：任何 `LimitResult x;` 都是**确定值**，
    // 不会因"忘了初始化"读到垃圾（铁律 §2.5 不静默吞错）。
    Twist out_{};                                  // limited (and optionally smoothed) output
    bool is_vx_lim_ = false;                       // the rate limit changed this component
    bool is_vy_lim_ = false;
    bool is_wz_lim_ = false;
};

class TwistAccLimiter {
public:
    // filter_tf == 0 disables smoothing; one time constant keeps the filter linear across components.
    TwistAccLimiter(float acc_vx, float acc_vy, float acc_wz, float filter_tf = 0.0f);
    LimitResult limit(const Twist& t_cmd, float dt);
    void reset();                       // restart every stage from zero
    void set_state(const Twist& state); // continue every stage from state without a jump

private:
    // One Twist component: rate limit, then optional two-stage smoothing.
    struct Channel {
        Channel(float acc, float filter_tf);
        float shape(float cmd, float dt, bool filtered, bool& is_lim);
        void reset();
        void set_state(float value);

        ctl::signal::ramp::Ramp ramp_;
        ctl::signal::lpf::LPF first_;
        ctl::signal::lpf::LPF second_;
    };

    Channel vx_;
    Channel vy_;
    Channel wz_;
    bool filtered_;
};

}  // namespace lunokhod::twist_acc_limiter
