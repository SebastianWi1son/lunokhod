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

// Translation (vx, vy) is rate limited as one vector: each tick its change stays inside the
// ellipse with semi-axes acc_vx·dt and acc_vy·dt, keeping the requested direction. Equal limits
// therefore bound the magnitude of the acceleration vector. wz is rate limited on its own.
class TwistAccLimiter {
public:
    // filter_tf == 0 disables smoothing; one time constant keeps the filter linear across components.
    TwistAccLimiter(float acc_vx, float acc_vy, float acc_wz, float filter_tf = 0.0f);
    LimitResult limit(const Twist& t_cmd, float dt);
    void reset();                       // restart every stage from zero
    void set_state(const Twist& state); // continue every stage from state without a jump

private:
    // Two-stage smoothing of one component after the rate limit.
    struct Smoother {
        explicit Smoother(float filter_tf);
        float calc(float value, float dt);
        void reset();
        void set_state(float value);

        ctl::signal::lpf::LPF first_;
        ctl::signal::lpf::LPF second_;
    };

    void limit_translation(const Twist& t_cmd, float dt, LimitResult& r);

    float acc_vx_;
    float acc_vy_;
    float vx_prev_ = 0.0f;              // translation rate-limit state
    float vy_prev_ = 0.0f;
    ctl::signal::ramp::Ramp wz_ramp_;
    Smoother vx_filter_;
    Smoother vy_filter_;
    Smoother wz_filter_;
    bool filtered_;
};

}  // namespace lunokhod::twist_acc_limiter
