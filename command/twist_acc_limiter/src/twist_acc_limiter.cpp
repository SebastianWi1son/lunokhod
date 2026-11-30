#include <command/twist_acc_limiter/twist_acc_limiter.hpp>

#include <cmath>

namespace lunokhod::twist_acc_limiter {

namespace {

// Change in units of one full step along that axis. NaN changes and frozen axes
// (a zero limit, as in ctlkit Ramp) take no part in the vector norm.
float normalised(float delta, float step) {
    if (std::isnan(delta) || step == 0.0f) { return 0.0f; }
    return delta / step;
}

}  // namespace


TwistAccLimiter::TwistAccLimiter(float acc_vx, float acc_vy, float acc_wz, float filter_tf)
        : acc_vx_(acc_vx), acc_vy_(acc_vy), wz_ramp_(acc_wz),
          vx_filter_(filter_tf), vy_filter_(filter_tf), wz_filter_(filter_tf),
          // Only an exact zero disables the filter; other values are used as given.
          filtered_(filter_tf != 0.0f) {}



LimitResult TwistAccLimiter::limit(const Twist& t_cmd, float dt) {       // time decoupling, need dt injected
    if (dt <= 0.0f) {       // against invalid dt injected
        set_state(t_cmd);
        return {t_cmd, false, false, false};
    }
    LimitResult r;
    limit_translation(t_cmd, dt, r);
    r.out_.wz_ = wz_ramp_.calc(t_cmd.wz_, dt);
    // NaN never compares equal, so it would otherwise always read as limited.
    r.is_wz_lim_ = !std::isnan(t_cmd.wz_) && r.out_.wz_ != t_cmd.wz_;
    if (filtered_) {
        r.out_.vx_ = vx_filter_.calc(r.out_.vx_, dt);
        r.out_.vy_ = vy_filter_.calc(r.out_.vy_, dt);
        r.out_.wz_ = wz_filter_.calc(r.out_.wz_, dt);
    }
    return r;
}

void TwistAccLimiter::limit_translation(const Twist& t_cmd, float dt, LimitResult& r) {
    const float step_x = acc_vx_ * dt;
    const float step_y = acc_vy_ * dt;
    float ux = normalised(t_cmd.vx_ - vx_prev_, step_x);
    float uy = normalised(t_cmd.vy_ - vy_prev_, step_y);

    // An infinite request keeps only its direction, the limit of the finite case.
    const bool infinite = std::isinf(ux) || std::isinf(uy);
    if (infinite) {
        ux = std::isinf(ux) ? std::copysign(1.0f, ux) : 0.0f;
        uy = std::isinf(uy) ? std::copysign(1.0f, uy) : 0.0f;
    }
    // Double keeps the norm finite for any float pair.
    const double norm = std::hypot(static_cast<double>(ux), static_cast<double>(uy));
    // With one moving axis, test its bounds exactly as a scalar Ramp does.
    auto outside = [](float cmd, float prev, float step) {
        return cmd > prev + step || cmd < prev - step;
    };
    bool over = infinite || norm > 1.0;
    if (!infinite && uy == 0.0f) { over = outside(t_cmd.vx_, vx_prev_, step_x); }
    else if (!infinite && ux == 0.0f) { over = outside(t_cmd.vy_, vy_prev_, step_y); }

    // Per axis: NaN passes through, a frozen axis holds, otherwise move along the scaled change.
    // x / |x| is exact, so a single moving axis matches a scalar Ramp bit for bit.
    auto axis = [&](float cmd, float prev, float step, float u) {
        if (std::isnan(cmd - prev)) { return cmd; }
        if (step == 0.0f) { return prev; }
        if (!over) { return cmd; }
        return prev + static_cast<float>(static_cast<double>(u) / norm) * step;
    };
    r.out_.vx_ = axis(t_cmd.vx_, vx_prev_, step_x, ux);
    r.out_.vy_ = axis(t_cmd.vy_, vy_prev_, step_y, uy);
    r.is_vx_lim_ = !std::isnan(t_cmd.vx_) && r.out_.vx_ != t_cmd.vx_;
    r.is_vy_lim_ = !std::isnan(t_cmd.vy_) && r.out_.vy_ != t_cmd.vy_;
    vx_prev_ = r.out_.vx_;
    vy_prev_ = r.out_.vy_;
}

void TwistAccLimiter::reset() {
    vx_prev_ = 0.0f;
    vy_prev_ = 0.0f;
    wz_ramp_.reset();
    vx_filter_.reset();
    vy_filter_.reset();
    wz_filter_.reset();
}

void TwistAccLimiter::set_state(const Twist& state) {
    vx_prev_ = state.vx_;
    vy_prev_ = state.vy_;
    wz_ramp_.set_state(state.wz_);
    vx_filter_.set_state(state.vx_);
    vy_filter_.set_state(state.vy_);
    wz_filter_.set_state(state.wz_);
}



TwistAccLimiter::Smoother::Smoother(float filter_tf) : first_(filter_tf), second_(filter_tf) {}

float TwistAccLimiter::Smoother::calc(float value, float dt) {
    return second_.calc(first_.calc(value, dt), dt);
}

void TwistAccLimiter::Smoother::reset() {
    first_.reset();
    second_.reset();
}

void TwistAccLimiter::Smoother::set_state(float value) {
    first_.set_state(value);
    second_.set_state(value);
}

}  // namespace lunokhod::twist_acc_limiter
