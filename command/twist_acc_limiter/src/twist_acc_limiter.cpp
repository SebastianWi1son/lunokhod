#include <command/twist_acc_limiter/twist_acc_limiter.hpp>

#include <cmath>

namespace lunokhod::twist_acc_limiter {


TwistAccLimiter::TwistAccLimiter(float acc_vx, float acc_vy, float acc_wz, float filter_tf)
        : vx_(acc_vx, filter_tf), vy_(acc_vy, filter_tf), wz_(acc_wz, filter_tf),
          // Only an exact zero disables the filter; other values are used as given.
          filtered_(filter_tf != 0.0f) {}



LimitResult TwistAccLimiter::limit(const Twist& t_cmd, float dt) {       // time decoupling, need dt injected
    if (dt <= 0.0f) {       // against invalid dt injected
        set_state(t_cmd);
        return {t_cmd, false, false, false};
    }
    LimitResult r;
    r.out_.vx_ = vx_.shape(t_cmd.vx_, dt, filtered_, r.is_vx_lim_);
    r.out_.vy_ = vy_.shape(t_cmd.vy_, dt, filtered_, r.is_vy_lim_);
    r.out_.wz_ = wz_.shape(t_cmd.wz_, dt, filtered_, r.is_wz_lim_);
    return r;
}

void TwistAccLimiter::reset() {
    vx_.reset();
    vy_.reset();
    wz_.reset();
}

void TwistAccLimiter::set_state(const Twist& state) {
    vx_.set_state(state.vx_);
    vy_.set_state(state.vy_);
    wz_.set_state(state.wz_);
}



TwistAccLimiter::Channel::Channel(float acc, float filter_tf)
        : ramp_(acc), first_(filter_tf), second_(filter_tf) {}

float TwistAccLimiter::Channel::shape(float cmd, float dt, bool filtered, bool& is_lim) {
    const float limited = ramp_.calc(cmd, dt);
    // NaN never compares equal, so it would otherwise always read as limited.
    is_lim = !std::isnan(cmd) && limited != cmd;
    if (!filtered) { return limited; }
    return second_.calc(first_.calc(limited, dt), dt);
}

void TwistAccLimiter::Channel::reset() {
    ramp_.reset();
    first_.reset();
    second_.reset();
}

void TwistAccLimiter::Channel::set_state(float value) {
    ramp_.set_state(value);
    first_.set_state(value);
    second_.set_state(value);
}

}  // namespace lunokhod::twist_acc_limiter
