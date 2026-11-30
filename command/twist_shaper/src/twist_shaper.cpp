#include <command/twist_shaper/twist_shaper.hpp>

#include <cmath>

namespace lunokhod::twist_shaper {

namespace {

// Change in units of one full step along that axis. NaN changes, frozen axes (a zero limit,
// as in ctlkit Ramp) and free axes (an infinite limit) take no part in the vector norm.
float normalised(float delta, float step) {
    if (std::isnan(delta) || step == 0.0f || std::isinf(step)) { return 0.0f; }
    return delta / step;
}

// A component heads towards zero when it is non-zero and the request lies on the zero side.
bool towards_zero(float prev, float cmd) {
    return (prev > 0.0f && cmd < prev) || (prev < 0.0f && cmd > prev);
}

bool crossed_zero(float prev, float out) {
    return (prev > 0.0f && out < 0.0f) || (prev < 0.0f && out > 0.0f);
}

// Largest change allowed over time; time left after a split may round to zero.
float step_over(float rate, float time) {
    return time > 0.0f ? rate * time : 0.0f;
}

// One translation move under fixed steps. used_ is the share of the time budget the move takes:
// 1 when the limit is hit, less when the request is reached early.
struct Move {
    float x_;
    float y_;
    float used_;
};

Move move_translation(float px, float py, float cx, float cy, float step_x, float step_y) {
    float ux = normalised(cx - px, step_x);
    float uy = normalised(cy - py, step_y);

    // An infinite request keeps only its direction, the limit of the finite case.
    const bool infinite = std::isinf(ux) || std::isinf(uy);
    if (infinite) {
        ux = std::isinf(ux) ? std::copysign(1.0f, ux) : 0.0f;
        uy = std::isinf(uy) ? std::copysign(1.0f, uy) : 0.0f;
    }
    // Double keeps the norm finite for any float pair.
    const double norm = std::hypot(static_cast<double>(ux), static_cast<double>(uy));
    // With one limited moving axis, test its bounds exactly as a scalar Ramp does.
    auto outside = [](float cmd, float prev, float step) {
        return cmd > prev + step || cmd < prev - step;
    };
    bool over = infinite || norm > 1.0;
    if (!infinite && uy == 0.0f) { over = outside(cx, px, step_x); }
    else if (!infinite && ux == 0.0f) { over = outside(cy, py, step_y); }

    // Per axis: NaN passes through, a frozen axis holds, otherwise move along the scaled change.
    // x / |x| is exact, so a single moving axis matches a scalar Ramp bit for bit.
    auto axis = [&](float cmd, float prev, float step, float u) {
        if (std::isnan(cmd - prev)) { return cmd; }
        if (step == 0.0f) { return prev; }
        if (!over) { return cmd; }
        if (std::isinf(step)) {
            // A free axis keeps pace with the limited one, so the direction is kept; an
            // infinite request sets the direction alone, and a free axis follows it only there.
            if (infinite) { return std::isinf(cmd - prev) ? cmd : prev; }
            return prev + static_cast<float>(static_cast<double>(cmd - prev) / norm);
        }
        return prev + static_cast<float>(static_cast<double>(u) / norm) * step;
    };
    const float used = over ? 1.0f : static_cast<float>(norm < 1.0 ? norm : 1.0);
    return {axis(cx, px, step_x, ux), axis(cy, py, step_y, uy), used};
}

}  // namespace


TwistShaper::TwistShaper(float acc_vx, float acc_vy, float acc_wz, float filter_tf)
        : TwistShaper({acc_vx, acc_vy, acc_wz}, {acc_vx, acc_vy, acc_wz}, filter_tf) {}

TwistShaper::TwistShaper(RateLimits acc, RateLimits dec, float filter_tf)
        : acc_(acc), dec_(dec), wz_acc_ramp_(acc.wz_), wz_dec_ramp_(dec.wz_),
          vx_filter_(filter_tf), vy_filter_(filter_tf), wz_filter_(filter_tf),
          // Only an exact zero disables the filter; other values are used as given.
          filtered_(filter_tf != 0.0f) {}



ShapeResult TwistShaper::shape(const Twist& t_cmd, float dt) {       // time decoupling, need dt injected
    if (dt <= 0.0f) {       // against invalid dt injected
        set_state(t_cmd);
        return {t_cmd, false, false, false};
    }
    ShapeResult r;
    limit_translation(t_cmd, dt, r);
    r.out_.wz_ = limit_wz(t_cmd.wz_, dt);
    // NaN never compares equal, so it would otherwise always read as limited.
    r.is_wz_lim_ = !std::isnan(t_cmd.wz_) && r.out_.wz_ != t_cmd.wz_;
    if (filtered_) {
        r.out_.vx_ = vx_filter_.calc(r.out_.vx_, dt);
        r.out_.vy_ = vy_filter_.calc(r.out_.vy_, dt);
        r.out_.wz_ = wz_filter_.calc(r.out_.wz_, dt);
    }
    return r;
}

void TwistShaper::limit_translation(const Twist& t_cmd, float dt, ShapeResult& r) {
    const float cx = t_cmd.vx_;
    const float cy = t_cmd.vy_;
    float x = vx_prev_;
    float y = vy_prev_;
    float budget = dt;
    Move m{x, y, 0.0f};
    // Each axis crosses zero at most once along the straight change, so three moves suffice.
    for (int segment = 0; segment < 3; ++segment) {
        const bool dec_x = towards_zero(x, cx);
        const bool dec_y = towards_zero(y, cy);
        m = move_translation(x, y, cx, cy, step_over(dec_x ? dec_.vx_ : acc_.vx_, budget),
                             step_over(dec_y ? dec_.vy_ : acc_.vy_, budget));
        // Split only where an axis passes zero and its limit changes there; equal limits keep the
        // symmetric result bit for bit.
        const bool split_x = dec_x && dec_.vx_ != acc_.vx_ && crossed_zero(x, m.x_);
        const bool split_y = dec_y && dec_.vy_ != acc_.vy_ && crossed_zero(y, m.y_);
        if (segment == 2 || (!split_x && !split_y)) { break; }
        // Share of this move done when the first splitting axis reaches zero; the move is linear in time.
        const float share_x = split_x ? x / (x - m.x_) : 1.0f;
        const float share_y = split_y ? y / (y - m.y_) : 1.0f;
        const float share = share_x < share_y ? share_x : share_y;
        x = split_x && share_x == share ? 0.0f : x + share * (m.x_ - x);
        y = split_y && share_y == share ? 0.0f : y + share * (m.y_ - y);
        budget -= share * m.used_ * budget;
    }
    r.out_.vx_ = m.x_;
    r.out_.vy_ = m.y_;
    r.is_vx_lim_ = !std::isnan(cx) && r.out_.vx_ != cx;
    r.is_vy_lim_ = !std::isnan(cy) && r.out_.vy_ != cy;
    vx_prev_ = r.out_.vx_;
    vy_prev_ = r.out_.vy_;
}

float TwistShaper::limit_wz(float cmd, float dt) {
    float w = wz_prev_;
    float budget = dt;
    float out = w;
    for (int segment = 0; segment < 2; ++segment) {
        if (!(budget > 0.0f)) { out = w; break; }   // time left after a split rounded to zero
        const bool dec = towards_zero(w, cmd);
        ctl::signal::ramp::Ramp& ramp = dec ? wz_dec_ramp_ : wz_acc_ramp_;
        ramp.set_state(w);
        out = ramp.calc(cmd, budget);
        const bool split = dec && dec_.wz_ != acc_.wz_ && crossed_zero(w, out);
        if (segment == 1 || !split) { break; }
        // A move that reached the request early took only part of the budget.
        const float step = ramp.get_max_rate() * budget;
        const float used = out == cmd ? std::fabs(cmd - w) / step : 1.0f;
        const float share = w / (w - out);
        budget -= share * used * budget;
        w = 0.0f;
    }
    wz_prev_ = out;
    return out;
}

void TwistShaper::reset() {
    vx_prev_ = 0.0f;
    vy_prev_ = 0.0f;
    wz_prev_ = 0.0f;
    vx_filter_.reset();
    vy_filter_.reset();
    wz_filter_.reset();
}

void TwistShaper::set_state(const Twist& state) {
    vx_prev_ = state.vx_;
    vy_prev_ = state.vy_;
    wz_prev_ = state.wz_;
    vx_filter_.set_state(state.vx_);
    vy_filter_.set_state(state.vy_);
    wz_filter_.set_state(state.wz_);
}



TwistShaper::Smoother::Smoother(float filter_tf) : first_(filter_tf), second_(filter_tf) {}

float TwistShaper::Smoother::calc(float value, float dt) {
    return second_.calc(first_.calc(value, dt), dt);
}

void TwistShaper::Smoother::reset() {
    first_.reset();
    second_.reset();
}

void TwistShaper::Smoother::set_state(float value) {
    first_.set_state(value);
    second_.set_state(value);
}

}  // namespace lunokhod::twist_shaper
