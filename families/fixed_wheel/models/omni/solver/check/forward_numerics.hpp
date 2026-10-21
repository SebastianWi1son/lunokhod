#pragma once

#include <families/fixed_wheel/shared/feedback.hpp>
#include <families/fixed_wheel/models/omni/solver/check/angle_numerics.hpp>
#include <families/fixed_wheel/models/omni/solver/contracts/report/forward.hpp>

namespace lunokhod::fixed_wheel::omni::check {

template<std::size_t N>
inline ForwardNumericsStatus check_forward_numerics(
    const Geometry& geometry, const FixedWheelFeedback<N>& feedback) {
    if (!wheel_angles_resolved<N>(geometry)) {
        return ForwardNumericsStatus::wheel_angle_resolution_lost;
    }
    const float denominator = static_cast<float>(N) * geometry.center_radius_;
    if (!std::isfinite(denominator)) {
        return ForwardNumericsStatus::angular_denominator_non_finite;
    }
    if (denominator <= 0.0f) { return ForwardNumericsStatus::angular_denominator_non_positive; }

    float sx = 0.0f, sy = 0.0f, sw = 0.0f;
    for (std::size_t wheel = 0; wheel < N; ++wheel) {
        const float angle = (wheel * kinematics::k2PI) / N + geometry.angle_offset_;
        const float speed = geometry.wheel_radius_ * feedback.wheel_[wheel].velocity_;
        if (!std::isfinite(speed)) { return ForwardNumericsStatus::linear_speed_non_finite; }
        if (feedback.wheel_[wheel].velocity_ != 0.0f && speed == 0.0f) {
            return ForwardNumericsStatus::linear_speed_underflow;
        }
        sx += -sinf(angle) * speed;
        sy += cosf(angle) * speed;
        sw += speed;
        if (!std::isfinite(sx) || !std::isfinite(sy) || !std::isfinite(sw)) {
            return ForwardNumericsStatus::accumulation_non_finite;
        }
    }
    return ForwardNumericsStatus::valid;
}

} // namespace lunokhod::fixed_wheel::omni::check
