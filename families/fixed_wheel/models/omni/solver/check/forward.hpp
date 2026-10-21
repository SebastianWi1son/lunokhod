#pragma once

#include <common/types.hpp>
#include <common/check_vel_axis_feedback.hpp>
#include <common/check_twist_finite.hpp>
#include <families/fixed_wheel/shared/feedback.hpp>
#include <families/fixed_wheel/models/omni/solver/contracts/report/forward.hpp>

namespace lunokhod::fixed_wheel::omni::check {

template<std::size_t N>
inline FeedbackReport<N> check_feedback(const FixedWheelFeedback<N>& feedback) {
    FeedbackReport<N> report;
    for (std::size_t wheel = 0; wheel < N; ++wheel) {
        report.wheel_[wheel] = lunokhod::check::check_vel_axis_feedback(feedback.wheel_[wheel]);
    }
    return report;
}

inline ForwardOutputStatus check_forward_output(const Twist& twist) {
    return lunokhod::check::check_twist_finite(twist);
}

} // namespace lunokhod::fixed_wheel::omni::check
