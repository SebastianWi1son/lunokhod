#pragma once

#include <families/fixed_wheel/models/omni/kinematics/kinematics.hpp>
#include <families/fixed_wheel/shared/wheel_speeds.hpp>
#include <families/fixed_wheel/models/omni/solver/contracts/result.hpp>
#include <families/fixed_wheel/models/omni/solver/check/forward.hpp>
#include <families/fixed_wheel/models/omni/solver/check/forward_numerics.hpp>

namespace lunokhod::fixed_wheel::omni::solve {

// Geometry, cached status and kinematics must describe the same configuration.
template<std::size_t N>
inline ForwardResult<N> solve_forward(const FixedWheelFeedback<N>& feedback,
                                      const Geometry& geometry,
                                      GeometryStatus geometry_status,
                                      const omni::Kinematics<N>& kinematics) {
    ForwardResult<N> result;
    result.feedback_report_ = check::check_feedback(feedback);
    for (auto state : result.feedback_report_->wheel_) {
        if (state != WheelFeedbackStatus::finite_measurement) { return result; }
    }
    result.geometry_status_ = geometry_status;
    if (geometry_status != GeometryStatus::valid) { return result; }
    result.numerics_status_ = check::check_forward_numerics(geometry, feedback);
    if (*result.numerics_status_ != ForwardNumericsStatus::valid) { return result; }
    const WheelSpeeds measured = fixed_wheel::feedback::copy_wheel_speeds(feedback);
    const Twist observed = kinematics.forward_kinematics(measured);
    result.output_status_ = check::check_forward_output(observed);
    if (*result.output_status_ != ForwardOutputStatus::valid) { return result; }
    result.twist_ = observed;
    return result;
}

} // namespace lunokhod::fixed_wheel::omni::solve
