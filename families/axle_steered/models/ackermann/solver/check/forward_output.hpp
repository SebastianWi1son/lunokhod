#pragma once

#include <cmath>
#include <common/check_twist_finite.hpp>
#include <families/axle_steered/models/ackermann/kinematics/contracts/forward_output.hpp>
#include <families/axle_steered/models/ackermann/solver/contracts/report/forward_output_status.hpp>

namespace lunokhod::axle_steered::ackermann::check {

inline ForwardOutputStatus check_forward_output(const ForwardOutput& output) {
    switch (lunokhod::check::check_twist_finite(output.twist_)) {
        case TwistFiniteStatus::vx_non_finite: return ForwardOutputStatus::vx_non_finite;
        case TwistFiniteStatus::vy_non_finite: return ForwardOutputStatus::vy_non_finite;
        case TwistFiniteStatus::wz_non_finite: return ForwardOutputStatus::wz_non_finite;
        case TwistFiniteStatus::valid: break;
    }
    if (!std::isfinite(output.steer_fl_)) { return ForwardOutputStatus::steer_fl_non_finite; }
    if (!std::isfinite(output.steer_fr_)) { return ForwardOutputStatus::steer_fr_non_finite; }
    return ForwardOutputStatus::finite;
}

} // namespace lunokhod::axle_steered::ackermann::check
