#pragma once

#include <cmath>

#include <families/axle_steered/models/ackermann/contracts/inverse_output.hpp>
#include <families/axle_steered/models/ackermann/contracts/report/inverse_output_status.hpp>

namespace lunokhod::axle_steered::ackermann::check {

// Reports the first non-finite field in declaration order.
inline InverseOutputStatus check_inverse_output(
    const InverseOutput& output) {
    if (!std::isfinite(output.steer_fl_)) {
        return InverseOutputStatus::steer_fl_non_finite;
    }
    if (!std::isfinite(output.steer_fr_)) {
        return InverseOutputStatus::steer_fr_non_finite;
    }
    if (!std::isfinite(output.drive_rl_)) {
        return InverseOutputStatus::drive_rl_non_finite;
    }
    if (!std::isfinite(output.drive_rr_)) {
        return InverseOutputStatus::drive_rr_non_finite;
    }
    return InverseOutputStatus::finite;
}

} // namespace lunokhod::axle_steered::ackermann::check