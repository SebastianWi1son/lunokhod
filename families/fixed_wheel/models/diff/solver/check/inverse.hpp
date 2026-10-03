#pragma once

#include <common/twist_request.hpp>
#include <families/fixed_wheel/models/diff/solver/contracts/report/inverse.hpp>
#include <common/check_twist_finite.hpp>
#include <cmath>
#include <common/types.hpp>

namespace lunokhod::fixed_wheel::diff::check {

inline RequestStatus check_request(const TwistRequest& request) {
    const Twist& t = request.twist_;
    if (lunokhod::check::check_twist_finite(t) != TwistFiniteStatus::valid) {
        return RequestStatus::non_finite;
    }

    // Do not silently discard lateral motion.
    if (t.vy_ != 0.0f) {
        return RequestStatus::lateral_motion;
    }
    return RequestStatus::compatible;
}

inline InverseOutputStatus check_inverse_output(const WheelSpeeds& ws) {
    if (ws.count_ != 2) { return InverseOutputStatus::unexpected_wheel_count; }
    const bool left_finite = std::isfinite(ws.values_[0]);
    const bool right_finite = std::isfinite(ws.values_[1]);

    if (!left_finite && !right_finite) { return InverseOutputStatus::both_non_finite; }
    if (!left_finite) { return InverseOutputStatus::left_non_finite; }
    if (!right_finite) { return InverseOutputStatus::right_non_finite; }
    return InverseOutputStatus::valid;
}

} // namespace lunokhod::fixed_wheel::diff::check
