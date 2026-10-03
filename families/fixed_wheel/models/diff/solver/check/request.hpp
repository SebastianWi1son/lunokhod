#pragma once

#include <common/twist_request.hpp>

#include <families/fixed_wheel/models/diff/solver/contracts/report/request_status.hpp>
#include <common/check_twist_finite.hpp>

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

} // namespace lunokhod::fixed_wheel::diff::check
