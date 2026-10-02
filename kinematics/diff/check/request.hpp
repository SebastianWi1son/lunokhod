#pragma once

#include <request.hpp>

#include "diff/report/request_status.hpp"
#include "check/twist_finite.hpp"

namespace lunokhod::diff::check {

inline RequestStatus check_request(const TwistRequest& request) {
    const Twist& t = request.twist_;
    if (kinematics::check::check_twist_finite(t) != TwistFiniteStatus::valid) {
        return RequestStatus::non_finite;
    }

    // Do not silently discard lateral motion.
    if (t.vy_ != 0.0f) {
        return RequestStatus::lateral_motion;
    }
    return RequestStatus::compatible;
}

} // namespace lunokhod::diff::check
