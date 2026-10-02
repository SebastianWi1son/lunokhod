#pragma once

#include <cmath>

#include "request_status_diff.hpp"
#include "request.hpp"

namespace lunokhod::detail {


inline DiffRequestStatus check_request_diff(const TwistRequest& request) {
    const Twist& t = request.twist_;
    // is_input_finite
    if (!std::isfinite(t.vx_)
        || !std::isfinite(t.vy_)
        || !std::isfinite(t.wz_)) {
        return DiffRequestStatus::non_finite;
    }
    // Do not silently discard lateral motion.
    if (t.vy_ != 0.0f) { return DiffRequestStatus::lateral_motion; }

    return DiffRequestStatus::compatible;
}







}