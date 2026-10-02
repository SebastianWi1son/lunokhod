#pragma once

#include <cmath>

#include "diff/report/request_status.hpp"
#include <request.hpp>

namespace lunokhod::diff::check {


inline RequestStatus check_request(const TwistRequest& request) {
    const Twist& t = request.twist_;
    // is_input_finite
    if (!std::isfinite(t.vx_)
        || !std::isfinite(t.vy_)
        || !std::isfinite(t.wz_)) {
        return RequestStatus::non_finite;
    }
    // Do not silently discard lateral motion.
    if (t.vy_ != 0.0f) { return RequestStatus::lateral_motion; }

    return RequestStatus::compatible;
}







}
