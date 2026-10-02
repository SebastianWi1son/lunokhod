#pragma once

#include <cmath>

#include "mecanum/report/request_status.hpp"
#include <request.hpp>

namespace lunokhod::mecanum::check {


inline RequestStatus check_request(const TwistRequest& request) {
    const Twist& t = request.twist_;
    if (!std::isfinite(t.vx_)
        || !std::isfinite(t.vy_)
        || !std::isfinite(t.wz_)) {
        return RequestStatus::non_finite;
    }
    return RequestStatus::compatible;
}


}
