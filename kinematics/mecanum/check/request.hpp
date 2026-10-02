#pragma once

#include <request.hpp>

#include "mecanum/report/request_status.hpp"
#include "check/twist_finite.hpp"

namespace lunokhod::mecanum::check {

inline RequestStatus check_request(const TwistRequest& request) {
    const Twist& t = request.twist_;
    if (kinematics::check::check_twist_finite(t) != TwistFiniteStatus::valid) {
        return RequestStatus::non_finite;
    }
    return RequestStatus::compatible;
}

} // namespace lunokhod::mecanum::check
