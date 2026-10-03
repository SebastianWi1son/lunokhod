#pragma once

#include <common/twist_request.hpp>

#include <families/fixed_wheel/models/mecanum/solver/contracts/report/request_status.hpp>
#include <common/check_twist_finite.hpp>

namespace lunokhod::fixed_wheel::mecanum::check {

inline RequestStatus check_request(const TwistRequest& request) {
    const Twist& t = request.twist_;
    if (lunokhod::check::check_twist_finite(t) != TwistFiniteStatus::valid) {
        return RequestStatus::non_finite;
    }
    return RequestStatus::compatible;
}

} // namespace lunokhod::fixed_wheel::mecanum::check
