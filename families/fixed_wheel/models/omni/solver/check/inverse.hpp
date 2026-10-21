#pragma once

#include <cmath>
#include <common/twist_request.hpp>
#include <common/check_twist_finite.hpp>
#include <families/fixed_wheel/models/omni/solver/contracts/report/inverse.hpp>

namespace lunokhod::fixed_wheel::omni::check {

inline RequestStatus check_request(const TwistRequest& request) {
    return lunokhod::check::check_twist_finite(request.twist_) == TwistFiniteStatus::valid
        ? RequestStatus::compatible : RequestStatus::non_finite;
}

template<std::size_t N>
inline InverseOutputReport check_inverse_output(const WheelSpeeds& speeds) {
    static_assert(N >= 3 && N <= 6, "Omni wheel count must be in [3, 6]");
    if (speeds.count_ != N) { return {InverseOutputStatus::unexpected_wheel_count, {}}; }
    for (std::size_t wheel = 0; wheel < N; ++wheel) {
        if (!std::isfinite(speeds.values_[wheel])) {
            return {InverseOutputStatus::wheel_non_finite, wheel};
        }
    }
    return {};
}

} // namespace lunokhod::fixed_wheel::omni::check
