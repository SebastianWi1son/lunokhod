#pragma once

#include <cmath>

#include <families/axle_steered/shared/request.hpp>
#include <families/axle_steered/shared/request_finite_status.hpp>

namespace lunokhod::axle_steered::check {

inline RequestFiniteStatus check_request_finite(
    const CurvatureRequest& request) {
    if (!std::isfinite(request.speed_)) {
        return RequestFiniteStatus::speed_non_finite;
    }
    if (!std::isfinite(request.curvature_)) {
        return RequestFiniteStatus::curvature_non_finite;
    }
    return RequestFiniteStatus::finite;
}

} // namespace lunokhod::axle_steered::check
