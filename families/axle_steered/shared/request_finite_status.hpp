#pragma once

namespace lunokhod::axle_steered {


enum class RequestFiniteStatus {
    finite,
    speed_non_finite,
    curvature_non_finite,
};


}