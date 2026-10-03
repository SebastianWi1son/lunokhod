#pragma once
#include <cstdint>

namespace lunokhod::fixed_wheel::mecanum {


enum class ForwardNumericsStatus {
    valid,
    half_spacing_sum_non_finite,
    angular_denominator_non_finite,
    angular_denominator_non_positive,
};


}
