#pragma once

namespace lunokhod::mecanum {

enum class GeometryStatus {
    valid,
    non_finite,
    non_positive,
};

} // namespace lunokhod::mecanum
