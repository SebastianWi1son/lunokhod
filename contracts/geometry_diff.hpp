#pragma once


namespace lunokhod {


// vehicle mechanic restriction
struct DiffGeometry {
    float track_width_;
    float wheel_radius_;
};

enum class DiffGeometryStatus {
    valid,
    non_finite,
    non_positive,
};


}

