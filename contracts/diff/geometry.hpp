#pragma once


namespace lunokhod::diff {


// vehicle mechanic restriction
struct Geometry {
    float track_width_;
    float wheel_radius_;
};

enum class GeometryStatus {
    valid,
    non_finite,
    non_positive,
};


}

