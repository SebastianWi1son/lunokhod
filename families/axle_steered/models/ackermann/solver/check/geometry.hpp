#pragma once

#include <array>

#include <common/check_positive_lengths.hpp>
#include <families/axle_steered/models/ackermann/kinematics/contracts/geometry.hpp>
#include <families/axle_steered/models/ackermann/solver/contracts/report/geometry_status.hpp>


namespace lunokhod::axle_steered::ackermann::check {


inline GeometryStatus check_geometry(const Geometry& g) {
    return lunokhod::check::check_positive_lengths(std::array<float, 4>{
        g.wheelbase_,
        g.front_track_width_,
        g.rear_track_width_,
        g.wheel_radius_,
    });
}


}
