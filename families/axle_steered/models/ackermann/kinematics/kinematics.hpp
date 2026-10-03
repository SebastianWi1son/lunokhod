#pragma once

#include <cmath>
#include <interfaces/kinematics_interface.hpp>

#include <families/axle_steered/shared/request.hpp>
#include <families/axle_steered/models/ackermann/kinematics/contracts/geometry.hpp>
#include <families/axle_steered/models/ackermann/kinematics/contracts/inverse_output.hpp>
#include <families/axle_steered/models/ackermann/kinematics/contracts/forward_input.hpp>
#include <families/axle_steered/models/ackermann/kinematics/contracts/forward_output.hpp>

namespace lunokhod::axle_steered::ackermann {

class Kinematics : public KinematicsBase<
    Kinematics, CurvatureRequest, InverseOutput, ForwardInput, ForwardOutput> {
public:
    explicit Kinematics(const Geometry& geometry)
        : geometry_(geometry) {}

    // Unchecked pure math for the ordinary steering branch.
    // Input, intermediate and output validation are separate responsibilities.
    InverseOutput inverse_impl(const CurvatureRequest& request) const {
        const float curvature = request.curvature_;
        const float speed = request.speed_;

        const float front_offset = curvature * (geometry_.front_track_width_ * 0.5f);
        const float rear_offset = curvature * (geometry_.rear_track_width_ * 0.5f);
        const float steering_numerator = geometry_.wheelbase_ * curvature;

        return InverseOutput{
            std::atan2(steering_numerator, 1.0f - front_offset),
            std::atan2(steering_numerator, 1.0f + front_offset),
            speed * (1.0f - rear_offset) / geometry_.wheel_radius_,
            speed * (1.0f + rear_offset) / geometry_.wheel_radius_,
        };
    }

    // Rear rolling constraints uniquely determine the candidate body motion.
    // Front positions are retained; consistency is checked separately.
    ForwardOutput forward_impl(const ForwardInput& measured) const {
        const float left = geometry_.wheel_radius_ * measured.drive_rl_;
        const float right = geometry_.wheel_radius_ * measured.drive_rr_;
        return {
            {(left + right) * 0.5f, 0.0f,
             (right - left) / geometry_.rear_track_width_},
            measured.steer_fl_, measured.steer_fr_,
        };
    }

private:
    Geometry geometry_;
};

} // namespace lunokhod::axle_steered::ackermann
