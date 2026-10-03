#pragma once

#include <common/twist_request.hpp>
#include <families/fixed_wheel/shared/feedback.hpp>
#include <families/fixed_wheel/models/mecanum/contracts/geometry.hpp>
#include <families/fixed_wheel/models/mecanum/contracts/result.hpp>
#include <families/fixed_wheel/models/mecanum/kinematics.hpp>
#include <families/fixed_wheel/models/mecanum/check/geometry.hpp>

#include <families/fixed_wheel/models/mecanum/solve/inverse.hpp>
#include <families/fixed_wheel/models/mecanum/solve/forward.hpp>

namespace lunokhod::fixed_wheel::mecanum {

class KinematicsSolver {
public:
    using Request = TwistRequest;
    using Feedback = FixedWheelFeedback<4>;
    using Result = SolveResult;

    explicit KinematicsSolver(Geometry geometry)
        : geometry_(geometry),
          geometry_status_(check::check_geometry(geometry)),
          kinematics_(geometry.half_wheelbase_,
                     geometry.half_track_width_,
                     geometry.wheel_radius_) {}

    // dt is reserved for the shared solver interface.
    // This stateless solver does not use or validate elapsed time.
    Result solve(const Request& request,
                 const Feedback& feedback,
                 float /* dt */) const {
        Result result;
        result.inverse_ = lunokhod::fixed_wheel::mecanum::solve::solve_inverse(
            request, geometry_, geometry_status_, kinematics_);
        result.forward_ = lunokhod::fixed_wheel::mecanum::solve::solve_forward(
            feedback, geometry_, geometry_status_, kinematics_);
        return result;
    }

private:
    Geometry geometry_;
    GeometryStatus geometry_status_;
    fixed_wheel::mecanum::Kinematics kinematics_;
};

} // namespace lunokhod::fixed_wheel::mecanum
