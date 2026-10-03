#pragma once

#include <common/twist_request.hpp>
#include <families/fixed_wheel/shared/feedback.hpp>
#include <families/fixed_wheel/models/mecanum/kinematics/contracts/geometry.hpp>
#include <families/fixed_wheel/models/mecanum/solver/contracts/result.hpp>
#include <families/fixed_wheel/models/mecanum/kinematics/kinematics.hpp>
#include <families/fixed_wheel/models/mecanum/solver/check/configuration.hpp>

#include <families/fixed_wheel/models/mecanum/solver/solve/inverse.hpp>
#include <families/fixed_wheel/models/mecanum/solver/solve/forward.hpp>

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
