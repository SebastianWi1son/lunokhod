#pragma once

#include <common/twist_request.hpp>
#include <families/fixed_wheel/shared/feedback.hpp>
#include <families/fixed_wheel/models/diff/kinematics/contracts/geometry.hpp>
#include <families/fixed_wheel/models/diff/solver/contracts/result.hpp>
#include <families/fixed_wheel/models/diff/kinematics/kinematics.hpp>
#include <families/fixed_wheel/models/diff/solver/check/configuration.hpp>

#include <families/fixed_wheel/models/diff/solver/solve/inverse.hpp>
#include <families/fixed_wheel/models/diff/solver/solve/forward.hpp>

namespace lunokhod::fixed_wheel::diff {

class KinematicsSolver {
public:
    using Request = TwistRequest;
    using Feedback = FixedWheelFeedback<2>;
    using Result = SolveResult;

    explicit KinematicsSolver(Geometry geometry)
        : geometry_(geometry),
          geometry_status_(check::check_geometry(geometry)),
          kinematics_(geometry.track_width_, geometry.wheel_radius_) {}

    // dt is reserved for the shared solver interface.
    // This stateless solver does not use or validate elapsed time.
    Result solve(const Request& request,
                 const Feedback& feedback, float /* dt */) const {
        Result result;
        result.inverse_ = lunokhod::fixed_wheel::diff::solve::solve_inverse(
            request, geometry_, geometry_status_, kinematics_);
        result.forward_ = lunokhod::fixed_wheel::diff::solve::solve_forward(
            feedback, geometry_status_, kinematics_);
        return result;
    }

private:
    Geometry geometry_;
    GeometryStatus geometry_status_;
    Kinematics kinematics_;
};

} // namespace lunokhod::fixed_wheel::diff
