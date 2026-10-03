#pragma once

#include <families/axle_steered/shared/request.hpp>
#include <families/axle_steered/models/ackermann/solver/contracts/feedback.hpp>
#include <families/axle_steered/models/ackermann/kinematics/contracts/geometry.hpp>
#include <families/axle_steered/models/ackermann/solver/contracts/consistency_tolerance.hpp>
#include <families/axle_steered/models/ackermann/solver/contracts/result.hpp>
#include <families/axle_steered/models/ackermann/solver/check/geometry.hpp>
#include <families/axle_steered/models/ackermann/solver/check/tolerance.hpp>
#include <families/axle_steered/models/ackermann/kinematics/kinematics.hpp>
#include <families/axle_steered/models/ackermann/solver/solve/inverse.hpp>
#include <families/axle_steered/models/ackermann/solver/solve/forward.hpp>

namespace lunokhod::axle_steered::ackermann {

class KinematicsSolver {
public:
    using Request = CurvatureRequest;
    using Feedback = AckermannFeedback;
    using Result = SolveResult;

    // Comparison tolerances are explicitly selected by the caller.
    KinematicsSolver(Geometry geometry, ConsistencyTolerance tolerance)
        : geometry_(geometry), tolerance_(tolerance),
          geometry_status_(check::check_geometry(geometry)),
          tolerance_status_(check::check_tolerance(tolerance)),
          kinematics_(geometry) {}

    // Reserved for the shared solver interface; no time-dependent state.
    // This solver neither uses nor validates dt.
    Result solve(const Request& request, const Feedback& feedback, float /* dt */) const {
        Result result;
        result.inverse_ = solve::solve_inverse(request, geometry_, geometry_status_, kinematics_);
        result.forward_ = solve::solve_forward(feedback, geometry_, geometry_status_,
            tolerance_, tolerance_status_, kinematics_);
        return result;
    }

private:
    Geometry geometry_;
    ConsistencyTolerance tolerance_;
    GeometryStatus geometry_status_;
    ToleranceStatus tolerance_status_;
    Kinematics kinematics_;
};

} // namespace lunokhod::axle_steered::ackermann
