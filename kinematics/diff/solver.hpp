#pragma once

#include "request.hpp"
#include "feedback_fixed_wheel.hpp"
#include "diff/geometry.hpp"
#include "diff/result.hpp"
#include "diff/kinematic.hpp"
#include "diff/check/geometry.hpp"

#include "diff/solve/inverse.hpp"
#include "diff/solve/forward.hpp"

namespace lunokhod::diff {

class Solver {
public:
    using Request = TwistRequest;
    using Feedback = FixedWheelFeedback<2>;
    using Result = SolveResult;

    explicit Solver(Geometry geometry)
        : geometry_(geometry),
          geometry_status_(check::check_geometry(geometry)),
          kinematic_(geometry.track_width_, geometry.wheel_radius_) {}

    // dt is reserved for the shared solver interface.
    // This stateless solver does not use or validate elapsed time.
    Result solve(const Request& request,
                 const Feedback& feedback, float /* dt */) const {
        Result result;
        result.inverse_ = lunokhod::diff::solve::solve_inverse(
            request, geometry_, geometry_status_, kinematic_);
        result.forward_ = lunokhod::diff::solve::solve_forward(
            feedback, geometry_status_, kinematic_);
        return result;
    }

private:
    Geometry geometry_;
    GeometryStatus geometry_status_;
    Kinematic kinematic_;
};

} // namespace lunokhod::diff
