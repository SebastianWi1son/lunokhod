#pragma once

#include "request.hpp"
#include "feedback/feedback_fixed_wheel.hpp"
#include "mecanum/geometry.hpp"
#include "mecanum/result.hpp"
#include "mecanum/kinematic.hpp"

#include "mecanum/solve/inverse.hpp"
#include "mecanum/solve/forward.hpp"

namespace lunokhod::mecanum {

class Solver {
public:
    using Request = TwistRequest;
    using Feedback = FixedWheelFeedback<4>;
    using Result = SolveResult;

    explicit Solver(Geometry geometry)
        : geometry_(geometry),
          kinematic_(geometry.half_wheelbase_,
                     geometry.half_track_width_,
                     geometry.wheel_radius_) {}

    // dt is reserved for the shared solver interface.
    // This stateless solver does not use or validate elapsed time.
    Result solve(const Request& request,
                 const Feedback& feedback,
                 float /* dt */) const {
        Result result;
        result.inverse_ = lunokhod::mecanum::solve::solve_inverse(
            request, geometry_, kinematic_);
        result.forward_ = lunokhod::mecanum::solve::solve_forward(
            feedback, geometry_, kinematic_);
        return result;
    }

private:
    Geometry geometry_;
    kinematics::MecanumKinematic kinematic_;
};

} // namespace lunokhod::mecanum
