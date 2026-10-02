#pragma once

#include "request.hpp"
#include "feedback/feedback_fixed_wheel.hpp"
#include "mecanum/geometry.hpp"
#include "mecanum/result.hpp"

#include "detail/solve_inverse.hpp"
#include "detail/solve_forward.hpp"

namespace lunokhod::mecanum {

class Solver {
public:
    using Request = TwistRequest;
    using Feedback = FixedWheelFeedback<4>;
    using Result = SolveResult;

    explicit Solver(Geometry geometry)
        : geometry_(geometry) {}

    // dt is reserved for the shared solver interface.
    // This stateless solver does not use or validate elapsed time.
    Result solve(const Request& request,
                 const Feedback& feedback,
                 float /* dt */) const {
        Result result;
        result.inverse_ = detail::solve_inverse(request, geometry_);
        result.forward_ = detail::solve_forward(feedback, geometry_);
        return result;
    }

private:
    Geometry geometry_;
};

} // namespace lunokhod::mecanum