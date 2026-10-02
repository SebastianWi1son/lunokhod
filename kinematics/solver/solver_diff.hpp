#pragma once

#include "request.hpp"
#include "feedback_fixed_wheel.hpp"
#include "geometry_diff.hpp"
#include "result_diff.hpp"

#include "detail/solve_inverse_diff.hpp"
#include "detail/solve_forward_diff.hpp"

namespace lunokhod {

class DiffSolver {
public:
    using Request = TwistRequest;
    using Feedback = FixedWheelFeedback<2>;
    using Result = DiffSolveResult;

    explicit DiffSolver(DiffGeometry geometry): geometry_(geometry) {}

    // dt is reserved for the shared solver interface.
    // This stateless solver does not use or validate elapsed time.
    Result solve(const Request& request,
                 const Feedback& feedback, float /* dt */) const {

        Result result;
        result.inverse_ = detail::solve_inverse_diff(request, geometry_);
        result.forward_ = detail::solve_forward_diff(feedback, geometry_);
        return result;
    }

private:
    DiffGeometry geometry_;
};


}  // namespace lunokhod