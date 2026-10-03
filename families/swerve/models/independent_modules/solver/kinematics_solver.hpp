#pragma once
#include <cstddef>

#include <families/swerve/shared/feedback.hpp>
#include <common/twist_request.hpp>

namespace lunokhod::swerve::independent_modules {

template<std::size_t N>
struct SolveResult;

template<std::size_t N>
class KinematicsSolver {
public:
    using Request = TwistRequest;
    using Feedback = SwerveFeedback<N>;
    using Result = SolveResult<N>;
    
    Result solve(const Request& request, const Feedback& feedback, float dt);
};


}
