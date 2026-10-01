#pragma once
#include <cstddef>

#include "feedback_swerve.hpp"
#include "request.hpp"

namespace lunokhod {

template<std::size_t N>
struct SwerveSolveResult;

template<std::size_t N>
class SwerveSolver {
public:
    using Request = TwistRequest;
    using Feedback = SwerveFeedback<N>;
    using Result = SwerveSolveResult<N>;
    
    Result solve(const Request& request, const Feedback& feedback, float dt);
};


}
