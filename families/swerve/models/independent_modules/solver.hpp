#pragma once
#include <cstddef>

#include <families/swerve/contracts/feedback.hpp>
#include <contracts/request.hpp>

namespace lunokhod::swerve::independent_modules {

template<std::size_t N>
struct SolveResult;

template<std::size_t N>
class Solver {
public:
    using Request = TwistRequest;
    using Feedback = SwerveFeedback<N>;
    using Result = SolveResult<N>;
    
    Result solve(const Request& request, const Feedback& feedback, float dt);
};


}
