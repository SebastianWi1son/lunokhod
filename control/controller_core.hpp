#pragma once

#include <utility>

namespace lunokhod {


template<class Solver>
class ControllerCore {
public:
    using Request = typename Solver::Request;
    using Feedback = typename Solver::Feedback;
    using Result = typename Solver::Result;
    // --- constructor ---
    explicit ControllerCore(Solver solver): solver_(std::move(solver)) {}
    // --- solve step ---
    Result step(const Request& request, const Feedback& feedback, float dt) {
        return solver_.solve(request, feedback, dt);
    }
private:
    Solver solver_;
};


}
