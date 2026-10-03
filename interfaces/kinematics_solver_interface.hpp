#pragma once

#include <utility>

namespace lunokhod {


template<class KinematicsSolver>
class ControllerCore {
public:
    using Request = typename KinematicsSolver::Request;
    using Feedback = typename KinematicsSolver::Feedback;
    using Result = typename KinematicsSolver::Result;
    // --- constructor ---
    explicit ControllerCore(KinematicsSolver solver): solver_(std::move(solver)) {}
    // --- solve step ---
    Result step(const Request& request, const Feedback& feedback, float dt) {
        return solver_.solve(request, feedback, dt);
    }
private:
    KinematicsSolver solver_;
};


}
