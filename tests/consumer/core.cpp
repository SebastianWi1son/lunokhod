#include <control/controller_core.hpp>
#include <families/fixed_wheel/models/diff/solver.hpp>

int main() {
    namespace diff = lunokhod::fixed_wheel::diff;
    lunokhod::ControllerCore<diff::Solver> core{diff::Solver{{0.5f, 0.125f}}};
    lunokhod::fixed_wheel::FixedWheelFeedback<2> feedback{};
    feedback.wheel_[0] = {4.0f, true};
    feedback.wheel_[1] = {12.0f, true};
    const auto result = core.step({{1.0f, 0.0f, 2.0f}}, feedback, 0.01f);
    return !result.inverse_.wheel_speeds_ || !result.forward_.twist_
        || result.inverse_.wheel_speeds_->values_[0] != 4.0f
        || result.forward_.twist_->vx_ != 1.0f || result.forward_.twist_->wz_ != 2.0f;
}
