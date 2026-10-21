#include <cmath>
#include <families/fixed_wheel/models/omni/solver/kinematics_solver.hpp>
#include <interfaces/kinematics_solver_interface.hpp>
#include <families/fixed_wheel/models/diff/solver/kinematics_solver.hpp>
#include <families/axle_steered/models/ackermann/solver/kinematics_solver.hpp>

int main() {
    namespace diff = lunokhod::fixed_wheel::diff;
    lunokhod::ControllerCore<diff::KinematicsSolver> core{diff::KinematicsSolver{{0.5f, 0.125f}}};
    lunokhod::fixed_wheel::FixedWheelFeedback<2> feedback{};
    feedback.wheel_[0] = {4.0f, true};
    feedback.wheel_[1] = {12.0f, true};
    const auto result = core.step({{1.0f, 0.0f, 2.0f}}, feedback, 0.01f);
    const bool diff_failed = !result.inverse_.wheel_speeds_ || !result.forward_.twist_
        || result.inverse_.wheel_speeds_->values_[0] != 4.0f
        || result.forward_.twist_->vx_ != 1.0f || result.forward_.twist_->wz_ != 2.0f;
    namespace ack = lunokhod::axle_steered::ackermann;
    lunokhod::ControllerCore<ack::KinematicsSolver> ack_core{
        ack::KinematicsSolver{{1, 1, 1, 0.125f}, {0, 0, 0, 0}}};
    const ack::AckermannFeedback ack_feedback{{0, true}, {0, true}, {8, true}, {8, true}};
    const auto ack_result = ack_core.step({1, 0}, ack_feedback, 0.01f);
    namespace omni = lunokhod::fixed_wheel::omni;
    lunokhod::ControllerCore<omni::KinematicsSolver<6>> omni_core{
        omni::KinematicsSolver<6>{{0.5f, 0.3f, 0.125f}}};
    lunokhod::fixed_wheel::FixedWheelFeedback<6> omni_feedback{};
    for (auto& wheel : omni_feedback.wheel_) wheel = {8, true};
    const auto omni_result = omni_core.step({{0, 0, 2}}, omni_feedback, 0.01f);
    const bool omni_failed = !omni_result.inverse_.wheel_speeds_ || !omni_result.forward_.twist_
        || omni_result.inverse_.wheel_speeds_->count_ != 6
        || omni_result.inverse_.wheel_speeds_->values_[5] != 8
        || std::abs(omni_result.forward_.twist_->vx_) > 1e-5f
        || std::abs(omni_result.forward_.twist_->vy_) > 1e-5f
        || omni_result.forward_.twist_->wz_ != 2;
    return diff_failed || omni_failed || !ack_result.inverse_.output_ || !ack_result.forward_.output_
        || ack_result.inverse_.output_->drive_rl_ != 8
        || ack_result.forward_.output_->twist_.vx_ != 1;
}
