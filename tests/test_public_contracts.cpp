#include <families/fixed_wheel/models/omni/solver/kinematics_solver.hpp>
#include <common/twist_request.hpp>
#include <families/fixed_wheel/shared/feedback.hpp>
#include <families/axle_steered/shared/request.hpp>
#include <families/axle_steered/models/ackermann/solver/contracts/feedback.hpp>
#include <families/axle_steered/models/ackermann/solver/contracts/result.hpp>
#include <families/swerve/shared/feedback.hpp>
#include <families/swerve/models/independent_modules/solver/kinematics_solver.hpp>
#include <families/fixed_wheel/models/diff/kinematics/kinematics.hpp>
#include <families/fixed_wheel/models/mecanum/kinematics/kinematics.hpp>
#include <families/fixed_wheel/models/omni/kinematics/kinematics.hpp>
#include <families/axle_steered/models/ackermann/kinematics/kinematics.hpp>

#include <type_traits>

using Swerve = lunokhod::swerve::independent_modules::KinematicsSolver<4>;
using DiffMath = lunokhod::fixed_wheel::diff::Kinematics;
using MecanumMath = lunokhod::fixed_wheel::mecanum::Kinematics;
using OmniSolver = lunokhod::fixed_wheel::omni::KinematicsSolver<5>;
static_assert(std::is_same_v<OmniSolver::Request, lunokhod::TwistRequest>);
static_assert(std::is_same_v<OmniSolver::Feedback, lunokhod::fixed_wheel::FixedWheelFeedback<5>>);
static_assert(std::is_same_v<OmniSolver::Result, lunokhod::fixed_wheel::omni::SolveResult<5>>);
using OmniMath = lunokhod::fixed_wheel::omni::Kinematics<3>;
using AckMath = lunokhod::axle_steered::ackermann::Kinematics;
namespace ack = lunokhod::axle_steered::ackermann;
static_assert(std::is_same_v<DiffMath::InverseInput, lunokhod::Twist>);
static_assert(std::is_same_v<DiffMath::InverseOutput, lunokhod::WheelSpeeds>);
static_assert(std::is_same_v<MecanumMath::ForwardInput, lunokhod::WheelSpeeds>);
static_assert(std::is_same_v<OmniMath::ForwardOutput, lunokhod::Twist>);
static_assert(std::is_same_v<AckMath::InverseInput, lunokhod::axle_steered::CurvatureRequest>);
static_assert(std::is_same_v<AckMath::InverseOutput, ack::InverseOutput>);
static_assert(std::is_same_v<AckMath::ForwardInput, ack::ForwardInput>);
static_assert(std::is_same_v<AckMath::ForwardOutput, ack::ForwardOutput>);
static_assert(!std::is_same_v<AckMath::InverseOutput, AckMath::ForwardInput>);

// A generic consumer uses associated types, not fixed-wheel assumptions.
template<class Model>
typename Model::InverseOutput inverse(const Model& model,
                                     const typename Model::InverseInput& input) {
    return model.inverse_kinematics(input);
}

template<class Model>
typename Model::ForwardOutput forward(const Model& model,
                                     const typename Model::ForwardInput& input) {
    return model.forward_kinematics(input);
}
static_assert(std::is_same_v<Swerve::Request, lunokhod::TwistRequest>);
static_assert(std::is_same_v<Swerve::Feedback, lunokhod::swerve::SwerveFeedback<4>>);
static_assert(std::is_same_v<Swerve::Result,
              lunokhod::swerve::independent_modules::SolveResult<4>>);

int main() {
    const DiffMath diff_math{1.0f, 0.25f};
    const MecanumMath mecanum_math{0.5f, 0.5f, 0.25f};
    const OmniMath omni_math{0.5f, 0.0f, 0.25f};
    const AckMath ack_math{{2.0f, 1.0f, 1.0f, 0.25f}};
    if (inverse(diff_math, {}).count_ != 2 || inverse(mecanum_math, {}).count_ != 4
        || inverse(omni_math, {}).count_ != 3
        || inverse(ack_math, {}).steer_fl_ != 0.0f
        || forward(diff_math, {}).vx_ != 0.0f
        || forward(mecanum_math, {}).vx_ != 0.0f
        || forward(omni_math, {}).vx_ != 0.0f
        || forward(ack_math, {}).twist_.vx_ != 0.0f) {
        return 1;
    }
    const lunokhod::fixed_wheel::FixedWheelFeedback<2> fixed{};
    const lunokhod::swerve::SwerveFeedback<4> swerve{};
    const lunokhod::axle_steered::ackermann::AckermannFeedback ackermann{};
    const lunokhod::axle_steered::CurvatureRequest stopped{0.0f, 2.0f};
    const lunokhod::axle_steered::ackermann::SolveResult ack_result{};
    // Structural placement must preserve measurement presence and request data.
    return fixed.wheel_[0].has_meas_ || swerve.modules_[0].drive_.has_meas_
        || swerve.modules_[0].steer_.has_meas_ || ackermann.steer_fl_.has_meas_
        || ackermann.drive_rl_.has_meas_ || stopped.speed_ != 0.0f
        || stopped.curvature_ != 2.0f || ack_result.inverse_.output_.has_value()
        || ack_result.forward_.output_.has_value() || ack_result.forward_.feedback_report_.has_value();
}
