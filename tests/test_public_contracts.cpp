#include <common/twist_request.hpp>
#include <families/fixed_wheel/shared/feedback.hpp>
#include <families/axle_steered/shared/request.hpp>
#include <families/axle_steered/models/ackermann/contracts/feedback.hpp>
#include <families/axle_steered/models/ackermann/contracts/result.hpp>
#include <families/swerve/shared/feedback.hpp>
#include <families/swerve/models/independent_modules/kinematics_solver.hpp>

#include <type_traits>

using Swerve = lunokhod::swerve::independent_modules::KinematicsSolver<4>;
static_assert(std::is_same_v<Swerve::Request, lunokhod::TwistRequest>);
static_assert(std::is_same_v<Swerve::Feedback, lunokhod::swerve::SwerveFeedback<4>>);
static_assert(std::is_same_v<Swerve::Result,
              lunokhod::swerve::independent_modules::SolveResult<4>>);

int main() {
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
