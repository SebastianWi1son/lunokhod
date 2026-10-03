#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <initializer_list>
#include <limits>
#include <type_traits>

#include <common/check_vel_axis_feedback.hpp>
#include <families/fixed_wheel/models/diff/solver/check/feedback.hpp>
#include <families/fixed_wheel/models/mecanum/solver/check/feedback.hpp>

using namespace lunokhod;
using namespace lunokhod::fixed_wheel;
using Status = VelAxisFeedbackStatus;
static int checks = 0;

static void require(bool condition) {
    ++checks;
    if (!condition) std::exit(EXIT_FAILURE);
}

int main() {
    static_assert(std::is_same<diff::WheelFeedbackStatus, Status>::value, "Diff alias");
    static_assert(std::is_same<mecanum::WheelFeedbackStatus, Status>::value, "Mecanum alias");
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const float inf = std::numeric_limits<float>::infinity();
    for (float value : {0.0f, -0.0f, 1.0f, -1.0f,
                       std::numeric_limits<float>::denorm_min(),
                       std::numeric_limits<float>::max(), nan, inf, -inf}) {
        require(lunokhod::check::check_vel_axis_feedback({value, false})
                == Status::missing_measurement);
    }
    for (float value : {nan, inf, -inf}) {
        require(lunokhod::check::check_vel_axis_feedback({value, true})
                == Status::non_finite);
    }
    for (float value : {0.0f, -0.0f, 1.0f, -1.0f,
                       std::numeric_limits<float>::denorm_min(),
                       std::numeric_limits<float>::max()}) {
        require(lunokhod::check::check_vel_axis_feedback({value, true})
                == Status::finite_measurement);
    }
    const diff::FeedbackReport diff_default{};
    require(diff_default.left_ == Status::not_checked);
    require(diff_default.right_ == Status::not_checked);
    const mecanum::FeedbackReport mecanum_default{};
    require(mecanum_default.front_left_ == Status::not_checked);
    require(mecanum_default.front_right_ == Status::not_checked);
    require(mecanum_default.rear_left_ == Status::not_checked);
    require(mecanum_default.rear_right_ == Status::not_checked);
    FixedWheelFeedback<2> diff_feedback{};
    diff_feedback.wheel_[0] = {nan, false};
    diff_feedback.wheel_[1] = {inf, true};
    const auto diff_report = diff::check::check_feedback(diff_feedback);
    require(diff_report.left_ == Status::missing_measurement);
    require(diff_report.right_ == Status::non_finite);
    FixedWheelFeedback<4> mecanum_feedback{};
    mecanum_feedback.wheel_[0] = {nan, false};
    mecanum_feedback.wheel_[1] = {nan, true};
    mecanum_feedback.wheel_[2] = {-2.0f, true};
    mecanum_feedback.wheel_[3] = {inf, false};
    const auto mecanum_report = mecanum::check::check_feedback(mecanum_feedback);
    require(mecanum_report.front_left_ == Status::missing_measurement);
    require(mecanum_report.front_right_ == Status::non_finite);
    require(mecanum_report.rear_left_ == Status::finite_measurement);
    require(mecanum_report.rear_right_ == Status::missing_measurement);
    std::printf("PASS: shared velocity-axis feedback, %d checks\n", checks);
}
