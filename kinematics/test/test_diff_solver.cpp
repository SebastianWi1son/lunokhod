#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <type_traits>

#include "solver_diff.hpp"
#include "controller_core.hpp"

using namespace lunokhod;

static int checks = 0;

static void check(bool condition, const char* expression, int line) {
    ++checks;
    if (!condition) {
        std::fprintf(stderr, "FAIL line %d: %s\n", line, expression);
        std::exit(EXIT_FAILURE);
    }
}

#define CHECK(expression) check(bool(expression), #expression, __LINE__)

static void near(float actual, double expected) {
    CHECK(std::isfinite(actual));
    CHECK(std::abs(double(actual) - expected)
          <= 2e-5 * (1.0 + std::abs(expected)));
}

static FixedWheelFeedback<2> measured(float left, float right) {
    FixedWheelFeedback<2> feedback{};
    feedback.wheel_[0] = {left, true};
    feedback.wheel_[1] = {right, true};
    return feedback;
}

static void test_nominal() {
    for (const DiffGeometry geometry :
         {DiffGeometry{0.5f, 0.125f}, {0.16f, 0.03f}, {1.2f, 0.21f}}) {
        const DiffSolver solver{geometry};
        for (int i = -15; i <= 15; ++i) {
            for (int j = -10; j <= 10; ++j) {
                const float vx = i * 0.07f;
                const float wz = j * 0.11f;
                const float left = i * 0.13f;
                const float right = j * 0.27f;
                const auto result = solver.solve(
                    {{vx, 0.0f, wz}}, measured(left, right), 0.01f);

                CHECK(result.inverse_.request_status_ == DiffRequestStatus::compatible);
                CHECK(result.inverse_.geometry_status_ == DiffGeometryStatus::valid);
                CHECK(result.inverse_.numerics_status_ == DiffInverseNumericsStatus::valid);
                CHECK(result.inverse_.output_status_ == DiffInverseOutputStatus::valid);
                CHECK(result.inverse_.wheel_speeds_);
                CHECK(result.forward_.feedback_report_);
                CHECK(result.forward_.feedback_report_->left_ ==
                      DiffWheelFeedbackStatus::finite_measurement);
                CHECK(result.forward_.feedback_report_->right_ ==
                      DiffWheelFeedbackStatus::finite_measurement);
                CHECK(result.forward_.geometry_status_ == DiffGeometryStatus::valid);
                CHECK(result.forward_.output_status_ == DiffForwardOutputStatus::valid);
                CHECK(result.forward_.twist_);

                // Independent double-precision equations, not DUT-generated values.
                const double width = geometry.track_width_;
                const double radius = geometry.wheel_radius_;
                const auto& wheels = *result.inverse_.wheel_speeds_;
                CHECK(wheels.count_ == 2);
                near(wheels.values_[0], (double(vx) - width * double(wz) / 2) / radius);
                near(wheels.values_[1], (double(vx) + width * double(wz) / 2) / radius);
                for (int k = 2; k < 6; ++k) CHECK(wheels.values_[k] == 0.0f);
                near(result.forward_.twist_->vx_, radius * (double(left) + right) / 2);
                near(result.forward_.twist_->vy_, 0);
                near(result.forward_.twist_->wz_, radius * (double(right) - left) / width);
            }
        }
    }
}

static void test_request() {
    const DiffSolver solver{{0.5f, 0.125f}};
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const float inf = std::numeric_limits<float>::infinity();

    for (int axis = 0; axis < 3; ++axis) {
        for (float dirty : {nan, inf, -inf}) {
            Twist request{};
            if (axis == 0) request.vx_ = dirty;
            if (axis == 1) request.vy_ = dirty;
            if (axis == 2) request.wz_ = dirty;
            const auto result = solver.solve({request}, measured(4, 12), 0.01f);
            CHECK(result.inverse_.request_status_ == DiffRequestStatus::non_finite);
            CHECK(!result.inverse_.geometry_status_);
            CHECK(!result.inverse_.numerics_status_);
            CHECK(!result.inverse_.output_status_);
            CHECK(!result.inverse_.wheel_speeds_);
            CHECK(result.forward_.twist_);
        }
    }

    for (float lateral : {1.0f, -1.0f, std::numeric_limits<float>::denorm_min()}) {
        const auto result = solver.solve({{0, lateral, 0}}, measured(4, 12), 0.01f);
        CHECK(result.inverse_.request_status_ == DiffRequestStatus::lateral_motion);
        CHECK(!result.inverse_.geometry_status_);
        CHECK(!result.inverse_.wheel_speeds_);
        CHECK(result.forward_.twist_);
    }
}

static void test_feedback() {
    const DiffSolver solver{{0.5f, 0.125f}};
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const DiffWheelFeedbackStatus states[] = {
        DiffWheelFeedbackStatus::missing_measurement,
        DiffWheelFeedbackStatus::non_finite,
        DiffWheelFeedbackStatus::finite_measurement,
    };

    for (int left = 0; left < 3; ++left) {
        for (int right = 0; right < 3; ++right) {
            auto feedback = measured(4, 12);
            const int state[] = {left, right};
            for (int wheel = 0; wheel < 2; ++wheel) {
                feedback.wheel_[wheel].has_meas_ = state[wheel] != 0;
                if (state[wheel] != 2) feedback.wheel_[wheel].velocity_ = nan;
            }
            const auto result = solver.solve({{1, 0, 2}}, feedback, 0.01f);
            CHECK(result.inverse_.wheel_speeds_);
            CHECK(result.forward_.feedback_report_);
            CHECK(result.forward_.feedback_report_->left_ == states[left]);
            CHECK(result.forward_.feedback_report_->right_ == states[right]);
            const bool complete = left == 2 && right == 2;
            CHECK(result.forward_.geometry_status_.has_value() == complete);
            CHECK(result.forward_.output_status_.has_value() == complete);
            CHECK(result.forward_.twist_.has_value() == complete);
        }
    }

    for (int wheel = 0; wheel < 2; ++wheel) {
        for (float dirty : {std::numeric_limits<float>::infinity(),
                            -std::numeric_limits<float>::infinity()}) {
            auto feedback = measured(4, 12);
            feedback.wheel_[wheel].velocity_ = dirty;
            const auto result = solver.solve({{1, 0, 2}}, feedback, 0.01f);
            CHECK(!result.forward_.twist_);
            CHECK(result.inverse_.wheel_speeds_);
        }
    }
}

static void test_geometry_and_coefficients() {
    const float max = std::numeric_limits<float>::max();
    const float tiny = std::numeric_limits<float>::denorm_min();
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const float inf = std::numeric_limits<float>::infinity();

    for (int dimension = 0; dimension < 2; ++dimension) {
        for (float dirty : {0.0f, -1.0f, nan, inf, -inf}) {
            DiffGeometry geometry{0.5f, 0.125f};
            if (dimension == 0) geometry.track_width_ = dirty;
            else geometry.wheel_radius_ = dirty;
            const auto expected = std::isfinite(dirty)
                ? DiffGeometryStatus::non_positive : DiffGeometryStatus::non_finite;
            const auto result = DiffSolver{geometry}.solve({{1, 0, 2}}, measured(4, 12), 0);
            CHECK(result.inverse_.geometry_status_ == expected);
            CHECK(result.forward_.geometry_status_ == expected);
            CHECK(!result.inverse_.numerics_status_);
            CHECK(!result.inverse_.output_status_);
            CHECK(!result.inverse_.wheel_speeds_);
            CHECK(!result.forward_.output_status_);
            CHECK(!result.forward_.twist_);
        }
    }

    struct Case { DiffGeometry geometry; DiffInverseNumericsStatus expected; };
    const Case cases[] = {
        {{max, max}, DiffInverseNumericsStatus::diameter_non_finite},
        {{1, tiny}, DiffInverseNumericsStatus::linear_coefficient_non_finite},
        {{max, 0.25f}, DiffInverseNumericsStatus::angular_coefficient_non_finite},
        {{tiny, max / 4}, DiffInverseNumericsStatus::angular_coefficient_non_positive},
    };
    for (const auto& test : cases) {
        const auto result = DiffSolver{test.geometry}.solve({{0, 0, 1}}, measured(0, 0), 0);
        CHECK(result.inverse_.geometry_status_ == DiffGeometryStatus::valid);
        CHECK(result.inverse_.numerics_status_ == test.expected);
        CHECK(!result.inverse_.output_status_);
        CHECK(!result.inverse_.wheel_speeds_);
        CHECK(result.forward_.twist_);
    }
}

static void test_outputs() {
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const float inf = std::numeric_limits<float>::infinity();
    const float max = std::numeric_limits<float>::max();

    WheelSpeeds wheels{};
    for (int count : {0, 1, 3, 6, 255}) {
        wheels.count_ = static_cast<uint8_t>(count);
        CHECK(detail::check_inverse_output_diff(wheels) ==
              DiffInverseOutputStatus::unexpected_wheel_count);
    }
    wheels.count_ = 2;
    for (int i = 2; i < 6; ++i) wheels.values_[i] = nan;
    CHECK(detail::check_inverse_output_diff(wheels) == DiffInverseOutputStatus::valid);
    wheels.values_[0] = nan;
    CHECK(detail::check_inverse_output_diff(wheels) == DiffInverseOutputStatus::left_non_finite);
    wheels.values_[0] = 0;
    wheels.values_[1] = inf;
    CHECK(detail::check_inverse_output_diff(wheels) == DiffInverseOutputStatus::right_non_finite);
    wheels.values_[0] = nan;
    CHECK(detail::check_inverse_output_diff(wheels) == DiffInverseOutputStatus::both_non_finite);

    const DiffForwardOutputStatus expected[] = {
        DiffForwardOutputStatus::vx_non_finite,
        DiffForwardOutputStatus::vy_non_finite,
        DiffForwardOutputStatus::wz_non_finite,
    };
    for (int axis = 0; axis < 3; ++axis) {
        for (float dirty : {nan, inf, -inf}) {
            Twist twist{};
            if (axis == 0) twist.vx_ = dirty;
            if (axis == 1) twist.vy_ = dirty;
            if (axis == 2) twist.wz_ = dirty;
            CHECK(check_forward_output_diff(twist) == expected[axis]);
        }
    }
    CHECK(check_forward_output_diff({nan, nan, nan}) == DiffForwardOutputStatus::vx_non_finite);

    const DiffSolver solver{{2, 1}};
    auto result = solver.solve({{max, 0, max}}, measured(0, 0), 0);
    CHECK(result.inverse_.output_status_ == DiffInverseOutputStatus::right_non_finite);
    CHECK(!result.inverse_.wheel_speeds_);
    result = solver.solve({{-max, 0, max}}, measured(0, 0), 0);
    CHECK(result.inverse_.output_status_ == DiffInverseOutputStatus::left_non_finite);
    result = DiffSolver{{0.5f, 0.125f}}.solve({{max, 0, 0}}, measured(0, 0), 0);
    CHECK(result.inverse_.output_status_ == DiffInverseOutputStatus::both_non_finite);

    result = solver.solve({{0, 0, 0}}, measured(max, max), 0);
    CHECK(result.forward_.output_status_ == DiffForwardOutputStatus::vx_non_finite);
    CHECK(!result.forward_.twist_);
    CHECK(result.inverse_.wheel_speeds_);
    result = solver.solve({{0, 0, 0}}, measured(-max, max), 0);
    CHECK(result.forward_.output_status_ == DiffForwardOutputStatus::wz_non_finite);
    CHECK(!result.forward_.twist_);
}

static void test_core() {
    static_assert(std::is_same_v<DiffSolver::Request, TwistRequest>);
    static_assert(std::is_same_v<DiffSolver::Feedback, FixedWheelFeedback<2>>);
    static_assert(std::is_same_v<DiffSolver::Result, DiffSolveResult>);

    DiffGeometry geometry{0.5f, 0.125f};
    ControllerCore<DiffSolver> core{DiffSolver{geometry}};
    geometry.wheel_radius_ = 1; // The core's solver owns a geometry copy.
    for (float dt : {0.01f, 0.0f, -1.0f,
                     std::numeric_limits<float>::quiet_NaN(),
                     std::numeric_limits<float>::infinity()}) {
        const auto result = core.step({{1, -0.0f, 2}}, measured(4, 12), dt);
        CHECK(result.inverse_.wheel_speeds_);
        CHECK(result.forward_.twist_);
        near(result.inverse_.wheel_speeds_->values_[0], 4);
        near(result.inverse_.wheel_speeds_->values_[1], 12);
        near(result.forward_.twist_->vx_, 1);
        near(result.forward_.twist_->wz_, 2);
    }
    auto result = core.step({{0, 1, 0}}, measured(4, 12), 0);
    CHECK(!result.inverse_.wheel_speeds_ && result.forward_.twist_);
    result = core.step({{1, 0, 2}}, FixedWheelFeedback<2>{}, 0);
    CHECK(result.inverse_.wheel_speeds_ && !result.forward_.twist_);
    result = core.step({{1, 0, 2}}, measured(4, 12), 0);
    CHECK(result.inverse_.wheel_speeds_ && result.forward_.twist_);
}

int main() {
    test_nominal();
    test_request();
    test_feedback();
    test_geometry_and_coefficients();
    test_outputs();
    test_core();
    std::printf("PASS: diff solver, %d checks\n", checks);
}
