#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <initializer_list>
#include <limits>
#include <type_traits>

#include <families/fixed_wheel/models/mecanum/solver/kinematics_solver.hpp>
#include <interfaces/kinematics_solver_interface.hpp>

using namespace lunokhod;
using namespace lunokhod::fixed_wheel;
namespace m = lunokhod::fixed_wheel::mecanum;
static int checks = 0;

static void check(bool condition, const char* expression, int line) {
    ++checks;
    if (!condition) {
        std::fprintf(stderr, "FAIL line %d: %s\n", line, expression);
        std::exit(EXIT_FAILURE);
    }
}
#define CHECK(expression) ::check(bool(expression), #expression, __LINE__)

static void near(float actual, double expected) {
    CHECK(std::isfinite(actual));
    CHECK(std::abs(double(actual) - expected) <= 2e-5 * (1 + std::abs(expected)));
}
static FixedWheelFeedback<4> measured(std::array<float, 4> velocities) {
    FixedWheelFeedback<4> feedback{};
    for (int wheel = 0; wheel < 4; ++wheel) {
        feedback.wheel_[wheel] = {velocities[wheel], true};
    }
    return feedback;
}
static void axis(Twist& twist, int index, float value) {
    if (index == 0) twist.vx_ = value;
    if (index == 1) twist.vy_ = value;
    if (index == 2) twist.wz_ = value;
}
static void inverse_ok(const m::InverseResult& result) {
    CHECK(result.request_status_ == m::RequestStatus::compatible);
    CHECK(result.geometry_status_ == m::GeometryStatus::valid);
    CHECK(result.numerics_status_ == m::InverseNumericsStatus::valid);
    CHECK(result.output_status_ == m::InverseOutputStatus::valid);
    CHECK(result.wheel_speeds_);
    CHECK(result.wheel_speeds_->count_ == 4);
}
static void forward_ok(const m::ForwardResult& result) {
    CHECK(result.feedback_report_);
    CHECK(result.feedback_report_->front_left_ == m::WheelFeedbackStatus::finite_measurement);
    CHECK(result.feedback_report_->front_right_ == m::WheelFeedbackStatus::finite_measurement);
    CHECK(result.feedback_report_->rear_left_ == m::WheelFeedbackStatus::finite_measurement);
    CHECK(result.feedback_report_->rear_right_ == m::WheelFeedbackStatus::finite_measurement);
    CHECK(result.geometry_status_ == m::GeometryStatus::valid);
    CHECK(result.numerics_status_ == m::ForwardNumericsStatus::valid);
    CHECK(result.output_status_ == m::ForwardOutputStatus::valid);
    CHECK(result.twist_);
}
static void test_nominal() {
    for (m::Geometry g : {m::Geometry{0.25f, 0.5f, 0.125f},
                         {0.16f, 0.09f, 0.03f}, {0.42f, 0.71f, 0.21f}}) {
        const m::KinematicsSolver solver{g};
        for (int i = -6; i <= 6; ++i) {
            for (int j = -5; j <= 5; ++j) {
                for (int k = -4; k <= 4; ++k) {
                    const Twist request{i * 0.13f, j * 0.17f, k * 0.23f};
                    const std::array<float, 4> w{
                        i * 0.19f + j * 0.04f, j * 0.23f - k * 0.07f,
                        k * 0.31f + i * 0.11f, (i - j + k) * 0.17f};
                    const auto result = solver.solve({request}, measured(w), 0.01f);
                    inverse_ok(result.inverse_);
                    forward_ok(result.forward_);
                    // Independent double equations from wheel positions and roller constraints.
                    const double x[] = {g.half_wheelbase_, g.half_wheelbase_,
                                        -g.half_wheelbase_, -g.half_wheelbase_};
                    const double y[] = {g.half_track_width_, -g.half_track_width_,
                                        g.half_track_width_, -g.half_track_width_};
                    const double normal_y[] = {-1, 1, 1, -1};
                    for (int wheel = 0; wheel < 4; ++wheel) {
                        const double vx = double(request.vx_) - double(request.wz_) * y[wheel];
                        const double vy = double(request.vy_) + double(request.wz_) * x[wheel];
                        near(result.inverse_.wheel_speeds_->values_[wheel],
                             (vx + normal_y[wheel] * vy) / double(g.wheel_radius_));
                    }
                    CHECK(result.inverse_.wheel_speeds_->values_[4] == 0);
                    CHECK(result.inverse_.wheel_speeds_->values_[5] == 0);
                    // Feedback values are chosen independently of the inverse output.
                    const double radius = g.wheel_radius_;
                    near(result.forward_.twist_->vx_, radius * (double(w[0]) + w[1] + w[2] + w[3]) / 4);
                    near(result.forward_.twist_->vy_, radius * (-double(w[0]) + w[1] + w[2] - w[3]) / 4);
                    near(result.forward_.twist_->wz_, radius * (-double(w[0]) + w[1] - w[2] + w[3])
                         / (4 * (double(g.half_wheelbase_) + g.half_track_width_)));
                }
            }
        }
    }
    const m::KinematicsSolver solver{{0.25f, 0.5f, 0.125f}};
    const std::array<std::array<float, 4>, 3> anchors{{
        {{8, 8, 8, 8}}, {{-8, 8, 8, -8}}, {{-6, 6, -6, 6}}}};
    for (int index = 0; index < 3; ++index) {
        Twist request{};
        axis(request, index, 1);
        const auto result = solver.solve({request}, measured(anchors[index]), 0);
        inverse_ok(result.inverse_);
        forward_ok(result.forward_);
        for (int wheel = 0; wheel < 4; ++wheel)
            near(result.inverse_.wheel_speeds_->values_[wheel], anchors[index][wheel]);
        near(result.forward_.twist_->vx_, request.vx_);
        near(result.forward_.twist_->vy_, request.vy_);
        near(result.forward_.twist_->wz_, request.wz_);
    }
}
static void test_request_and_feedback() {
    const m::KinematicsSolver solver{{0.25f, 0.5f, 0.125f}};
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const float inf = std::numeric_limits<float>::infinity();
    for (int index = 0; index < 3; ++index) {
        for (float dirty : {nan, inf, -inf}) {
            Twist request{};
            axis(request, index, dirty);
            const auto result = solver.solve({request}, measured({1, 2, 4, 8}), 0);
            CHECK(result.inverse_.request_status_ == m::RequestStatus::non_finite);
            CHECK(!result.inverse_.geometry_status_);
            CHECK(!result.inverse_.numerics_status_);
            CHECK(!result.inverse_.output_status_);
            CHECK(!result.inverse_.wheel_speeds_);
            forward_ok(result.forward_);
        }
    }
    for (float lateral : {-1.0f, 1.0f, -0.0f, std::numeric_limits<float>::denorm_min()}) {
        inverse_ok(solver.solve({{0, lateral, 0}}, measured({0, 0, 0, 0}), 0).inverse_);
    }
    const m::WheelFeedbackStatus states[] = {
        m::WheelFeedbackStatus::missing_measurement, m::WheelFeedbackStatus::non_finite,
        m::WheelFeedbackStatus::finite_measurement};
    for (int combination = 0; combination < 81; ++combination) {
        auto feedback = measured({1, 2, 4, 8});
        int value = combination;
        std::array<m::WheelFeedbackStatus, 4> expected{};
        bool complete = true;
        for (int wheel = 0; wheel < 4; ++wheel) {
            const int state = value % 3;
            value /= 3;
            expected[wheel] = states[state];
            feedback.wheel_[wheel].has_meas_ = state != 0;
            if (state != 2) feedback.wheel_[wheel].velocity_ = nan;
            complete = complete && state == 2;
        }
        const auto result = solver.solve({{1, 2, 3}}, feedback, 0);
        inverse_ok(result.inverse_);
        CHECK(result.forward_.feedback_report_);
        const auto& report = *result.forward_.feedback_report_;
        CHECK(report.front_left_ == expected[0]);
        CHECK(report.front_right_ == expected[1]);
        CHECK(report.rear_left_ == expected[2]);
        CHECK(report.rear_right_ == expected[3]);
        CHECK(result.forward_.geometry_status_.has_value() == complete);
        CHECK(result.forward_.numerics_status_.has_value() == complete);
        CHECK(result.forward_.output_status_.has_value() == complete);
        CHECK(result.forward_.twist_.has_value() == complete);
    }
    for (int wheel = 0; wheel < 4; ++wheel) {
        for (float dirty : {inf, -inf}) {
            auto feedback = measured({1, 2, 4, 8});
            feedback.wheel_[wheel].velocity_ = dirty;
            const auto result = solver.solve({{1, 2, 3}}, feedback, 0);
            CHECK(!result.forward_.twist_);
            inverse_ok(result.inverse_);
        }
    }
}
static void test_geometry_and_numerics() {
    const float max = std::numeric_limits<float>::max();
    const float tiny = std::numeric_limits<float>::denorm_min();
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const float inf = std::numeric_limits<float>::infinity();
    for (int dimension = 0; dimension < 3; ++dimension) {
        for (float dirty : {0.0f, -0.0f, -1.0f, nan, inf, -inf}) {
            m::Geometry g{0.25f, 0.5f, 0.125f};
            if (dimension == 0) g.half_wheelbase_ = dirty;
            if (dimension == 1) g.half_track_width_ = dirty;
            if (dimension == 2) g.wheel_radius_ = dirty;
            const auto expected = std::isfinite(dirty)
                ? m::GeometryStatus::non_positive : m::GeometryStatus::non_finite;
            const auto result = m::KinematicsSolver{g}.solve({{0, 0, 0}}, measured({0, 0, 0, 0}), 0);
            CHECK(result.inverse_.geometry_status_ == expected);
            CHECK(result.forward_.geometry_status_ == expected);
            CHECK(!result.inverse_.numerics_status_);
            CHECK(!result.inverse_.output_status_);
            CHECK(!result.inverse_.wheel_speeds_);
            CHECK(!result.forward_.numerics_status_);
            CHECK(!result.forward_.output_status_);
            CHECK(!result.forward_.twist_);
        }
    }
    using I = m::InverseNumericsStatus;
    using F = m::ForwardNumericsStatus;
    struct Case { m::Geometry geometry; I inverse; F forward; };
    const Case cases[] = {
        {{max, max, 1}, I::half_spacing_sum_non_finite, F::half_spacing_sum_non_finite},
        {{1, 1, tiny}, I::linear_coefficient_non_finite, F::valid},
        {{max / 4, max / 4, 0.25f}, I::angular_coefficient_non_finite, F::angular_denominator_non_finite},
        {{tiny, tiny, max / 4}, I::angular_coefficient_non_positive, F::valid},
        {{max / 4, max / 4, max / 4}, I::valid, F::angular_denominator_non_finite},
    };
    for (const auto& test : cases) {
        const auto result = m::KinematicsSolver{test.geometry}.solve({{0, 0, 0}}, measured({0, 0, 0, 0}), 0);
        CHECK(result.inverse_.geometry_status_ == m::GeometryStatus::valid);
        CHECK(result.forward_.geometry_status_ == m::GeometryStatus::valid);
        CHECK(result.inverse_.numerics_status_ == test.inverse);
        CHECK(result.forward_.numerics_status_ == test.forward);
        CHECK(result.inverse_.output_status_.has_value() == (test.inverse == I::valid));
        CHECK(result.inverse_.wheel_speeds_.has_value() == (test.inverse == I::valid));
        CHECK(result.forward_.output_status_.has_value() == (test.forward == F::valid));
        CHECK(result.forward_.twist_.has_value() == (test.forward == F::valid));
    }
    // An ideal yaw rate of 1/8 would otherwise collapse to zero with an infinite denominator.
    const m::Geometry huge{max / 4, max / 4, max / 4};
    const auto guarded = m::KinematicsSolver{huge}.solve({{0, 0, 0}}, measured({0, 0, 0, 1}), 0);
    CHECK(guarded.forward_.numerics_status_ == F::angular_denominator_non_finite);
    CHECK(!guarded.forward_.twist_);
    inverse_ok(guarded.inverse_);
    const auto rejected = m::KinematicsSolver{{nan, 0.5f, 0.125f}}.solve({{nan, 0, 0}}, {}, 0);
    CHECK(rejected.inverse_.request_status_ == m::RequestStatus::non_finite);
    CHECK(!rejected.inverse_.geometry_status_);
    CHECK(!rejected.forward_.geometry_status_);
    CHECK(rejected.forward_.feedback_report_->front_left_ == m::WheelFeedbackStatus::missing_measurement);
}
static void test_output_reports_and_overflow() {
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const float inf = std::numeric_limits<float>::infinity();
    const float max = std::numeric_limits<float>::max();
    WheelSpeeds wheels{};
    for (int count : {0, 1, 2, 3, 5, 6, 255}) {
        wheels.count_ = static_cast<uint8_t>(count);
        CHECK(m::check::check_inverse_output(wheels) == m::InverseOutputStatus::unexpected_wheel_count);
    }
    const m::InverseOutputStatus inverse_status[] = {
        m::InverseOutputStatus::front_left_non_finite, m::InverseOutputStatus::front_right_non_finite,
        m::InverseOutputStatus::rear_left_non_finite, m::InverseOutputStatus::rear_right_non_finite};
    for (int mask = 1; mask < 16; ++mask) {
        for (float dirty : {nan, inf, -inf}) {
            wheels = {};
            wheels.count_ = 4;
            int first = -1;
            for (int wheel = 0; wheel < 4; ++wheel) {
                if ((mask & (1 << wheel)) != 0) {
                    wheels.values_[wheel] = dirty;
                    if (first < 0) first = wheel;
                }
            }
            CHECK(m::check::check_inverse_output(wheels) == inverse_status[first]);
        }
    }
    wheels = {};
    wheels.count_ = 4;
    wheels.values_[4] = nan;
    wheels.values_[5] = inf;
    CHECK(m::check::check_inverse_output(wheels) == m::InverseOutputStatus::valid);
    const m::ForwardOutputStatus forward_status[] = {
        m::ForwardOutputStatus::vx_non_finite, m::ForwardOutputStatus::vy_non_finite,
        m::ForwardOutputStatus::wz_non_finite};
    for (int mask = 1; mask < 8; ++mask) {
        for (float dirty : {nan, inf, -inf}) {
            Twist twist{};
            int first = -1;
            for (int index = 0; index < 3; ++index) {
                if ((mask & (1 << index)) != 0) {
                    axis(twist, index, dirty);
                    if (first < 0) first = index;
                }
            }
            CHECK(m::check::check_forward_output(twist) == forward_status[first]);
        }
    }
    const m::KinematicsSolver inverse_solver{{0.25f, 0.5f, 0.125f}};
    for (int index = 0; index < 3; ++index) {
        Twist twist{};
        axis(twist, index, max);
        const auto result = inverse_solver.solve({twist}, measured({0, 0, 0, 0}), 0);
        CHECK(result.inverse_.numerics_status_ == m::InverseNumericsStatus::valid);
        CHECK(result.inverse_.output_status_ == m::InverseOutputStatus::front_left_non_finite);
        CHECK(!result.inverse_.wheel_speeds_);
        forward_ok(result.forward_);
    }
    const std::array<std::array<float, 4>, 3> overflowing{{
        {{max, max, max, max}}, {{0, 0, max, -max}},
        {{-max / 2, max / 2, -max / 2, max / 2}}}};
    for (int index = 0; index < 3; ++index) {
        const auto result = m::KinematicsSolver{{0.25f, 0.5f, 1}}.solve(
            {{0, 0, 0}}, measured(overflowing[index]), 0);
        CHECK(result.forward_.numerics_status_ == m::ForwardNumericsStatus::valid);
        CHECK(result.forward_.output_status_ == forward_status[index]);
        CHECK(!result.forward_.twist_);
        inverse_ok(result.inverse_);
    }
}
static void test_solver_copy_and_assignment() {
    m::Geometry geometry{0.25f, 0.5f, 0.125f};
    const m::KinematicsSolver source{geometry};
    const m::KinematicsSolver copied{source};
    m::KinematicsSolver assigned{{1.0f, 1.0f, 0.25f}};
    assigned = source;
    geometry = {0, 0, 0};

    // Owned geometry and kinematics parameters must remain consistent after copying.
    const m::KinematicsSolver* solvers[] = {&source, &copied, &assigned};
    for (const m::KinematicsSolver* solver : solvers) {
        const auto result = solver->solve({{1, 2, 4}}, measured({1, 2, 4, 8}), 0);
        inverse_ok(result.inverse_);
        forward_ok(result.forward_);
        // Independent anchors: spacing sum 0.75 m and wheel radius 0.125 m.
        const double expected_wheels[] = {-32, 48, 0, 16};
        for (int wheel = 0; wheel < 4; ++wheel)
            near(result.inverse_.wheel_speeds_->values_[wheel], expected_wheels[wheel]);
        near(result.forward_.twist_->vx_, 15.0 / 32);
        near(result.forward_.twist_->vy_, -3.0 / 32);
        near(result.forward_.twist_->wz_, 5.0 / 24);
    }
}
static void test_owned_geometry_status() {
    const float nan = std::numeric_limits<float>::quiet_NaN();
    for (float wheelbase : {0.25f, 0.0f, nan}) {
        m::Geometry geometry{wheelbase, 0.5f, 0.125f};
        const auto expected = !std::isfinite(wheelbase) ? m::GeometryStatus::non_finite
            : wheelbase <= 0 ? m::GeometryStatus::non_positive : m::GeometryStatus::valid;
        const m::KinematicsSolver source{geometry};
        const m::KinematicsSolver copied{source};
        m::KinematicsSolver assigned{{1.0f, 1.0f, 0.25f}};
        assigned = source;
        geometry = {2.0f, 2.0f, 1.0f};

        const m::KinematicsSolver* solvers[] = {&source, &copied, &assigned};
        for (const m::KinematicsSolver* solver : solvers) {
            for (int repeat = 0; repeat < 3; ++repeat) {
                const auto result = solver->solve({{1, 2, 4}}, measured({1, 2, 4, 8}), 0);
                CHECK(result.inverse_.geometry_status_ == expected);
                CHECK(result.forward_.geometry_status_ == expected);
                const bool valid = expected == m::GeometryStatus::valid;
                CHECK(result.inverse_.wheel_speeds_.has_value() == valid);
                CHECK(result.forward_.twist_.has_value() == valid);
                if (valid) {
                    const double wheels[] = {-32, 48, 0, 16};
                    for (int wheel = 0; wheel < 4; ++wheel)
                        near(result.inverse_.wheel_speeds_->values_[wheel], wheels[wheel]);
                    near(result.forward_.twist_->vx_, 15.0 / 32);
                    near(result.forward_.twist_->vy_, -3.0 / 32);
                    near(result.forward_.twist_->wz_, 5.0 / 24);
                } else {
                    CHECK(!result.inverse_.numerics_status_);
                    CHECK(!result.forward_.numerics_status_);
                    CHECK(!result.inverse_.output_status_);
                    CHECK(!result.forward_.output_status_);
                }
                // A saved geometry status is reported only when the branch reaches it.
                const auto skipped = solver->solve({{nan, 0, 0}}, {}, 0);
                CHECK(skipped.inverse_.request_status_ == m::RequestStatus::non_finite);
                CHECK(!skipped.inverse_.geometry_status_);
                CHECK(!skipped.forward_.geometry_status_);
                CHECK(!skipped.inverse_.wheel_speeds_ && !skipped.forward_.twist_);
            }
        }
    }
    m::KinematicsSolver valid{{0.25f, 0.5f, 0.125f}};
    m::KinematicsSolver invalid{{0, 0.5f, 0.125f}};
    valid = invalid;
    CHECK(valid.solve({{}}, measured({0, 0, 0, 0}), 0).inverse_.geometry_status_
          == m::GeometryStatus::non_positive);
    invalid = m::KinematicsSolver{{0.25f, 0.5f, 0.125f}};
    CHECK(invalid.solve({{}}, measured({0, 0, 0, 0}), 0).inverse_.wheel_speeds_);
    CHECK(invalid.solve({{}}, measured({0, 0, 0, 0}), 0).forward_.twist_);
}
static void test_core_and_recovery() {
    static_assert(std::is_same<m::KinematicsSolver::Request, TwistRequest>::value, "Request");
    static_assert(std::is_same<m::KinematicsSolver::Feedback, FixedWheelFeedback<4>>::value, "Feedback");
    static_assert(std::is_same<m::KinematicsSolver::Result, m::SolveResult>::value, "Result");
    m::Geometry geometry{0.25f, 0.5f, 0.125f};
    const m::KinematicsSolver solver{geometry};
    ControllerCore<m::KinematicsSolver> core{solver};
    geometry = {0, 0, 0};
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const float inf = std::numeric_limits<float>::infinity();
    for (float dt : {0.0f, -1.0f, nan, inf, -inf}) {
        const auto result = core.step({{1, 0, 0}}, measured({8, 8, 8, 8}), dt);
        inverse_ok(result.inverse_);
        forward_ok(result.forward_);
        near(result.inverse_.wheel_speeds_->values_[0], 8);
        near(result.forward_.twist_->vx_, 1);
    }
    for (int repeat = 0; repeat < 10; ++repeat) {
        const auto failed = core.step({{nan, 0, 0}}, {}, 0);
        CHECK(!failed.inverse_.wheel_speeds_);
        CHECK(!failed.forward_.twist_);
        const auto recovered = core.step({{0, 1, 0}}, measured({-8, 8, 8, -8}), 0);
        inverse_ok(recovered.inverse_);
        forward_ok(recovered.forward_);
        near(recovered.forward_.twist_->vy_, 1);
    }
    const m::InverseResult inverse{};
    const m::ForwardResult forward{};
    const m::FeedbackReport report{};
    CHECK(!inverse.request_status_ && !inverse.geometry_status_ && !inverse.numerics_status_);
    CHECK(!inverse.output_status_ && !inverse.wheel_speeds_);
    CHECK(!forward.feedback_report_ && !forward.geometry_status_ && !forward.numerics_status_);
    CHECK(!forward.output_status_ && !forward.twist_);
    CHECK(report.front_left_ == m::WheelFeedbackStatus::not_checked);
    CHECK(report.front_right_ == m::WheelFeedbackStatus::not_checked);
    CHECK(report.rear_left_ == m::WheelFeedbackStatus::not_checked);
    CHECK(report.rear_right_ == m::WheelFeedbackStatus::not_checked);
}
int main() {
    test_nominal();
    test_request_and_feedback();
    test_geometry_and_numerics();
    test_output_reports_and_overflow();
    test_solver_copy_and_assignment();
    test_owned_geometry_status();
    test_core_and_recovery();
    std::printf("PASS: Mecanum solver, %d checks\n", checks);
}
