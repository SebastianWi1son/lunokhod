#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <type_traits>
#include <families/fixed_wheel/models/omni/solver/kinematics_solver.hpp>
#include <interfaces/kinematics_solver_interface.hpp>

namespace o = lunokhod::fixed_wheel::omni;
using lunokhod::Twist;
using lunokhod::fixed_wheel::FixedWheelFeedback;
static int checks = 0;
static void check(bool value, const char* expression, int line) {
    ++checks;
    if (!value) { std::fprintf(stderr, "FAIL line %d: %s\n", line, expression); std::exit(1); }
}
#define CHECK(x) check(bool(x), #x, __LINE__)
static void near(float actual, double expected) {
    CHECK(std::isfinite(actual));
    CHECK(std::abs(double(actual) - expected) <= 3e-5 * (1 + std::abs(expected)));
}
template<std::size_t N>
static FixedWheelFeedback<N> measured(const std::array<float, N>& speeds = {}) {
    FixedWheelFeedback<N> feedback{};
    for (std::size_t i = 0; i < N; ++i) feedback.wheel_[i] = {speeds[i], true};
    return feedback;
}
static void inverse_ok(const o::InverseResult& result) {
    CHECK(result.request_status_ == o::RequestStatus::compatible);
    CHECK(result.geometry_status_ == o::GeometryStatus::valid);
    CHECK(result.numerics_status_ == o::InverseNumericsStatus::valid);
    CHECK(result.output_report_);
    CHECK(result.output_report_->status_ == o::InverseOutputStatus::valid);
    CHECK(!result.output_report_->wheel_index_);
    CHECK(result.wheel_speeds_);
}
template<std::size_t N>
static void forward_ok(const o::ForwardResult<N>& result) {
    CHECK(result.feedback_report_);
    for (auto status : result.feedback_report_->wheel_)
        CHECK(status == o::WheelFeedbackStatus::finite_measurement);
    CHECK(result.geometry_status_ == o::GeometryStatus::valid);
    CHECK(result.numerics_status_ == o::ForwardNumericsStatus::valid);
    CHECK(result.output_status_ == o::ForwardOutputStatus::valid);
    CHECK(result.twist_);
}
// Independent double least-squares solution from tangent velocities at wheel points.
// This uses a general 3x3 elimination, not the production closed-form pseudoinverse.
static std::array<double, 3> eliminate(double (&augmented)[3][4]) {
    for (int column = 0; column < 3; ++column) {
        int pivot = column;
        for (int row = column + 1; row < 3; ++row)
            if (std::abs(augmented[row][column]) > std::abs(augmented[pivot][column])) pivot = row;
        CHECK(std::abs(augmented[pivot][column]) > 1e-12);
        for (int j = 0; j < 4; ++j) {
            const double value = augmented[column][j];
            augmented[column][j] = augmented[pivot][j];
            augmented[pivot][j] = value;
        }
        const double divisor = augmented[column][column];
        for (int j = column; j < 4; ++j) augmented[column][j] /= divisor;
        for (int row = 0; row < 3; ++row) {
            if (row == column) continue;
            const double factor = augmented[row][column];
            for (int j = column; j < 4; ++j) augmented[row][j] -= factor * augmented[column][j];
        }
    }
    return {augmented[0][3], augmented[1][3], augmented[2][3]};
}
template<std::size_t N>
static void nominal() {
    constexpr double pi = 3.1415926535897932384626433832795;
    for (float offset : {0.0f, -0.8f, 0.4f, 2.7f}) {
        for (o::Geometry g : {o::Geometry{0.5f, offset, 0.125f}, {0.17f, offset, 0.031f}}) {
            const o::KinematicsSolver<N> solver{g};
            for (int sample = -12; sample <= 12; ++sample) {
                const Twist request{sample * 0.13f, (sample + 3) * -0.17f, (sample - 2) * 0.23f};
                std::array<float, N> speeds{};
                for (std::size_t i = 0; i < N; ++i) speeds[i] = float(sample + int(i) * int(i)) * 0.37f;
                const auto result = solver.solve({request}, measured(speeds), 0.01f);
                inverse_ok(result.inverse_); forward_ok(result.forward_);
                CHECK(result.inverse_.wheel_speeds_->count_ == N);
                double normal[3][4]{};
                for (std::size_t i = 0; i < N; ++i) {
                    const double angle = 2 * pi * i / N + double(offset);
                    const double x = g.center_radius_ * std::cos(angle);
                    const double y = g.center_radius_ * std::sin(angle);
                    const double tx = -std::sin(angle), ty = std::cos(angle);
                    const double velocity_x = request.vx_ - request.wz_ * y;
                    const double velocity_y = request.vy_ + request.wz_ * x;
                    near(result.inverse_.wheel_speeds_->values_[i],
                         (tx * velocity_x + ty * velocity_y) / g.wheel_radius_);
                    const double row[] = {tx, ty, -tx * y + ty * x};
                    for (int a = 0; a < 3; ++a) {
                        for (int b = 0; b < 3; ++b) normal[a][b] += row[a] * row[b];
                        normal[a][3] += row[a] * double(g.wheel_radius_) * speeds[i];
                    }
                }
                for (std::size_t i = N; i < 6; ++i) CHECK(result.inverse_.wheel_speeds_->values_[i] == 0);
                const auto expected = eliminate(normal);
                near(result.forward_.twist_->vx_, expected[0]);
                near(result.forward_.twist_->vy_, expected[1]);
                near(result.forward_.twist_->wz_, expected[2]);
            }
        }
    }
    // Hand-derived circular anchors: identical wheel velocities mean pure yaw.
    const auto yaw = o::KinematicsSolver<N>{{0.5f, 0.3f, 0.125f}}.solve(
        {{0, 0, 2}}, measured<N>([] { std::array<float, N> w{}; w.fill(8); return w; }()), 0);
    inverse_ok(yaw.inverse_); forward_ok(yaw.forward_);
    for (std::size_t i = 0; i < N; ++i) near(yaw.inverse_.wheel_speeds_->values_[i], 8);
    near(yaw.forward_.twist_->vx_, 0); near(yaw.forward_.twist_->vy_, 0); near(yaw.forward_.twist_->wz_, 2);
}
template<std::size_t N>
static void stages_and_ownership() {
    static_assert(std::is_same_v<typename o::KinematicsSolver<N>::Request, lunokhod::TwistRequest>);
    static_assert(std::is_same_v<typename o::KinematicsSolver<N>::Feedback, FixedWheelFeedback<N>>);
    static_assert(std::is_same_v<typename o::KinematicsSolver<N>::Result, o::SolveResult<N>>);
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const float inf = std::numeric_limits<float>::infinity();
    const o::KinematicsSolver<N> solver{{0.5f, 0, 0.125f}};
    for (int axis = 0; axis < 3; ++axis) {
        for (float dirty : {nan, inf, -inf}) {
            Twist request{};
            if (axis == 0) request.vx_ = dirty;
            if (axis == 1) request.vy_ = dirty;
            if (axis == 2) request.wz_ = dirty;
            const auto result = solver.solve({request}, measured<N>(), 0);
            CHECK(result.inverse_.request_status_ == o::RequestStatus::non_finite);
            CHECK(!result.inverse_.geometry_status_ && !result.inverse_.numerics_status_);
            CHECK(!result.inverse_.output_report_ && !result.inverse_.wheel_speeds_);
            forward_ok(result.forward_);
        }
    }
    int combinations = 1;
    for (std::size_t i = 0; i < N; ++i) combinations *= 3;
    for (int mask = 0; mask < combinations; ++mask) {
        auto feedback = measured<N>();
        int digits = mask;
        for (std::size_t i = 0; i < N; ++i) {
            const int digit = digits % 3; digits /= 3;
            feedback.wheel_[i] = {digit == 2 ? 1.0f : nan, digit != 0};
        }
        const auto result = solver.solve({{1, 2, 3}}, feedback, 0);
        inverse_ok(result.inverse_);
        const bool complete = mask == combinations - 1;
        CHECK(result.forward_.feedback_report_);
        CHECK(result.forward_.geometry_status_.has_value() == complete);
        CHECK(result.forward_.numerics_status_.has_value() == complete);
        CHECK(result.forward_.output_status_.has_value() == complete);
        CHECK(result.forward_.twist_.has_value() == complete);
    }
    for (std::size_t wheel = 0; wheel < N; ++wheel) {
        for (float dirty : {inf, -inf}) {
            auto feedback = measured<N>(); feedback.wheel_[wheel].velocity_ = dirty;
            const auto result = solver.solve({{}}, feedback, 0);
            CHECK(result.forward_.feedback_report_->wheel_[wheel] == o::WheelFeedbackStatus::non_finite);
            CHECK(!result.forward_.geometry_status_ && !result.forward_.twist_);
            inverse_ok(result.inverse_);
        }
    }
    for (o::Geometry g : {o::Geometry{0.5f, 0.3f, 0.125f}, {0, 0, 1}, {1, nan, 1}, {1, 0, -1}}) {
        const auto expected = !std::isfinite(g.angle_offset_) ? o::GeometryStatus::non_finite
            : (g.center_radius_ <= 0 || g.wheel_radius_ <= 0) ? o::GeometryStatus::non_positive
            : o::GeometryStatus::valid;
        const o::KinematicsSolver<N> original{g};
        const o::KinematicsSolver<N> copied{original};
        o::KinematicsSolver<N> assigned{{2, 2, 2}}; assigned = original;
        g = {9, 9, 9};
        const o::KinematicsSolver<N>* instances[] = {&original, &copied, &assigned};
        for (const auto* current : instances) {
            const auto result = current->solve({{0, 0, 2}}, measured<N>(), 0);
            CHECK(result.inverse_.geometry_status_ == expected);
            CHECK(result.forward_.geometry_status_ == expected);
            if (expected == o::GeometryStatus::valid) {
                inverse_ok(result.inverse_); forward_ok(result.forward_);
                for (std::size_t i = 0; i < N; ++i) near(result.inverse_.wheel_speeds_->values_[i], 8);
            } else {
                CHECK(!result.inverse_.numerics_status_ && !result.inverse_.wheel_speeds_);
                CHECK(!result.forward_.numerics_status_ && !result.forward_.twist_);
            }
            const auto skipped = current->solve({{nan, 0, 0}}, {}, 0);
            CHECK(!skipped.inverse_.geometry_status_ && !skipped.forward_.geometry_status_);
        }
    }
    lunokhod::ControllerCore<o::KinematicsSolver<N>> core{solver};
    for (float dt : {0.01f, 0.0f, -1.0f, nan, inf, -inf}) {
        const auto failed = core.step({{nan, 0, 0}}, {}, dt);
        CHECK(!failed.inverse_.wheel_speeds_ && !failed.forward_.twist_);
        const auto recovered = core.step({{0, 0, 2}}, measured<N>(), dt);
        inverse_ok(recovered.inverse_); forward_ok(recovered.forward_);
        near(recovered.inverse_.wheel_speeds_->values_[0], 8);
    }
}
template<std::size_t N>
static void numerical_boundaries() {
    using I = o::InverseNumericsStatus; using F = o::ForwardNumericsStatus;
    const float max = std::numeric_limits<float>::max();
    const float tiny = std::numeric_limits<float>::denorm_min();
    struct Case { o::Geometry g; I inverse; F forward; };
    const Case cases[] = {
        {{1, 0, tiny}, I::linear_coefficient_non_finite, F::valid},
        {{tiny, 0, 8}, I::angular_coefficient_non_positive, F::valid},
        {{max / 2, 0, 0.25f}, I::angular_coefficient_non_finite, F::angular_denominator_non_finite},
        {{1, tiny, max}, I::linear_coefficient_underflow, F::valid},
        {{1, max, 1}, I::wheel_angle_resolution_lost, F::wheel_angle_resolution_lost},
        {{1, -max, 1}, I::wheel_angle_resolution_lost, F::wheel_angle_resolution_lost},
        {{max / 2, 0, 1}, I::valid, F::angular_denominator_non_finite},
    };
    for (const auto& item : cases) {
        const auto result = o::KinematicsSolver<N>{item.g}.solve({{}}, measured<N>(), 0);
        CHECK(result.inverse_.geometry_status_ == o::GeometryStatus::valid);
        CHECK(result.forward_.geometry_status_ == o::GeometryStatus::valid);
        CHECK(result.inverse_.numerics_status_ == item.inverse);
        CHECK(result.forward_.numerics_status_ == item.forward);
        CHECK(result.inverse_.wheel_speeds_.has_value() == (item.inverse == I::valid));
        CHECK(result.forward_.twist_.has_value() == (item.forward == F::valid));
        CHECK(result.inverse_.output_report_.has_value() == (item.inverse == I::valid));
        CHECK(result.forward_.output_status_.has_value() == (item.forward == F::valid));
    }
    // A finite zero from division by an infinite N*R must not be delivered.
    auto feedback = measured<N>(); feedback.wheel_[0].velocity_ = 1;
    const auto denominator = o::KinematicsSolver<N>{{max / 2, 0, 1}}.solve({{}}, feedback, 0);
    CHECK(denominator.forward_.numerics_status_ == F::angular_denominator_non_finite);
    CHECK(!denominator.forward_.twist_); inverse_ok(denominator.inverse_);

    feedback.wheel_[0].velocity_ = max;
    const auto product = o::KinematicsSolver<N>{{1, 0, 2}}.solve({{}}, feedback, 0);
    CHECK(product.forward_.numerics_status_ == F::linear_speed_non_finite);
    CHECK(!product.forward_.output_status_ && !product.forward_.twist_);
    inverse_ok(product.inverse_);
    feedback.wheel_[0].velocity_ = 0.25f;
    const auto underflow = o::KinematicsSolver<N>{{1, 0, tiny}}.solve({{}}, feedback, 0);
    CHECK(underflow.forward_.numerics_status_ == F::linear_speed_underflow);
    CHECK(!underflow.forward_.output_status_ && !underflow.forward_.twist_);
    for (auto& wheel : feedback.wheel_) wheel.velocity_ = max / 2;
    const auto accumulation = o::KinematicsSolver<N>{{1, 0, 1}}.solve({{}}, feedback, 0);
    CHECK(accumulation.forward_.numerics_status_ == F::accumulation_non_finite);
    CHECK(!accumulation.forward_.twist_); inverse_ok(accumulation.inverse_);

    feedback = measured<N>(); feedback.wheel_[0].velocity_ = max * 0.75f;
    const auto linear = o::KinematicsSolver<N>{{1, 0, 1}}.solve({{}}, feedback, 0);
    CHECK(linear.forward_.numerics_status_ == F::valid);
    CHECK(linear.forward_.output_status_ == o::ForwardOutputStatus::vy_non_finite);
    CHECK(!linear.forward_.twist_); inverse_ok(linear.inverse_);
    feedback = measured<N>(); feedback.wheel_[0].velocity_ = 1;
    const auto angular = o::KinematicsSolver<N>{{tiny, 0, 1}}.solve({{}}, feedback, 0);
    CHECK(angular.forward_.numerics_status_ == F::valid);
    CHECK(angular.forward_.output_status_ == o::ForwardOutputStatus::wz_non_finite);
    CHECK(!angular.forward_.twist_); inverse_ok(angular.inverse_);
    const auto inverse = o::KinematicsSolver<N>{{2, 0, 0.125f}}.solve({{0, 0, max}}, measured<N>(), 0);
    CHECK(inverse.inverse_.numerics_status_ == I::valid);
    CHECK(inverse.inverse_.output_report_->status_ == o::InverseOutputStatus::wheel_non_finite);
    CHECK(inverse.inverse_.output_report_->wheel_index_ == 0);
    CHECK(!inverse.inverse_.wheel_speeds_); forward_ok(inverse.forward_);
}
template<std::size_t N>
static void all() { nominal<N>(); stages_and_ownership<N>(); numerical_boundaries<N>(); }
int main() {
    all<3>(); all<4>(); all<5>(); all<6>();
    // Exact four-wheel tangent anchors for gamma=0: +y -> [8,0,-8,0].
    const o::KinematicsSolver<4> solver{{0.5f, 0, 0.125f}};
    const auto result = solver.solve({{0, 1, 0}}, measured<4>({8, 0, -8, 0}), 0);
    inverse_ok(result.inverse_); forward_ok(result.forward_);
    const double expected[] = {8, 0, -8, 0};
    for (int i = 0; i < 4; ++i) near(result.inverse_.wheel_speeds_->values_[i], expected[i]);
    near(result.forward_.twist_->vx_, 0); near(result.forward_.twist_->vy_, 1); near(result.forward_.twist_->wz_, 0);
    // The actual tangent coefficients are finite even though the unused 1/r overflows.
    const float radius = 2.5e-39f;
    const auto subnormal = o::KinematicsSolver<4>{{radius, 0.7853981634f, radius}}.solve(
        {{}}, measured<4>(), 0);
    inverse_ok(subnormal.inverse_); forward_ok(subnormal.forward_);
    std::printf("PASS: Omni solver, %d checks\n", checks);
}
