#include "ackermann_test_support.hpp"

#include <families/axle_steered/models/ackermann/solver/check/geometry.hpp>
#include <families/axle_steered/models/ackermann/solver/solve/inverse.hpp>
#include <families/axle_steered/models/ackermann/solver/check/feedback.hpp>
#include <families/axle_steered/models/ackermann/solver/check/tolerance.hpp>
#include <families/axle_steered/models/ackermann/solver/check/steering_feedback_domain.hpp>
#include <families/axle_steered/models/ackermann/solver/check/consistency.hpp>
#include <families/axle_steered/models/ackermann/solver/solve/forward.hpp>
#include <families/axle_steered/models/ackermann/solver/kinematics_solver.hpp>
#include <interfaces/controller_core.hpp>
#include <array>
#include <cstring>
#include <type_traits>

namespace ack = lunokhod::axle_steered::ackermann;
using lunokhod::axle_steered::CurvatureRequest;
using lunokhod::axle_steered::RequestFiniteStatus;
using namespace ackermann_test;

static ack::InverseResult inverse(CurvatureRequest request, ack::Geometry g = {2, 1.2f, 1, 0.2f}) {
    return ack::solve::solve_inverse(request, g, ack::check::check_geometry(g), ack::Kinematics{g});
}

static void test_inverse_stages() {
    auto result = inverse({1.5f, 0.25f});
    CHECK(result.request_status_ == RequestFiniteStatus::finite);
    CHECK(result.geometry_status_ == ack::GeometryStatus::valid);
    CHECK(result.steering_status_ == ack::SteeringDomainStatus::within_domain);
    CHECK(result.numerics_status_ == ack::InverseNumericsStatus::valid);
    CHECK(result.output_status_ == ack::InverseOutputStatus::finite);
    CHECK(result.output_);
    near(result.output_->steer_fl_, 0.5317240672588056);
    near(result.output_->drive_rr_, 135.0 / 16.0);
    for (float dirty : {quiet_nan, inf, -inf}) {
        result = inverse({dirty, dirty}, {0, 0, 0, 0});
        CHECK(result.request_status_ == RequestFiniteStatus::speed_non_finite);
        CHECK(!result.geometry_status_ && !result.steering_status_ && !result.numerics_status_ && !result.output_status_ && !result.output_);
        result = inverse({0, dirty});
        CHECK(result.request_status_ == RequestFiniteStatus::curvature_non_finite);
        CHECK(!result.geometry_status_ && !result.output_);
    }
    for (int field = 0; field < 4; ++field) {
        for (float dirty : {0.0f, -1.0f, quiet_nan, inf, -inf}) {
            ack::Geometry g{2, 1.2f, 1, 0.2f};
            if (field == 0) g.wheelbase_ = dirty;
            if (field == 1) g.front_track_width_ = dirty;
            if (field == 2) g.rear_track_width_ = dirty;
            if (field == 3) g.wheel_radius_ = dirty;
            result = inverse({1, 0.25f}, g);
            CHECK(result.geometry_status_ == (std::isfinite(dirty) ? ack::GeometryStatus::non_positive : ack::GeometryStatus::non_finite));
            CHECK(!result.steering_status_ && !result.numerics_status_ && !result.output_status_ && !result.output_);
        }
    }
    for (float curvature : {-3.0f, -2.0f, 2.0f, 3.0f}) {
        result = inverse({0, curvature}, {2, 1, 1, 0.2f});
        CHECK(result.steering_status_ == ack::SteeringDomainStatus::outside_domain);
        CHECK(!result.numerics_status_ && !result.output_status_ && !result.output_);
    }
    struct Case { ack::Geometry g; CurvatureRequest request; ack::InverseNumericsStatus status; };
    const Case cases[] = {
        {{1, tiny, 1, 1}, {0, 0}, ack::InverseNumericsStatus::front_half_track_non_positive},
        {{1, 1, tiny, 1}, {0, 0}, ack::InverseNumericsStatus::rear_half_track_non_positive},
        {{1, 0.5f, max, 1}, {0, 3}, ack::InverseNumericsStatus::rear_offset_non_finite},
        {{max, 0.5f, 1, 1}, {0, 2}, ack::InverseNumericsStatus::steering_numerator_non_finite},
        {{tiny, 1, 1, 1}, {0, 0.5f}, ack::InverseNumericsStatus::steering_numerator_underflow},
        {{max, 1, 1, 1}, {0, 0.5f}, ack::InverseNumericsStatus::steer_fl_not_representable},
        {{8e7f, 2, 1, 1}, {0, -0.5f}, ack::InverseNumericsStatus::steer_fr_not_representable},
        {{tiny, 2, 1, 1}, {0, std::nextafter(1.0f, 0.0f)}, ack::InverseNumericsStatus::steer_fr_not_representable},
        {{1, std::nextafter(2.0f, inf), 1, 1},
            {0, std::nextafter(std::nextafter(1.0f, 0.0f), 0.0f)}, ack::InverseNumericsStatus::steer_fl_denominator_non_positive},
        {{1, std::nextafter(2.0f, inf), 1, 1},
            {0, -std::nextafter(std::nextafter(1.0f, 0.0f), 0.0f)}, ack::InverseNumericsStatus::steer_fr_denominator_non_positive},
        {{1, 1, 2, 1}, {max, -0.5f}, ack::InverseNumericsStatus::drive_rl_numerator_non_finite},
        {{1, 1, 2, 1}, {max, 0.5f}, ack::InverseNumericsStatus::drive_rr_numerator_non_finite},
        {{1, 0.25f, 1.5f, 1}, {tiny, 1}, ack::InverseNumericsStatus::drive_rl_numerator_underflow},
        {{1, 0.25f, 1.5f, 1}, {tiny, -1}, ack::InverseNumericsStatus::drive_rr_numerator_underflow},
        {{1, 0.25f, 1, 2}, {2 * tiny, 1}, ack::InverseNumericsStatus::drive_rl_target_underflow},
        {{1, 0.25f, 1, 2}, {2 * tiny, -1}, ack::InverseNumericsStatus::drive_rr_target_underflow},
        {{1, 1, std::nextafter(2.0f, inf), 1},
            {1, std::nextafter(std::nextafter(1.0f, 0.0f), 0.0f)}, ack::InverseNumericsStatus::drive_rl_factor_not_representable},
        {{1, 1, std::nextafter(2.0f, inf), 1},
            {1, -std::nextafter(std::nextafter(1.0f, 0.0f), 0.0f)}, ack::InverseNumericsStatus::drive_rr_factor_not_representable},
    };
    for (const auto& c : cases) {
        result = inverse(c.request, c.g);
        CHECK(result.numerics_status_ == c.status);
        CHECK(!result.output_status_ && !result.output_);
    }
    result = inverse({max, 0}, {1, 1, 1, 0.5f});
    CHECK(result.output_status_ == ack::InverseOutputStatus::drive_rl_non_finite);
    CHECK(!result.output_);
    // A wide rear track may require a reversing inner rear wheel; this is not clamped.
    result = inverse({1, 1}, {1, 0.25f, 4, 1});
    CHECK(result.output_);
    near(result.output_->drive_rl_, -1);
    near(result.output_->drive_rr_, 3);
    // Curvature placing the turn center exactly on a rear wheel legitimately stops it.
    result = inverse({1, 1}, {1, 0.25f, 2, 1});
    CHECK(result.output_ && result.output_->drive_rl_ == 0);
    near(result.output_->drive_rr_, 2);
    result = inverse({1, -1}, {1, 0.25f, 2, 1});
    CHECK(result.output_ && result.output_->drive_rr_ == 0);
    near(result.output_->drive_rl_, 2);
    CHECK(inverse({0, 1}, {1, 1, std::nextafter(2.0f, inf), 1}).output_);
    CHECK(inverse({0, 0.25f}).output_->steer_fl_ != 0);
}

static void test_feedback_classification() {
    using Pos = lunokhod::PosAxisFeedbackStatus;
    using Vel = lunokhod::VelAxisFeedbackStatus;
    const Pos pos_states[] = {Pos::missing_measurement, Pos::non_finite, Pos::finite_measurement};
    const Vel vel_states[] = {Vel::missing_measurement, Vel::non_finite, Vel::finite_measurement};
    const ack::FeedbackReport empty{};
    CHECK(empty.steer_fl_ == Pos::not_checked && empty.steer_fr_ == Pos::not_checked);
    CHECK(empty.drive_rl_ == Vel::not_checked && empty.drive_rr_ == Vel::not_checked);
    CHECK(!empty.complete());
    for (int sample = 0; sample < 81; ++sample) {
        const int states[] = {sample / 27, (sample / 9) % 3, (sample / 3) % 3, sample % 3};
        const auto value = [](int state) { return state == 2 ? -1.0f : quiet_nan; };
        const ack::AckermannFeedback feedback{
            {value(states[0]), states[0] != 0}, {value(states[1]), states[1] != 0},
            {value(states[2]), states[2] != 0}, {value(states[3]), states[3] != 0},
        };
        const auto report = ack::check::check_feedback(feedback);
        CHECK(report.steer_fl_ == pos_states[states[0]]);
        CHECK(report.steer_fr_ == pos_states[states[1]]);
        CHECK(report.drive_rl_ == vel_states[states[2]]);
        CHECK(report.drive_rr_ == vel_states[states[3]]);
        CHECK(report.complete() == (sample == 80));
    }
}

static void test_consistency_checks() {
    CHECK(!ack::SteeringFeedbackDomainReport{}.within_domain());
    const ack::Geometry g{2, 1.2f, 1, 0.2f};
    const ack::ConsistencyTolerance tolerance{1e-5f, 1e-5f, 1e-5f, 1e-5f};
    CHECK(ack::check::check_tolerance(tolerance) == ack::ToleranceStatus::valid);
    CHECK(ack::check::check_tolerance({0, -0.0f, 0, 0}) == ack::ToleranceStatus::valid);
    for (int field = 0; field < 4; ++field) {
        for (float dirty : {-1.0f, quiet_nan, inf, -inf}) {
            auto t = tolerance;
            if (field == 0) t.curvature_absolute_ = dirty;
            if (field == 1) t.curvature_relative_ = dirty;
            if (field == 2) t.lateral_velocity_absolute_ = dirty;
            if (field == 3) t.lateral_velocity_relative_ = dirty;
            CHECK(ack::check::check_tolerance(t) == (std::isfinite(dirty) ? ack::ToleranceStatus::negative : ack::ToleranceStatus::non_finite));
        }
    }
    CHECK(ack::check::check_tolerance({-1, quiet_nan, 0, 0}) == ack::ToleranceStatus::non_finite);
    const ack::ForwardInput measured{0.5317240673f, 0.4101273405f, 6.5625f, 8.4375f};
    const ack::ForwardOutput candidate{{1.5f, 0, 0.375f}, measured.steer_fl_, measured.steer_fr_};
    CHECK(ack::check::check_steering_feedback_domain(measured, g).within_domain());
    const auto report = ack::check::check_consistency(measured, candidate, g, tolerance);
    CHECK(report.within_tolerance());
    near(report.curvature_fl_, 0.25);
    near(report.curvature_fr_, 0.25);
    near(report.lateral_velocity_fl_, 0);
    near(report.lateral_velocity_fr_, 0);
    // Same front angle on a finite-track axle is generally not Ackermann steering.
    auto inconsistent = measured;
    inconsistent.steer_fr_ = inconsistent.steer_fl_;
    const auto moving = ack::check::check_consistency(inconsistent, candidate, g, tolerance);
    CHECK(!moving.steering_within_tolerance_ && !moving.rolling_fr_within_tolerance_);
    const auto stopped = ack::check::check_consistency(inconsistent, {{0, 0, 0}, 0, 0}, g, tolerance);
    CHECK(!stopped.steering_within_tolerance_);
    CHECK(stopped.rolling_fl_within_tolerance_ && stopped.rolling_fr_within_tolerance_);
    // Consistent steering does not make conflicting drive motion consistent.
    const auto wrong_drive = ack::check::check_consistency(measured, {{1.5f, 0, 0}, 0, 0}, g, tolerance);
    CHECK(wrong_drive.steering_within_tolerance_);
    CHECK(!wrong_drive.rolling_fl_within_tolerance_ && !wrong_drive.rolling_fr_within_tolerance_);
    using Domain = ack::SteeringFeedbackDomainStatus;
    const float half_pi = float(std::acos(-1.0) * 0.5);
    for (float angle : {half_pi, -half_pi, 3.0f, -3.0f, max}) {
        const auto domain = ack::check::check_steering_feedback_domain({angle, angle, 0, 0}, g);
        CHECK(domain.steer_fl_ == Domain::angle_outside_domain);
        CHECK(domain.steer_fr_ == Domain::angle_outside_domain);
    }
    const auto sharp = ack::check::check_steering_feedback_domain({-1.4f, 1.4f, 0, 0}, {0.1f, 1, 1, 1});
    CHECK(sharp.steer_fl_ == Domain::curvature_outside_domain);
    CHECK(sharp.steer_fr_ == Domain::curvature_outside_domain);
    // Explicit absolute and relative tolerances have inclusive boundaries.
    const ack::ForwardInput zero_steer{0, 0, 0, 0};
    const ack::ForwardOutput turning{{0, 0, 1}, 0, 0};
    CHECK(ack::check::check_consistency(zero_steer, turning, {2, 1, 1, 1}, {0, 0, 2, 0}).within_tolerance());
    CHECK(!ack::check::check_consistency(zero_steer, turning, {2, 1, 1, 1}, {0, 0, std::nextafter(2.0f, 0.0f), 0}).within_tolerance());
    CHECK(ack::check::check_consistency(zero_steer, turning, {2, 1, 1, 1}, {0, 0, 0, 1}).within_tolerance());
}

static ack::AckermannFeedback measured_feedback(ack::ForwardInput input = {0.5317240673f, 0.4101273405f, 6.5625f, 8.4375f}) {
    return {{input.steer_fl_, true}, {input.steer_fr_, true},
            {input.drive_rl_, true}, {input.drive_rr_, true}};
}

static ack::ForwardResult forward(const ack::AckermannFeedback& measured,
                                 ack::Geometry g = {2, 1.2f, 1, 0.2f},
                                 ack::ConsistencyTolerance tolerance = {1e-5f, 1e-5f, 1e-5f, 1e-5f}) {
    return ack::solve::solve_forward(measured, g, ack::check::check_geometry(g),
        tolerance, ack::check::check_tolerance(tolerance), ack::Kinematics{g});
}

static void test_forward_stages() {
    auto result = forward(measured_feedback());
    CHECK(result.feedback_report_->complete());
    CHECK(result.geometry_status_ == ack::GeometryStatus::valid);
    CHECK(result.tolerance_status_ == ack::ToleranceStatus::valid);
    CHECK(result.steering_report_->within_domain());
    CHECK(result.numerics_status_ == ack::ForwardNumericsStatus::valid);
    CHECK(result.output_status_ == ack::ForwardOutputStatus::finite);
    CHECK(result.consistency_report_->within_tolerance());
    CHECK(result.output_);
    near(result.output_->twist_.vx_, 1.5);
    near(result.output_->twist_.wz_, 0.375);
    near(result.output_->steer_fl_, 0.5317240672588056);
    for (int field = 0; field < 4; ++field) {
        for (float dirty : {quiet_nan, inf, -inf}) {
            auto feedback = measured_feedback();
            if (field == 0) feedback.steer_fl_.position_ = dirty;
            if (field == 1) feedback.steer_fr_.position_ = dirty;
            if (field == 2) feedback.drive_rl_.velocity_ = dirty;
            if (field == 3) feedback.drive_rr_.velocity_ = dirty;
            result = forward(feedback);
            CHECK(!result.feedback_report_->complete());
            CHECK(!result.geometry_status_ && !result.tolerance_status_ && !result.steering_report_);
            CHECK(!result.numerics_status_ && !result.output_status_ && !result.consistency_report_ && !result.output_);
        }
    }
    result = forward({});
    CHECK(!result.geometry_status_ && !result.output_);
    result = forward(measured_feedback(), {0, 1, 1, 1}, {quiet_nan, 0, 0, 0});
    CHECK(result.geometry_status_ == ack::GeometryStatus::non_positive);
    CHECK(!result.tolerance_status_ && !result.output_);
    result = forward(measured_feedback(), {2, 1.2f, 1, 0.2f}, {-1, 0, 0, 0});
    CHECK(result.tolerance_status_ == ack::ToleranceStatus::negative);
    CHECK(!result.steering_report_ && !result.output_);
    result = forward(measured_feedback({2, -2, 0, 0}));
    CHECK(result.steering_report_->steer_fl_ == ack::SteeringFeedbackDomainStatus::angle_outside_domain);
    CHECK(result.steering_report_->steer_fr_ == ack::SteeringFeedbackDomainStatus::angle_outside_domain);
    CHECK(!result.numerics_status_ && !result.output_status_ && !result.consistency_report_ && !result.output_);
    struct Case { ack::Geometry g; float left; float right; ack::ForwardNumericsStatus status; };
    const Case cases[] = {
        {{1, 1, 1, max}, 2, 0, ack::ForwardNumericsStatus::drive_rl_velocity_non_finite},
        {{1, 1, 1, max}, 0, 2, ack::ForwardNumericsStatus::drive_rr_velocity_non_finite},
        {{1, 1, 1, 0.5f}, tiny, 0, ack::ForwardNumericsStatus::drive_rl_velocity_underflow},
        {{1, 1, 1, 0.5f}, 0, tiny, ack::ForwardNumericsStatus::drive_rr_velocity_underflow},
        {{1, 1, 1, 1}, max, max, ack::ForwardNumericsStatus::velocity_sum_non_finite},
        {{1, 1, 1, 1}, tiny, 0, ack::ForwardNumericsStatus::speed_underflow},
        {{1, 1, 1, 1}, -max, max, ack::ForwardNumericsStatus::velocity_difference_non_finite},
        {{1, 1, max, 1}, -tiny, tiny, ack::ForwardNumericsStatus::yaw_rate_underflow},
    };
    for (const auto& c : cases) {
        result = forward(measured_feedback({0, 0, c.left, c.right}), c.g);
        CHECK(result.numerics_status_ == c.status);
        CHECK(!result.output_status_ && !result.consistency_report_ && !result.output_);
    }
    result = forward(measured_feedback({0, 0, -1, 1}), {1, 1, tiny, 1});
    CHECK(result.output_status_ == ack::ForwardOutputStatus::wz_non_finite);
    CHECK(!result.consistency_report_ && !result.output_);
    result = forward(measured_feedback({0.5317240673f, 0.5317240673f, 0, 0}));
    CHECK(result.output_status_ == ack::ForwardOutputStatus::finite);
    CHECK(!result.consistency_report_->steering_within_tolerance_ && !result.output_);
    CHECK(result.consistency_report_->rolling_fl_within_tolerance_ && result.consistency_report_->rolling_fr_within_tolerance_);
    result = forward(measured_feedback({0.5317240673f, 0.4101273405f, 7.5f, 7.5f}));
    CHECK(result.consistency_report_->steering_within_tolerance_);
    CHECK(!result.consistency_report_->rolling_fl_within_tolerance_ && !result.consistency_report_->rolling_fr_within_tolerance_);
    CHECK(!result.output_);
    result = forward(measured_feedback({0.5317240673f, 0.4101273405f, 0, 0}));
    CHECK(result.output_);
    CHECK(result.output_->steer_fl_ != 0 && result.output_->steer_fr_ != 0);
    CHECK(result.output_->twist_.vx_ == 0 && result.output_->twist_.wz_ == 0);
    const ack::ForwardOutputStatus expected[] = {ack::ForwardOutputStatus::vx_non_finite,
        ack::ForwardOutputStatus::vy_non_finite, ack::ForwardOutputStatus::wz_non_finite,
        ack::ForwardOutputStatus::steer_fl_non_finite, ack::ForwardOutputStatus::steer_fr_non_finite};
    for (int field = 0; field < 5; ++field) {
        for (float dirty : {quiet_nan, inf, -inf}) {
            ack::ForwardOutput output{{0, 0, 0}, 0, 0};
            if (field == 0) output.twist_.vx_ = dirty;
            if (field == 1) output.twist_.vy_ = dirty;
            if (field == 2) output.twist_.wz_ = dirty;
            if (field == 3) output.steer_fl_ = dirty;
            if (field == 4) output.steer_fr_ = dirty;
            CHECK(ack::check::check_forward_output(output) == expected[field]);
        }
    }
}

static ack::AckermannFeedback independent_fixture(const ack::Geometry& g, float speed, float curvature) {
    // Independently construct wheel-point velocities at unit signed forward speed.
    // No production inverse/forward implementation is called here.
    const double angular = double(speed) * curvature;
    const double y_fl = double(g.front_track_width_) / 2;
    const double qy = double(g.wheelbase_) * curvature;
    return {
        {float(std::atan2(qy, 1 - double(curvature) * y_fl)), true},
        {float(std::atan2(qy, 1 + double(curvature) * y_fl)), true},
        {float((double(speed) - angular * double(g.rear_track_width_) / 2) / g.wheel_radius_), true},
        {float((double(speed) + angular * double(g.rear_track_width_) / 2) / g.wheel_radius_), true},
    };
}

static void test_solver_grid() {
    const ack::ConsistencyTolerance tolerance{1e-5f, 1e-5f, 1e-5f, 1e-5f};
    for (const ack::Geometry g : {ack::Geometry{2, 1.2f, 1, 0.2f},
                                ack::Geometry{0.3f, 0.2f, 0.25f, 0.04f},
                                ack::Geometry{1, 0.25f, 4, 0.1f}}) {
        const ack::KinematicsSolver solver{g, tolerance};
        for (int i = -12; i <= 12; ++i) {
            for (int j = -12; j <= 12; ++j) {
                const float speed = i * 0.2f;
                const float curvature = j * 0.05f;
                const auto feedback = independent_fixture(g, speed, curvature);
                const CurvatureRequest request{1.5f, 0.25f}; // Deliberately independent of feedback.
                const std::array<float, 6> before{request.speed_, request.curvature_,
                    feedback.steer_fl_.position_, feedback.steer_fr_.position_,
                    feedback.drive_rl_.velocity_, feedback.drive_rr_.velocity_};
                const auto result = solver.solve(request, feedback, 0.01f);
                CHECK(result.inverse_.output_ && result.forward_.output_);
                CHECK(result.forward_.consistency_report_->within_tolerance());
                near(result.forward_.output_->twist_.vx_, speed);
                near(result.forward_.output_->twist_.vy_, 0);
                near(result.forward_.output_->twist_.wz_, double(speed) * curvature);
                CHECK(result.forward_.output_->steer_fl_ == feedback.steer_fl_.position_);
                CHECK(result.forward_.output_->steer_fr_ == feedback.steer_fr_.position_);
                // Inverse rear target verified independently of the observation path.
                near(double(result.inverse_.output_->drive_rl_) * g.wheel_radius_,
                     1.5 - 0.375 * double(g.rear_track_width_) / 2);
                near(double(result.inverse_.output_->drive_rr_) * g.wheel_radius_,
                     1.5 + 0.375 * double(g.rear_track_width_) / 2);
                const std::array<float, 6> after{request.speed_, request.curvature_,
                    feedback.steer_fl_.position_, feedback.steer_fr_.position_,
                    feedback.drive_rl_.velocity_, feedback.drive_rr_.velocity_};
                CHECK(std::memcmp(before.data(), after.data(), sizeof(float) * before.size()) == 0);
                CHECK(feedback.steer_fl_.has_meas_ && feedback.steer_fr_.has_meas_
                      && feedback.drive_rl_.has_meas_ && feedback.drive_rr_.has_meas_);
            }
        }
    }
}

static void test_independent_branches() {
    const ack::KinematicsSolver solver{{2, 1.2f, 1, 0.2f}, {1e-5f, 1e-5f, 1e-5f, 1e-5f}};
    for (int sample = 0; sample < 81; ++sample) {
        const int states[] = {sample / 27, (sample / 9) % 3, (sample / 3) % 3, sample % 3};
        auto feedback = measured_feedback();
        feedback.steer_fl_.has_meas_ = states[0] != 0;
        feedback.steer_fr_.has_meas_ = states[1] != 0;
        feedback.drive_rl_.has_meas_ = states[2] != 0;
        feedback.drive_rr_.has_meas_ = states[3] != 0;
        if (states[0] != 2) feedback.steer_fl_.position_ = quiet_nan;
        if (states[1] != 2) feedback.steer_fr_.position_ = quiet_nan;
        if (states[2] != 2) feedback.drive_rl_.velocity_ = quiet_nan;
        if (states[3] != 2) feedback.drive_rr_.velocity_ = quiet_nan;
        const auto result = solver.solve({1.5f, 0.25f}, feedback, 0);
        CHECK(result.inverse_.output_);
        CHECK(result.forward_.output_.has_value() == (sample == 80));
        CHECK(result.forward_.geometry_status_.has_value() == (sample == 80));
        CHECK(result.forward_.consistency_report_.has_value() == (sample == 80));
    }
    for (CurvatureRequest invalid : {CurvatureRequest{quiet_nan, 0}, CurvatureRequest{0, 2}, CurvatureRequest{max, 0}}) {
        const auto result = solver.solve(invalid, measured_feedback(), 0);
        CHECK(!result.inverse_.output_ && result.forward_.output_);
    }
    auto result = solver.solve({1.5f, 0.25f}, measured_feedback({0.5f, 0.5f, 0, 0}), 0);
    CHECK(result.inverse_.output_ && !result.forward_.output_);
    CHECK(result.forward_.consistency_report_);
    const ack::KinematicsSolver invalid_tolerance{{2, 1.2f, 1, 0.2f}, {-1, 0, 0, 0}};
    result = invalid_tolerance.solve({1.5f, 0.25f}, measured_feedback(), 0);
    CHECK(result.inverse_.output_ && !result.forward_.output_);
    CHECK(result.forward_.tolerance_status_ == ack::ToleranceStatus::negative);
    // A failed preceding step must not leave stale payloads or reports.
    result = solver.solve({0, 2}, {}, 0);
    CHECK(!result.inverse_.output_ && !result.forward_.output_);
    CHECK(!result.forward_.geometry_status_ && !result.forward_.consistency_report_);
    result = solver.solve({1.5f, 0.25f}, measured_feedback(), 0);
    CHECK(result.inverse_.output_ && result.forward_.output_);
}

static void test_configuration_ownership_and_core() {
    static_assert(std::is_same_v<ack::KinematicsSolver::Request, CurvatureRequest>);
    static_assert(std::is_same_v<ack::KinematicsSolver::Feedback, ack::AckermannFeedback>);
    static_assert(std::is_same_v<ack::KinematicsSolver::Result, ack::SolveResult>);
    for (float length : {2.0f, 0.0f, quiet_nan}) {
        ack::Geometry g{length, 1.2f, 1, 0.2f};
        ack::ConsistencyTolerance t{1e-5f, 1e-5f, 1e-5f, 1e-5f};
        const ack::KinematicsSolver source{g, t};
        const ack::KinematicsSolver copied{source};
        ack::KinematicsSolver assigned{{1, 1, 1, 1}, {0, 0, 0, 0}};
        assigned = source;
        g = {1, 2, 3, 4};
        t = {quiet_nan, -1, -1, -1};
        const ack::GeometryStatus expected = length == 2 ? ack::GeometryStatus::valid
            : length == 0 ? ack::GeometryStatus::non_positive : ack::GeometryStatus::non_finite;
        for (const ack::KinematicsSolver* solver : {&source, &copied, static_cast<const ack::KinematicsSolver*>(&assigned)}) {
            for (int repeat = 0; repeat < 3; ++repeat) {
                const auto result = solver->solve({1.5f, 0.25f}, measured_feedback(), 0);
                CHECK(result.inverse_.geometry_status_ == expected);
                CHECK(result.forward_.geometry_status_ == expected);
                CHECK(result.inverse_.output_.has_value() == (length == 2));
                CHECK(result.forward_.output_.has_value() == (length == 2));
                if (length == 2) {
                    near(result.forward_.output_->twist_.vx_, 1.5);
                    near(result.forward_.output_->twist_.wz_, 0.375);
                    CHECK(result.forward_.tolerance_status_ == ack::ToleranceStatus::valid);
                }
                const auto skipped = solver->solve({quiet_nan, 0}, {}, 0);
                CHECK(!skipped.inverse_.geometry_status_ && !skipped.forward_.geometry_status_);
            }
        }
    }
    lunokhod::ControllerCore<ack::KinematicsSolver> core{ack::KinematicsSolver{{2, 1.2f, 1, 0.2f}, {1e-5f, 1e-5f, 1e-5f, 1e-5f}}};
    for (float dt : {0.01f, 0.0f, -1.0f, quiet_nan, inf}) {
        const auto result = core.step({1.5f, 0.25f}, measured_feedback(), dt);
        CHECK(result.inverse_.output_ && result.forward_.output_);
        near(result.inverse_.output_->drive_rr_, 135.0 / 16.0);
        near(result.forward_.output_->twist_.wz_, 0.375);
    }
    // Cached invalid tolerance also survives copy and assignment.
    const ack::KinematicsSolver invalid{{2, 1.2f, 1, 0.2f}, {0, quiet_nan, 0, 0}};
    const ack::KinematicsSolver copied{invalid};
    ack::KinematicsSolver assigned{{1, 1, 1, 1}, {0, 0, 0, 0}};
    assigned = invalid;
    for (const ack::KinematicsSolver* solver : {&invalid, &copied, static_cast<const ack::KinematicsSolver*>(&assigned)}) {
        const auto result = solver->solve({1.5f, 0.25f}, measured_feedback(), 0);
        CHECK(result.inverse_.output_ && !result.forward_.output_);
        CHECK(result.forward_.tolerance_status_ == ack::ToleranceStatus::non_finite);
    }
}

int main() {
    test_inverse_stages();
    test_feedback_classification();
    test_consistency_checks();
    test_forward_stages();
    test_solver_grid();
    test_independent_branches();
    test_configuration_ownership_and_core();
    std::printf("PASS: Ackermann checked solving, %d checks\n", checks);
}
