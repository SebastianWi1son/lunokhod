#include "ackermann_test_support.hpp"

#include <families/axle_steered/models/ackermann/check/geometry.hpp>
#include <families/axle_steered/models/ackermann/solve/inverse.hpp>
#include <families/axle_steered/models/ackermann/check/feedback.hpp>
#include <families/axle_steered/models/ackermann/check/tolerance.hpp>
#include <families/axle_steered/models/ackermann/check/steering_feedback_domain.hpp>
#include <families/axle_steered/models/ackermann/check/consistency.hpp>

namespace ack = lunokhod::axle_steered::ackermann;
using lunokhod::axle_steered::CurvatureRequest;
using lunokhod::axle_steered::RequestFiniteStatus;
using namespace ackermann_test;

static ack::InverseResult inverse(CurvatureRequest request, ack::Geometry g = {2, 1.2f, 1, 0.2f}) {
    return ack::solve::solve_inverse(request, g, ack::check::check_geometry(g), ack::Kinematic{g});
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
        {{1, 1, 2, 1}, {max, -0.5f}, ack::InverseNumericsStatus::drive_rl_numerator_non_finite},
        {{1, 1, 2, 1}, {max, 0.5f}, ack::InverseNumericsStatus::drive_rr_numerator_non_finite},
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

int main() {
    test_inverse_stages();
    test_feedback_classification();
    test_consistency_checks();
    std::printf("PASS: Ackermann checked solving, %d checks\n", checks);
}
