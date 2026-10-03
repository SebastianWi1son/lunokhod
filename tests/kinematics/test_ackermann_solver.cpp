#include "ackermann_test_support.hpp"

#include <families/axle_steered/models/ackermann/check/geometry.hpp>
#include <families/axle_steered/models/ackermann/solve/inverse.hpp>
#include <families/axle_steered/models/ackermann/check/feedback.hpp>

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

int main() {
    test_inverse_stages();
    test_feedback_classification();
    std::printf("PASS: Ackermann checked solving, %d checks\n", checks);
}
