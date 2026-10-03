#include "ackermann_test_support.hpp"

#include <array>
#include <cstring>
#include <families/axle_steered/models/ackermann/solver/check/steering_domain.hpp>
#include <families/axle_steered/models/ackermann/kinematics/kinematics.hpp>

namespace ack = lunokhod::axle_steered::ackermann;
using lunokhod::axle_steered::CurvatureRequest;
using namespace ackermann_test;

static void test_domain() {
    // Power-of-two tracks have exactly representable boundary curvatures.
    for (int exponent = -20; exponent <= 20; ++exponent) {
        const float track = std::ldexp(1.0f, exponent);
        const float boundary = std::ldexp(2.0f, -exponent);
        const float inside = std::nextafter(boundary, 0.0f);
        const float outside = std::nextafter(boundary, inf);
        for (float sign : {-1.0f, 1.0f}) {
            for (float speed : {-3.0f, 0.0f, 3.0f}) {
                const ack::Geometry geometry{2, track, 1, 0.2f};
                const CurvatureRequest requests[] = {
                    {speed, sign * inside}, {speed, sign * boundary},
                    {speed, sign * outside}, {speed, sign * 0.0f},
                };
                const ack::SteeringDomainStatus expected[] = {
                    ack::SteeringDomainStatus::within_domain,
                    ack::SteeringDomainStatus::outside_domain,
                    ack::SteeringDomainStatus::outside_domain,
                    ack::SteeringDomainStatus::within_domain,
                };
                for (int i = 0; i < 4; ++i) {
                    CHECK(ack::check::check_steering_domain(requests[i], geometry) == expected[i]);
                }
            }
        }
    }
    // Neither speed nor the other valid dimensions determine this domain.
    for (float dimension : {tiny, 1.0f, max}) {
        const ack::Geometry g{dimension, 1, dimension, dimension};
        const CurvatureRequest request{0, 1};
        const std::array<float, 6> before{request.speed_, request.curvature_,
            g.wheelbase_, g.front_track_width_, g.rear_track_width_, g.wheel_radius_};
        CHECK(ack::check::check_steering_domain(request, g) == ack::SteeringDomainStatus::within_domain);
        const std::array<float, 6> after{request.speed_, request.curvature_,
            g.wheelbase_, g.front_track_width_, g.rear_track_width_, g.wheel_radius_};
        CHECK(std::memcmp(before.data(), after.data(), sizeof(float) * before.size()) == 0);
    }
    // Widening avoids overflow and loss of a subnormal half-track.
    CHECK(ack::check::check_steering_domain({0, max}, {1, max, 1, 1})
          == ack::SteeringDomainStatus::outside_domain);
    CHECK(ack::check::check_steering_domain({0, max}, {1, tiny, 1, 1})
          == ack::SteeringDomainStatus::within_domain);
}

static void test_inverse() {
    const ack::Geometry anchor{2, 1.2f, 1, 0.2f};
    const ack::Kinematics model{anchor};
    const auto output = model.inverse_kinematics({1.5f, 0.25f});
    // Hand-derived rational fixture: tan(FL)=10/17, tan(FR)=10/23.
    near(output.steer_fl_, 0.5317240672588056);
    near(output.steer_fr_, 0.4101273405414910);
    near(output.drive_rl_, 105.0 / 16.0);
    near(output.drive_rr_, 135.0 / 16.0);
    for (const ack::Geometry g : {anchor, ack::Geometry{0.3f, 0.2f, 0.25f, 0.04f},
                                 ack::Geometry{1, 0.25f, 4, 0.1f}}) {
        const ack::Kinematics kinematics{g};
        for (int i = -12; i <= 12; ++i) {
            const float curvature = i * 0.05f;
            for (float speed : {-2.0f, -0.0f, 0.0f, 1.5f}) {
                const auto targets = kinematics.inverse_kinematics({speed, curvature});
                const double yaw = double(speed) * curvature;
                // Independent rigid-body point velocities, not an inverse call as oracle.
                near(double(targets.drive_rl_) * g.wheel_radius_,
                     double(speed) - yaw * double(g.rear_track_width_) / 2);
                near(double(targets.drive_rr_) * g.wheel_radius_,
                     double(speed) + yaw * double(g.rear_track_width_) / 2);
                const double angles[] = {targets.steer_fl_, targets.steer_fr_};
                const double y[] = {double(g.front_track_width_) / 2,
                                    -double(g.front_track_width_) / 2};
                for (int wheel = 0; wheel < 2; ++wheel) {
                    CHECK(std::cos(angles[wheel]) > 0);
                    // Unit-speed construction also verifies nonzero steering at standstill.
                    const double qx = 1 - double(curvature) * y[wheel];
                    const double qy = double(curvature) * g.wheelbase_;
                    near(-std::sin(angles[wheel]) * qx + std::cos(angles[wheel]) * qy, 0);
                    near(std::sin(angles[wheel]) /
                         (double(g.wheelbase_) * std::cos(angles[wheel]) + y[wheel] * std::sin(angles[wheel])),
                         curvature);
                }
                const auto reversed = kinematics.inverse_kinematics({-speed, curvature});
                near(reversed.steer_fl_, targets.steer_fl_);
                near(reversed.steer_fr_, targets.steer_fr_);
                near(reversed.drive_rl_, -double(targets.drive_rl_));
                near(reversed.drive_rr_, -double(targets.drive_rr_));
                const auto mirrored = kinematics.inverse_kinematics({speed, -curvature});
                near(mirrored.steer_fl_, -double(targets.steer_fr_));
                near(mirrored.steer_fr_, -double(targets.steer_fl_));
                near(mirrored.drive_rl_, targets.drive_rr_);
                near(mirrored.drive_rr_, targets.drive_rl_);
            }
        }
    }
    const auto stopped = model.inverse_kinematics({0, 0.25f});
    CHECK(stopped.steer_fl_ > stopped.steer_fr_ && stopped.steer_fr_ > 0);
    CHECK(stopped.drive_rl_ == 0 && stopped.drive_rr_ == 0);
}

static void test_forward() {
    const ack::Kinematics anchor{{2, 1.2f, 1, 0.2f}};
    const ack::ForwardInput measured{0.5317240673f, 0.4101273405f, 6.5625f, 8.4375f};
    const auto observed = anchor.forward_kinematics(measured);
    near(observed.twist_.vx_, 1.5);
    near(observed.twist_.vy_, 0);
    near(observed.twist_.wz_, 0.375);
    CHECK(observed.steer_fl_ == measured.steer_fl_ && observed.steer_fr_ == measured.steer_fr_);
    for (float left : {-3.0f, 0.0f, 2.0f}) {
        for (float right : {-3.0f, 0.0f, 2.0f}) {
            const auto result = ack::Kinematics{{1, 0.5f, 0.75f, 0.125f}}.forward_kinematics({0.2f, 0.1f, left, right});
            // Independent linear system solution for measured rear velocities.
            near(result.twist_.vx_, 0.0625 * (double(left) + right));
            near(result.twist_.wz_, (double(right) - left) / 6);
            CHECK(result.steer_fl_ == 0.2f && result.steer_fr_ == 0.1f);
        }
    }
    const auto stopped = anchor.forward_kinematics({0.5f, 0.4f, 0, 0});
    CHECK(stopped.twist_.vx_ == 0 && stopped.twist_.wz_ == 0);
    CHECK(stopped.steer_fl_ == 0.5f && stopped.steer_fr_ == 0.4f);
}

int main() {
    test_domain();
    test_inverse();
    test_forward();
    std::printf("PASS: Ackermann kinematics/domain, %d checks\n", checks);
}
