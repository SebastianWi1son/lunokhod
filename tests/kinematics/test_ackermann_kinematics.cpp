#include "ackermann_test_support.hpp"

#include <array>
#include <cstring>
#include <families/axle_steered/models/ackermann/check/steering_domain.hpp>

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

int main() {
    test_domain();
    std::printf("PASS: Ackermann kinematics/domain, %d checks\n", checks);
}
