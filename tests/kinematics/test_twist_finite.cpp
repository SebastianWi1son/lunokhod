#include <array>
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <limits>
#include <type_traits>

#include <families/axle_steered/shared/check_request_finite.hpp>
#include <families/axle_steered/models/ackermann/solver/check/inverse_output.hpp>
#include <families/fixed_wheel/models/diff/solver/check/forward_output.hpp>
#include <families/fixed_wheel/models/mecanum/solver/check/forward_output.hpp>
#include <families/fixed_wheel/models/diff/solver/check/request.hpp>
#include <families/fixed_wheel/models/mecanum/solver/check/request.hpp>

using namespace lunokhod;
using namespace lunokhod::fixed_wheel;
using Status = TwistFiniteStatus;
static int checks = 0;

static void require(bool condition) {
    ++checks;
    if (!condition) {
        std::fprintf(stderr, "FAIL: check %d\n", checks);
        std::exit(EXIT_FAILURE);
    }
}

int main() {
    static_assert(std::is_same<diff::ForwardOutputStatus, Status>::value, "Diff alias");
    static_assert(std::is_same<mecanum::ForwardOutputStatus, Status>::value, "Mecanum alias");
    static_assert(!std::is_same<diff::RequestStatus, mecanum::RequestStatus>::value,
                  "Model compatibility statuses remain distinct");
    const float values[] = {
        -std::numeric_limits<float>::max(), -1.0f, -0.0f, 0.0f,
        std::numeric_limits<float>::denorm_min(), std::numeric_limits<float>::max(),
        std::numeric_limits<float>::quiet_NaN(),
        std::numeric_limits<float>::infinity(),
        -std::numeric_limits<float>::infinity(),
    };
    for (int x = 0; x < 9; ++x) {
        for (int y = 0; y < 9; ++y) {
            for (int z = 0; z < 9; ++z) {
                // The first six fixtures are finite; the last three are not.
                const Status expected = x >= 6 ? Status::vx_non_finite
                    : y >= 6 ? Status::vy_non_finite
                    : z >= 6 ? Status::wz_non_finite : Status::valid;
                const Twist twist{values[x], values[y], values[z]};
                require(lunokhod::check::check_twist_finite(twist) == expected);
                require(diff::check::check_forward_output(twist) == expected);
                require(mecanum::check::check_forward_output(twist) == expected);

                // Only fixture indices 2 and 3 are zero; the last three are non-finite.
                const bool non_finite = x >= 6 || y >= 6 || z >= 6;
                const auto diff_expected = non_finite ? diff::RequestStatus::non_finite
                    : (y == 2 || y == 3) ? diff::RequestStatus::compatible
                    : diff::RequestStatus::lateral_motion;
                const auto mecanum_expected = non_finite ? mecanum::RequestStatus::non_finite
                    : mecanum::RequestStatus::compatible;
                const TwistRequest request{twist};
                require(diff::check::check_request(request) == diff_expected);
                require(mecanum::check::check_request(request) == mecanum_expected);
            }
        }
    }
    for (int speed = 0; speed < 9; ++speed) {
        for (int curvature = 0; curvature < 9; ++curvature) {
            using RequestStatus = axle_steered::RequestFiniteStatus;
            // Expected categories come from fixtures, not the tested check.
            const auto expected = speed >= 6 ? RequestStatus::speed_non_finite
                : curvature >= 6 ? RequestStatus::curvature_non_finite
                : RequestStatus::finite;
            const axle_steered::CurvatureRequest request{
                values[speed], values[curvature]};
            const std::array<float, 2> before{request.speed_, request.curvature_};

            require(axle_steered::check::check_request_finite(request) == expected);

            const std::array<float, 2> after{request.speed_, request.curvature_};
            require(std::memcmp(before.data(), after.data(),
                                before.size() * sizeof(float)) == 0);
        }
    }
    namespace ackermann = lunokhod::axle_steered::ackermann;
    using OutputStatus = ackermann::InverseOutputStatus;
    for (int sample = 0; sample < 6561; ++sample) {
        const int fl = sample / 729;
        const int fr = (sample / 81) % 9;
        const int rl = (sample / 9) % 9;
        const int rr = sample % 9;

        // Fixture indices 0..5 are finite; 6..8 are NaN or infinity.
        const auto expected = fl >= 6 ? OutputStatus::steer_fl_non_finite
            : fr >= 6 ? OutputStatus::steer_fr_non_finite
            : rl >= 6 ? OutputStatus::drive_rl_non_finite
            : rr >= 6 ? OutputStatus::drive_rr_non_finite
            : OutputStatus::finite;

        const ackermann::InverseOutput output{
            values[fl], values[fr], values[rl], values[rr]};
        const std::array<float, 4> before{
            output.steer_fl_, output.steer_fr_,
            output.drive_rl_, output.drive_rr_};

        require(ackermann::check::check_inverse_output(output) == expected);

        const std::array<float, 4> after{
            output.steer_fl_, output.steer_fr_,
            output.drive_rl_, output.drive_rr_};
        require(std::memcmp(before.data(), after.data(),
                            before.size() * sizeof(float)) == 0);
    }
    std::printf("PASS: Twist, curvature request and Ackermann output finite checks, %d checks\n", checks);
}
