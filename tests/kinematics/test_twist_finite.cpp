#include <cstdio>
#include <cstdlib>
#include <limits>
#include <type_traits>

#include <families/fixed_wheel/models/diff/check/forward_output.hpp>
#include <families/fixed_wheel/models/mecanum/check/forward_output.hpp>
#include <families/fixed_wheel/models/diff/check/request.hpp>
#include <families/fixed_wheel/models/mecanum/check/request.hpp>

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
    std::printf("PASS: shared Twist finite check and request integration, %d checks\n", checks);
}
