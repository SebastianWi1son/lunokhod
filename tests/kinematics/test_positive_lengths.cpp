#include <array>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <type_traits>

#include <common/check_positive_lengths.hpp>
#include <families/fixed_wheel/models/diff/check/geometry.hpp>
#include <families/fixed_wheel/models/mecanum/check/geometry.hpp>

using namespace lunokhod;
using namespace lunokhod::fixed_wheel;
using Status = PositiveLengthsStatus;
static int checks = 0;

static void require(bool condition) {
    ++checks;
    if (!condition) {
        std::fprintf(stderr, "FAIL: check %d\n", checks);
        std::exit(EXIT_FAILURE);
    }
}

template<std::size_t N>
static void test_lengths(const std::array<float, 9>& fixtures) {
    for (std::size_t index = 0; index < fixtures.size(); ++index) {
        for (std::size_t slot = 0; slot < N; ++slot) {
            std::array<float, N> lengths{};
            lengths.fill(1.0f);
            lengths[slot] = fixtures[index];
            const auto before = lengths;
            // Fixture categories, not an invocation of the implementation under test.
            const Status expected = index >= 6 ? Status::non_finite
                : index <= 3 ? Status::non_positive : Status::valid;
            require(lunokhod::check::check_positive_lengths(lengths) == expected);
            require(std::memcmp(before.data(), lengths.data(), N * sizeof(float)) == 0);
        }
    }
}

int main() {
    static_assert(std::is_same_v<diff::GeometryStatus, Status>);
    static_assert(std::is_same_v<mecanum::GeometryStatus, Status>);
    const std::array<float, 9> fixtures{
        -std::numeric_limits<float>::max(), -1.0f, -0.0f, 0.0f,
        std::numeric_limits<float>::denorm_min(), std::numeric_limits<float>::max(),
        std::numeric_limits<float>::quiet_NaN(),
        std::numeric_limits<float>::infinity(), -std::numeric_limits<float>::infinity()};
    test_lengths<1>(fixtures);
    test_lengths<2>(fixtures);
    test_lengths<3>(fixtures);
    test_lengths<4>(fixtures);
    test_lengths<5>(fixtures);
    test_lengths<6>(fixtures);
    for (int x = 0; x < 9; ++x) {
        for (int y = 0; y < 9; ++y) {
            const Status expected = x >= 6 || y >= 6 ? Status::non_finite
                : x <= 3 || y <= 3 ? Status::non_positive : Status::valid;
            require(diff::check::check_geometry({fixtures[x], fixtures[y]}) == expected);
            for (int z = 0; z < 9; ++z) {
                const Status triple_expected = x >= 6 || y >= 6 || z >= 6
                    ? Status::non_finite : x <= 3 || y <= 3 || z <= 3
                    ? Status::non_positive : Status::valid;
                require(mecanum::check::check_geometry(
                    {fixtures[x], fixtures[y], fixtures[z]}) == triple_expected);
            }
        }
    }
    std::printf("PASS: shared positive lengths check and geometry integration, %d checks\n", checks);
}
