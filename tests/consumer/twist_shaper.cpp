#include <command/twist_shaper/twist_shaper.hpp>

int main() {
    lunokhod::twist_shaper::TwistShaper shaper{1.0f, 1.0f, 1.0f};
    const auto result = shaper.shape({1.0f, 0.0f, 0.0f}, 0.5f);
    return result.out_.vx_ != 0.5f;
}
