#include <families/fixed_wheel/feedback/wheel_speeds.hpp>

int main() {
    const lunokhod::fixed_wheel::FixedWheelFeedback<7> feedback{};
    return lunokhod::fixed_wheel::feedback::copy_wheel_speeds(feedback).count_;
}
