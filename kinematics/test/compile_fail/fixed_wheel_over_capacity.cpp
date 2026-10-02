#include "fixed_wheel/feedback/wheel_speeds.hpp"

int main() {
    const lunokhod::FixedWheelFeedback<7> feedback{};
    return lunokhod::kinematics::fixed_wheel::copy_wheel_speeds(feedback).count_;
}
