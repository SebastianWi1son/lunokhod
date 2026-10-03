#include <families/fixed_wheel/models/diff/kinematics/kinematics.hpp>
#include <families/axle_steered/models/ackermann/kinematics/kinematics.hpp>

int main() {
    const lunokhod::fixed_wheel::diff::Kinematics model{0.5f, 0.125f};
    const auto wheels = model.inverse_kinematics({1.0f, 0.0f, 2.0f});
    // Independent exact fixture: (v +/- w * width / 2) / radius.
    const lunokhod::axle_steered::ackermann::Kinematics ack{{1, 1, 1, 0.125f}};
    const auto targets = ack.inverse_kinematics({1, 0});
    const auto observed = ack.forward_kinematics({0, 0, 8, 8});
    return wheels.count_ != 2 || wheels.values_[0] != 4.0f || wheels.values_[1] != 12.0f
        || targets.drive_rl_ != 8 || targets.steer_fl_ != 0
        || observed.twist_.vx_ != 1 || observed.twist_.wz_ != 0;
}
