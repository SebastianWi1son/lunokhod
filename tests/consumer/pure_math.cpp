#include <families/fixed_wheel/models/diff/kinematic.hpp>

int main() {
    const lunokhod::fixed_wheel::diff::Kinematic model{0.5f, 0.125f};
    const auto wheels = model.inverse_kinematics({1.0f, 0.0f, 2.0f});
    // Independent exact fixture: (v +/- w * width / 2) / radius.
    return wheels.count_ != 2 || wheels.values_[0] != 4.0f || wheels.values_[1] != 12.0f;
}
