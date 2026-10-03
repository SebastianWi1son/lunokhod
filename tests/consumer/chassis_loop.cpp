#include <chassis_loop/wheel_set.hpp>
#include <families/fixed_wheel/models/mecanum/kinematics/kinematics.hpp>

static float measure(std::uint8_t, float) { return 0.0f; }
static void effort(std::uint8_t, std::int16_t) {}

int main() {
    using Model = lunokhod::fixed_wheel::mecanum::Kinematics;
    using namespace lunokhod::chassis_loop;
    const Model model{0.10f, 0.12f, 0.03f};
    WheelLoop<Model> loop{{}, WheelSet<Model>{{}, model, measure, effort}};
    loop.set_cmd({0.3f, 0.0f, 0.0f});
    loop.tick(0.001f, 2u);
    return loop.wheel_target(0) <= 0.0f;
}
