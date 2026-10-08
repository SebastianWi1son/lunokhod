#include <actuator/wheel/wheel.hpp>
#include <ctl/pid.hpp>

static float measure(std::uint8_t, float) { return 0.0f; }
static void effort(std::uint8_t, std::int16_t) {}

int main() {
    const ctl::PIDConfig config{};
    lunokhod::wheel::Wheel wheel{0, {}, config, measure, effort};
    wheel.update(0.01f);
    return 0;
}
