#include <actuator/wheel/wheel.hpp>
#include <pid/solver/pid_solver.hpp>

static float measure(std::uint8_t, float) { return 0.0f; }
static void effort(std::uint8_t, std::int16_t) {}

int main() {
    const ctl::pid::Config config{};
    lunokhod::wheel::Wheel wheel{0, {}, config, measure, effort};
    wheel.update(0.01f);
    return 0;
}
