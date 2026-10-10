#include <actuator/wheel/wheel.hpp>

using namespace lunokhod::wheel;

static float measure(uint8_t, float) { return 0.0f; }
static void effort(uint8_t, int16_t) {}
static void coast_output(uint8_t) {}

int main() {
    Wheel wheel{0, {}, ctl::pid::Config{}, measure, effort, coast_output};
    if (wheel.update(0.01f).status_ != UpdateStatus::completed
        || wheel.brake({30.0f}) != BrakeRequestStatus::valid
        || wheel.update(0.01f).mode_ != OutputMode::immediate_brake
        || wheel.track_brake({5.0f, 30.0f}) != BrakeRequestStatus::valid
        || wheel.update(0.01f).speed_reference_ != 5.0f
        || wheel.coast() != CoastRequestStatus::accepted) {
        return 1;
    }
    const auto report = wheel.update(0.01f);
    return report.status_ != UpdateStatus::completed
        || !report.coast_callback_called_ || report.output_callback_called_;
}
