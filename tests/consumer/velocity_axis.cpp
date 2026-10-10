#include <actuator/axis/velocity/velocity_axis_controller.hpp>

using namespace lunokhod::actuator::velocity;

static float measure(uint8_t, float) { return 0.0f; }
static void effort(uint8_t, int16_t) {}
static void coast_output(uint8_t) {}

int main() {
    VelocityAxisController axis{0, {}, ctl::pid::Config{}, measure, effort, coast_output};
    if (axis.update(0.01f).status_ != UpdateStatus::completed
        || axis.brake({30.0f}) != BrakeRequestStatus::valid
        || axis.update(0.01f).mode_ != OutputMode::immediate_brake
        || axis.track_brake({5.0f, 30.0f}) != BrakeRequestStatus::valid
        || axis.update(0.01f).speed_reference_ != 5.0f
        || axis.coast() != CoastRequestStatus::accepted) {
        return 1;
    }
    const auto report = axis.update(0.01f);
    return report.status_ != UpdateStatus::completed
        || !report.coast_callback_called_ || report.output_callback_called_;
}
