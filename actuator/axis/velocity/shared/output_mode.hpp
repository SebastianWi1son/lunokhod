#pragma once

namespace lunokhod::actuator::velocity {

enum class OutputMode {
    speed_control,
    immediate_brake,
    brake_reference,
    coast,
};

enum class CoastRequestStatus {
    accepted,
    output_unavailable,
};

}  // namespace lunokhod::actuator::velocity
