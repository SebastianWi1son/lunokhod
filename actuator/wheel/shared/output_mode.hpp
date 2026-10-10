#pragma once

namespace lunokhod::wheel {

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

}  // namespace lunokhod::wheel
