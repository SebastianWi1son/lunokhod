#pragma once

namespace lunokhod::actuator::velocity {


// Immediately set the velocity reference to zero.
// This does not mean the physical wheel stops immediately.
struct ImmediateBrakeRequest {
    // Positive finite magnitude, in the same units as SetEffortFn.
    // This is an effort bound, not a current or torque bound.
    float limit_effort_ = 0.0f;
};

// Generate a velocity reference that approaches zero
// under independent braking constraints.
struct PlannedBrakeRequest {
    // Positive finite magnitude; rad/s^2.
    float max_deceleration_ = 0.0f;
    // Positive finite magnitude; rad/s^3.
    float max_jerk_ = 0.0f;
    // Positive finite magnitude, in the same units as SetEffortFn.
    float limit_effort_ = 0.0f;
};

// Hold a caller-supplied braking reference without replanning.
// This does not validate its trajectory or guarantee physical deceleration.
struct BrakeReferenceRequest {
    // Finite signed speed, in the same units as VelocityAxisController commands and measurements.
    float speed_reference_ = 0.0f;
    // Positive finite magnitude, in the same units as SetEffortFn.
    float limit_effort_ = 0.0f;
};

// Parameter validity only, not brake execution or stopping status.
enum class BrakeRequestStatus {
    valid,
    limit_effort_non_finite,
    limit_effort_non_positive,
    limit_effort_out_of_range,
    deceleration_non_finite,
    deceleration_non_positive,
    jerk_non_finite,
    jerk_non_positive,
    speed_reference_non_finite,
};


}  // namespace lunokhod::actuator::velocity
