#pragma once

namespace lunokhod::axle_steered::ackermann {


// Ordinary same-direction steering branch, continuous from straight ahead.
// Both front wheel angles remain strictly within (-pi/2, pi/2).
// This status does not describe actuator limits.
enum class SteeringDomainStatus {
    within_domain,
    outside_domain,
};


}
