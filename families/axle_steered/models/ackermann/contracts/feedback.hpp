#pragma once

#include <contracts/feedback/axis_feedback.hpp>

namespace lunokhod::axle_steered::ackermann {


// Independently steered front wheels and independently driven rear wheels.
struct AckermannFeedback {
    PosAxisFeedback steer_fl_;  // Measured front-left wheel steering angle
    PosAxisFeedback steer_fr_;  // Measured front-right wheel steering angle
    VelAxisFeedback drive_rl_;  // Measured rear-left wheel angular velocity
    VelAxisFeedback drive_rr_;  // Measured rear-right wheel angular velocity
};


}
