#pragma once

namespace lunokhod {


// has_meas_ indicates whether a measurement is provided.
// The caller must ensure that the measurement belongs to the current step.
// It does not guarantee sensor reliability or numerical validity.
// The solver must still check for NaN, Inf, and invalid values.

struct VelAxisFeedback {
    float velocity_ = 0.0f; // rad/s; positive direction defined by the model
    bool has_meas_ = false;
};

struct PosAxisFeedback {
    float position_ = 0.0f; // rad; zero reference, positive direction defined by the model
    bool has_meas_ = false;
};


}
