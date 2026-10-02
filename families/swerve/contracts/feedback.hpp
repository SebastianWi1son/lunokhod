#pragma once

#include <array>
#include <cstddef>

#include <contracts/feedback/axis_feedback.hpp>

namespace lunokhod::swerve {


struct SwerveModuleFeedback {
    VelAxisFeedback drive_;
    PosAxisFeedback steer_;
};

template<std::size_t N>
struct SwerveFeedback {
    static_assert(N > 0, "Module count must be positive");
    // Array indices must match the module order in the model's geometry configuration.
    std::array<SwerveModuleFeedback, N> modules_;
};


}
