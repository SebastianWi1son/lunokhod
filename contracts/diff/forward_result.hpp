#pragma once

#include <optional>

#include "contracts.hpp"
#include "diff/geometry.hpp"
#include "diff/feedback.hpp"

namespace lunokhod::diff {


enum class ForwardOutputStatus {
    valid,
    vx_non_finite,
    vy_non_finite,
    wz_non_finite,
};

struct ForwardResult {
    // Absent means that this check was not performed.
    std::optional<FeedbackReport> feedback_report_;
    std::optional<GeometryStatus> geometry_status_;
    std::optional<ForwardOutputStatus> output_status_;
    // Present only after successful forward solving and output validation.
    // Body motion inferred from wheel measurements under the model.
    // This is not guaranteed ground-truth motion.
    // Reference point: the midpoint of the wheel axle.
    std::optional<Twist> twist_;
};


}