#pragma once

#include <optional>

#include "contracts.hpp"
#include "diff/report/forward_output_status.hpp"
#include "diff/report/geometry_status.hpp"
#include "diff/report/feedback.hpp"

namespace lunokhod::diff {



struct ForwardResult {
    // Absent means this branch did not reach the corresponding stage.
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
