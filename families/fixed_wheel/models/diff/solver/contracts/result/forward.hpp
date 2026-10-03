#pragma once

#include <optional>

#include <common/types.hpp>
#include <families/fixed_wheel/models/diff/solver/contracts/report/forward_output_status.hpp>
#include <families/fixed_wheel/models/diff/solver/contracts/report/geometry_status.hpp>
#include <families/fixed_wheel/models/diff/solver/contracts/report/feedback.hpp>

namespace lunokhod::fixed_wheel::diff {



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
