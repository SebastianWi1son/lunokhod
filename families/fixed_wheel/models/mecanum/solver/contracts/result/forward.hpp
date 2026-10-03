#pragma once

#include <optional>

#include <common/types.hpp>
#include <families/fixed_wheel/models/mecanum/solver/contracts/report/feedback.hpp>
#include <families/fixed_wheel/models/mecanum/solver/contracts/report/geometry_status.hpp>
#include <families/fixed_wheel/models/mecanum/solver/contracts/report/forward_numerics_status.hpp>
#include <families/fixed_wheel/models/mecanum/solver/contracts/report/forward_output_status.hpp>

namespace lunokhod::fixed_wheel::mecanum {

struct ForwardResult {
    // Absent means this branch did not reach the corresponding stage.
    std::optional<FeedbackReport> feedback_report_;
    std::optional<GeometryStatus> geometry_status_;
    std::optional<ForwardNumericsStatus> numerics_status_;
    std::optional<ForwardOutputStatus> output_status_;

    // Present only after successful forward solving and output validation.
    // Body motion inferred from wheel measurements under the model.
    // This is not guaranteed ground-truth motion.
    // Reference point: the center of the wheel rectangle.
    std::optional<Twist> twist_;
};

} // namespace lunokhod::fixed_wheel::mecanum
