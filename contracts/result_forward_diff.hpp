#pragma once

#include <optional>

#include "contracts.hpp"
#include "geometry_diff.hpp"
#include "feedback_status_diff.hpp"

namespace lunokhod {


enum class DiffForwardOutputStatus {
    valid,
    vx_non_finite,
    vy_non_finite,
    wz_non_finite,
};

struct DiffForwardResult {
    // Absent means that this check was not performed.
    std::optional<DiffFeedbackReport> feedback_report_;
    std::optional<DiffGeometryStatus> geometry_status_;
    std::optional<DiffForwardOutputStatus> output_status_;
    // Present only after successful forward solving and output validation.
    // Body motion inferred from wheel measurements under the model.
    // This is not guaranteed ground-truth motion.
    // Reference point: the midpoint of the wheel axle.
    std::optional<Twist> twist_;
};


}