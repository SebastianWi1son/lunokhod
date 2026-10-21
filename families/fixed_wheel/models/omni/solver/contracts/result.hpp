#pragma once

#include <optional>
#include <common/types.hpp>
#include <families/fixed_wheel/models/omni/solver/contracts/report/configuration.hpp>
#include <families/fixed_wheel/models/omni/solver/contracts/report/inverse.hpp>
#include <families/fixed_wheel/models/omni/solver/contracts/report/forward.hpp>

namespace lunokhod::fixed_wheel::omni {

struct InverseResult {
    // Absent means this branch did not reach the corresponding stage.
    std::optional<RequestStatus> request_status_;
    std::optional<GeometryStatus> geometry_status_;
    std::optional<InverseNumericsStatus> numerics_status_;
    std::optional<InverseOutputReport> output_report_;
    // Ideal rad/s targets, present only after all inverse checks pass.
    std::optional<WheelSpeeds> wheel_speeds_;
};

template<std::size_t N>
struct ForwardResult {
    std::optional<FeedbackReport<N>> feedback_report_;
    std::optional<GeometryStatus> geometry_status_;
    std::optional<ForwardNumericsStatus> numerics_status_;
    std::optional<ForwardOutputStatus> output_status_;
    // Motion at the wheel-circle center inferred from complete measurements.
    // Present only after all forward checks pass; not ground-truth motion.
    std::optional<Twist> twist_;
};

template<std::size_t N>
struct SolveResult {
    InverseResult inverse_;
    ForwardResult<N> forward_;
};

} // namespace lunokhod::fixed_wheel::omni
