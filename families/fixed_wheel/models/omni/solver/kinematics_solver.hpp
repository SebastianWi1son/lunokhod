#pragma once

#include <families/fixed_wheel/models/omni/solver/check/configuration.hpp>
#include <families/fixed_wheel/models/omni/solver/solve/inverse.hpp>
#include <families/fixed_wheel/models/omni/solver/solve/forward.hpp>

namespace lunokhod::fixed_wheel::omni {

template<std::size_t N>
class KinematicsSolver {
    static_assert(N >= 3 && N <= 6, "Omni wheel count must be in [3, 6]");
public:
    using Request = TwistRequest;
    using Feedback = FixedWheelFeedback<N>;
    using Result = SolveResult<N>;

    explicit KinematicsSolver(Geometry geometry)
        : geometry_(geometry), geometry_status_(check::check_geometry(geometry)),
          kinematics_(geometry.center_radius_, geometry.angle_offset_, geometry.wheel_radius_) {}

    // Reserved for the shared solver interface; no time-dependent state or dt check.
    Result solve(const Request& request, const Feedback& feedback, float /* dt */) const {
        Result result;
        result.inverse_ = omni::solve::solve_inverse<N>(request, geometry_, geometry_status_, kinematics_);
        result.forward_ = omni::solve::solve_forward<N>(feedback, geometry_, geometry_status_, kinematics_);
        return result;
    }

private:
    Geometry geometry_;
    GeometryStatus geometry_status_;
    omni::Kinematics<N> kinematics_;
};

} // namespace lunokhod::fixed_wheel::omni
