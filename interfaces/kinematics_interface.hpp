#pragma once

namespace lunokhod {

template<class Derived,
         class InverseInputT, class InverseOutputT,
         class ForwardInputT, class ForwardOutputT>
class KinematicsBase {
public:
    using InverseInput = InverseInputT;
    using InverseOutput = InverseOutputT;
    using ForwardInput = ForwardInputT;
    using ForwardOutput = ForwardOutputT;

    // Unchecked static forwarding; each model defines its own math.
    InverseOutput inverse_kinematics(const InverseInput& input) const {
        return static_cast<const Derived*>(this)->inverse_impl(input);
    }

    ForwardOutput forward_kinematics(const ForwardInput& input) const {
        return static_cast<const Derived*>(this)->forward_impl(input);
    }
};

} // namespace lunokhod
