#include <families/fixed_wheel/models/omni/solver/kinematics_solver.hpp>

int main() {
    const lunokhod::fixed_wheel::omni::KinematicsSolver<2> solver{{0.5f, 0, 0.125f}};
    (void)solver;
}
