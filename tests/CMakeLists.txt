# Tests retain their independent expectations; only wiring changes here.
function(lunokhod_test name source target label)
    add_executable(${name} ${source})
    target_link_libraries(${name} PRIVATE ${target})
    target_compile_options(${name} PRIVATE
        -Wall -Wextra -Werror -fno-exceptions -fno-rtti)
    add_test(NAME ${name} COMMAND ${name})
    set_tests_properties(${name} PROPERTIES LABELS "${label}")
endfunction()

foreach(name IN ITEMS kinematics omni_checks omni_solver diff_solver mecanum_solver ackermann_kinematics ackermann_solver vel_axis_feedback pos_axis_feedback
                      twist_finite positive_lengths fixed_wheel_speeds)
    lunokhod_test(test_${name} kinematics/test_${name}.cpp lunokhod::core core)
endforeach()
lunokhod_test(test_public_contracts test_public_contracts.cpp lunokhod::core core)
lunokhod_test(test_brake_request actuator/axis/velocity/test_brake_request.cpp
              lunokhod::core "velocity_axis;contracts")
lunokhod_test(test_standstill actuator/observation/test_standstill.cpp
              lunokhod::core "actuator;observation")
# Independent brake planning is optional; component-only VelocityAxisController hosts need no trapezoid.
if(TARGET ctlkit::trapezoid)
    lunokhod_test(test_brake_plan actuator/axis/velocity/test_brake_plan.cpp
                  "lunokhod::core;ctlkit::trapezoid" "velocity_axis;planning")
    lunokhod_test(test_brake_reference actuator/axis/velocity/test_brake_reference.cpp
                  "lunokhod::core;ctlkit::trapezoid" "velocity_axis;planning")
    lunokhod_test(test_brake_playback actuator/axis/velocity/test_brake_playback.cpp
                  "lunokhod::core;ctlkit::trapezoid" "velocity_axis;planning")
    if(LUNOKHOD_BUILD_VELOCITY_AXIS)
        lunokhod_test(test_brake_execution actuator/axis/velocity/test_brake_execution.cpp
                      "lunokhod::velocity_axis;ctlkit::trapezoid" "velocity_axis;planning")
    endif()
endif()
lunokhod_test(test_odometry odometry/test_odometry.cpp lunokhod::core odometry)
# Header-only rotation with no external dependency, so it ships with core.
lunokhod_test(test_field_frame command/field_frame/test_field_frame.cpp
              lunokhod::core "command;field_frame")
lunokhod_test(example_diff ../examples/kinematics/example.cpp lunokhod::core core)
lunokhod_test(simulation_demo ../examples/kinematics/simulation_demo.cpp lunokhod::core core)

add_executable(odometry_demo ../tools/odometry/odometry_demo.cpp)
target_link_libraries(odometry_demo PRIVATE lunokhod::core)
target_compile_options(odometry_demo PRIVATE -Wall -Wextra -Werror)

if(LUNOKHOD_BUILD_VELOCITY_AXIS)
    lunokhod_test(test_velocity_axis actuator/axis/velocity/test_velocity_axis.cpp lunokhod::velocity_axis velocity_axis)
    lunokhod_test(test_coast actuator/axis/velocity/test_coast.cpp lunokhod::velocity_axis velocity_axis)
    # The standalone example shapes its own command, as hosts without a request shaper must.
    lunokhod_test(example_velocity_axis ../examples/actuator/axis/velocity/example_velocity_axis.cpp
                  "lunokhod::velocity_axis;ctlkit::smooth_planner" velocity_axis)
endif()
if(LUNOKHOD_BUILD_TWIST_SHAPER)
    lunokhod_test(test_twist_shaper command/twist_shaper/test_twist_shaper.cpp
                 lunokhod::twist_shaper twist_shaper)
    lunokhod_test(example_twist_shaper ../examples/command/twist_shaper/example_twist_shaper.cpp
                 lunokhod::twist_shaper twist_shaper)
endif()
if(LUNOKHOD_BUILD_CHASSIS_LOOP)
    lunokhod_test(test_chassis_loop chassis_loop/test_chassis_loop.cpp
                 lunokhod::chassis_loop chassis_loop)
endif()

# Invalid sizes must fail to compile for their intended static assertion.
foreach(name IN ITEMS omni_over_capacity omni_under_minimum fixed_wheel_over_capacity
                      omni_solver_over_capacity omni_solver_under_minimum)
    try_compile(compiled_${name}
        ${CMAKE_CURRENT_BINARY_DIR}/compile_fail/${name}
        SOURCES ${CMAKE_CURRENT_SOURCE_DIR}/kinematics/compile_fail/${name}.cpp
        CMAKE_FLAGS "-DCMAKE_CXX_STANDARD=17"
                    "-DINCLUDE_DIRECTORIES=${PROJECT_SOURCE_DIR}"
        OUTPUT_VARIABLE diagnostics)
    if(compiled_${name})
        message(FATAL_ERROR "Invalid wheel count compiled: ${name}")
    endif()
    if(name MATCHES "^omni_solver_" AND NOT diagnostics MATCHES "Omni wheel count must be in")
        message(FATAL_ERROR "Omni solver failed without its wheel-count assertion: ${name}\n${diagnostics}")
    endif()
    if(NOT diagnostics MATCHES "static assertion failed")
        message(FATAL_ERROR "Negative fixture failed for an unrelated reason: ${name}\n${diagnostics}")
    endif()
endforeach()
