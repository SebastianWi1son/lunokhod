# Tests retain their independent expectations; only wiring changes here.
function(lunokhod_test name source target label)
    add_executable(${name} ${source})
    target_link_libraries(${name} PRIVATE ${target})
    target_compile_options(${name} PRIVATE
        -Wall -Wextra -Werror -fno-exceptions -fno-rtti)
    add_test(NAME ${name} COMMAND ${name})
    set_tests_properties(${name} PROPERTIES LABELS "${label}")
endfunction()

foreach(name IN ITEMS kinematics diff_solver mecanum_solver ackermann_kinematics ackermann_solver vel_axis_feedback pos_axis_feedback
                      twist_finite positive_lengths fixed_wheel_speeds)
    lunokhod_test(test_${name} kinematics/test_${name}.cpp lunokhod::core core)
endforeach()
lunokhod_test(test_public_contracts test_public_contracts.cpp lunokhod::core core)
lunokhod_test(test_brake_request actuator/wheel/test_brake_request.cpp
              lunokhod::core "wheel;contracts")
lunokhod_test(test_standstill actuator/wheel/test_standstill.cpp
              lunokhod::core "wheel;observation")
# Independent brake planning is optional; component-only Wheel hosts need no trapezoid.
if(TARGET ctlkit::trapezoid)
    lunokhod_test(test_brake_plan actuator/wheel/test_brake_plan.cpp
                  "lunokhod::core;ctlkit::trapezoid" "wheel;planning")
    lunokhod_test(test_brake_reference actuator/wheel/test_brake_reference.cpp
                  "lunokhod::core;ctlkit::trapezoid" "wheel;planning")
    lunokhod_test(test_brake_playback actuator/wheel/test_brake_playback.cpp
                  "lunokhod::core;ctlkit::trapezoid" "wheel;planning")
    if(LUNOKHOD_BUILD_WHEEL)
        lunokhod_test(test_brake_execution actuator/wheel/test_brake_execution.cpp
                      "lunokhod::wheel;ctlkit::trapezoid" "wheel;planning")
    endif()
endif()
lunokhod_test(test_odometry odometry/test_odometry.cpp lunokhod::core odometry)
lunokhod_test(example_diff ../examples/kinematics/example.cpp lunokhod::core core)
lunokhod_test(simulation_demo ../examples/kinematics/simulation_demo.cpp lunokhod::core core)

add_executable(odometry_demo ../tools/odometry/odometry_demo.cpp)
target_link_libraries(odometry_demo PRIVATE lunokhod::core)
target_compile_options(odometry_demo PRIVATE -Wall -Wextra -Werror)

if(LUNOKHOD_BUILD_WHEEL)
    lunokhod_test(test_wheel actuator/wheel/test_wheel.cpp lunokhod::wheel wheel)
    lunokhod_test(test_coast actuator/wheel/test_coast.cpp lunokhod::wheel wheel)
    lunokhod_test(example_wheel ../examples/actuator/wheel/example_wheel.cpp lunokhod::wheel wheel)
endif()
if(LUNOKHOD_BUILD_TWIST_ACC_LIMITER)
    lunokhod_test(test_twist_acc_limiter command/twist_acc_limiter/test_twist_acc_limiter.cpp
                 lunokhod::twist_acc_limiter limiter)
    lunokhod_test(example_twist_acc_limiter ../examples/command/twist_acc_limiter/example_twist_acc_limiter.cpp
                 lunokhod::twist_acc_limiter limiter)
endif()
if(LUNOKHOD_BUILD_CHASSIS_LOOP)
    lunokhod_test(test_chassis_loop chassis_loop/test_chassis_loop.cpp
                 lunokhod::chassis_loop chassis_loop)
endif()

# Invalid sizes must fail to compile for their intended static assertion.
foreach(name IN ITEMS omni_over_capacity omni_under_minimum fixed_wheel_over_capacity)
    try_compile(compiled_${name}
        ${CMAKE_CURRENT_BINARY_DIR}/compile_fail/${name}
        SOURCES ${CMAKE_CURRENT_SOURCE_DIR}/kinematics/compile_fail/${name}.cpp
        CMAKE_FLAGS "-DCMAKE_CXX_STANDARD=17"
                    "-DINCLUDE_DIRECTORIES=${PROJECT_SOURCE_DIR}"
        OUTPUT_VARIABLE diagnostics)
    if(compiled_${name})
        message(FATAL_ERROR "Invalid wheel count compiled: ${name}")
    endif()
    if(NOT diagnostics MATCHES "static assertion failed")
        message(FATAL_ERROR "Negative fixture failed for an unrelated reason: ${name}\n${diagnostics}")
    endif()
endforeach()
