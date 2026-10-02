# Header availability does not include or instantiate unrelated models.
add_library(lunokhod_core INTERFACE)
add_library(lunokhod::core ALIAS lunokhod_core)
target_include_directories(lunokhod_core INTERFACE
    $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}>)
target_compile_features(lunokhod_core INTERFACE cxx_std_17)

# The existing complete loop needs both compiled tools.
if(LUNOKHOD_BUILD_CHASSIS_LOOP)
    set(LUNOKHOD_BUILD_WHEEL ON)
    set(LUNOKHOD_BUILD_TWIST_ACC_LIMITER ON)
endif()

if(LUNOKHOD_BUILD_WHEEL)
    add_library(lunokhod_ctlkit STATIC
        third_party/ctlkit/src/lpf.cpp
        third_party/ctlkit/src/ramp.cpp
        third_party/ctlkit/src/smooth_planner.cpp
        third_party/ctlkit/src/pid.cpp)
    target_include_directories(lunokhod_ctlkit PUBLIC
        $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/third_party/ctlkit/inc>)
    target_compile_features(lunokhod_ctlkit PUBLIC cxx_std_17)
    target_compile_options(lunokhod_ctlkit PRIVATE -Wall -Wextra -Werror)

    add_library(lunokhod_wheel STATIC actuator/wheel/src/wheel.cpp)
    add_library(lunokhod::wheel ALIAS lunokhod_wheel)
    target_include_directories(lunokhod_wheel PUBLIC
        $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}>)
    target_link_libraries(lunokhod_wheel PUBLIC lunokhod_ctlkit)
    target_compile_features(lunokhod_wheel PUBLIC cxx_std_17)
    target_compile_options(lunokhod_wheel PRIVATE -Wall -Wextra -Werror)
endif()

if(LUNOKHOD_BUILD_TWIST_ACC_LIMITER)
    add_library(lunokhod_twist_acc_limiter STATIC
        command/twist_acc_limiter/src/twist_acc_limiter.cpp)
    add_library(lunokhod::twist_acc_limiter ALIAS lunokhod_twist_acc_limiter)
    target_link_libraries(lunokhod_twist_acc_limiter PUBLIC lunokhod::core)
    target_compile_options(lunokhod_twist_acc_limiter PRIVATE -Wall -Wextra -Werror)
endif()

if(LUNOKHOD_BUILD_CHASSIS_LOOP)
    add_library(lunokhod_chassis_loop INTERFACE)
    add_library(lunokhod::chassis_loop ALIAS lunokhod_chassis_loop)
    target_link_libraries(lunokhod_chassis_loop INTERFACE
        lunokhod::core lunokhod::wheel lunokhod::twist_acc_limiter)
endif()
