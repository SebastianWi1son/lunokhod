# Header availability does not include or instantiate unrelated models.
add_library(lunokhod_core INTERFACE)
add_library(lunokhod::core ALIAS lunokhod_core)
target_include_directories(lunokhod_core INTERFACE
    $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}>)
target_compile_features(lunokhod_core INTERFACE cxx_std_17)

# The existing complete loop needs both compiled tools.
if(LUNOKHOD_BUILD_CHASSIS_LOOP)
    set(LUNOKHOD_BUILD_VELOCITY_AXIS ON)
    set(LUNOKHOD_BUILD_TWIST_ACC_LIMITER ON)
endif()

# One pinned upstream baseline for every tool that consumes ctlkit.
set(LUNOKHOD_CTLKIT_REPOSITORY https://github.com/SebastianWi1son/ctlkit.git)
set(LUNOKHOD_CTLKIT_TAG d23a42c52b395dd3102107d0a47aaaf3ffcdb0a7)

if(LUNOKHOD_BUILD_VELOCITY_AXIS)
    # Reuse both components supplied by the host, or fetch the pinned baseline.
    if(NOT TARGET ctlkit::pid OR NOT TARGET ctlkit::smooth_planner)
        if(TARGET ctlkit::ctl OR TARGET ctlkit::pid OR TARGET ctlkit::smooth_planner)
            message(FATAL_ERROR
                "VelocityAxisController requires both ctlkit::pid and ctlkit::smooth_planner from the pinned ctlkit API")
        endif()
        include(FetchContent)
        FetchContent_Declare(ctlkit
            GIT_REPOSITORY ${LUNOKHOD_CTLKIT_REPOSITORY}
            GIT_TAG ${LUNOKHOD_CTLKIT_TAG}
            EXCLUDE_FROM_ALL)
        FetchContent_MakeAvailable(ctlkit)
    endif()
    if(NOT TARGET ctlkit::pid OR NOT TARGET ctlkit::smooth_planner)
        message(FATAL_ERROR
            "The supplied ctlkit source must provide ctlkit::pid and ctlkit::smooth_planner")
    endif()

    add_library(lunokhod_velocity_axis STATIC actuator/axis/velocity/velocity_axis_controller.cpp)
    add_library(lunokhod::velocity_axis ALIAS lunokhod_velocity_axis)
    target_include_directories(lunokhod_velocity_axis PUBLIC
        $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}>)
    target_link_libraries(lunokhod_velocity_axis PUBLIC ctlkit::pid ctlkit::smooth_planner)
    target_compile_features(lunokhod_velocity_axis PUBLIC cxx_std_17)
    target_compile_options(lunokhod_velocity_axis PRIVATE -Wall -Wextra -Werror)
endif()

if(LUNOKHOD_BUILD_TWIST_ACC_LIMITER)
    # Reuse host components; alone, register only ctlkit's signal primitives, not PID or planning.
    if(NOT TARGET ctlkit::ramp OR NOT TARGET ctlkit::lpf)
        if(TARGET ctlkit::ramp OR TARGET ctlkit::lpf)
            message(FATAL_ERROR
                "TwistAccLimiter requires both ctlkit::ramp and ctlkit::lpf from the pinned ctlkit API")
        endif()
        include(FetchContent)
        FetchContent_Declare(ctlkit
            GIT_REPOSITORY ${LUNOKHOD_CTLKIT_REPOSITORY}
            GIT_TAG ${LUNOKHOD_CTLKIT_TAG}
            SOURCE_SUBDIR signal
            EXCLUDE_FROM_ALL)
        FetchContent_MakeAvailable(ctlkit)
    endif()
    if(NOT TARGET ctlkit::ramp OR NOT TARGET ctlkit::lpf)
        message(FATAL_ERROR
            "The supplied ctlkit source must provide ctlkit::ramp and ctlkit::lpf")
    endif()

    add_library(lunokhod_twist_acc_limiter STATIC
        command/twist_acc_limiter/src/twist_acc_limiter.cpp)
    add_library(lunokhod::twist_acc_limiter ALIAS lunokhod_twist_acc_limiter)
    target_link_libraries(lunokhod_twist_acc_limiter PUBLIC lunokhod::core ctlkit::ramp ctlkit::lpf)
    target_compile_options(lunokhod_twist_acc_limiter PRIVATE -Wall -Wextra -Werror)
endif()

if(LUNOKHOD_BUILD_CHASSIS_LOOP)
    add_library(lunokhod_chassis_loop INTERFACE)
    add_library(lunokhod::chassis_loop ALIAS lunokhod_chassis_loop)
    target_link_libraries(lunokhod_chassis_loop INTERFACE
        lunokhod::core lunokhod::velocity_axis lunokhod::twist_acc_limiter)
endif()
