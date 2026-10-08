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
    # Reuse both components supplied by the host, or fetch the pinned baseline.
    if(NOT TARGET ctlkit::pid OR NOT TARGET ctlkit::smooth_planner)
        if(TARGET ctlkit::ctl OR TARGET ctlkit::pid OR TARGET ctlkit::smooth_planner)
            message(FATAL_ERROR
                "Wheel requires both ctlkit::pid and ctlkit::smooth_planner from the pinned ctlkit API")
        endif()
        include(FetchContent)
        FetchContent_Declare(ctlkit
            GIT_REPOSITORY https://github.com/SebastianWi1son/ctlkit.git
            GIT_TAG 2b42d6ee45c104a27854c310886c877d9349364d
            EXCLUDE_FROM_ALL)
        FetchContent_MakeAvailable(ctlkit)
    endif()
    if(NOT TARGET ctlkit::pid OR NOT TARGET ctlkit::smooth_planner)
        message(FATAL_ERROR
            "The supplied ctlkit source must provide ctlkit::pid and ctlkit::smooth_planner")
    endif()

    add_library(lunokhod_wheel STATIC actuator/wheel/src/wheel.cpp)
    add_library(lunokhod::wheel ALIAS lunokhod_wheel)
    target_include_directories(lunokhod_wheel PUBLIC
        $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}>)
    target_link_libraries(lunokhod_wheel PUBLIC ctlkit::pid ctlkit::smooth_planner)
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
