cmake_minimum_required(VERSION 3.28)
project(lunokhod LANGUAGES CXX)

option(LUNOKHOD_DEV_BUILD "Build tests, examples and tools"
       ${PROJECT_IS_TOP_LEVEL})
option(LUNOKHOD_BUILD_VELOCITY_AXIS "Enable velocity axis control"
       ${LUNOKHOD_DEV_BUILD})
# Renamed without an alias; fail instead of silently dropping the old selection.
if(DEFINED LUNOKHOD_BUILD_TWIST_ACC_LIMITER)
    message(FATAL_ERROR "LUNOKHOD_BUILD_TWIST_ACC_LIMITER was renamed to LUNOKHOD_BUILD_TWIST_SHAPER")
endif()
option(LUNOKHOD_BUILD_TWIST_SHAPER "Enable twist request shaping"
       ${LUNOKHOD_DEV_BUILD})
option(LUNOKHOD_BUILD_CHASSIS_LOOP "Enable the existing chassis loop"
       ${LUNOKHOD_DEV_BUILD})

include(cmake/Targets.cmake)

if(LUNOKHOD_DEV_BUILD)
    enable_testing()
    add_subdirectory(tests)
endif()
