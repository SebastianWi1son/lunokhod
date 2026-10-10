cmake_minimum_required(VERSION 3.28)
project(lunokhod LANGUAGES CXX)

option(LUNOKHOD_DEV_BUILD "Build tests, examples and tools"
       ${PROJECT_IS_TOP_LEVEL})
option(LUNOKHOD_BUILD_VELOCITY_AXIS "Enable velocity axis control"
       ${LUNOKHOD_DEV_BUILD})
option(LUNOKHOD_BUILD_TWIST_ACC_LIMITER "Enable twist acceleration limiting"
       ${LUNOKHOD_DEV_BUILD})
option(LUNOKHOD_BUILD_CHASSIS_LOOP "Enable the existing chassis loop"
       ${LUNOKHOD_DEV_BUILD})

include(cmake/Targets.cmake)

if(LUNOKHOD_DEV_BUILD)
    enable_testing()
    add_subdirectory(tests)
endif()
