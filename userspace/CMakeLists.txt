cmake_minimum_required(VERSION 3.16)
project(linux_auto_imu_userspace LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_CROSSCOMPILING)
    set(_default_build_tests OFF)
else()
    set(_default_build_tests ON)
endif()

option(AUTO_IMU_BUILD_TESTS "Build host C++17 unit tests" ${_default_build_tests})
option(AUTO_IMU_ENABLE_SANITIZERS "Enable ASan + UBSan on core & unit tests" OFF)

set(AUTO_IMU_UAPI_INCLUDE_DIR
    "${CMAKE_CURRENT_SOURCE_DIR}/../include/uapi"
    CACHE PATH "Path to directory containing auto_imu.h")

find_package(Threads REQUIRED)

set(AUTO_IMU_CORE_SOURCES
    src/attitude_filter.cpp
    src/fault_detector.cpp
    src/fusion_pipeline.cpp
    src/imu_device.cpp
    src/json_report.cpp
    src/latency_tracker.cpp
    src/rt_utils.cpp
    src/uapi_contract.cpp
)

set(AUTO_IMU_WARN_FLAGS
    -Wall
    -Wextra
    -Werror
    -Wpedantic
    -Wconversion
    -Wsign-conversion
)

set(AUTO_IMU_SAN_FLAGS "")
if(AUTO_IMU_ENABLE_SANITIZERS)
    set(AUTO_IMU_SAN_FLAGS
        -fsanitize=address,undefined
        -fno-omit-frame-pointer
        -fno-sanitize-recover=all
    )
endif()

add_library(auto_imu_core STATIC ${AUTO_IMU_CORE_SOURCES})
target_include_directories(auto_imu_core
    PUBLIC
        "${CMAKE_CURRENT_SOURCE_DIR}/include"
        "${AUTO_IMU_UAPI_INCLUDE_DIR}"
)
target_compile_options(auto_imu_core PRIVATE ${AUTO_IMU_WARN_FLAGS} ${AUTO_IMU_SAN_FLAGS})
target_link_options(auto_imu_core PUBLIC ${AUTO_IMU_SAN_FLAGS})

add_executable(auto_imu_daemon src/main.cpp)
target_link_libraries(auto_imu_daemon PRIVATE auto_imu_core Threads::Threads)
target_compile_options(auto_imu_daemon PRIVATE ${AUTO_IMU_WARN_FLAGS} ${AUTO_IMU_SAN_FLAGS})
target_link_options(auto_imu_daemon PRIVATE ${AUTO_IMU_SAN_FLAGS})

add_executable(auto_imu_stress src/stress_main.cpp)
target_link_libraries(auto_imu_stress PRIVATE auto_imu_core Threads::Threads)
target_compile_options(auto_imu_stress PRIVATE ${AUTO_IMU_WARN_FLAGS} ${AUTO_IMU_SAN_FLAGS})
target_link_options(auto_imu_stress PRIVATE ${AUTO_IMU_SAN_FLAGS})

install(TARGETS auto_imu_daemon auto_imu_stress
    RUNTIME DESTINATION bin
)

if(AUTO_IMU_BUILD_TESTS)
    enable_testing()

    function(add_auto_imu_test name src)
        add_executable(${name} ${src})
        target_link_libraries(${name} PRIVATE auto_imu_core Threads::Threads)
        target_compile_options(${name} PRIVATE ${AUTO_IMU_WARN_FLAGS} ${AUTO_IMU_SAN_FLAGS})
        target_link_options(${name} PRIVATE ${AUTO_IMU_SAN_FLAGS})
        add_test(NAME ${name} COMMAND ${name})
    endfunction()

    add_auto_imu_test(test_uapi_contract tests/test_uapi_contract.cpp)
    add_auto_imu_test(test_attitude_filter tests/test_attitude_filter.cpp)
    add_auto_imu_test(test_fault_detector tests/test_fault_detector.cpp)
    add_auto_imu_test(test_latency_and_pipeline tests/test_latency_and_pipeline.cpp)

    # Non-sanitized core + test binary so custom global operator new accurately
    # verifies zero heap allocations in the streaming hot path without ASan conflicts.
    add_library(auto_imu_core_nosan STATIC ${AUTO_IMU_CORE_SOURCES})
    target_include_directories(auto_imu_core_nosan
        PUBLIC
            "${CMAKE_CURRENT_SOURCE_DIR}/include"
            "${AUTO_IMU_UAPI_INCLUDE_DIR}"
    )
    target_compile_options(auto_imu_core_nosan PRIVATE ${AUTO_IMU_WARN_FLAGS})

    add_executable(test_zero_alloc tests/test_zero_alloc.cpp)
    target_link_libraries(test_zero_alloc PRIVATE auto_imu_core_nosan Threads::Threads)
    target_compile_options(test_zero_alloc PRIVATE ${AUTO_IMU_WARN_FLAGS})
    add_test(NAME test_zero_alloc COMMAND test_zero_alloc)
endif()
