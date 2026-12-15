cmake_minimum_required(VERSION 3.16)
project(AetherSafe3D VERSION 1.0.0 LANGUAGES CXX)

option(WITH_CUDA "Enable NVIDIA CUDA 4D Occupancy Risk Field Kernel" OFF)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic -O3)
include_directories(include)

set(CORE_SOURCES src/kernel.cpp src/c_api.cpp)
if(WITH_CUDA)
    enable_language(CUDA)
    list(APPEND CORE_SOURCES src/cuda_occupancy_risk.cu)
    add_compile_definitions(AETHERSAFE_HAS_CUDA=1)
endif()

add_library(aethersafe_core STATIC ${CORE_SOURCES})

add_executable(aethersafe_benchmark apps/aethersafe_benchmark.cpp)
target_link_libraries(aethersafe_benchmark PRIVATE aethersafe_core)

add_executable(generate_telemetry apps/generate_telemetry.cpp)
target_link_libraries(generate_telemetry PRIVATE aethersafe_core)

enable_testing()
add_executable(test_safety_kernel tests/test_safety_kernel.cpp)
target_link_libraries(test_safety_kernel PRIVATE aethersafe_core)
add_test(NAME SafetyAndDeterminismTests COMMAND test_safety_kernel)

add_executable(test_penumbra_filter tests/test_penumbra_filter.cpp)
target_include_directories(test_penumbra_filter PRIVATE include)
add_test(NAME PenumbraFilterTests COMMAND test_penumbra_filter)
