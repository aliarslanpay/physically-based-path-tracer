cmake_minimum_required(VERSION 3.20)

project(cpp_physically_based_path_tracer VERSION 1.0.0 LANGUAGES CXX)

option(PATHTRACER_WARNINGS_AS_ERRORS "Treat compiler warnings as errors" OFF)
option(PATHTRACER_BUILD_BENCHMARKS "Build the benchmark executables" ON)

set(THREADS_PREFER_PTHREAD_FLAG TRUE)
find_package(Threads REQUIRED)

add_library(pathtracer_core
        src/aabb.cpp
        src/accelerator.cpp
        src/bvh.cpp
        src/camera.cpp
        src/cli.cpp
        src/color_pipeline.cpp
        src/geometry.cpp
        src/image.cpp
        src/materials.cpp
        src/obj_loader.cpp
        src/ppm_writer.cpp
        src/procedural_mesh.cpp
        src/renderer.cpp
        src/scenes.cpp
        src/triangle_mesh.cpp
)

target_include_directories(pathtracer_core PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_compile_features(pathtracer_core PUBLIC cxx_std_20)
target_link_libraries(pathtracer_core PRIVATE Threads::Threads)
target_compile_definitions(pathtracer_core PRIVATE
        PATHTRACER_ASSET_DIR="${CMAKE_CURRENT_SOURCE_DIR}/assets/models"
)

function(pathtracer_enable_warnings target)
    if(MSVC)
        target_compile_options(${target} PRIVATE /W4 /permissive-)
        if(PATHTRACER_WARNINGS_AS_ERRORS)
            target_compile_options(${target} PRIVATE /WX)
        endif()
    elseif(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(${target} PRIVATE
                -Wall
                -Wextra
                -Wpedantic
                -Wconversion
                -Wsign-conversion
                -Wshadow
        )
        if(PATHTRACER_WARNINGS_AS_ERRORS)
            target_compile_options(${target} PRIVATE -Werror)
        endif()
    endif()
endfunction()

pathtracer_enable_warnings(pathtracer_core)

add_executable(pathtracer src/main.cpp)
target_link_libraries(pathtracer PRIVATE pathtracer_core)
pathtracer_enable_warnings(pathtracer)

if(PATHTRACER_BUILD_BENCHMARKS)
    add_executable(pathtracer_benchmark benchmarks/acceleration_benchmark.cpp)
    target_link_libraries(pathtracer_benchmark PRIVATE pathtracer_core)
    pathtracer_enable_warnings(pathtracer_benchmark)
    add_executable(pathtracer_bvh_workloads benchmarks/bvh_workloads.cpp)
    target_link_libraries(pathtracer_bvh_workloads PRIVATE pathtracer_core)
    pathtracer_enable_warnings(pathtracer_bvh_workloads)
    add_executable(pathtracer_render_scaling benchmarks/render_scaling.cpp)
    target_include_directories(pathtracer_render_scaling PRIVATE src)
    target_link_libraries(pathtracer_render_scaling PRIVATE pathtracer_core)
    pathtracer_enable_warnings(pathtracer_render_scaling)
endif()

include(CTest)
if(BUILD_TESTING)
    add_executable(pathtracer_tests tests/tests.cpp)
    target_include_directories(pathtracer_tests PRIVATE src)
    target_link_libraries(pathtracer_tests PRIVATE pathtracer_core Threads::Threads)
    pathtracer_enable_warnings(pathtracer_tests)

    add_test(NAME unit_tests COMMAND pathtracer_tests)
    set_tests_properties(unit_tests PROPERTIES TIMEOUT 45)
    add_test(
            NAME deterministic_render_regression
            COMMAND ${CMAKE_COMMAND}
            -DPATHTRACER=$<TARGET_FILE:pathtracer>
            -DOUTPUT_DIR=${CMAKE_CURRENT_BINARY_DIR}/regression
            -P ${CMAKE_CURRENT_SOURCE_DIR}/tests/render_regression.cmake
    )
    add_test(
            NAME mesh_acceleration_equivalence
            COMMAND ${CMAKE_COMMAND}
            -DPATHTRACER=$<TARGET_FILE:pathtracer>
            -DOUTPUT_DIR=${CMAKE_CURRENT_BINARY_DIR}/mesh-regression
            -P ${CMAKE_CURRENT_SOURCE_DIR}/tests/mesh_acceleration_regression.cmake
    )
    add_test(NAME cli_rejects_invalid_width COMMAND pathtracer --width 0)
    add_test(NAME cli_rejects_invalid_accelerator COMMAND pathtracer --accel octree)
    set_tests_properties(cli_rejects_invalid_width PROPERTIES
            WILL_FAIL TRUE
    )
    set_tests_properties(cli_rejects_invalid_accelerator PROPERTIES
            WILL_FAIL TRUE
    )
    add_test(
            NAME parallel_render_equivalence
            COMMAND ${CMAKE_COMMAND}
            -DPATHTRACER=$<TARGET_FILE:pathtracer>
            -DOUTPUT_DIR=${CMAKE_CURRENT_BINARY_DIR}/parallel-regression
            -P ${CMAKE_CURRENT_SOURCE_DIR}/tests/parallel_render_regression.cmake
    )
    add_test(
            NAME cli_rejects_invalid_threads
            COMMAND ${CMAKE_COMMAND}
            -DPATHTRACER=$<TARGET_FILE:pathtracer>
            -DOUTPUT_DIR=${CMAKE_CURRENT_BINARY_DIR}/threads-regression
            -DTEST_INVALID_THREADS=ON
            -P ${CMAKE_CURRENT_SOURCE_DIR}/tests/parallel_render_regression.cmake
    )
    set_tests_properties(parallel_render_equivalence cli_rejects_invalid_threads
            PROPERTIES TIMEOUT 45)
endif()
