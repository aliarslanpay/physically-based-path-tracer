cmake_minimum_required(VERSION 3.20)

project(cpp_physically_based_path_tracer VERSION 1.0.0 LANGUAGES CXX)

option(PATHTRACER_WARNINGS_AS_ERRORS "Treat compiler warnings as errors" OFF)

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

add_library(pathtracer_core
        src/camera.cpp
        src/cli.cpp
        src/color_pipeline.cpp
        src/geometry.cpp
        src/image.cpp
        src/materials.cpp
        src/ppm_writer.cpp
        src/renderer.cpp
        src/scenes.cpp
)

target_include_directories(pathtracer_core PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

target_compile_features(pathtracer_core PUBLIC cxx_std_20)

pathtracer_enable_warnings(pathtracer_core)

add_executable(pathtracer src/main.cpp)
target_link_libraries(pathtracer PRIVATE pathtracer_core)

pathtracer_enable_warnings(pathtracer)