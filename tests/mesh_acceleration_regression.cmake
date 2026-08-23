if(NOT DEFINED PATHTRACER OR NOT DEFINED OUTPUT_DIR)
    message(FATAL_ERROR "PATHTRACER and OUTPUT_DIR are required")
endif()

file(MAKE_DIRECTORY "${OUTPUT_DIR}")
set(linear "${OUTPUT_DIR}/mesh-linear.ppm")
set(bvh "${OUTPUT_DIR}/mesh-bvh.ppm")

foreach(mode IN ITEMS linear bvh)
    execute_process(
        COMMAND "${PATHTRACER}"
            --scene mesh
            --accel "${mode}"
            --width 32
            --samples 2
            --depth 4
            --seed 1729
            --output "${OUTPUT_DIR}/mesh-${mode}.ppm"
        RESULT_VARIABLE render_result
        OUTPUT_QUIET
        ERROR_VARIABLE render_error
    )
    if(NOT render_result EQUAL 0)
        message(FATAL_ERROR "Mesh ${mode} render failed: ${render_error}")
    endif()
endforeach()

file(SHA256 "${linear}" linear_hash)
file(SHA256 "${bvh}" bvh_hash)
if(NOT linear_hash STREQUAL bvh_hash)
    message(FATAL_ERROR "Linear and BVH mesh renders differ")
endif()

file(SIZE "${bvh}" output_size)
if(output_size LESS 100)
    message(FATAL_ERROR "Mesh regression render is unexpectedly small")
endif()
