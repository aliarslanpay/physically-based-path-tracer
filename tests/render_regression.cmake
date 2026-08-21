if(NOT DEFINED PATHTRACER OR NOT DEFINED OUTPUT_DIR)
    message(FATAL_ERROR "PATHTRACER and OUTPUT_DIR are required")
endif()

file(MAKE_DIRECTORY "${OUTPUT_DIR}")
set(first "${OUTPUT_DIR}/first.ppm")
set(second "${OUTPUT_DIR}/second.ppm")

foreach(output IN ITEMS "${first}" "${second}")
    execute_process(
        COMMAND "${PATHTRACER}"
            --scene materials
            --width 24
            --samples 3
            --depth 4
            --seed 1729
            --output "${output}"
        RESULT_VARIABLE render_result
        OUTPUT_QUIET
        ERROR_VARIABLE render_error
    )
    if(NOT render_result EQUAL 0)
        message(FATAL_ERROR "Deterministic smoke render failed: ${render_error}")
    endif()
endforeach()

file(SHA256 "${first}" first_hash)
file(SHA256 "${second}" second_hash)
if(NOT first_hash STREQUAL second_hash)
    message(FATAL_ERROR "Fixed-seed renders differ")
endif()

file(SIZE "${first}" output_size)
if(output_size LESS 100)
    message(FATAL_ERROR "Smoke render is unexpectedly small")
endif()
