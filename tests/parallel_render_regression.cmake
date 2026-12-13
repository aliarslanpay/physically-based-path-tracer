if(NOT DEFINED PATHTRACER OR NOT DEFINED OUTPUT_DIR)
    message(FATAL_ERROR "PATHTRACER and OUTPUT_DIR are required")
endif()

file(MAKE_DIRECTORY "${OUTPUT_DIR}")

function(require_threads_error value result error path)
    if(NOT result STREQUAL "1" OR NOT error MATCHES "^error: [^\n]*--threads")
        message(FATAL_ERROR "Invalid --threads '${value}' returned ${result}: ${error}")
    endif()
    if(EXISTS "${path}")
        message(FATAL_ERROR "Invalid --threads '${value}' created ${path}")
    endif()
endfunction()

if(TEST_INVALID_THREADS)
    set(path "${OUTPUT_DIR}/invalid.ppm")
    file(REMOVE "${path}")
    execute_process(
        COMMAND "${PATHTRACER}" --output "${path}" --threads
        RESULT_VARIABLE result OUTPUT_QUIET ERROR_VARIABLE error TIMEOUT 10
    )
    require_threads_error("missing" "${result}" "${error}" "${path}")
    foreach(value IN ITEMS "" -1 257 999999999999999999999 2x 1.5 auto)
        execute_process(
            COMMAND "${PATHTRACER}" --output "${path}" --threads "${value}"
            RESULT_VARIABLE result OUTPUT_QUIET ERROR_VARIABLE error TIMEOUT 10
        )
        require_threads_error("${value}" "${result}" "${error}" "${path}")
    endforeach()
    return()
endif()

function(render_case scene accelerator label width height request effective)
    set(arguments)
    if(NOT accelerator STREQUAL "default")
        list(APPEND arguments --accel "${accelerator}")
    endif()
    set(expected_request "${request}")
    if(request STREQUAL "default")
        set(expected_request "1")
    else()
        list(APPEND arguments --threads "${request}")
        if(request STREQUAL "0")
            set(expected_request "0 [(]auto[)]")
        endif()
    endif()

    set(path "${OUTPUT_DIR}/${scene}-${accelerator}-${label}.ppm")
    file(REMOVE "${path}")
    execute_process(
        COMMAND "${PATHTRACER}" --scene "${scene}" ${arguments}
            --width "${width}" --samples 3 --depth 5 --seed 1729 --exposure 1.15
            --output "${path}"
        RESULT_VARIABLE result OUTPUT_VARIABLE output ERROR_VARIABLE error TIMEOUT 10
    )
    if(NOT result STREQUAL "0")
        message(FATAL_ERROR "${label} render returned ${result}: ${error}")
    endif()
    if(NOT output MATCHES "Render participants: requested=${expected_request}, effective=(${effective})[\r\n]")
        message(FATAL_ERROR "Unexpected ${label} participant counts in ${output}")
    endif()
    set(header "P6\n${width} ${height}\n255\n")
    string(LENGTH "${header}" header_length)
    file(READ "${path}" actual_header LIMIT "${header_length}")
    file(SIZE "${path}" actual_size)
    math(EXPR expected_size "${header_length} + 3 * ${width} * ${height}")
    if(NOT actual_header STREQUAL header OR NOT actual_size EQUAL expected_size)
        message(FATAL_ERROR "Unexpected PPM header or size in ${path}")
    endif()
    set(rendered_file "${path}" PARENT_SCOPE)
endfunction()

function(compare_images first second)
    execute_process(
        COMMAND "${CMAKE_COMMAND}" -E compare_files "${first}" "${second}"
        RESULT_VARIABLE result
    )
    if(NOT result STREQUAL "0")
        message(FATAL_ERROR "Render files differ: ${first} and ${second}")
    endif()
endfunction()

foreach(scene IN ITEMS materials mesh)
    render_case("${scene}" bvh omitted 65 37 default 1)
    set(reference "${rendered_file}")
    foreach(accelerator IN ITEMS linear bvh)
        foreach(count IN ITEMS 1 2 4)
            render_case("${scene}" "${accelerator}" "${count}" 65 37 "${count}" "${count}")
            compare_images("${reference}" "${rendered_file}")
        endforeach()
        render_case("${scene}" "${accelerator}" repeat 65 37 4 4)
        compare_images("${reference}" "${rendered_file}")
        render_case("${scene}" "${accelerator}" auto 65 37 0 "[1-9]|1[0-5]")
        compare_images("${reference}" "${rendered_file}")
    endforeach()
    render_case("${scene}" default default-accelerator 65 37 2 2)
    compare_images("${reference}" "${rendered_file}")
endforeach()

render_case(materials bvh one-tile 1 1 256 1)
render_case(materials bvh two-tiles 17 10 16 2)
