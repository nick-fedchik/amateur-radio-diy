cmake_minimum_required(VERSION 3.16)
project(rc_dsp VERSION 1.0.0 LANGUAGES C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

set(RC_DSP_DEFAULT_SAN OFF)
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    set(RC_DSP_DEFAULT_SAN ON)
endif()
option(RC_DSP_ENABLE_SANITIZERS "Enable AddressSanitizer and UndefinedBehaviorSanitizer" ${RC_DSP_DEFAULT_SAN})

add_compile_options(-Wall -Wextra -Werror -Wpedantic -Wshadow -Wconversion)

if(RC_DSP_ENABLE_SANITIZERS AND NOT MSVC)
    add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer -g -O2)
    add_link_options(-fsanitize=address,undefined)
endif()

add_library(rc_dsp STATIC
    src/rc_dsp.c
)
target_include_directories(rc_dsp PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

enable_testing()

add_executable(test_rc_dsp tests/test_rc_dsp.c)
target_link_libraries(test_rc_dsp PRIVATE rc_dsp m)

add_test(NAME rc_dsp_unit_suite COMMAND test_rc_dsp)

find_program(NM_EXECUTABLE nm)
if(NM_EXECUTABLE)
    add_test(
        NAME rc_dsp_no_heap_alloc
        COMMAND ${CMAKE_COMMAND} -E env bash -c
            "! \"${NM_EXECUTABLE}\" -u \"$<TARGET_FILE:rc_dsp>\" | grep -E '(^|[[:space:]])(malloc|calloc|realloc|free|aligned_alloc)($|@)'"
    )
endif()
