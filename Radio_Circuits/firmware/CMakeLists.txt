cmake_minimum_required(VERSION 3.16)
project(radio_circuits_firmware VERSION 1.0.0 LANGUAGES C)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type (Release defaults to -O3)" FORCE)
endif()

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

add_subdirectory(dsp)
add_subdirectory(mesh_crypto)

add_executable(bench_rc_target bench_rc_target.c)
target_compile_options(bench_rc_target PRIVATE -Wall -Wextra -Werror -Wpedantic)
if((RC_DSP_ENABLE_SANITIZERS OR MESH_CRYPTO_ENABLE_SANITIZERS) AND NOT MSVC)
    target_compile_options(bench_rc_target PRIVATE -fsanitize=address,undefined -fno-omit-frame-pointer -g -O2)
    target_link_options(bench_rc_target PRIVATE -fsanitize=address,undefined)
endif()
target_link_libraries(bench_rc_target PRIVATE rc_dsp mesh_crypto m)

enable_testing()
add_test(NAME rc_target_bench_smoke COMMAND bench_rc_target --bench)
