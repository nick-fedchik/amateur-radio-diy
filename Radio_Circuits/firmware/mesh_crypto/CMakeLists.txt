cmake_minimum_required(VERSION 3.16)
project(mesh_crypto VERSION 1.0.0 LANGUAGES C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

set(MESH_CRYPTO_DEFAULT_SAN OFF)
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    set(MESH_CRYPTO_DEFAULT_SAN ON)
endif()
option(MESH_CRYPTO_ENABLE_SANITIZERS "Enable ASan and UBSan" ${MESH_CRYPTO_DEFAULT_SAN})

add_compile_options(-Wall -Wextra -Werror -Wpedantic -Wshadow -Wconversion)

if(MESH_CRYPTO_ENABLE_SANITIZERS AND NOT MSVC)
    add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer -g -O2)
    add_link_options(-fsanitize=address,undefined)
endif()

add_library(mesh_crypto STATIC
    src/mesh_crypto_primitives.c
    src/mesh_protocol.c
)
target_include_directories(mesh_crypto PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

enable_testing()

add_executable(test_mesh_crypto tests/test_mesh_crypto.c)
target_link_libraries(test_mesh_crypto PRIVATE mesh_crypto m)

add_test(NAME mesh_crypto_rfc_and_sim COMMAND test_mesh_crypto)

find_program(NM_EXECUTABLE nm)
if(NM_EXECUTABLE)
    add_test(
        NAME mesh_crypto_no_heap_alloc
        COMMAND sh -c "! \"${NM_EXECUTABLE}\" -u \"$<TARGET_FILE:mesh_crypto>\" | grep -E '(^|[^A-Za-z0-9_])(malloc|calloc|realloc|free|aligned_alloc)($|@)'"
    )
endif()
