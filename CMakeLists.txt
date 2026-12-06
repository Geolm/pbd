cmake_minimum_required(VERSION 3.16)
project(pbd C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

add_library(pbd STATIC src/pbd.c src/collision.c)
target_include_directories(pbd PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)

option(PBD_ENABLE_ASAN "Build with AddressSanitizer" OFF)
if(PBD_ENABLE_ASAN)
    add_compile_options(-fsanitize=address -fno-omit-frame-pointer)
    add_link_options(-fsanitize=address)
endif()

enable_testing()

add_executable(unit_tests
    tests/unit_tests.c
    tests/test_pbd.c
    tests/integration_tests.c
    tests/rig_tests.c
    tests/collision_tests.c
)
target_link_libraries(unit_tests PRIVATE pbd)
target_include_directories(unit_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/third_party)

add_test(NAME unit_tests COMMAND unit_tests)
