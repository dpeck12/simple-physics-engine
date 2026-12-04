cmake_minimum_required(VERSION 3.20)
project(simple_physics_engine VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(spe STATIC
    src/world.cpp
    src/collision.cpp
    src/solver.cpp
)
target_include_directories(spe PUBLIC include)

if(MSVC)
    target_compile_options(spe PUBLIC /W4 /WX /fp:precise)
else()
    target_compile_options(spe PUBLIC -Wall -Wextra -Wpedantic -Werror -ffp-contract=off)
endif()

enable_testing()
add_executable(spe_tests tests/test_main.cpp tests/test_math.cpp tests/test_world.cpp tests/test_collision.cpp tests/test_response.cpp)
target_link_libraries(spe_tests PRIVATE spe)
add_test(NAME spe_tests COMMAND spe_tests)
