cmake_minimum_required(VERSION 3.20)
project(simple_physics_engine VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(SPE_SOURCES
    src/world.cpp
    src/collision.cpp
    src/solver.cpp
    src/capi.cpp
)

if(MSVC)
    set(SPE_WARNINGS /W4 /WX /fp:precise)
else()
    set(SPE_WARNINGS -Wall -Wextra -Wpedantic -Werror -ffp-contract=off)
endif()

if(EMSCRIPTEN)
    # The browser build: one self-contained JavaScript file (WebAssembly embedded) exporting the spe_* C interface.
    # Build with scripts/build-wasm-wsl.sh, which copies the result to engine/spe_wasm.js.
    add_executable(spe_wasm ${SPE_SOURCES})
    target_include_directories(spe_wasm PRIVATE include)
    target_compile_options(spe_wasm PRIVATE ${SPE_WARNINGS})
    target_link_options(spe_wasm PRIVATE
        --no-entry
        -sMODULARIZE=1
        -sEXPORT_NAME=createSpeModule
        -sSINGLE_FILE=1
        -sALLOW_MEMORY_GROWTH=1
        -sENVIRONMENT=web,node
        -sEXPORTED_RUNTIME_METHODS=HEAPF64
        -sFILESYSTEM=0)
    set_target_properties(spe_wasm PROPERTIES SUFFIX ".js")
    return()
endif()

add_library(spe STATIC ${SPE_SOURCES})
target_include_directories(spe PUBLIC include)
target_compile_options(spe PUBLIC ${SPE_WARNINGS})

enable_testing()
add_library(spe_demos STATIC demos/scenes.cpp)
target_link_libraries(spe_demos PUBLIC spe)

# Writes viewer/data/*.js for the browser viewer: spe_record viewer/data
add_executable(spe_record demos/record.cpp)
target_link_libraries(spe_record PRIVATE spe_demos)

# Steps per second at 100, 500 and 1000 bodies: scripts/bench-wsl.sh
add_executable(spe_bench bench/bench.cpp)
target_link_libraries(spe_bench PRIVATE spe)

add_executable(spe_tests tests/test_main.cpp tests/test_math.cpp tests/test_world.cpp tests/test_collision.cpp
               tests/test_response.cpp tests/test_demos.cpp tests/test_joints.cpp tests/test_properties.cpp
               tests/test_capi.cpp)
target_link_libraries(spe_tests PRIVATE spe spe_demos)
add_test(NAME spe_tests COMMAND spe_tests)
