cmake_minimum_required(VERSION 3.20)
project(hm3d_cpp VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(Threads REQUIRED)

add_library(hm3d_core STATIC
    src/json.cpp
    src/bvh.cpp
    src/house.cpp
    src/renderer.cpp
    src/io_png.cpp
    src/drone_link.cpp
    src/sim_world.cpp
    src/pilot.cpp
    src/bundle.cpp
)

target_include_directories(hm3d_core PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(hm3d_core PUBLIC Threads::Threads)

target_compile_options(hm3d_core PRIVATE
    -Wall -Wextra -Wpedantic
)

add_executable(hm3d_sim src/sim_main.cpp)
target_link_libraries(hm3d_sim PRIVATE hm3d_core)
target_compile_options(hm3d_sim PRIVATE -Wall -Wextra -Wpedantic)

add_executable(hm3d_pilot src/pilot_main.cpp)
target_link_libraries(hm3d_pilot PRIVATE hm3d_core)
target_compile_options(hm3d_pilot PRIVATE -Wall -Wextra -Wpedantic)

add_executable(hm3d_reconstruct src/reconstruct_main.cpp)
target_link_libraries(hm3d_reconstruct PRIVATE hm3d_core)
target_compile_options(hm3d_reconstruct PRIVATE -Wall -Wextra -Wpedantic)

enable_testing()
add_executable(hm3d_core_tests tests/test_core.cpp)
target_link_libraries(hm3d_core_tests PRIVATE hm3d_core)
target_compile_options(hm3d_core_tests PRIVATE -Wall -Wextra -Wpedantic)
add_test(NAME hm3d_core_tests COMMAND hm3d_core_tests)
