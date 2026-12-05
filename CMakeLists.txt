cmake_minimum_required(VERSION 3.16)
project(rigzib CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

add_compile_options(-O2 -Wall)

# header-only core in src/
include_directories(src)

add_executable(m1m2_turntable demos/m1m2_turntable.cpp)
add_executable(m3_ik_test demos/m3_ik_test.cpp)
add_executable(m4_walk demos/m4_walk.cpp)
add_executable(m5_bench demos/m5_bench.cpp)
add_executable(m6_showcase demos/m6_showcase.cpp)

add_executable(sdf_view demos/sdf_view.cpp)
target_link_libraries(sdf_view PRIVATE OpenMP::OpenMP_CXX)

add_executable(sdf_showcase demos/sdf_showcase.cpp)
target_link_libraries(sdf_showcase PRIVATE OpenMP::OpenMP_CXX)
