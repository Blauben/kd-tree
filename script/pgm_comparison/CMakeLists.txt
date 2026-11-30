# Builds pgm_comparison against one polyhedral-gravity-model checkout.
# Configure once per variant, e.g.
#   cmake -S script/pgm_comparison -B build/pgm-bundled-omp -DPG_SOURCE_DIR=<PG main> -DPG_VARIANT=bundled \
#         -DPOLYHEDRAL_GRAVITY_PARALLELIZATION=OMP -DCMAKE_BUILD_TYPE=Release
#   cmake -S script/pgm_comparison -B build/pgm-library-omp -DPG_SOURCE_DIR=<PG branch> -DPG_VARIANT=library \
#         -DFETCHCONTENT_SOURCE_DIR_KDTREE=<this kd-tree checkout> -DPOLYHEDRAL_GRAVITY_PARALLELIZATION=OMP -DCMAKE_BUILD_TYPE=Release
# The FETCHCONTENT_SOURCE_DIR_KDTREE override makes PG use the local kd-tree instead of the tag in its cmake/kd-tree.cmake.
cmake_minimum_required(VERSION 3.16)
project(pgm_comparison CXX)

# the branch needs C++20 for the kd-tree headers, main is fine with it too
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(PG_SOURCE_DIR "" CACHE PATH "polyhedral-gravity-model checkout to benchmark")
set(PG_VARIANT "" CACHE STRING "label written into the benchmark json context (bundled/library)")
if (NOT EXISTS "${PG_SOURCE_DIR}/CMakeLists.txt")
    message(FATAL_ERROR "PG_SOURCE_DIR must point to a polyhedral-gravity-model checkout, got '${PG_SOURCE_DIR}'")
endif ()

# only the PG library, everything else just costs fetch + build time
set(BUILD_POLYHEDRAL_GRAVITY_EXECUTABLE OFF CACHE BOOL "" FORCE)
set(BUILD_POLYHEDRAL_GRAVITY_PYTHON_INTERFACE OFF CACHE BOOL "" FORCE)
set(BUILD_POLYHEDRAL_GRAVITY_TESTS OFF CACHE BOOL "" FORCE)
set(BUILD_POLYHEDRAL_GRAVITY_DOCS OFF CACHE BOOL "" FORCE)
# old suite on main, would pull its own google benchmark
set(BUILD_POLYHEDRAL_GRAVITY_TIME_MEASUREMENT OFF CACHE BOOL "" FORCE)
set(POLYHEDRAL_GRAVITY_LOGGING_LEVEL "WARN" CACHE STRING "" FORCE)
set(KD_TREE_LOGGING_LEVEL "WARN" CACHE STRING "" FORCE)

# PG fetches tetgen 1.6, which still says cmake_minimum_required(3.1). CMake 4 refuses anything < 3.5,
# so bump it for all subprojects. older CMake just ignores this variable
set(CMAKE_POLICY_VERSION_MINIMUM 3.5)

add_subdirectory(${PG_SOURCE_DIR} polyhedral-gravity EXCLUDE_FROM_ALL)

# same google benchmark version as the kd-tree suite (KDTree_time)
include(FetchContent)
set(BENCHMARK_ENABLE_TESTING OFF CACHE BOOL "" FORCE)
set(BENCHMARK_ENABLE_GTEST_TESTS OFF CACHE BOOL "" FORCE)
set(BENCHMARK_ENABLE_INSTALL OFF CACHE BOOL "" FORCE)
FetchContent_Declare(googlebenchmark
        GIT_REPOSITORY https://github.com/google/benchmark.git
        GIT_TAG v1.9.4
)
FetchContent_MakeAvailable(googlebenchmark)

add_executable(pgm_comparison pgm_comparison.cpp)
target_link_libraries(pgm_comparison PRIVATE polyhedralGravity_lib benchmark::benchmark)
target_compile_definitions(pgm_comparison PRIVATE
        PG_MESH_DIR="${PG_SOURCE_DIR}/example-config/data"
        PG_VARIANT="${PG_VARIANT}"
)
# main still has the tree in its own sources, the branch links the kd-tree library instead
if (EXISTS "${PG_SOURCE_DIR}/src/polyhedralGravity/model/KDTree/KDTree.h")
    message(STATUS "pgm_comparison: bundled kd-tree found, NoTreeCheck enabled")
    target_compile_definitions(pgm_comparison PRIVATE PG_BUNDLED_KDTREE)
else ()
    message(STATUS "pgm_comparison: no bundled kd-tree, benchmarking the linked kd-tree library")
endif ()
