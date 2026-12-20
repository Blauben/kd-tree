# kd-tree vs. CGAL AABB tree benchmark (cgal_comparison), both linked into one binary so compiler and flags match.
# Configure once per kd-tree backend, e.g.
#   cmake -S script/cgal_comparison -B build/cgal-omp -DKD_TREE_PARALLELIZATION=OMP -DCMAKE_BUILD_TYPE=Release
#   cmake --build build/cgal-omp --target cgal_comparison
# Meshes: by default the scaled meshes get generated into <build>/resources (needs python + open3d, see
# cmake/scale_test_meshes.cmake). Point KD_TREE_MESH_DIR at an existing one to skip that, e.g.
#   -DKD_TREE_MESH_DIR=$PWD/build/test-release/resources
# CGAL: an installed CGAL >= 6 is used if find_package finds it, otherwise CGAL + Boost headers are fetched
# (header only, GMP is disabled). -DCGAL_COMPARISON_FETCH_CGAL=ON forces the fetched version.
cmake_minimum_required(VERSION 3.18)
project(cgal_comparison CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if (NOT CMAKE_CONFIGURATION_TYPES AND NOT CMAKE_BUILD_TYPE)
    # CGAL in debug is all assertions, numbers would be useless
    set(CMAKE_BUILD_TYPE "Release" CACHE STRING "" FORCE)
endif ()

get_filename_component(KD_TREE_REPO_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)

##########
# kd-tree
##########
set(KD_TREE_LOGGING_LEVEL "WARN" CACHE STRING "" FORCE)
set(KD_TREE_PARALLELIZATION "CPP" CACHE STRING "kd-tree host parallelization (CPP or OMP)")
# tetgen still says cmake_minimum_required(3.1), CMake 4 refuses < 3.5
set(CMAKE_POLICY_VERSION_MINIMUM 3.5)
add_subdirectory(${KD_TREE_REPO_DIR} kdtree EXCLUDE_FROM_ALL)

#########
# meshes
#########
set(KD_TREE_MESH_DIR "" CACHE PATH "existing dir with the scaled meshes, empty = generate them into <build>/resources")
if (KD_TREE_MESH_DIR)
    # just steal the size list from scale_test_meshes.cmake, no venv/open3d needed then
    file(STRINGS "${KD_TREE_REPO_DIR}/cmake/scale_test_meshes.cmake" _amounts_line REGEX "^set\\(KD_TREE_SCALED_MESH_AMOUNTS ")
    string(REGEX REPLACE "^set\\(KD_TREE_SCALED_MESH_AMOUNTS ([0-9 ]+)\\).*" "\\1" _amounts "${_amounts_line}")
    separate_arguments(KD_TREE_SCALED_MESH_AMOUNTS UNIX_COMMAND "${_amounts}")
    set(CGAL_CMP_MESH_DIR "${KD_TREE_MESH_DIR}")
    message(STATUS "cgal_comparison: using existing meshes in ${CGAL_CMP_MESH_DIR}")
else ()
    # scale_test_meshes.cmake wants these, normally set by the kd-tree's own CMakeLists
    set(KD_TREE_SOURCE_DIR "${KD_TREE_REPO_DIR}")
    set(KD_TREE_BINARY_DIR "${CMAKE_CURRENT_BINARY_DIR}")
    list(APPEND CMAKE_MODULE_PATH "${KD_TREE_REPO_DIR}/cmake")
    include(scale_test_meshes)
    set(CGAL_CMP_MESH_DIR "${SCALED_MESH_DIR}")
endif ()
if (NOT KD_TREE_SCALED_MESH_AMOUNTS)
    message(FATAL_ERROR "cgal_comparison: couldn't figure out the scaled mesh sizes")
endif ()
list(JOIN KD_TREE_SCALED_MESH_AMOUNTS "," CGAL_CMP_MESH_SIZES)

#######
# CGAL
#######
include(FetchContent)
option(CGAL_COMPARISON_FETCH_CGAL "Fetch CGAL (+ Boost if missing) instead of using an installed CGAL" OFF)
set(CGAL_COMPARISON_CGAL_VERSION "6.1" CACHE STRING "CGAL release to fetch")
set(CGAL_COMPARISON_BOOST_VERSION "1.87.0" CACHE STRING "Boost release to fetch if none is installed")

if (NOT CGAL_COMPARISON_FETCH_CGAL)
    find_package(CGAL 6.0 QUIET CONFIG)
endif ()

if (CGAL_FOUND)
    message(STATUS "cgal_comparison: using installed CGAL ${CGAL_VERSION} from ${CGAL_DIR}")
    set(CGAL_CMP_CGAL_TARGET CGAL::CGAL)
else ()
    message(STATUS "cgal_comparison: fetching CGAL ${CGAL_COMPARISON_CGAL_VERSION}")
    # SOURCE_SUBDIR that doesn't exist -> download only, no add_subdirectory. CGAL is header only anyway
    FetchContent_Declare(cgal
            URL https://github.com/CGAL/cgal/releases/download/v${CGAL_COMPARISON_CGAL_VERSION}/CGAL-${CGAL_COMPARISON_CGAL_VERSION}-library.tar.xz
            DOWNLOAD_EXTRACT_TIMESTAMP ON
            SOURCE_SUBDIR do-not-add
    )
    FetchContent_MakeAvailable(cgal)

    add_library(cgal_headers INTERFACE)
    target_include_directories(cgal_headers SYSTEM INTERFACE "${cgal_SOURCE_DIR}/include")
    # no GMP around -> Boost.Multiprecision does the exact fallback of Epick
    target_compile_definitions(cgal_headers INTERFACE CGAL_DISABLE_GMP CGAL_DISABLE_MPFR)

    find_package(Boost 1.74 QUIET CONFIG)
    if (Boost_FOUND)
        message(STATUS "cgal_comparison: using installed Boost ${Boost_VERSION}")
        target_link_libraries(cgal_headers INTERFACE Boost::headers)
    else ()
        # the b2 tarball has the flat boost/ header dir, the -cmake one doesn't. ~100 MB, sorry
        message(STATUS "cgal_comparison: fetching Boost ${CGAL_COMPARISON_BOOST_VERSION} headers")
        FetchContent_Declare(boost_headers
                URL https://github.com/boostorg/boost/releases/download/boost-${CGAL_COMPARISON_BOOST_VERSION}/boost-${CGAL_COMPARISON_BOOST_VERSION}-b2-nodocs.tar.xz
                DOWNLOAD_EXTRACT_TIMESTAMP ON
                SOURCE_SUBDIR do-not-add
        )
        FetchContent_MakeAvailable(boost_headers)
        target_include_directories(cgal_headers SYSTEM INTERFACE "${boost_headers_SOURCE_DIR}")
    endif ()
    set(CGAL_CMP_CGAL_TARGET cgal_headers)
endif ()

###################
# google benchmark
###################
# same version as KDTree_time
set(BENCHMARK_ENABLE_TESTING OFF CACHE BOOL "" FORCE)
set(BENCHMARK_ENABLE_GTEST_TESTS OFF CACHE BOOL "" FORCE)
set(BENCHMARK_ENABLE_INSTALL OFF CACHE BOOL "" FORCE)
FetchContent_Declare(googlebenchmark
        GIT_REPOSITORY https://github.com/google/benchmark.git
        GIT_TAG v1.9.4
)
FetchContent_MakeAvailable(googlebenchmark)

#############
# executable
#############
add_executable(cgal_comparison cgal_comparison.cpp)
target_link_libraries(cgal_comparison PRIVATE KDTree_lib ${CGAL_CMP_CGAL_TARGET} benchmark::benchmark)
target_compile_definitions(cgal_comparison PRIVATE
        CGAL_CMP_MESH_DIR="${CGAL_CMP_MESH_DIR}"
        CGAL_CMP_MESH_SIZES=${CGAL_CMP_MESH_SIZES}
        CGAL_CMP_KD_TREE_PARALLELIZATION="${KD_TREE_PARALLELIZATION}"
)
if (MSVC)
    # CGAL templates blow past the default section limit
    target_compile_options(cgal_comparison PRIVATE /bigobj)
    target_compile_definitions(cgal_comparison PRIVATE NOMINMAX)
endif ()
if (TARGET scale_test_meshes)
    add_dependencies(cgal_comparison scale_test_meshes)
endif ()
