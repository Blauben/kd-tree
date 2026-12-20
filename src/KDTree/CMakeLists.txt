# Including the actual KD Tree source files
file(GLOB_RECURSE SRC
        "${CMAKE_CURRENT_SOURCE_DIR}/*.h"
        "${CMAKE_CURRENT_SOURCE_DIR}/*.cpp")

add_library(${PROJECT_NAME}_lib STATIC ${SRC} ${KD_TREE_GENERATED_INFO_HEADER})
add_library(KDTree::${PROJECT_NAME}_lib ALIAS ${PROJECT_NAME}_lib)

if (NOT BUILD_KD_TREE_EXECUTABLE)
    add_library(KDTree::${PROJECT_NAME} ALIAS ${PROJECT_NAME}_lib)
endif()

set_target_properties(${PROJECT_NAME}_lib PROPERTIES
            ARCHIVE_OUTPUT_DIRECTORY ${KD_TREE_BINARY_DIR}
            LIBRARY_OUTPUT_DIRECTORY ${KD_TREE_BINARY_DIR}
            RUNTIME_OUTPUT_DIRECTORY ${KD_TREE_BINARY_DIR}
)

# LTO only for the optimized configs, debug builds stay quick to link and easy to step through
if (KD_TREE_ENABLE_LTO)
    include(CheckIPOSupported)
    check_ipo_supported(RESULT KD_TREE_IPO_SUPPORTED OUTPUT KD_TREE_IPO_ERROR LANGUAGES CXX)
    if (KD_TREE_IPO_SUPPORTED)
        message(STATUS "KD Tree LTO              ON (Release, RelWithDebInfo)")
        set_target_properties(${PROJECT_NAME}_lib PROPERTIES
                INTERPROCEDURAL_OPTIMIZATION_RELEASE ON
                INTERPROCEDURAL_OPTIMIZATION_RELWITHDEBINFO ON
        )
    else ()
        message(STATUS "KD Tree LTO              not supported by this toolchain: ${KD_TREE_IPO_ERROR}")
    endif ()
endif ()

# Install targets, headers and exported target file for package config
include(GNUInstallDirs)

install(TARGETS ${PROJECT_NAME}_lib ${KD_TREE_TETGEN_TARGET}
    EXPORT KDTreeTargets
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
    INCLUDES DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/KDTree
)

install(EXPORT KDTreeTargets
    NAMESPACE KDTree::
    FILE KDTreeTargets.cmake
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/KDTree
)

install(DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/
    DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/KDTree
    FILES_MATCHING PATTERN "*.h" PATTERN "*.hpp"
)
