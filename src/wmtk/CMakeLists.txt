# ###############################################################################
# WildMeshingToolkit library
# ###############################################################################

# Core library
file(GLOB_RECURSE SRC_FILES CONFIGURE_DEPENDS
    "*.cpp"
    "*.h"
    "*.hpp"
)
message(DEBUG "SRC_FILES: ${SRC_FILES}")

target_sources(wildmeshing_toolkit PRIVATE ${SRC_FILES})

# Error-free transformations in wmtk::dd and NFG's expansion arithmetic must not be contracted
# into compiler-chosen FMAs; set per-file so meshing code stays untouched.
if(CMAKE_CXX_COMPILER_ID MATCHES "Clang|GNU")
    # wildmeshing_toolkit is created in the top-level CMakeLists.txt: without TARGET_DIRECTORY
    # the property would only reach targets made in this directory, and the files would get the
    # option only through VolumeRemesher's public compile options.
    set_source_files_properties(
        ${CMAKE_CURRENT_SOURCE_DIR}/utils/predicates.cpp
        ${CMAKE_CURRENT_SOURCE_DIR}/history/History.cpp
        ${CMAKE_CURRENT_SOURCE_DIR}/history/VolumeHistory.cpp
        TARGET_DIRECTORY wildmeshing_toolkit
        PROPERTIES COMPILE_OPTIONS -ffp-contract=off
    )
endif()
