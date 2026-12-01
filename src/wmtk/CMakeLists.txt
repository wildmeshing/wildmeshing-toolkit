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
    set_source_files_properties(
        ${CMAKE_CURRENT_SOURCE_DIR}/utils/predicates.cpp
        ${CMAKE_CURRENT_SOURCE_DIR}/history/History.cpp
        ${CMAKE_CURRENT_SOURCE_DIR}/history/VolumeHistory.cpp
        PROPERTIES COMPILE_OPTIONS -ffp-contract=off
    )
endif()
