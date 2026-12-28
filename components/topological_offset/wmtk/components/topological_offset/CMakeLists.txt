# topological offset

set(COMPONENT_NAME topological_offset)
add_component(${COMPONENT_NAME})

if(NOT ${WMTK_ENABLE_COMPONENT_${COMPONENT_NAME}})
	return()
endif()

set(SRC_FILES
	TopoOffsetTetMesh.h
	TopoOffsetTetMesh.cpp
	Optimize3d.cpp
	FrontSmooth3d.cpp
	Optimize2d.cpp
	GrowthShared.hpp
	GrowthShared.cpp
	Growth2d.hpp
	Growth2d.cpp
	GrowthCondition2d.cpp
	GrowthCuts2d.cpp
	GrowthOperation2d.cpp
	GrowthTrial2d.cpp
	GrowthRemesh2d.cpp
	GrowthExit2d.cpp
	GrowthOutput2d.cpp
	Growth3d.hpp
	Growth3d.cpp
	GrowthCondition3d.cpp
	GrowthCuts3d.cpp
	GrowthOperation3d.cpp
	GrowthTrial3d.cpp
	GrowthRemesh3d.cpp
	GrowthExit3d.cpp
	GrowthOutput3d.cpp
	TrackedFeatures.hpp

	TopoOffsetTriMesh.h
	TopoOffsetTriMesh.cpp
	FrontSmooth2d.cpp

	Parameters.h

	EdgeSplittingTet.cpp
	EdgeSplittingTri.cpp
	SimplicialComplexBVH.hpp

	OffsetPotential.hpp
	OffsetPotential.cpp
	ExactBandIntegral.hpp
	ExactBandIntegral.cpp
	ExactBandIntegral2D.hpp
	ExactBandIntegral2D.cpp
	TOpsGrowExact.hpp
	TOpsGrowExact.cpp

	topological_offset.hpp
	topological_offset.cpp

	LabelChangeTest.hpp
	LabelChangeMeshes.hpp
	LabelChangeSlides.hpp
	LabelChangeBall.hpp
)

target_sources(wmtk_${COMPONENT_NAME} PRIVATE ${SRC_FILES})

# PYTHON BINDINGS FOR THE 2D POTENTIALS. scripts/visualize_error_field.py draws E = (Phi - c)^2,
# and the `smooth` field is the ipc-toolkit ESP potential -- not something a script can
# reimplement, so the script calls this and gets the same field the run uses. Optional: the
# component builds and the app runs whether or not this target exists.
if(WMTK_PYBIND AND TARGET pybind11::module)
    # No LTO: pybind11_add_module adds its own unless CMAKE_INTERPROCEDURAL_OPTIMIZATION is
    # defined (OFF is CMake's default for every target, so this directory loses nothing). With
    # it, the module's source is compiled -flto -fno-fat-lto-objects while the static libraries
    # it links are plain objects that define the same inline Eigen and libigl functions, and
    # with GCC 15.2 (ubuntu-26.04) the link left TopoOffsetTetMesh.cpp.o's calls to some of them
    # undefined (Eigen's resize, assignment and storage destructor; libigl's default_num_threads
    # guard), apparently because it keeps the module's LTO copies and LTO then drops them. GCC
    # 13.3 linked it. Not NO_EXTRAS: that would also drop the Release strip and, on MSVC,
    # /bigobj. python/src/CMakeLists.txt does the same for wildmeshing._core.
    set(CMAKE_INTERPROCEDURAL_OPTIMIZATION OFF)
    pybind11_add_module(wmtk_offset_field python/offset_field_py.cpp)
    target_link_libraries(wmtk_offset_field PRIVATE wmtk_${COMPONENT_NAME})
    # The component and everything under it are static; a shared module can only link them if
    # they were compiled position-independent.
    set_property(TARGET wmtk_${COMPONENT_NAME} PROPERTY POSITION_INDEPENDENT_CODE ON)
    set_target_properties(wmtk_offset_field PROPERTIES
        LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")
endif()

# The smooth offset potential. Deliberately linked HERE and not into wmtk::toolkit: this is the
# only consumer, and ipc-toolkit brings geogram, filib, TBB and tight_inclusion with it, none of
# which tetwild / triwild / simwild have any use for. Being the only consumer is also why this
# component's test binaries were the only ones exposed when ipc and tight_inclusion compiled
# themselves for the host CPU; recipes/ipc_toolkit.cmake and cmake/FindAVX.cmake stop that.
include(ipc_toolkit)

target_link_libraries(wmtk_${COMPONENT_NAME} PUBLIC
	wmtk::toolkit
	wmtk::simwild
	jse::jse
	ipc::toolkit
)

# #####################
# # TESTS
# #####################
if(${WMTK_COMPONENT_TESTS})
	add_subdirectory(tests)
endif()
