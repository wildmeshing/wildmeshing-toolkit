set(COMPONENT_NAME tracking)
add_component(${COMPONENT_NAME})

if(NOT ${WMTK_ENABLE_COMPONENT_${COMPONENT_NAME}})
    return()
endif()

set(SRC_FILES
	SurfaceMap.hpp
	SurfaceMap.cpp
	segment_walk.hpp
	segment_walk.cpp
	dyadic.hpp
	CurveMap.hpp
	CurveMap.cpp
	volume_dd.hpp
	volume_fixed.hpp
	VolumeMap.hpp
	VolumeMap.cpp
	volume_clip.inl
	volume_surfaces.inl
	volume_complex.hpp
	volume_complex.cpp
	volume_geometry.hpp
	volume_geometry.cpp
	volume_atlas.hpp
	volume_atlas.cpp
	volume_io.hpp
	volume_io.cpp
	volume_app.hpp
	volume_app.cpp

	slim2d.hpp
	slim2d.cpp
	scaffold2d.hpp
	scaffold2d.cpp

	surface_io.hpp
	surface_io.cpp

	transfer.hpp
	transfer.cpp

	tracking.hpp
	tracking.cpp

	app.cpp
)

target_sources(wmtk_${COMPONENT_NAME} PRIVATE ${SRC_FILES})

target_link_libraries(wmtk_${COMPONENT_NAME} PUBLIC
	wmtk::toolkit
)

# The error bounds of segment_walk.cpp, the double-double arithmetic of wmtk/utils/dd.hpp and the
# bounded double-doubles of volume_dd.hpp assume every product is rounded on its own: no fused
# multiply-add the compiler chose. Clang contracts within an expression by default, and GCC
# across them in its GNU modes. PUBLIC so any target including volume_dd.hpp / volume_geometry.hpp
# also disables implicit FMA contraction. (Not -mfma, which changes Eigen's alignment; MSVC does
# not contract under /fp:precise.)
if(CMAKE_CXX_COMPILER_ID MATCHES "Clang|GNU")
	target_compile_options(wmtk_${COMPONENT_NAME} PUBLIC -ffp-contract=off)
endif()

######################
## TESTS
######################

if(${WMTK_COMPONENT_TESTS})
    add_subdirectory(tests)
endif()
