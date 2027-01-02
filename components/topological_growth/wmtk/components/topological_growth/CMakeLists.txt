# topological growth

set(COMPONENT_NAME topological_growth)
add_component(${COMPONENT_NAME})

if(NOT ${WMTK_ENABLE_COMPONENT_${COMPONENT_NAME}})
	return()
endif()

set(SRC_FILES
	GrowthMesh2d.hpp
	GrowthMesh2d.cpp
	GrowthMesh3d.hpp
	GrowthMesh3d.cpp
	GrowthShared.hpp
	GrowthShared.cpp
	Growth.hpp
	Growth.cpp
	GrowthScaffold2d.hpp
	GrowthScaffold2d.cpp
	GrowthOperation2d.hpp
	GrowthOperation2d.cpp
	GrowthScaffold3d.hpp
	GrowthScaffold3d.cpp
	GrowthOperation3d.hpp
	GrowthOperation3d.cpp
	TrackedFeatures.hpp

	Parameters.h

	GrowthExact.hpp
	GrowthExact.cpp
	InputDistance.hpp
	InputDistance.cpp

	topological_growth.hpp
	topological_growth.cpp
)

target_sources(wmtk_${COMPONENT_NAME} PRIVATE ${SRC_FILES})

target_link_libraries(wmtk_${COMPONENT_NAME} PUBLIC
	wmtk::toolkit
	wmtk::simwild
	jse::jse
)

# #####################
# # TESTS
# #####################
if(${WMTK_COMPONENT_TESTS})
	add_subdirectory(tests)
endif()
