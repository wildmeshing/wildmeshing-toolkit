if(NOT BUILD_TESTING)
    return()
endif()
if(NOT ${WMTK_ENABLE_COMPONENT_TEST_${COMPONENT_NAME}})
    return()
endif()
# The tests remesh with isotropic_remeshing, added before this component.
if(NOT TARGET wmtk::isotropic_remeshing)
    return()
endif()

add_component_test(${COMPONENT_NAME})

set(SRC_FILES
    test_surface_io.cpp
    test_surface_map.cpp
    test_surface_curves.cpp
    test_curve_map.cpp
    test_tracking.cpp
    test_volume_map.cpp
    test_volume_ops.cpp
    test_volume_atlas.cpp
    test_volume_surfaces.cpp
    test_dd.cpp
    test_volume_dd.cpp
    test_volume_fixed.cpp
)

target_sources(wmtk_test_${COMPONENT_NAME} PRIVATE ${SRC_FILES})
target_link_libraries(wmtk_test_${COMPONENT_NAME} PRIVATE wmtk::isotropic_remeshing)
# test_dd.cpp and test_volume_dd.cpp check the double-double error bounds, which need products
# rounded on their own (see the component's CMakeLists.txt).
if(CMAKE_CXX_COMPILER_ID MATCHES "Clang|GNU")
    target_compile_options(wmtk_test_${COMPONENT_NAME} PRIVATE -ffp-contract=off)
endif()
