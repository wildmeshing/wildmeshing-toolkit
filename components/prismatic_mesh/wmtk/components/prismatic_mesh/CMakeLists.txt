set(COMPONENT_NAME prismatic_mesh)
add_component(${COMPONENT_NAME})

if(NOT ${WMTK_ENABLE_COMPONENT_${COMPONENT_NAME}})
    return()
endif()

set(SRC_FILES
    prismatic_mesh.hpp
    prismatic_mesh.cpp
    read_mesh.hpp
    read_mesh.cpp
    input_conversion.cpp
    read_msh.cpp
    read_vtu.cpp
    write_vtu.cpp
    write_msh.hpp
    write_msh.cpp
    prism_main.cpp
    rod_mesh.hpp
    rod_mesh.cpp
    rod_tet_positions.cpp
    rod_background_remeshing.cpp
    rod_fairing.hpp
    rod_joint_radius.hpp
    rod_ends.cpp
    rod_frame_mapping.cpp
    rod_interface_swaps.cpp
    open_boundary.cpp
    junction_protection.hpp
    junction_protection.cpp
    background_pyramids.hpp
    background_pyramids.cpp
    prism_dominant.cpp
    prism_jacobian.hpp
    prism_jacobian.cpp
    jacobian_smoothing.cpp
    thickness_smoothing.hpp
    thickness_smoothing.cpp
    quality_improvement.hpp
    quality_improvement.cpp
    quality/rod_tet_remeshing.hpp
    quality/rod_tet_remeshing.cpp
    quality/rod_tet_backend.hpp
    quality/rod_tet_geometry.hpp
    write_improved_mesh.cpp
    target_positions.cpp
    background_remeshing.hpp
    background_remeshing.cpp
    collapse_pass.hpp
    optimization.cpp
    unlock.cpp
    prismatic_mesh_spec.json
)

target_sources(wmtk_${COMPONENT_NAME} PRIVATE ${SRC_FILES})

target_link_libraries(wmtk_${COMPONENT_NAME} PUBLIC
    wmtk::toolkit
    PRIVATE tinyxml2
)

if(${WMTK_COMPONENT_TESTS})
    add_subdirectory(tests)
endif()
