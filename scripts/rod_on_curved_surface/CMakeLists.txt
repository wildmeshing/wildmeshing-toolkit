# These adapters use the same component targets and generated specs as the Python bindings.
foreach(component IN ITEMS prismatic_mesh topological_offset)
    if(NOT TARGET wmtk::${component})
        message(FATAL_ERROR "The curved surface rod pipeline requires WMTK_ENABLE_COMPONENT_${component}=ON")
    endif()
endforeach()

function(add_rod_helper name component)
    set(target wmtk_curved_rod_${name})
    add_executable(${target} ${name}.cpp)
    target_compile_features(${target} PRIVATE cxx_std_20)
    target_link_libraries(${target} PRIVATE wmtk::${component})
    if(component STREQUAL "topological_offset")
        target_link_libraries(${target} PRIVATE wmtk_topological_offset_spec)
    endif()
    set_target_properties(${target} PROPERTIES
        OUTPUT_NAME ${name}
        RUNTIME_OUTPUT_DIRECTORY "$<1:${CMAKE_CURRENT_BINARY_DIR}/bin>"
    )
    add_dependencies(wmtk_curved_rod_helpers ${target})
endfunction()

add_custom_target(wmtk_curved_rod_helpers)
add_rod_helper(march_surface topological_offset)
add_rod_helper(offset_sheet_rod topological_offset)
add_rod_helper(prepare_surface prismatic_mesh)
add_rod_helper(shell_before_surface_rod prismatic_mesh)
add_rod_helper(optimize_joint_amips prismatic_mesh)

if(BUILD_TESTING AND TARGET wildmeshing AND Python_EXECUTABLE)
    add_test(NAME wmtk_curved_rod_pipeline
        COMMAND ${CMAKE_COMMAND} -E env
            "PYTHONPATH=$<TARGET_FILE_DIR:wildmeshing>/.."
            "WMTK_BUILD_DIR=${CMAKE_BINARY_DIR}"
            "${Python_EXECUTABLE}" -m unittest discover -s "${CMAKE_CURRENT_SOURCE_DIR}"
    )
endif()
