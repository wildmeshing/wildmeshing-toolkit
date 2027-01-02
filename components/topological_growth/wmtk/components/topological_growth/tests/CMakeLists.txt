if(NOT BUILD_TESTING)
    return()
endif()
if(NOT ${WMTK_ENABLE_COMPONENT_TEST_${COMPONENT_NAME}})
    return()
endif()

add_component_test(${COMPONENT_NAME} PER_CASE)

set(SRC_FILES
    test_topological_growth.cpp
    test_growth_exact.cpp
    )

target_sources(wmtk_test_${COMPONENT_NAME} PRIVATE ${SRC_FILES})
# The spec's defaults, so a test can build Parameters as the app does.
target_link_libraries(wmtk_test_${COMPONENT_NAME} PRIVATE wmtk_${COMPONENT_NAME}_spec)
