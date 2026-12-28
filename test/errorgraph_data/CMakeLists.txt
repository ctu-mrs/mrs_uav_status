get_filename_component(TEST_NAME "${CMAKE_CURRENT_SOURCE_DIR}" NAME)

# errorgraphToData() is the ROS layer (mrs_msgs -> status::ErrorgraphData), header-only
ament_add_gtest(test_${TEST_NAME}
  test.cpp
)

target_include_directories(test_${TEST_NAME} PRIVATE "${PROJECT_SOURCE_DIR}/include")
target_link_libraries(test_${TEST_NAME} ${mrs_msgs_TARGETS})
