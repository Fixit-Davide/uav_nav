cmake_minimum_required(VERSION 3.20)
project(uav_localization)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 20)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(tf2_eigen REQUIRED)

add_library(${PROJECT_NAME} SHARED src/px4_vision_bridge.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(${PROJECT_NAME}
  Eigen3::Eigen
  rclcpp::rclcpp
  rclcpp_components::component
  ${sensor_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${px4_msgs_TARGETS}
  tf2_eigen::tf2_eigen
)

rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN "uav_localization::Px4VisionBridge"
  EXECUTABLE px4_vision_bridge
)

install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_frames test/test_frames.cpp)
  target_include_directories(test_frames PRIVATE include)
  target_link_libraries(test_frames Eigen3::Eigen)
  ament_add_gtest(test_slip_guard test/test_slip_guard.cpp)
  target_include_directories(test_slip_guard PRIVATE include)
  target_link_libraries(test_slip_guard Eigen3::Eigen)
endif()

ament_package()
