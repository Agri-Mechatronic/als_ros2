cmake_minimum_required(VERSION 3.8)
project(als_ros2)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(std_msgs REQUIRED)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_library(als_mcl_component SHARED
  src/mcl_component.cpp
  src/mcl_node.cpp
)
target_compile_definitions(als_mcl_component PRIVATE "COMPONENT_BUILD")
target_include_directories(als_mcl_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(als_mcl_component
  rclcpp rclcpp_components
  tf2 tf2_ros tf2_geometry_msgs
  sensor_msgs nav_msgs geometry_msgs
  std_srvs std_msgs
)
rclcpp_components_register_nodes(als_mcl_component "als_ros2::MCLNode")

add_executable(als_mcl_node
  src/mcl_main.cpp
)
target_include_directories(als_mcl_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(als_mcl_node
  rclcpp
  tf2 tf2_ros tf2_geometry_msgs
  sensor_msgs nav_msgs geometry_msgs
  std_srvs std_msgs
)
target_link_libraries(als_mcl_node als_mcl_component)

install(TARGETS
  als_mcl_component
  als_mcl_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/
  DESTINATION include
)
install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)
install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

ament_export_include_directories(include)
ament_export_dependencies(
  rclcpp rclcpp_components
  tf2 tf2_ros tf2_geometry_msgs
  sensor_msgs nav_msgs geometry_msgs
  std_srvs std_msgs
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
  ament_add_gtest(test_params test/test_params.cpp)
  if(TARGET test_params)
    target_link_libraries(test_params als_mcl_component)
    ament_target_dependencies(test_params rclcpp)
  endif()
endif()

ament_package()
