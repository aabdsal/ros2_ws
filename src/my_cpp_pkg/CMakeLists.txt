cmake_minimum_required(VERSION 3.10)
project(my_cpp_pkg)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(example_interfaces REQUIRED)
find_package(my_robot_interfaces REQUIRED)

add_executable(test_node src/my_first_node.cpp)
add_executable(number_publisher src/number_publisher.cpp)
add_executable(number_counter src/number_counter.cpp)
add_executable(reset_counter_client src/reset_counter_client.cpp)

ament_target_dependencies(test_node rclcpp)
ament_target_dependencies(number_publisher rclcpp example_interfaces)
ament_target_dependencies(number_counter rclcpp example_interfaces my_robot_interfaces)
ament_target_dependencies(reset_counter_client rclcpp my_robot_interfaces)

add_library(action_server SHARED
  src/action_server.cpp
)

target_include_directories(action_server PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_definitions(action_server
  PRIVATE "CUSTOM_ACTION_CPP_BUILDING_DLL")

ament_target_dependencies(action_server
  rclcpp
  rclcpp_action
  rclcpp_components
  my_robot_interfaces
)

rclcpp_components_register_node(action_server
  PLUGIN "action_cpp::ActionServer"
  EXECUTABLE action_server_node
)

install(TARGETS
  action_server
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

add_library(action_client SHARED
  src/action_client.cpp)

target_include_directories(action_client PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

target_compile_definitions(action_client
  PRIVATE "CUSTOM_ACTION_CPP_BUILDING_DLL")

ament_target_dependencies(action_client
  "my_robot_interfaces"
  "rclcpp"
  "rclcpp_action"
  "rclcpp_components")

rclcpp_components_register_node(action_client PLUGIN "action_cpp::ActionClient" EXECUTABLE action_client_node)

install(TARGETS
  action_client
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)


install(TARGETS
 test_node
 number_publisher
 number_counter
 reset_counter_client
 DESTINATION lib/${PROJECT_NAME}/
)

ament_package()
