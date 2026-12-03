cmake_minimum_required(VERSION 3.8)
project(minos_rviz_panel)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rviz_common REQUIRED)
find_package(pluginlib REQUIRED)
find_package(std_msgs REQUIRED)
find_package(minos_interfaces REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets)

set(CMAKE_AUTOMOC ON)   # required for Q_OBJECT

add_library(${PROJECT_NAME} SHARED
  src/minos_panel.cpp
  include/minos_rviz_panel/minos_panel.hpp)   # header listed so moc sees it
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME} PUBLIC
  rclcpp::rclcpp rviz_common::rviz_common pluginlib::pluginlib
  ${std_msgs_TARGETS} Qt5::Widgets)

# Messages générés par minos_interfaces (StateInfo)
ament_target_dependencies(${PROJECT_NAME} PUBLIC minos_interfaces)

pluginlib_export_plugin_description_file(rviz_common plugins.xml)

install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY icons DESTINATION share/${PROJECT_NAME} OPTIONAL)

ament_package()