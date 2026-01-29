
cmake_minimum_required(VERSION 3.8)
project(minos_simulation_nav2)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)

install(
  DIRECTORY launch rviz world config
  DESTINATION share/${PROJECT_NAME}
)

install(
  DIRECTORY src/description
  DESTINATION share/${PROJECT_NAME}/src
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

install(PROGRAMS
  src/controller/key_controller.py
  DESTINATION lib/${PROJECT_NAME}
)


ament_package()
