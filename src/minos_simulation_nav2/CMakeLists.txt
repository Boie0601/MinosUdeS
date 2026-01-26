
cmake_minimum_required(VERSION 3.8)
project(minos_simulation_nav2)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY src launch rviz world src/description/minos_urdf/assets
  DESTINATION share/${PROJECT_NAME}
)

install( 
  DIRECTORY world/ 
  DESTINATION share/${PROJECT_NAME}/world 
) 

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
