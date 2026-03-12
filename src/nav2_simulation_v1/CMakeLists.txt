cmake_minimum_required(VERSION 3.16)

# CMP0009: Make GLOB_RECURSE NOT follow symlinks
if(POLICY CMP0009)
  cmake_policy(SET CMP0009 NEW)
endif()

project(nav2_simulation_v1)

project(nav2_simulation_v1)

# Compiler warnings
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
# find_package(<dependency> REQUIRED)

# Install resources
install(
  DIRECTORY src launch rviz config world
  DESTINATION share/${PROJECT_NAME}
)

# Enable linters/tests only when testing is requested
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)

  # The following lines skip copyright and cpplint.
  # Remove these once you add headers to source files and use a git repo.
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)

  ament_lint_auto_find_test_dependencies()
endif()

ament_package()