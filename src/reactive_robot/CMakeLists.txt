cmake_minimum_required(VERSION 3.8)
project(reactive_robot)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclpy REQUIRED)

# Install Python package (reactive_robot/)
ament_python_install_package(${PROJECT_NAME})

# Install executable scripts
install(PROGRAMS
  reactive_robot/subsumption_node.py
  reactive_robot/trajectory_logger.py
  scripts/plot_trajectories.py
  DESTINATION lib/${PROJECT_NAME}
)

# Install resource directories
install(DIRECTORY launch      DESTINATION share/${PROJECT_NAME}/)
install(DIRECTORY description DESTINATION share/${PROJECT_NAME}/)
install(DIRECTORY worlds      DESTINATION share/${PROJECT_NAME}/)
install(DIRECTORY models      DESTINATION share/${PROJECT_NAME}/)
install(DIRECTORY config      DESTINATION share/${PROJECT_NAME}/)
install(DIRECTORY scripts     DESTINATION share/${PROJECT_NAME}/)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
