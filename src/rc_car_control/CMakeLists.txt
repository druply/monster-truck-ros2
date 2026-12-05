cmake_minimum_required(VERSION 3.20)
project(rc_car_control LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(LIBGPIODCXX REQUIRED IMPORTED_TARGET libgpiodcxx)

add_library(rc_car_control_core
  src/app/robot.cpp
  src/app/robot_factory.cpp
  src/core/odometry.cpp
  src/drivers/lm393_encoder.cpp
  src/drivers/pwm.cpp
)
target_include_directories(rc_car_control_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(rc_car_control_core PUBLIC PkgConfig::LIBGPIODCXX)

add_executable(drive_controller src/main.cpp)
ament_target_dependencies(drive_controller rclcpp geometry_msgs nav_msgs sensor_msgs)
target_link_libraries(drive_controller rc_car_control_core)
target_include_directories(drive_controller PRIVATE test)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  enable_testing()

  add_executable(robot_runtime_test test/robot_runtime_test.cpp)
  target_include_directories(robot_runtime_test PRIVATE test)
  target_link_libraries(robot_runtime_test PRIVATE rc_car_control_core)
  add_test(NAME robot_runtime_test COMMAND robot_runtime_test)

  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

install(TARGETS
  drive_controller
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  description
  launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
