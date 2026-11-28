cmake_minimum_required(VERSION 3.8)
project(robot_teleop)

# retargeting.hpp uses `inline const` variables, which need C++17
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(Eigen3 REQUIRED)
# (add geometry_msgs and tf2_ros here if you kept the palm_frame_debug_node from the last phase)

add_executable(teleop_node
  src/teleop_node.cpp
)
target_include_directories(teleop_node PRIVATE src)

ament_target_dependencies(
  teleop_node
  rclcpp
  std_msgs
  sensor_msgs
  std_srvs
)

install(
  TARGETS teleop_node
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  # plain-assert math test, registered as a CTest so `colcon test` runs it
  add_executable(test_retargeting test/test_retargeting.cpp)
  target_include_directories(test_retargeting PRIVATE src)
  add_test(NAME test_retargeting COMMAND test_retargeting)

  # gtest suites: palm frame, finger kinematics, DLS IK, and the end-to-end round trip
  find_package(ament_cmake_gtest REQUIRED)
  foreach(suite test_palm_frame test_kinematics test_dls_ik test_roundtrip)
    ament_add_gtest(${suite} test/${suite}.cpp)
    target_include_directories(${suite} PRIVATE src)
    target_link_libraries(${suite} Eigen3::Eigen)
  endforeach()

  # the hand-copied URDF numbers must agree with robot_hand.urdf and the fake hand
  add_test(
    NAME check_urdf_constants
    COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/scripts/check_urdf_constants.py
      ${CMAKE_CURRENT_SOURCE_DIR}/../robot_description/urdf/robot_hand.urdf
      ${CMAKE_CURRENT_SOURCE_DIR}/src/kinematics.hpp
      ${CMAKE_CURRENT_SOURCE_DIR}/../robot_vision/robot_vision/fake_hand_node.py)

  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
