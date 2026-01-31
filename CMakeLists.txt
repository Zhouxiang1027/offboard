cmake_minimum_required(VERSION 3.8)
project(traj_offboard)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(tf2 REQUIRED)

# ===== traj_offboard =====
add_executable(traj_offboard
  src/traj_offboard.cpp
)

ament_target_dependencies(traj_offboard
  rclcpp
  px4_msgs
  tf2
)

# ✅ 推荐：用 Eigen3::Eigen target，自动带 include
target_link_libraries(traj_offboard Eigen3::Eigen)

install(TARGETS traj_offboard
  DESTINATION lib/${PROJECT_NAME}
)


# ===== 可执行文件 =====
add_executable(offboard_servo_control_node
  src/offboard_servo_control_do_set_actuator.cpp
)

# ===== 依赖链接 =====
ament_target_dependencies(offboard_servo_control_node
  rclcpp
  px4_msgs
)

# ===== 安装 =====
install(TARGETS
  offboard_servo_control_node
  DESTINATION lib/${PROJECT_NAME}
)


################### 起飞就变形 #################
add_executable(traj_offboard_servo_once src/traj_offboard_servo_once.cpp)

ament_target_dependencies(traj_offboard_servo_once
  rclcpp
  px4_msgs
)

target_include_directories(traj_offboard_servo_once PRIVATE
  ${EIGEN3_INCLUDE_DIRS}
)

install(TARGETS traj_offboard_servo_once
  DESTINATION lib/${PROJECT_NAME}
)





if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
