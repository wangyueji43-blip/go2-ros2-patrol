cmake_minimum_required(VERSION 3.20)
project(go2_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)

add_executable(velocity_listener src/velocity_listener.cpp)
target_compile_features(velocity_listener PRIVATE cxx_std_17)
ament_target_dependencies(velocity_listener rclcpp geometry_msgs)

add_executable(velocity_publisher src/velocity_publisher.cpp)
target_compile_features(velocity_publisher PRIVATE cxx_std_17)
ament_target_dependencies(velocity_publisher rclcpp geometry_msgs)

# 复用相邻项目的仿真入口、观测、推理和可视化代码。
set(DEPLOY_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../../go2-learning/deploy_cpp" CACHE PATH "Go2 C++ sources")
if(EXISTS "${DEPLOY_DIR}/src/ros_main.cpp")
  set(GO2_ROS ON)
  set(GO2_MJ_PYTHON "$ENV{HOME}/.venvs/go2/bin/python" CACHE FILEPATH "Python with MuJoCo")
  add_subdirectory("${DEPLOY_DIR}" go2_build EXCLUDE_FROM_ALL)
  add_custom_target(build_go2_ros ALL DEPENDS go2_ros)
  set_target_properties(go2_ros PROPERTIES INSTALL_RPATH_USE_LINK_PATH TRUE)
  install(TARGETS go2_ros DESTINATION lib/${PROJECT_NAME})
endif()

# ros2 run 在安装目录的 lib/<包名> 下查找可执行文件。
#它将生成的可执行程序安装到软件包的对应目录。
#以后才能通过：
#ros2 run go2_controller velocity_listener 找到并启动
install(
  TARGETS velocity_listener velocity_publisher
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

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
