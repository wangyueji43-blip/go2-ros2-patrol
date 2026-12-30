cmake_minimum_required(VERSION 3.20)
project(go2_deploy LANGUAGES CXX)

set(ORT_ROOT "$ENV{HOME}/.local/onnxruntime-cpp-1.22.0" CACHE PATH "ORT SDK")

find_path(ORT_INCLUDE onnxruntime_cxx_api.h
    HINTS "${ORT_ROOT}/include" "${ORT_ROOT}/include/onnxruntime/core/session" REQUIRED)

find_library(ORT_LIB onnxruntime HINTS "${ORT_ROOT}/lib" REQUIRED)

find_package(Python3 REQUIRED COMPONENTS Interpreter)
if(NOT GO2_MJ_PYTHON)
    set(GO2_MJ_PYTHON "${Python3_EXECUTABLE}")
endif()

execute_process(
    COMMAND "${GO2_MJ_PYTHON}" -c
        "import pathlib,mujoco; print(pathlib.Path(mujoco.__file__).parent); print(mujoco.__version__)"
    OUTPUT_VARIABLE MJ_INFO OUTPUT_STRIP_TRAILING_WHITESPACE
    COMMAND_ERROR_IS_FATAL ANY)

string(REPLACE "\n" ";" MJ_INFO "${MJ_INFO}")
list(GET MJ_INFO 0 MJ_ROOT)
list(GET MJ_INFO 1 MJ_VERSION)
set(MJ_LIB "${MJ_ROOT}/libmujoco.so.${MJ_VERSION}")

add_executable(go2_deploy src/main.cpp src/policy.cpp src/observation.cpp)
target_compile_features(go2_deploy PRIVATE cxx_std_17)
target_include_directories(go2_deploy PRIVATE include "${ORT_INCLUDE}" "${MJ_ROOT}/include")
target_link_libraries(go2_deploy PRIVATE "${ORT_LIB}" "${MJ_LIB}")

find_path(GLFW_INCLUDE GLFW/glfw3.h HINTS "$ENV{HOME}/.local/go2-glfw/include" REQUIRED)
find_library(GLFW_LIB glfw HINTS "$ENV{HOME}/.local/go2-glfw/lib" REQUIRED)
target_sources(go2_deploy PRIVATE src/viewer.cpp)
target_include_directories(go2_deploy PRIVATE "${GLFW_INCLUDE}")
target_link_libraries(go2_deploy PRIVATE "${GLFW_LIB}")

add_executable(go2_bench src/benchmark.cpp src/policy.cpp src/observation.cpp)
target_compile_features(go2_bench PRIVATE cxx_std_17)
target_include_directories(go2_bench PRIVATE include "${ORT_INCLUDE}" "${MJ_ROOT}/include")
target_link_libraries(go2_bench PRIVATE "${ORT_LIB}" "${MJ_LIB}")

option(GO2_ROS "Build the ROS 2 velocity subscriber" OFF)
add_executable(go2_turn_test EXCLUDE_FROM_ALL src/turn_test.cpp src/policy.cpp src/observation.cpp)
target_compile_features(go2_turn_test PRIVATE cxx_std_17)
target_include_directories(go2_turn_test PRIVATE include "${ORT_INCLUDE}" "${MJ_ROOT}/include")
target_link_libraries(go2_turn_test PRIVATE "${ORT_LIB}" "${MJ_LIB}")
if(GO2_ROS)
    find_package(rclcpp REQUIRED)
    find_package(geometry_msgs REQUIRED)
    find_package(nav_msgs REQUIRED)
    find_package(tf2_ros REQUIRED)
    find_package(sensor_msgs REQUIRED)
    add_executable(go2_ros src/ros_main.cpp src/policy.cpp src/observation.cpp src/viewer.cpp)
    target_compile_features(go2_ros PRIVATE cxx_std_17)
    target_include_directories(go2_ros PRIVATE include "${ORT_INCLUDE}" "${MJ_ROOT}/include" "${GLFW_INCLUDE}")
    target_link_libraries(go2_ros PRIVATE "${ORT_LIB}" "${MJ_LIB}" "${GLFW_LIB}"
                          rclcpp::rclcpp tf2_ros::tf2_ros ${geometry_msgs_TARGETS} ${nav_msgs_TARGETS}
                          ${sensor_msgs_TARGETS})
endif()
