cmake_minimum_required(VERSION 3.16)
project(pecka_tvmc VERSION 2.0.0 LANGUAGES C CXX)


set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64")
  add_compile_options(
    -O3
    -march=armv8.2-a+fp16+rcpc+dotprod
    -mtune=cortex-a78ae
    -ffast-math
    -fno-finite-math-only   # keep inf/nan safe
    -Wall -Wextra
  )
else()
  add_compile_options(-O2 -Wall -Wextra)
endif()

find_package(ament_cmake        REQUIRED)
find_package(rclcpp             REQUIRED)
find_package(rclcpp_components  REQUIRED)
find_package(rcl_interfaces     REQUIRED)
find_package(std_msgs           REQUIRED)
find_package(geometry_msgs      REQUIRED)
find_package(sensor_msgs        REQUIRED)
find_package(tf2                REQUIRED)
find_package(tf2_ros            REQUIRED)
find_package(tf2_geometry_msgs  REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(ament_index_cpp    REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/DoF.msg"
  "msg/Command.msg"
  "msg/ControlMode.msg"
  "msg/CurrentPoint.msg"
  "msg/TargetPoint.msg"
  "msg/PidConstants.msg"
  "msg/PidLimits.msg"
  "msg/Thrust.msg"
  "msg/LEDControl.msg"
  "msg/SensorData.msg"
  "msg/PwmValues.msg"
  "msg/ThrustVector.msg"
  "srv/SetControlMode.srv"
  "srv/GetPidConstants.srv"
  DEPENDENCIES std_msgs geometry_msgs
)

rosidl_get_typesupport_target(cpp_typesupport_target
  ${PROJECT_NAME} "rosidl_typesupport_cpp")

include_directories(include)

add_library(thruster_config SHARED
  src/thruster_config.cpp
)
target_include_directories(thruster_config PUBLIC include)
ament_target_dependencies(thruster_config rclcpp ament_index_cpp)

add_library(motion_controller_component SHARED
  src/motion_controller_node.cpp
)
target_link_libraries(motion_controller_component
  thruster_config
  "${cpp_typesupport_target}"
)
ament_target_dependencies(motion_controller_component
  rclcpp rclcpp_components rcl_interfaces
  std_msgs geometry_msgs sensor_msgs
  tf2 tf2_ros tf2_geometry_msgs
  ament_index_cpp
)
rclcpp_components_register_node(motion_controller_component
  PLUGIN    "pecka_tvmc::MotionControllerNode"
  EXECUTABLE motion_controller_node
)

add_library(pwm_bridge_component SHARED
  src/pwm_bridge_node.cpp
)
target_link_libraries(pwm_bridge_component
  thruster_config
  "${cpp_typesupport_target}"
)
ament_target_dependencies(pwm_bridge_component
  rclcpp rclcpp_components std_msgs ament_index_cpp
)
rclcpp_components_register_node(pwm_bridge_component
  PLUGIN    "pecka_tvmc::PwmBridgeNode"
  EXECUTABLE pwm_bridge_node
)

add_library(imu_bridge_component SHARED
  src/imu_bridge_node.cpp
)
target_link_libraries(imu_bridge_component
  "${cpp_typesupport_target}"
)
ament_target_dependencies(imu_bridge_component
  rclcpp rclcpp_components
  std_msgs sensor_msgs geometry_msgs
  tf2 tf2_ros tf2_geometry_msgs
)
rclcpp_components_register_node(imu_bridge_component
  PLUGIN    "pecka_tvmc::ImuBridgeNode"
  EXECUTABLE imu_bridge_node
)

install(TARGETS
  thruster_config
  motion_controller_component
  pwm_bridge_component
  imu_bridge_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/ DESTINATION include)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/thruster_test.py
  scripts/pid_tuner.py
  scripts/interface.py
  scripts/mission_sm.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_pecka_tvmc test/test_pecka_tvmc.cpp)
  target_link_libraries(test_pecka_tvmc
    thruster_config
    imu_bridge_component
    pwm_bridge_component
    "${cpp_typesupport_target}"
  )
  target_compile_definitions(test_pecka_tvmc PRIVATE
    PECKA_TEST_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/config/config.json"
  )
  ament_target_dependencies(test_pecka_tvmc
    rclcpp rclcpp_components std_msgs sensor_msgs geometry_msgs tf2 tf2_ros tf2_geometry_msgs
  )
  add_test(
    NAME test_pecka_scripts
    COMMAND python3 -m unittest discover -s ${CMAKE_CURRENT_SOURCE_DIR}/test -p "test_*.py" -v
  )
endif()

ament_package()
