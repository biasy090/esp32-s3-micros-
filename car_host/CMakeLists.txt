cmake_minimum_required(VERSION 3.8)
project(car_host)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Werror)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(action_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(SQLite3 REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(Threads REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/StageResult.msg"
  "srv/SubmitCmd.srv"
  "srv/RecordRun.srv"
  "action/RunMission.action"
  DEPENDENCIES action_msgs
)

# 头部纯逻辑（模板/内联函数），不含 ROS 依赖，方便 gtest 直接测
add_library(car_host_core INTERFACE)
target_include_directories(car_host_core INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_include_directories(car_host_core SYSTEM INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/third_party>)

# ---------------- 可执行文件 ----------------
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} rosidl_typesupport_cpp)

add_executable(car_gateway src/car_gateway_node.cpp)
target_link_libraries(car_gateway car_host_core)
ament_target_dependencies(car_gateway rclcpp std_msgs geometry_msgs nav_msgs std_srvs)
target_link_libraries(car_gateway "${cpp_typesupport_target}")

add_executable(car_mission src/car_mission_node.cpp)
target_link_libraries(car_mission car_host_core Threads::Threads)
ament_target_dependencies(car_mission rclcpp rclcpp_action std_msgs nav_msgs std_srvs)
target_link_libraries(car_mission "${cpp_typesupport_target}")

add_executable(car_recorder src/car_recorder_node.cpp)
target_link_libraries(car_recorder car_host_core Threads::Threads SQLite::SQLite3)
ament_target_dependencies(car_recorder rclcpp std_msgs geometry_msgs nav_msgs)
target_link_libraries(car_recorder "${cpp_typesupport_target}")

add_executable(carctl src/carctl_main.cpp src/carctl_web.cpp)
target_link_libraries(carctl car_host_core Threads::Threads SQLite::SQLite3)
ament_target_dependencies(carctl rclcpp rclcpp_action action_msgs)
target_link_libraries(carctl "${cpp_typesupport_target}")

add_executable(car_web src/car_web_node.cpp src/mission_bridge.cpp src/web_db.cpp)
target_link_libraries(car_web car_host_core Threads::Threads SQLite::SQLite3)
ament_target_dependencies(car_web rclcpp rclcpp_action std_msgs nav_msgs std_srvs action_msgs ament_index_cpp)
target_link_libraries(car_web "${cpp_typesupport_target}")

install(TARGETS car_gateway car_mission car_recorder carctl car_web
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config web
  DESTINATION share/${PROJECT_NAME})

# ---------------- 测试 ----------------
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_ring_buffer test/test_ring_buffer.cpp)
  target_link_libraries(test_ring_buffer car_host_core Threads::Threads)

  ament_add_gtest(test_mission_math test/test_mission_math.cpp)
  target_link_libraries(test_mission_math car_host_core)

  ament_add_gtest(test_safety_core test/test_safety_core.cpp)
  target_link_libraries(test_safety_core car_host_core)

  ament_add_gtest(test_mission_plan test/test_mission_plan.cpp)
  target_link_libraries(test_mission_plan car_host_core)

  ament_add_gtest(test_snapshot_ring test/test_snapshot_ring.cpp)
  target_link_libraries(test_snapshot_ring car_host_core Threads::Threads)

  ament_add_gtest(test_stats test/test_stats.cpp)
  target_link_libraries(test_stats car_host_core)

  ament_add_gtest(test_recorder_db test/test_recorder_db.cpp)
  target_link_libraries(test_recorder_db car_host_core SQLite::SQLite3 Threads::Threads)

  ament_add_gtest(test_web_state test/test_web_state.cpp)
  target_link_libraries(test_web_state car_host_core)

  ament_add_gtest(test_telemetry_cache test/test_telemetry_cache.cpp)
  target_link_libraries(test_telemetry_cache car_host_core Threads::Threads)

  ament_add_gtest(test_web_db test/test_web_db.cpp src/web_db.cpp)
  target_link_libraries(test_web_db car_host_core SQLite::SQLite3 Threads::Threads)

  ament_add_gtest(test_carctl_web test/test_carctl_web.cpp)
  target_link_libraries(test_carctl_web car_host_core)
endif()

ament_export_include_directories(include)
ament_package()