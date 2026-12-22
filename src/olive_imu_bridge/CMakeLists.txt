cmake_minimum_required(VERSION 3.16)
project(olive_imu_bridge LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

foreach(target imu_dds_rx imu_zenoh_tx)
  add_executable(${target} src/${target}.cpp)
  target_include_directories(${target} PRIVATE src)
  target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic)
  ament_target_dependencies(${target} rclcpp sensor_msgs)
endforeach()

install(TARGETS imu_dds_rx imu_zenoh_tx
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS scripts/run_olive_imu_bridge.sh
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
