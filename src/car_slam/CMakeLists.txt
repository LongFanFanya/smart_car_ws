cmake_minimum_required(VERSION 3.16)
project(car_slam)

# 使用 C++17
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# ROS2 依赖
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(geometry_msgs REQUIRED)

# 官方 SDK 接收线程需要 pthread
find_package(Threads REQUIRED)

# 官方 SDK 在当前包中的位置
set(
  LD14_DRIVER_DIR
  "${CMAKE_CURRENT_SOURCE_DIR}/vendor/ldlidar_sl_sdk/ldlidar_driver"
)

# 检查 SDK 是否下载到了正确位置
if(NOT EXISTS "${LD14_DRIVER_DIR}/include/ldlidar_driver.h")
  message(FATAL_ERROR
    "找不到 LD14 SDK，请先下载到 vendor/ldlidar_sl_sdk")
endif()

# 收集官方 SDK 的实现文件
file(
  GLOB LD14_SDK_SOURCES CONFIGURE_DEPENDS
  "${LD14_DRIVER_DIR}/src/*.cpp"
)

if(NOT LD14_SDK_SOURCES)
  message(FATAL_ERROR "没有找到 LD14 SDK 的 cpp 文件")
endif()

# 先把 SDK 编译成一个静态库
add_library(
  ld14_sdk STATIC
  ${LD14_SDK_SOURCES}
)

target_include_directories(
  ld14_sdk PUBLIC
  "${LD14_DRIVER_DIR}/include"
)

target_link_libraries(
  ld14_sdk PUBLIC
  Threads::Threads
)

# 编译你自己的 ROS2 节点
add_executable(
  lidar_node
  src/lidar_node.cpp
)

ament_target_dependencies(
  lidar_node
  rclcpp
  sensor_msgs
  tf2_ros
  geometry_msgs
)

# 将你的节点与官方 SDK 链接起来
target_link_libraries(
  lidar_node
  ld14_sdk
)

target_compile_options(
  lidar_node PRIVATE
  -Wall
  -Wextra
  -Wpedantic
)

# 安装后，ros2 run 才能找到这个可执行程序
install(
  TARGETS lidar_node
  DESTINATION lib/${PROJECT_NAME}
)

# 安装配置、地图、launch、rviz，供 get_package_share_directory 找到
install(
  DIRECTORY config map launch rviz
  DESTINATION share/${PROJECT_NAME}
)

ament_package()