cmake_minimum_required(VERSION 3.20.0)
project(controller)

# C++17标准（明确）
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

# ############# 查找所有依赖（明确，基于原ROS1依赖）############# #
find_package(ament_cmake REQUIRED)

# 原ROS1依赖映射到ROS2
find_package(rclcpp REQUIRED)                    # 原roscpp
find_package(nav2_costmap_2d REQUIRED)           # 原costmap_2d
find_package(geometry_msgs REQUIRED)             # 原geometry_msgs
find_package(angles REQUIRED)                    # 原angles（ROS2中存在）
find_package(common REQUIRED)                    # 原common（您的工具包）
find_package(system_config REQUIRED)             # 原system_config（您的配置包）

# 注意：base_local_planner在ROS2中已不存在
# 其功能（OdometryHelperRos）已在controller.cpp中用odom订阅替代

# ############# 包含目录（保持与原代码一致）############# #

include_directories(
  include
  ${rclcpp_INCLUDE_DIRS}
  ${nav2_costmap_2d_INCLUDE_DIRS}
  ${geometry_msgs_INCLUDE_DIRS}
  ${angles_INCLUDE_DIRS}
  ${common_INCLUDE_DIRS}
  ${system_config_INCLUDE_DIRS}
  ${CMAKE_CURRENT_BINARY_DIR}   # 生成的.pb.h（来自system_config）
)

# ############# 编译库（保持与原代码一致）############# #

# 源文件：与原代码完全相同
add_library(${PROJECT_NAME}
  src/controller.cpp
)

# 明确依赖（ament_target_dependencies自动处理链接）
ament_target_dependencies(${PROJECT_NAME}
  rclcpp                    # 原roscpp
  nav2_costmap_2d           # 原costmap_2d
  geometry_msgs            # 原geometry_msgs
  angles                   # 原angles
  common                   # 原common
  system_config            # 原system_config
)

# 如有需要，额外链接其他库
target_link_libraries(${PROJECT_NAME}
  ${angles_LIBRARIES}
)

# ############# 导出（ROS2方式，等同于catkin_package）############# #

# 导出include目录（原INCLUDE_DIRS）
ament_export_include_directories(include)

# 导出库（原LIBRARIES）
ament_export_libraries(${PROJECT_NAME})

# 导出依赖（原CATKIN_DEPENDS）
ament_export_dependencies(
  rclcpp
  nav2_costmap_2d
  geometry_msgs
  angles
  common
  system_config
)

# ############# 安装规则（保持与原代码一致）############# #

# 安装库（与原add_library一致）
install(TARGETS ${PROJECT_NAME}
  LIBRARY DESTINATION lib          # 与原LIBRARY_DESTINATION一致
  ARCHIVE DESTINATION lib          # 原ARCHIVE可能不在ROS1中，但ROS2需要
  RUNTIME DESTINATION bin          # 原RUNTIME可能不在ROS1中，但ROS2需要
)

# 安装头文件（与原INCLUDE_DIRS一致）
install(DIRECTORY include/
  DESTINATION include
  FILES_MATCHING PATTERN "*.hpp"  # ROS2推荐.hpp，但.hpp/.h均可
)

# ############# 元数据（必须）############# #

ament_package()

