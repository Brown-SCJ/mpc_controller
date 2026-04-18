cmake_minimum_required(VERSION 3.16.3)
project(mpc_controller)

# 设置C++标准
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 查找所有必需的依赖包
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(nav2_core REQUIRED)
find_package(pluginlib REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(osqp REQUIRED)
find_package(Protobuf REQUIRED)

# 项目内部依赖（请确认这些包确实存在且通过find_package可发现）
find_package(controller REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_controller REQUIRED)
find_package(common REQUIRED)
find_package(system_config REQUIRED)

# 创建共享库
add_library(${PROJECT_NAME}_lib SHARED
  src/mpc_controller.cpp
)

# 设置包含目录
target_include_directories(${PROJECT_NAME}_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${Eigen3_INCLUDE_DIRS}
  ${controller_INCLUDE_DIRS}
  ${common_INCLUDE_DIRS}
  ${system_config_INCLUDE_DIRS}
  ${Protobuf_INCLUDE_DIRS}
)

# 链接依赖项
target_link_libraries(${PROJECT_NAME}_lib
  ${Eigen3_LIBRARIES}
  osqp::osqp  # 如果找不到，尝试改为 osqp 或 ${osqp_LIBRARIES}
  ${controller_LIBRARIES}
  ${common_LIBRARIES}
  ${system_config_LIBRARIES}
  ${Protobuf_LIBRARIES}
)

# 使用ament_target_dependencies自动处理依赖
ament_target_dependencies(${PROJECT_NAME}_lib
  rclcpp
  rclcpp_lifecycle
  nav2_core
  pluginlib
  tf2_ros
  nav2_costmap_2d
  nav_msgs
  geometry_msgs
  visualization_msgs
  controller
  common
  system_config
)

# 插件导出（关键步骤）
pluginlib_export_plugin_description_file(nav2_core plugins.xml)

# 安装规则
install(TARGETS ${PROJECT_NAME}_lib
  EXPORT export_${PROJECT_NAME}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include
  PATTERN "*.hpp"
  PATTERN "*.h"
)

install(FILES plugins.xml
  DESTINATION share/${PROJECT_NAME}
)

# ament导出（关键步骤）
ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME}_lib)
ament_export_dependencies(
  rclcpp
  rclcpp_lifecycle
  nav2_core
  pluginlib
  tf2_ros
  nav2_costmap_2d
  nav_msgs
  geometry_msgs
  visualization_msgs
  controller
  common
  system_config
)

ament_package()
