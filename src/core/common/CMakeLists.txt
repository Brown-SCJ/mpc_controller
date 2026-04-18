cmake_minimum_required(VERSION 3.16.3)
project(common)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 查找所有依赖（必须：找到所有需要的包）
find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)          # 基础几何消息
find_package(visualization_msgs REQUIRED)     # ← 添加：可视化消息
find_package(nav2_costmap_2d REQUIRED)        # ← 添加：代价地图（ROS2中是nav2_costmap_2d）

# 包含目录
include_directories(
  include
  ${EIGEN3_INCLUDE_DIRS}
  ${nav2_costmap_2d_INCLUDE_DIRS}  # 添加costmap头文件路径
)

# 收集源文件（保持与原文件一致）
file(GLOB util_src_files src/util/*.cpp)
file(GLOB math_src_files src/math/*.cpp)
file(GLOB geometry_src_files src/geometry/*.cpp)
file(GLOB geometry_curve_src_files src/geometry/curve/*.cpp)

# 创建库
add_library(${PROJECT_NAME}_lib SHARED
  ${util_src_files}
  ${math_src_files}
  ${geometry_src_files}
  ${geometry_curve_src_files}
)

# 链接所有依赖（无遗漏）
ament_target_dependencies(${PROJECT_NAME}_lib
  geometry_msgs
  visualization_msgs  # 添加
  nav2_costmap_2d     # 添加
)

target_link_libraries(${PROJECT_NAME}_lib
  ${EIGEN3_LIBRARIES}
)

# 导出
ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME}_lib)
ament_export_dependencies(
  Eigen3
  geometry_msgs
  visualization_msgs  # 添加
  nav2_costmap_2d     # 添加
)

# 安装
install(DIRECTORY include/
  DESTINATION include
  FILES_MATCHING PATTERN "*.h" PATTERN "*.hpp"
)

install(TARGETS ${PROJECT_NAME}_lib
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
)

ament_package()

