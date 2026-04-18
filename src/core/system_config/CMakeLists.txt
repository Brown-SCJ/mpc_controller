cmake_minimum_required(VERSION 3.16.3)
project(system_config)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

# ############# 1. 查找依赖 ############# #
find_package(ament_cmake REQUIRED)
find_package(Protobuf REQUIRED)
find_package(common REQUIRED)

# ############# 2. Protobuf 生成（移除 TARGET 关键字）############# #
set(ALL_PROTO_SRCS "")

# 注意：这里去掉了 TARGET 参数，改用 OUT_VAR 收集生成的源文件路径
file(GLOB_RECURSE COMMON_PROTOS "${CMAKE_CURRENT_SOURCE_DIR}/system_config/common_protos/*.proto")
protobuf_generate(LANGUAGE cpp OUT_VAR COMMON_PROTO_SRCS PROTOS ${COMMON_PROTOS})
list(APPEND ALL_PROTO_SRCS ${COMMON_PROTO_SRCS})

file(GLOB_RECURSE PATH_PLANNER_PROTOS "${CMAKE_CURRENT_SOURCE_DIR}/system_config/path_planner_protos/*.proto")
protobuf_generate(LANGUAGE cpp OUT_VAR PATH_PLANNER_PROTO_SRCS PROTOS ${PATH_PLANNER_PROTOS})
list(APPEND ALL_PROTO_SRCS ${PATH_PLANNER_PROTO_SRCS})

file(GLOB CONTROLLER_PROTOS "${CMAKE_CURRENT_SOURCE_DIR}/system_config/controller_protos/*.proto")
protobuf_generate(LANGUAGE cpp OUT_VAR CONTROLLER_PROTO_SRCS PROTOS ${CONTROLLER_PROTOS})
list(APPEND ALL_PROTO_SRCS ${CONTROLLER_PROTO_SRCS})

file(GLOB SYSTEM_CONFIG_PROTOS "${CMAKE_CURRENT_SOURCE_DIR}/system_config/*.proto")
protobuf_generate(LANGUAGE cpp OUT_VAR SYSTEM_CONFIG_PROTO_SRCS PROTOS ${SYSTEM_CONFIG_PROTOS})
list(APPEND ALL_PROTO_SRCS ${SYSTEM_CONFIG_PROTO_SRCS})

# ############# 3. 构建库 ############# #

add_library(${PROJECT_NAME} SHARED
  src/proto_util.cpp
  src/system_config.cpp
  ${ALL_PROTO_SRCS}
)

# 确保能找到“自己”的头文件和生成的 .pb.h 文件
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}>
  $<INSTALL_INTERFACE:include>
)

# ############# 核心修改点：链接与依赖 ############# #

# 1. 链接 Protobuf（使用变量写法）
target_link_libraries(${PROJECT_NAME}
  ${Protobuf_LIBRARIES}
)

# 2. 强力链接 common 包（这是解决找不到 log.h 的绝招）
# ament_target_dependencies 会自动处理 common 的头文件搜索路径
ament_target_dependencies(${PROJECT_NAME} 
  common
)


# ############# 4. ROS 2 导出与安装 ############# #

ament_export_include_directories(include ${CMAKE_CURRENT_BINARY_DIR})
ament_export_libraries(${PROJECT_NAME})
ament_export_dependencies(common Protobuf)

install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/ DESTINATION include)

# 关键：安装生成的 .pb.h 文件，确保 controller 包能 include 到它们
install(DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/system_config/
  DESTINATION include/system_config
  FILES_MATCHING PATTERN "*.pb.h"
)

ament_package()
