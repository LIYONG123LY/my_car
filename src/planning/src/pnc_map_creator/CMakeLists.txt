# =============================================================================
# pnc_map_creator 子目录 CMakeLists.txt
# =============================================================================
# 作用：构建 PNC 地图创建动态库与地图服务器节点。

cmake_minimum_required(VERSION 3.22)
project(pnc_map_creator)

# ===================== 依赖设置 =====================
set(DEPENDS
  "rclcpp"              # ROS 2 C++ 客户端库
  "geometry_msgs"       # 几何消息
  "visualization_msgs"  # 可视化消息（边界 Marker 依赖）
  "base_msgs"           # 自定义消息
)

# ===================== 添加动态库 =====================
# 地图创建动态库：直道 + S 弯
add_library(pnc_map_creator SHARED
  ${CMAKE_CURRENT_SOURCE_DIR}/pnc_map_straight/pnc_map_creator_straight.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/pnc_map_sturn/pnc_map_creator_sturn.cpp
)

# ===================== 添加节点 =====================
# 地图服务器可执行节点
add_executable(pnc_map_server
  ${CMAKE_CURRENT_SOURCE_DIR}/pnc_map_server.cpp
)

# 所有目标列表
set(project_targets
  pnc_map_creator
  pnc_map_server
)

# ===================== 关联依赖 =====================
# foreach 循环遍历目标，逐个关联 ament 依赖
foreach(target ${project_targets})
  ament_target_dependencies(${target}
    ${DEPENDS}
  )
endforeach()

# 关联本工程内部动态库
target_link_libraries(pnc_map_creator
  config_reader
)

target_link_libraries(pnc_map_server
  pnc_map_creator
  config_reader
)

# ===================== 安装 =====================
# 动态库安装到 lib
install(TARGETS
  pnc_map_creator
  LIBRARY DESTINATION lib)

# 节点安装到 lib/${PLANNING_PACKAGE_NAME}（供 ros2 run 调用）
install(TARGETS
  pnc_map_server
  DESTINATION lib/${PLANNING_PACKAGE_NAME})
