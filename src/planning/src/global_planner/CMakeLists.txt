# =============================================================================
# global_planner 子目录 CMakeLists.txt
# =============================================================================
# 作用：构建全局规划动态库与全局路径服务器节点。

cmake_minimum_required(VERSION 3.22)
project(global_planner)

# ===================== 依赖设置 =====================
set(DEPENDS
  "rclcpp"              # ROS 2 C++ 客户端库
  "geometry_msgs"       # 几何消息
  "nav_msgs"            # 导航消息
  "visualization_msgs"  # 可视化消息
  "base_msgs"           # 自定义消息
)

# ===================== 添加动态库 =====================
# 全局规划动态库（普通规划，后续可添加 A* 等）
add_library(global_planner SHARED
  ${CMAKE_CURRENT_SOURCE_DIR}/global_planner_normal/global_planner_normal.cpp  # 普通规划，后续可添加 a* 等
)

# ===================== 添加节点 =====================
# 全局路径服务器可执行节点
add_executable(global_path_server
  ${CMAKE_CURRENT_SOURCE_DIR}/global_path_server.cpp
)

# 所有目标列表
set(project_targets
  global_planner
  global_path_server
)

# ===================== 关联依赖 =====================
# foreach 循环遍历目标（相当于 C++ 中的 for 循环），逐个关联 ament 依赖
foreach(target ${project_targets})
  ament_target_dependencies(${target}
    ${DEPENDS}
  )
endforeach()

# 关联本工程内部动态库
target_link_libraries(global_planner
  config_reader
)
target_link_libraries(global_path_server
  global_planner
)

# ===================== 安装 =====================
# 动态库安装到 lib
install(TARGETS
  global_planner
  LIBRARY DESTINATION lib)

# 节点安装到 lib/${PLANNING_PACKAGE_NAME}（供 ros2 run 调用）
install(TARGETS
  global_path_server
  DESTINATION lib/${PLANNING_PACKAGE_NAME})
