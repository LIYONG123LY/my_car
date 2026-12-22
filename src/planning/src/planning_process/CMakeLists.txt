# =============================================================================
# planning_process 子目录 CMakeLists.txt
# =============================================================================
# 作用：构建规划总流程节点 planning_node。

cmake_minimum_required(VERSION 3.22)
project(planning_process)

# ===================== 依赖设置 =====================
set(DEPENDS
  "rclcpp"      # ROS 2 C++ 客户端库
  "nav_msgs"    # 导航消息
  "base_msgs"   # 自定义消息
  "tf2"         # 坐标变换
  "tf2_ros"     # tf2 ROS 绑定
)

# ===================== 添加节点 =====================
# 规划总流程节点（含入口与流程实现）
add_executable(planning_node
  ${CMAKE_CURRENT_SOURCE_DIR}/planning_node.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/planning_process.cpp
)

set(target
  planning_node
)

# ===================== 关联依赖 =====================
# 关联 ament 依赖
ament_target_dependencies(${target}
  ${DEPENDS}
)

# 关联本工程内部动态库
target_link_libraries(${target}
  config_reader
  decision_center
  vehicle_info
  reference_line
  local_planner
  pnc_map_creator
  global_planner
)

# ===================== 安装 =====================
# 节点安装到 lib/${PLANNING_PACKAGE_NAME}（供 ros2 run 调用）
install(TARGETS
  ${target}
  DESTINATION lib/${PLANNING_PACKAGE_NAME})
