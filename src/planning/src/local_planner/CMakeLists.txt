# =============================================================================
# local_planner 子目录 CMakeLists.txt
# =============================================================================
# 作用：构建局部规划动态库（局部路径、速度规划、轨迹合成）。

cmake_minimum_required(VERSION 3.22)
project(local_planner)

# ===================== 依赖设置 =====================
set(DEPENDS
  "rclcpp"          # ROS 2 C++ 客户端库
  "geometry_msgs"   # 几何消息
  "nav_msgs"        # 导航消息
  "base_msgs"       # 自定义消息
  "tf2"             # 坐标变换
)

# ===================== 添加动态库 =====================
# 局部规划动态库：轨迹合成 + 局部路径规划/平滑 + 速度规划/平滑
add_library(local_planner SHARED
  ${CMAKE_CURRENT_SOURCE_DIR}/local_trajectory_combiner.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/local_path/local_path_planner.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/local_path/local_path_smoother.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/local_speeds/local_speeds_planner.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/local_speeds/local_speeds_smoother.cpp
)

set(target
  local_planner
)

# ===================== 关联依赖 =====================
# 关联 ament 依赖
ament_target_dependencies(${target}
  ${DEPENDS}
)

# 关联本工程内部动态库
target_link_libraries(${target}
  config_reader
  mathlibs
  vehicle_info
  decision_center
)

# ===================== 安装 =====================
install(TARGETS
  ${target}
  LIBRARY DESTINATION lib)
