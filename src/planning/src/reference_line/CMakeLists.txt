# =============================================================================
# reference_line 子目录 CMakeLists.txt
# =============================================================================
# 作用：构建参考线动态库（参考线生成 + 平滑）。

cmake_minimum_required(VERSION 3.22)
project(reference_line)

# ===================== 依赖设置 =====================
set(DEPENDS
  "rclcpp"          # ROS 2 C++ 客户端库
  "geometry_msgs"   # 几何消息
  "nav_msgs"        # 导航消息
  "base_msgs"       # 自定义消息
)

# ===================== 添加动态库 =====================
# 参考线动态库：生成 + 平滑
add_library(reference_line SHARED
  ${CMAKE_CURRENT_SOURCE_DIR}/reference_line_creator.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/reference_line_smoother.cpp
)

set(target
  reference_line
)

# ===================== 关联依赖 =====================
# 关联 ament 依赖
ament_target_dependencies(${target}
  ${DEPENDS}
)

# 关联本工程内部库与第三方库
target_link_libraries(${target}
  config_reader
  mathlibs
  Eigen3::Eigen
  OsqpEigen::OsqpEigen
)

# ===================== 安装 =====================
install(TARGETS
  ${target}
  LIBRARY DESTINATION lib)
