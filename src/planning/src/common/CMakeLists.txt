# =============================================================================
# common 子目录 CMakeLists.txt
# =============================================================================
# 作用：构建公共基础库，包括配置读取器（config_reader）与
#       数学工具库（mathlibs）。

cmake_minimum_required(VERSION 3.22)
project(common)

# ===================== 依赖设置 =====================
# 配置读取器依赖
set(CONFIG_DEPENDS
  "rclcpp"             # ROS 2 C++ 客户端库
  "yaml-cpp"           # YAML 解析
  "ament_index_cpp"    # 包路径定位
)

# 数学工具库依赖
set(MATH_DEPENDS
  "rclcpp"             # ROS 2 C++ 客户端库
  "base_msgs"          # 自定义消息
  "geometry_msgs"      # 几何消息
  "nav_msgs"           # 导航消息
)

# ===================== 添加动态库 =====================
# 配置读取器动态库
add_library(config_reader SHARED
  ${CMAKE_CURRENT_SOURCE_DIR}/config_reader/config_reader.cpp
)

# 数学工具动态库（曲线 + 多项式曲线）
add_library(mathlibs SHARED
  ${CMAKE_CURRENT_SOURCE_DIR}/math/curve.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/math/polynomial_curve.cpp
)

# ===================== 目标列表 =====================
set(config_target
  config_reader
)

set(math_target
  mathlibs
)

# ===================== 关联依赖 =====================
# 让动态库关联上各自的 ament 依赖
ament_target_dependencies(${config_target}
  ${CONFIG_DEPENDS}
)

ament_target_dependencies(${math_target}
  ${MATH_DEPENDS}
)

# 关联非 ament 的普通库
target_link_libraries(${config_target}
  yaml-cpp              # YAML 解析库
)

target_link_libraries(${math_target}
  Eigen3::Eigen         # Eigen 线性代数库
)

# ===================== 安装 =====================
# 安装动态库到 lib 目录
install(TARGETS
  ${config_target}
  ${math_target}
  LIBRARY DESTINATION lib)
