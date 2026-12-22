# =============================================================================
# decision_center 子目录 CMakeLists.txt
# =============================================================================
# 作用：构建决策中心动态库。

cmake_minimum_required(VERSION 3.22)
project(decision_center)

# ===================== 依赖设置 =====================
set(DEPENDS
  "rclcpp"       # ROS 2 C++ 客户端库
  "base_msgs"    # 自定义消息（Referline/ObsInfo）
)

# ===================== 添加动态库 =====================
add_library(decision_center SHARED
  ${CMAKE_CURRENT_SOURCE_DIR}/decision_center.cpp
)

set(target
  decision_center
)

# ===================== 关联依赖 =====================
# 关联 ament 依赖
ament_target_dependencies(${target}
  ${DEPENDS}
)

# 关联本工程内部动态库（配置读取器、车辆信息）
target_link_libraries(${target}
  config_reader
  vehicle_info
)

# ===================== 安装 =====================
install(TARGETS
  ${target}
  LIBRARY DESTINATION lib)
