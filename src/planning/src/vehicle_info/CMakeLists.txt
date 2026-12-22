# =============================================================================
# vehicle_info 子目录 CMakeLists.txt
# =============================================================================
# 作用：构建车辆信息动态库（主车 + 障碍车）。

cmake_minimum_required(VERSION 3.22)
project(vehicle_info)

# ===================== 依赖设置 =====================
set(DEPENDS
  "rclcpp"          # ROS 2 C++ 客户端库
  "geometry_msgs"   # 几何消息
  "nav_msgs"        # 导航消息
  "base_msgs"       # 自定义消息
)

# ===================== 添加动态库 =====================
# 车辆信息动态库：主车 + 障碍车
add_library(vehicle_info SHARED
  ${CMAKE_CURRENT_SOURCE_DIR}/main_car/main_car_info.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/obs_car/obs_car_info.cpp
)

set(target
  vehicle_info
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
)

# ===================== 安装 =====================
install(TARGETS
  ${target}
  LIBRARY DESTINATION lib)
