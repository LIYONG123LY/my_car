# =============================================================================
# move_cmd 子目录 CMakeLists.txt
# =============================================================================
# 作用：构建运动指令节点（主车运动指令、障碍车运动指令）。

cmake_minimum_required(VERSION 3.22)
project(move_cmd)

# ===================== 依赖设置 =====================
set(DEPENDS
  "rclcpp"          # ROS 2 C++ 客户端库
  "tf2_ros"         # tf2 ROS 绑定
  "tf2"             # 坐标变换
  "geometry_msgs"   # 几何消息
  "base_msgs"       # 自定义消息
)

# ===================== 添加节点 =====================
# 主车运动指令节点
add_executable(car_move_cmd
  ${CMAKE_CURRENT_SOURCE_DIR}/car_move_cmd.cpp
)

# 障碍车运动指令节点
add_executable(obs_move_cmd
  ${CMAKE_CURRENT_SOURCE_DIR}/obs_move_cmd.cpp
)

# 运动指令目标列表
set(MOVE_TARGETS
  car_move_cmd
  obs_move_cmd
)

# ===================== 关联依赖 =====================
# foreach 循环遍历目标，逐个关联 ament 依赖与内部库
foreach(target ${MOVE_TARGETS})
  ament_target_dependencies(${target}
    ${DEPENDS}
  )

  target_link_libraries(${target}
    config_reader
    vehicle_info
  )
endforeach()

# ===================== 安装 =====================
# 节点安装到 lib/${PLANNING_PACKAGE_NAME}（供 ros2 run 调用）
install(TARGETS
  ${MOVE_TARGETS}
  DESTINATION lib/${PLANNING_PACKAGE_NAME})
