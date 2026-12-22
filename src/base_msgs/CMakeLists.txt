# =============================================================================
# base_msgs 包 CMakeLists.txt
# =============================================================================
# 作用：构建 base_msgs 自定义接口包，根据 .msg / .srv 文件生成
#       ROS 2 消息与服务接口（含 C++ / Python 绑定）。

cmake_minimum_required(VERSION 3.22)
project(base_msgs)

# ===================== C/C++ 标准 =====================
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

# ===================== 编译警告选项 =====================
# CMAKE_COMPILER_IS_GNUCXX 在新版 cmake 中已弃用，改用 CMAKE_CXX_COMPILER_ID
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU" OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ===================== 兼容旧版 cmake =====================
# ROS 2 Humble 自动生成的 cmake 为 3.8 版本，此处对相关策略做兼容处理
if(POLICY CMP0148)
  cmake_policy(SET CMP0148 OLD)
endif()

# ===================== 查找依赖 =====================
find_package(ament_cmake REQUIRED)              # ament 构建系统
find_package(rosidl_default_generators REQUIRED)# rosidl 接口代码生成器
find_package(visualization_msgs REQUIRED)       # 可视化消息（PNCMap 依赖 Marker）
find_package(std_msgs REQUIRED)                 # 标准消息（Header 依赖）
find_package(geometry_msgs REQUIRED)            # 几何消息（PoseStamped 依赖）
find_package(nav_msgs REQUIRED)                 # 导航消息（Path 依赖）

# ===================== 生成接口 =====================
# 根据指定的 .srv 与 .msg 文件生成 ROS 2 接口
rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/GlobalPathService.srv"         # 全局路径服务
  "srv/PNCMapService.srv"             # PNC 地图服务
  "msg/PNCMap.msg"                    # PNC 地图
  "msg/ReferlinePoint.msg"            # 参考线点
  "msg/Referline.msg"                 # 参考线
  "msg/LocalPathPoint.msg"            # 局部路径点
  "msg/LocalPath.msg"                 # 局部路径
  "msg/LocalSpeedsPoint.msg"          # 速度点
  "msg/LocalSpeeds.msg"               # 速度规划结果
  "msg/LocalTrajectoryPoint.msg"      # 局部轨迹点
  "msg/LocalTrajectory.msg"           # 局部轨迹
  "msg/ObsInfo.msg"                   # 障碍物信息
  "msg/PlotInfo.msg"                  # 绘图信息

  # 接口所依赖的其他消息包
  DEPENDENCIES
  visualization_msgs
  std_msgs
  geometry_msgs
  nav_msgs
)

# ===================== 测试相关 =====================
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # 跳过版权检查（添加版权和许可证后可注释掉）
  set(ament_cmake_copyright_FOUND TRUE)
  # 跳过 cpplint（添加版权和许可证后可注释掉）
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
