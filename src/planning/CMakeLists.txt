# =============================================================================
# planning 包顶层 CMakeLists.txt
# =============================================================================
# 作用：构建 planning 核心规划包，包含公共库、各规划子模块、节点，
#       以及安装配置、启动文件、URDF 与 RViz 等辅助目录。

cmake_minimum_required(VERSION 3.22)
project(planning)

# ===================== C/C++ 标准 =====================
# 设置 C 和 C++ 编译标准（未指定时才设置，避免覆盖外部配置）
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

# ===================== 编译警告选项 =====================
# CMAKE_COMPILER_IS_GNUCXX 在新版 cmake 中已弃用，改用 CMAKE_CXX_COMPILER_ID
# 对 GNU 或 Clang 编译器开启常见警告，提升代码质量
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU" OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ===================== 导出编译数据库 =====================
# 生成 compile_commands.json，供 IDE（如 VSCode 的 c_cpp_properties.json）
# 通过 "compileCommands" 读取，从而正确解析 cmake 中定义的宏与头文件路径，
# 避免预编译找不到宏而报错。
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# ===================== 包名变量 =====================
# 记录包名，供子目录节点安装时使用（安装到 lib/${PLANNING_PACKAGE_NAME}）
set(PLANNING_PACKAGE_NAME ${PROJECT_NAME})

# ===================== 头文件搜索目录 =====================
# 统一包含各子模块头文件目录，简化源文件中的 include 写法
include_directories(
  /usr/include/eigen3                          # Eigen3 头文件
  src/common/config_reader                     # 配置读取器
  src/common/math                              # 数学工具
  src/decision_center                          # 决策中心
  src/pnc_map_creator                          # 地图创建器
  src/pnc_map_creator/pnc_map_straight         # 直道地图
  src/pnc_map_creator/pnc_map_sturn            # S 弯地图
  src/global_planner                           # 全局规划
  src/global_planner/global_planner_normal     # 普通全局规划
  src/local_planner                            # 局部规划
  src/local_planner/local_path                 # 局部路径
  src/local_planner/local_speeds               # 速度规划
  src/reference_line                           # 参考线
  src/vehicle_info                             # 车辆信息
  src/vehicle_info/main_car                    # 主车
  src/vehicle_info/obs_car                     # 障碍车
  src/planning_process                         # 规划总流程
  src/move_cmd                                 # 运动指令
)

# ===================== 查找依赖 =====================
find_package(ament_cmake REQUIRED)          # ament 构建系统
find_package(rclcpp REQUIRED)               # ROS 2 C++ 客户端库
find_package(tf2 REQUIRED)                  # tf2 坐标变换
find_package(tf2_ros REQUIRED)              # tf2 ROS 绑定
find_package(geometry_msgs REQUIRED)        # 几何消息
find_package(nav_msgs REQUIRED)             # 导航消息（Path 等）
find_package(visualization_msgs REQUIRED)   # 可视化消息（Marker 等）
find_package(base_msgs REQUIRED)            # 自定义接口包
find_package(yaml-cpp REQUIRED)             # YAML 配置解析
find_package(ament_index_cpp REQUIRED)      # 包路径定位
find_package(Eigen3 REQUIRED)               # Eigen 线性代数库
find_package(OsqpEigen REQUIRED)            # 二次规划求解（参考线平滑）

# ===================== 添加子目录 =====================
add_subdirectory(src/common)              # 公共基础库
add_subdirectory(src/decision_center)     # 决策中心
add_subdirectory(src/pnc_map_creator)     # 地图创建器
add_subdirectory(src/global_planner)      # 全局规划
add_subdirectory(src/local_planner)       # 局部规划
add_subdirectory(src/reference_line)      # 参考线
add_subdirectory(src/vehicle_info)        # 车辆信息
add_subdirectory(src/planning_process)    # 规划总流程
add_subdirectory(src/move_cmd)            # 运动指令

# ===================== 安装辅助目录 =====================
# 将 config、launch、urdf、rviz 目录安装到包 share 目录下
install(DIRECTORY
  config launch urdf rviz
  DESTINATION share/${PROJECT_NAME})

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
