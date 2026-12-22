# my_car —— 基于 ROS 2 的自动驾驶规划框架（PNC）

> 一个面向自动驾驶 **规划与控制（Planning & Control, PNC）** 的 ROS 2 工程框架。
> 当前处于 **早期搭建阶段**：整体架构、模块划分、通信接口、构建系统与仿真环境已就位，
> 各模块算法实现正在逐步填充中，后续会持续迭代完善。

---

## 目录

- [项目简介](#项目简介)
- [特性](#特性)
- [整体架构](#整体架构)
- [目录结构](#目录结构)
- [功能包说明](#功能包说明)
  - [base_msgs](#1-base_msgs自定义接口包)
  - [planning](#2-planning核心规划包)
  - [data_plot](#3-data_plot可视化调试包)
- [自定义接口说明](#自定义接口说明)
- [环境要求与依赖](#环境要求与依赖)
- [编译](#编译)
- [运行](#运行)
- [配置文件说明](#配置文件说明)
- [开发路线图](#开发路线图)
- [贡献与规范](#贡献与规范)
- [许可证](#许可证)

---

## 项目简介

`my_car` 是一个基于 **ROS 2 Humble** 的自动驾驶规划框架，参考了业界常见的
PNC（Planning and Control）分层设计思想，将自动驾驶中的核心规划任务拆分为：

**地图构建 → 全局规划 → 参考线生成 → 决策 → 局部路径规划 → 速度规划 → 轨迹合成 → 运动指令**

框架采用 **模块化、可插拔** 的设计，每个模块以基类 + 派生类的形式组织，
方便后续替换或新增不同算法（如全局规划中的普通规划 / A*，地图中的直道 / 弯道 / S 弯等）。

> ⚠️ 说明：当前仓库为框架骨架（skeleton），各模块的算法实现仍在完善中，
> 已有的消息接口、构建系统、启动文件和仿真配置可正常运行。

---

## 特性

- **标准 ROS 2 工作空间**：基于 `colcon` 构建，采用 `ament_cmake` / `ament_python` 构建体系。
- **分层模块化架构**：PNC 各环节相互解耦，接口清晰，便于独立开发与测试。
- **自定义消息 / 服务接口**：面向规划场景定制（路径、速度、轨迹、参考线、PNC 地图、障碍物等）。
- **参数化配置**：通过 YAML 配置文件管理车辆、地图、规划器参数，支持多场景切换。
- **可视化支持**：集成 RViz2 + URDF/xacro 车辆模型，并提供 Python 数据绘图节点。
- **依赖精简可控**：依赖 Eigen3、OsqpEigen、yaml-cpp 等常用库，构建门槛低。

---

## 整体架构

```
                          ┌─────────────────────────────────────────────┐
                          │                  data_plot                  │
                          │        (Python 数据可视化 / 调试)            │
                          └─────────────────────────────────────────────┘
                                              ▲
                                              │ PlotInfo (自定义消息)
                                              │
┌─────────────┐   GlobalPath   ┌─────────────┴──────────────────────────┐
│             │   (服务)       │                                        │
│  全局规划    ├───────────────►│            planning_process            │
│ global_planner               │           （规划总流程 / 编排）          │
│             │                │                                        │
└─────────────┘                │  ┌────────────┐  ┌─────────────────┐  │
                               │  │ 决策中心    │  │  参考线生成       │  │
┌─────────────┐   PNCMap       │  │ decision_   │  │ reference_line   │  │
│             │   (服务)       │  │ center      │  │                  │  │
│ 地图构建     ├───────────────►│  └─────┬──────┘  └────────┬────────┘  │
│ pnc_map_                    │        │                   │           │
│ creator                     │        │                   │           │
│             │                │  ┌─────▼───────────────────▼────────┐  │
└─────────────┘                │  │         local_planner 局部规划    │  │
                               │  │  ┌───────────┐ ┌───────────────┐ │  │
                               │  │  │ local_path │ │ local_speeds  │ │  │
                               │  │  │ 局部路径    │ │ 速度规划       │ │  │
                               │  │  └───────────┘ └───────────────┘ │  │
                               │  │           轨迹合成 combiner        │  │
                               │  └────────────────┬──────────────────┘  │
                               └───────────────────┼─────────────────────┘
                                                   │ 轨迹 / 运动指令
                                                   ▼
                               ┌─────────────────────────────────────────┐
                               │              move_cmd                   │
                               │     （主车 / 障碍车运动指令，tf 发布）     │
                               └─────────────────────────────────────────┘
```

---

## 目录结构

```
my_car/
├── src/                              # ROS 2 功能包源码
│   ├── base_msgs/                    # 自定义接口包（消息 + 服务）
│   │   ├── msg/                      #   .msg 自定义消息
│   │   ├── srv/                      #   .srv 自定义服务
│   │   ├── CMakeLists.txt
│   │   └── package.xml
│   │
│   ├── planning/                     # 核心规划包（C++）
│   │   ├── src/
│   │   │   ├── common/               # 公共基础库
│   │   │   │   ├── config_reader/    #   YAML 配置读取
│   │   │   │   └── math/             #   数学工具（曲线 / 多项式曲线）
│   │   │   ├── vehicle_info/         # 车辆信息（主车 / 障碍车）
│   │   │   ├── pnc_map_creator/      # PNC 地图构建（直道 / S 弯）
│   │   │   ├── global_planner/       # 全局路径规划（普通 / 未来 A* 等）
│   │   │   ├── reference_line/       # 参考线生成与平滑（OsqpEigen）
│   │   │   ├── decision_center/      # 决策中心
│   │   │   ├── local_planner/        # 局部规划
│   │   │   │   ├── local_path/       #   局部路径规划 + 平滑
│   │   │   │   └── local_speeds/     #   速度规划 + 平滑
│   │   │   ├── planning_process/     # 规划总流程（节点入口）
│   │   │   └── move_cmd/             # 运动指令（主车 / 障碍车）
│   │   ├── config/                   # 场景 YAML 配置
│   │   ├── launch/                   # launch 启动文件
│   │   ├── rviz/                     # RViz2 配置
│   │   ├── urdf/                     # 车辆 URDF/xacro 模型
│   │   ├── CMakeLists.txt
│   │   └── package.xml
│   │
│   └── data_plot/                    # 数据可视化包（Python）
│       ├── data_plot/
│       │   └── data_plot.py
│       ├── setup.py
│       ├── setup.cfg
│       └── package.xml
│
├── .gitignore
└── README.md
```

> `build/`、`install/`、`log/` 为 `colcon` 生成的构建产物，已加入 `.gitignore`，不会提交到仓库。

---

## 功能包说明

### 1. `base_msgs` —— 自定义接口包

定义规划系统所需的全部自定义 **消息（msg）** 与 **服务（srv）**，是整个框架的数据契约。

- **路径类**：`LocalPath` / `LocalPathPoint`
- **速度类**：`LocalSpeeds` / `LocalSpeedsPoint`
- **轨迹类**：`LocalTrajectory` / `LocalTrajectoryPoint`
- **参考线类**：`Referline` / `ReferlinePoint`
- **地图类**：`PNCMap`
- **障碍物类**：`ObsInfo`
- **可视化类**：`PlotInfo`
- **服务**：`GlobalPathService`、`PNCMapService`

详见 [自定义接口说明](#自定义接口说明)。

### 2. `planning` —— 核心规划包（C++）

规划系统的主体，按职责划分为多个子模块（每个子模块独立编译为动态库或可执行节点）：

| 模块 | 说明 |
| --- | --- |
| `common` | 公共基础库：`config_reader`（YAML 配置读取）、`math`（曲线 / 多项式曲线数学工具） |
| `vehicle_info` | 车辆信息封装：主车 `MainCar`、障碍车 `ObsCar`，统一继承 `VehicleBase` |
| `pnc_map_creator` | PNC 地图构建：直道 `straight`、S 弯 `sturn`，以服务方式提供地图 |
| `global_planner` | 全局路径规划：普通规划 `normal`，预留 A* 等扩展，以服务方式提供全局路径 |
| `reference_line` | 参考线生成与平滑，平滑基于 OsqpEigen 二次规划 |
| `decision_center` | 决策中心：障碍物检测、安全距离判断等 |
| `local_planner` | 局部规划：`local_path`（局部路径 + 平滑）、`local_speeds`（速度规划 + 平滑）、轨迹合成 |
| `planning_process` | 规划总流程，编排上述各模块，节点入口 |
| `move_cmd` | 运动指令：`car_move_cmd`（主车）、`obs_move_cmd`（障碍车），发布 tf |

### 3. `data_plot` —— 可视化调试包（Python）

基于 `rclpy` + `matplotlib` 的数据绘图节点，用于订阅规划输出并可视化调试
（当前为节点骨架，后续订阅 `PlotInfo` 等消息进行绘图）。

---

## 自定义接口说明

### 消息（msg）

| 消息 | 字段概要 | 用途 |
| --- | --- | --- |
| `LocalPath` | `Header` + `LocalPathPoint[]` | 局部路径 |
| `LocalPathPoint` | 位姿、Frenet 坐标（s, l）、各阶导数、曲率等 | 路径点 |
| `LocalSpeeds` | `Header` + `LocalSpeedsPoint[]` | 速度规划结果 |
| `LocalSpeedsPoint` | 时间 t、速度 / 加速度 / 加加速度等 | 速度点 |
| `LocalTrajectory` | `Header` + `LocalTrajectoryPoint[]` | 局部轨迹 |
| `LocalTrajectoryPoint` | `path_point` + `speed_point` | 轨迹点（路径 + 速度） |
| `Referline` | `Header` + `ReferlinePoint[]` | 参考线 |
| `ReferlinePoint` | 位姿、投影 rs、航向角、曲率等 | 参考线点 |
| `PNCMap` | 道路长度 / 半宽、左右边界、中线 Marker | PNC 地图 |
| `ObsInfo` | 障碍物尺寸、Frenet 投影、进出路径时间等 | 障碍物信息 |
| `PlotInfo` | 轨迹信息 + 障碍物信息 | 可视化数据 |

### 服务（srv）

| 服务 | 请求 | 响应 | 用途 |
| --- | --- | --- | --- |
| `GlobalPathService` | `global_planner_type` + `pnc_map` | `nav_msgs/Path global_path` | 获取全局路径 |
| `PNCMapService` | `map_type` | `PNCMap pnc_map` | 获取 PNC 地图 |

---

## 环境要求与依赖

| 依赖 | 说明 |
| --- | --- |
| Ubuntu 22.04 | 推荐发行版 |
| ROS 2 Humble | 核心框架 |
| colcon | ROS 2 构建工具 |
| C++17 | 编译标准 |
| Eigen3 | 线性代数库 |
| OsqpEigen | 二次规划求解（参考线平滑） |
| yaml-cpp | YAML 配置解析 |
| ament_index_cpp | 包路径定位 |
| rclcpp / rclpy | ROS 2 客户端库 |
| tf2 / tf2_ros | 坐标变换 |
| geometry_msgs / nav_msgs / visualization_msgs / std_msgs | 标准消息 |
| xacro / robot_state_publisher / joint_state_publisher / rviz2 | 模型与可视化 |

**安装 OsqpEigen**（默认源通常未包含）：

```bash
sudo apt update
sudo apt install ros-humble-osqp-eigen
```

其余 ROS 2 依赖可通过 `rosdep` 自动安装，见下方编译步骤。

---

## 编译

```bash
# 1. 创建工作空间（若尚未创建）
mkdir -p ~/my_car/src
cd ~/my_car

# 2. 克隆本仓库到 src（或直接将源码放入 src）
git clone <本仓库地址> src/my_car   # 或按你的实际目录组织

# 3. 安装依赖
rosdep update
rosdep install --from-paths src --ignore-src -r -y

# 4. 编译
colcon build --symlink-install

# 5. 加载环境
source install/setup.bash
```

> 若使用 `--symlink-install`，修改 Python 脚本无需重新编译；修改 C++ 代码后需重新 `colcon build`。

---

## 运行

编译并加载环境后，可分别启动各节点或使用 launch 文件整体启动：

```bash
source install/setup.bash

# 方式一：使用 launch 文件（启动车辆模型 + RViz2 + 规划节点）
ros2 launch planning planning_launch.py

# 方式二：单独启动各节点（示例）
ros2 run planning planning_node
ros2 run planning pnc_map_server
ros2 run planning global_path_server
ros2 run planning car_move_cmd
ros2 run planning obs_move_cmd
ros2 run data_plot data_plot
```

> 提示：当前为框架搭建阶段，节点实现仍在完善中，部分节点可能仅打印创建日志。

---

## 配置文件说明

规划参数通过 `src/planning/config/*.yaml` 管理，可通过切换配置文件应对不同场景：

| 配置文件 | 场景 |
| --- | --- |
| `planning_static_obs_config.yaml` | 静态障碍物场景 |
| `planning_dynamic_obs_config.yaml` | 动态障碍物场景 |
| `planning_onlane_obs_config.yaml` | 车道内障碍物场景 |

配置主要包含以下部分：

- **vehicle**：主车与障碍车的尺寸、初始位姿、初速度等；
- **pnc_map**：地图坐标系、类型（直道 / 弯道 / S 弯）、道路长度、半宽、限速等；
- **global_path**：全局规划器类型（普通 / A*）；
- **local_path**：局部路径多项式次数、路径点数；
- **local_speed**：速度规划点数；
- **reference_line**：参考线类型、前后点数；
- **decision**：横 / 纵向安全距离；
- **planning_process**：障碍物检测半径；
- **move_cmd**：运动指令相关参数。

---

## 开发路线图

- [x] ROS 2 工作空间与包结构搭建
- [x] 自定义消息 / 服务接口定义
- [x] 模块划分与构建系统（CMake）搭建
- [x] 车辆 URDF/xacro 模型与 RViz2 配置
- [x] 场景 YAML 配置文件
- [x] 配置读取器实现
- [x] 数学库（曲线 / 多项式曲线）实现
- [x] PNC 地图构建（直道 / S 弯）实现
- [x] 全局路径规划（普通规划）实现
- [x] 参考线生成与平滑（OsqpEigen）实现
- [x] 决策中心实现
- [x] 局部路径规划与平滑实现
- [x] 速度规划与平滑实现
- [x] 轨迹合成实现
- [x] 规划总流程编排实现
- [x] 运动指令（tf 发布）实现
- [x] 数据可视化绘图实现
- [ ] 全局路径规划 A* 算法扩展
- [ ] 弯道（turn）地图扩展
- [ ] 动态障碍物交互（进出路径时间计算）
- [ ] 单元测试与仿真验证

---

## 贡献与规范

- 模块采用「基类 + 派生类」的可插拔设计，新增算法时请继承对应基类；
- 消息接口变更请同步更新 `base_msgs` 并重新编译；
- 规划参数统一通过 YAML 配置，避免硬编码；
- 提交信息建议使用清晰的中文 / 英文描述，保持可追溯。

---

## 许可证

本项目当前未指定开源许可证（License 待定）。在确定许可证前，保留所有权利。
