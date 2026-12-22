"""
@file planning_launch.py
@brief 规划系统启动文件

一键启动车辆模型、RViz2、地图 / 全局路径服务器、规划节点、
运动指令节点与绘图节点，组成完整可运行的规划系统。
"""

from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import Command
from launch.actions import GroupAction
from launch_ros.actions import PushRosNamespace
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    """
    生成启动描述

    返回一个 LaunchDescription 对象，包含所有需要启动的节点与动作组。
    """
    # ===================== 路径设置 =====================
    # 获取 planning 包在 install 目录下的 share 路径
    planning_path = get_package_share_directory("planning")

    # 主车 URDF/xacro 模型文件路径
    car_path = os.path.join(planning_path, "urdf/main_car", "car.xacro")

    # RViz2 配置文件路径
    rviz_conf_path = os.path.join(planning_path, "rviz", "planning.rviz")

    # ===================== 车辆模型节点 =====================
    # 将 xacro 命令行指令封装成参数，用于解析 URDF 文件（xacro 后须加空格）
    car_para = ParameterValue(Command(["xacro ", car_path]))

    # 启动 robot_state_publisher 节点，加载 URDF 并发布机器人状态
    car_state_pub = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="car_state_pub",
        output="screen",
        parameters=[{"robot_description": car_para}],
    )

    # 启动 joint_state_publisher 节点，发布关节状态
    car_joint_state_pub = Node(
        package="joint_state_publisher",
        executable="joint_state_publisher",
        name="car_joint_state_pub",
    )

    # ===================== 规划相关节点 =====================
    # PNC 地图服务器
    pnc_map_server = Node(
        package="planning",
        executable="pnc_map_server",
        name="pnc_map_server",
    )

    # 全局路径服务器
    global_path_server = Node(
        package="planning",
        executable="global_path_server",
        name="global_path_server",
    )

    # 规划总流程节点
    planning_node = Node(
        package="planning",
        executable="planning_node",
        name="planning_node",
    )

    # 主车运动指令节点
    car_move_cmd = Node(
        package="planning",
        executable="car_move_cmd",
        name="car_move_cmd",
    )

    # 障碍车运动指令节点
    obs_move_cmd = Node(
        package="planning",
        executable="obs_move_cmd",
        name="obs_move_cmd",
    )

    # 数据绘图节点
    data_plot = Node(
        package="data_plot",
        executable="data_plot",
        name="data_plot",
    )

    # 启动 RViz2 节点，并加载配置文件
    rviz2 = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", rviz_conf_path],
    )

    # ===================== 节点分组 =====================
    # 主车模型分组：放入 "car" 命名空间（避免与运动指令的 tf 冲突）
    car_main = GroupAction(
        actions=[
            PushRosNamespace("car"),
            car_state_pub,
            car_joint_state_pub,
        ]
    )

    # 返回最终启动描述
    return LaunchDescription(
        [
            car_main,           # 主车模型组
            pnc_map_server,     # 地图服务器
            global_path_server, # 全局路径服务器
            planning_node,      # 规划总流程
            car_move_cmd,       # 主车运动指令
            obs_move_cmd,       # 障碍车运动指令
            data_plot,          # 数据绘图
            rviz2,              # RViz2 可视化
        ]
    )
