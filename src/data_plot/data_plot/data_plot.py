"""
@file data_plot.py
@brief 数据可视化绘图节点

基于 rclpy + matplotlib 的数据绘图节点，订阅规划系统的 PlotInfo 消息，
绘制局部轨迹（xy 平面）与障碍物分布（Frenet s-l 平面）。
"""

import rclpy                       # ROS 2 Python 客户端库
from rclpy.node import Node         # ROS 2 节点基类
import matplotlib.pyplot as plt     # 绘图库

from base_msgs.msg import PlotInfo  # 绘图信息消息


class PlotData(Node):
    """
    数据绘图节点类

    订阅 plot_info 话题，实时绘制局部轨迹与障碍物信息。
    """

    def __init__(self):
        # 调用父类构造函数，指定节点名称
        super().__init__("data_plot_node")

        # 订阅绘图信息话题
        self.create_subscription(PlotInfo, "plot_info", self.callback, 10)

        # 开启 matplotlib 交互模式，创建两个子图：
        #   左：轨迹 xy 平面；右：障碍物 s-l 平面
        plt.ion()
        self.fig, (self.ax_traj, self.ax_obs) = plt.subplots(1, 2, figsize=(12, 6))
        self.ax_traj.set_aspect("equal")
        self.ax_traj.grid(True)
        self.ax_traj.set_title("Local Trajectory (xy)")
        self.ax_traj.set_xlabel("x (m)")
        self.ax_traj.set_ylabel("y (m)")

        self.ax_obs.set_aspect("equal")
        self.ax_obs.grid(True)
        self.ax_obs.set_title("Obstacles (s-l)")
        self.ax_obs.set_xlabel("s (m)")
        self.ax_obs.set_ylabel("l (m)")

        self.get_logger().info("data_plot_node created")

    def callback(self, msg: PlotInfo):
        """
        消息回调：更新轨迹与障碍物绘图
        """
        # ---------- 左图：轨迹 ----------
        self.ax_traj.cla()
        self.ax_traj.set_title("Local Trajectory (xy)")
        self.ax_traj.grid(True)

        traj = msg.trajectory_info.local_trajectory
        if traj:
            xs = [p.path_point.pose.pose.position.x for p in traj]
            ys = [p.path_point.pose.pose.position.y for p in traj]
            self.ax_traj.plot(xs, ys, "b-", label="trajectory")
            # 标记起点
            self.ax_traj.plot(xs[0], ys[0], "go", label="start")
            self.ax_traj.legend()

        # ---------- 右图：障碍物 ----------
        self.ax_obs.cla()
        self.ax_obs.set_title("Obstacles (s-l)")
        self.ax_obs.grid(True)

        for obs in msg.obs_info:
            # 以障碍物 s 为左下角、l 为纵向位置，绘制矩形表示障碍物
            w = obs.obs_length   # 纵向尺寸（沿 s）
            h = obs.obs_width    # 横向尺寸（沿 l）
            self.ax_obs.add_patch(
                plt.Rectangle((obs.s - w / 2.0, obs.l - h / 2.0),
                              w, h, color="red", alpha=0.5)
            )
        self.ax_obs.axhline(0.0, color="gray", linestyle="--", linewidth=0.8)

        # 刷新绘图（非阻塞）
        self.fig.canvas.draw()
        self.fig.canvas.flush_events()


def main(args=None):
    """
    节点入口函数
    """
    rclpy.init(args=args)           # 初始化 ROS 2
    plot_node = PlotData()          # 创建绘图节点

    try:
        rclpy.spin(plot_node)       # 循环处理回调
    except KeyboardInterrupt:
        print("Interrupted by user")  # 用户按 Ctrl+C 中断
    finally:
        rclpy.shutdown()            # 关闭 ROS 2（防止按 Ctrl+C 时无法正常退出）


# 作为脚本直接运行时执行 main 函数
if __name__ == "__main__":
    main()
