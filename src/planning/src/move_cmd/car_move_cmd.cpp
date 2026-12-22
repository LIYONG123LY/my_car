/**
 * @file car_move_cmd.cpp
 * @brief 主车运动指令节点实现
 */

#include "car_move_cmd.h"

#include "geometry_msgs/msg/transform_stamped.hpp" // 带时间戳的坐标变换
#include <cmath>                                   // C++ 数学库（sin/cos）

namespace Planning
{
    /**
     * @brief 构造函数：创建订阅、定时器与 tf 广播器
     */
    CarMoveCmd::CarMoveCmd() : Node("car_move_cmd_node"), tf_broadcaster_(this) // 主车运动指令
    {
        // 订阅局部轨迹
        traj_sub_ = this->create_subscription<base_msgs::msg::LocalTrajectory>(
            "local_trajectory", 10,
            std::bind(&CarMoveCmd::trajectory_callback, this, std::placeholders::_1));

        // 50Hz 定时器：推进运动并发布 tf
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(20),
            std::bind(&CarMoveCmd::timer_callback, this));

        RCLCPP_INFO(this->get_logger(), "car_move_cmd_node created");
    }

    /**
     * @brief 轨迹订阅回调：用轨迹首点更新主车位姿
     */
    void CarMoveCmd::trajectory_callback(const base_msgs::msg::LocalTrajectory &msg)
    {
        if (msg.local_trajectory.empty())
        {
            return;
        }
        const auto &pt = msg.local_trajectory.front().path_point;
        car_.set_pose(pt.pose.pose.position.x,
                      pt.pose.pose.position.y,
                      pt.theta);
        if (!msg.local_trajectory.empty())
        {
            car_.set_speed(msg.local_trajectory.front().speed_point.speed);
        }
    }

    /**
     * @brief 定时器回调：推进主车运动并发布 tf
     */
    void CarMoveCmd::timer_callback()
    {
        // 按当前速度推进（简化自行车模型，无转向）
        car_.update(0.02);

        // 构造并发布 tf（map → base_footprint）
        geometry_msgs::msg::TransformStamped t;
        t.header.stamp = this->now();
        t.header.frame_id = "map";
        t.child_frame_id = car_.config().frame_;

        t.transform.translation.x = car_.x();
        t.transform.translation.y = car_.y();
        t.transform.translation.z = 0.0;

        // 由偏航角 theta 直接构造绕 z 轴旋转的四元数
        t.transform.rotation.z = std::sin(car_.theta() / 2.0);
        t.transform.rotation.w = std::cos(car_.theta() / 2.0);

        tf_broadcaster_.sendTransform(t);
    }
} // namespace Planning

/**
 * @brief 节点主函数
 */
int main(int argc, char *argv[])
{
  rclcpp::init(argc, argv);                                // 初始化 ROS 2
  auto node = std::make_shared<Planning::CarMoveCmd>();    // 创建节点
  rclcpp::spin(node);                                      // 循环处理回调
  rclcpp::shutdown();                                      // 关闭 ROS 2
  return 0;
}
