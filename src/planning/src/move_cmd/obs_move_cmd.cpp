/**
 * @file obs_move_cmd.cpp
 * @brief 障碍车运动指令节点实现
 */

#include "obs_move_cmd.h"

#include "geometry_msgs/msg/transform_stamped.hpp" // 带时间戳的坐标变换
#include <cmath>                                   // C++ 数学库（sin/cos）

namespace Planning
{
    /**
     * @brief 构造函数：创建障碍车集合、定时器与 tf 广播器
     */
    ObsMoveCmd::ObsMoveCmd() : Node("obs_move_cmd_node"), tf_broadcaster_(this) // 障碍车运动指令
    {
        // 创建三辆障碍车
        obs_cars_.emplace_back("obs_car1");
        obs_cars_.emplace_back("obs_car2");
        obs_cars_.emplace_back("obs_car3");

        // 50Hz 定时器：推进运动并发布 tf
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(20),
            std::bind(&ObsMoveCmd::timer_callback, this));

        RCLCPP_INFO(this->get_logger(), "obs_move_cmd_node created (%zu obs cars)",
                    obs_cars_.size());
    }

    /**
     * @brief 定时器回调：推进障碍车运动并发布 tf
     */
    void ObsMoveCmd::timer_callback()
    {
        for (auto &obs : obs_cars_)
        {
            // 按各自初速度推进（动态障碍物会移动，静态障碍物速度为零）
            obs.update(0.02);

            // 构造并发布 tf（map → 各障碍车 footprint）
            geometry_msgs::msg::TransformStamped t;
            t.header.stamp = this->now();
            t.header.frame_id = "map";
            t.child_frame_id = obs.config().frame_;

            t.transform.translation.x = obs.x();
            t.transform.translation.y = obs.y();
            t.transform.translation.z = 0.0;

            // 由偏航角 theta 直接构造绕 z 轴旋转的四元数
            t.transform.rotation.z = std::sin(obs.theta() / 2.0);
            t.transform.rotation.w = std::cos(obs.theta() / 2.0);

            tf_broadcaster_.sendTransform(t);
        }
    }
} // namespace Planning

/**
 * @brief 节点主函数
 */
int main(int argc, char *argv[])
{
  rclcpp::init(argc, argv);                                // 初始化 ROS 2
  auto node = std::make_shared<Planning::ObsMoveCmd>();    // 创建节点
  rclcpp::spin(node);                                      // 循环处理回调
  rclcpp::shutdown();                                      // 关闭 ROS 2
  return 0;
}
