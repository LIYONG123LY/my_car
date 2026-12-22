/**
 * @file car_move_cmd.h
 * @brief 主车运动指令节点头文件
 *
 * 定义主车运动指令节点 CarMoveCmd，订阅规划轨迹并发布主车的
 * tf 坐标变换，驱动主车在仿真环境中运动。
 */

#ifndef CAR_MOVE_CMD_H_
#define CAR_MOVE_CMD_H_

#include "rclcpp/rclcpp.hpp"                          // ROS 2 C++ 客户端库
#include "config_reader.h"                            // 配置文件读取器
#include "main_car_info.h"                            // 主车信息
#include "base_msgs/msg/local_trajectory.hpp"         // 局部轨迹消息
#include "tf2_ros/transform_broadcaster.h"            // tf 广播器

namespace Planning
{
    /**
     * @class CarMoveCmd
     * @brief 主车运动指令节点
     *
     * 订阅局部轨迹，更新主车位姿，并以固定频率发布 tf（map → base_footprint）。
     */
    class CarMoveCmd : public rclcpp::Node // 主车运动指令
    {
    public:
        CarMoveCmd();

    private:
        /**
         * @brief 轨迹订阅回调：用轨迹首点更新主车位姿
         */
        void trajectory_callback(const base_msgs::msg::LocalTrajectory &msg);

        /**
         * @brief 定时器回调：按当前速度推进并发布 tf
         */
        void timer_callback();

        MainCar car_;                                                  // 主车
        tf2_ros::TransformBroadcaster tf_broadcaster_;                 // tf 广播器
        rclcpp::Subscription<base_msgs::msg::LocalTrajectory>::SharedPtr traj_sub_; // 轨迹订阅
        rclcpp::TimerBase::SharedPtr timer_;                           // 定时器
    };
} // namespace Planning
#endif // CAR_MOVE_CMD_H_
