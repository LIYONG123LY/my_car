/**
 * @file obs_move_cmd.h
 * @brief 障碍车运动指令节点头文件
 *
 * 定义障碍车运动指令节点 ObsMoveCmd，按预设运动规律更新障碍车位姿
 * 并发布 tf，用于模拟动态 / 静态障碍物。
 */

#ifndef OBS_MOVE_CMD_H_
#define OBS_MOVE_CMD_H_

#include "rclcpp/rclcpp.hpp"                  // ROS 2 C++ 客户端库
#include "config_reader.h"                    // 配置文件读取器
#include "obs_car_info.h"                     // 障碍车信息
#include "tf2_ros/transform_broadcaster.h"    // tf 广播器
#include <vector>                             // 标准向量容器

namespace Planning
{
    /**
     * @class ObsMoveCmd
     * @brief 障碍车运动指令节点
     *
     * 管理多辆障碍车，按各自初速度推进运动，并发布对应 tf。
     */
    class ObsMoveCmd : public rclcpp::Node // 障碍物运动指令
    {
    public:
        ObsMoveCmd();

    private:
        /**
         * @brief 定时器回调：推进障碍车运动并发布 tf
         */
        void timer_callback();

        std::vector<ObsCar> obs_cars_;                    // 障碍车集合
        tf2_ros::TransformBroadcaster tf_broadcaster_;    // tf 广播器
        rclcpp::TimerBase::SharedPtr timer_;              // 定时器
    };
} // namespace Planning
#endif // OBS_MOVE_CMD_H_
