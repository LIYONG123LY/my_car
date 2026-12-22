/**
 * @file local_trajectory_combiner.h
 * @brief 局部轨迹合成器头文件
 *
 * 定义局部轨迹合成器 LocalTrajectoryCombiner，将局部路径与速度曲线
 * 合成为带时间信息的完整局部轨迹。
 */

#ifndef LOCAL_TRAJECTORY_COMBINER_H_
#define LOCAL_TRAJECTORY_COMBINER_H_

#include "rclcpp/rclcpp.hpp"                 // ROS 2 C++ 客户端库
#include "config_reader.h"                   // 配置文件读取器
#include "base_msgs/msg/local_path.hpp"      // 局部路径消息
#include "base_msgs/msg/local_speeds.hpp"    // 速度规划消息
#include "base_msgs/msg/local_trajectory.hpp"// 局部轨迹消息

namespace Planning
{
    /**
     * @class LocalTrajectoryCombiner
     * @brief 局部轨迹合成器
     *
     * 按弧长将路径点与速度点配对，合成带时间的局部轨迹。
     */
    class LocalTrajectoryCombiner // 轨迹合成器
    {
    public:
        LocalTrajectoryCombiner();

        /**
         * @brief 合成局部轨迹
         * @param path       [in]  局部路径
         * @param speeds     [in]  速度曲线
         * @param trajectory [out] 合成后的局部轨迹
         * @return true 成功；false 失败
         */
        bool combine(const base_msgs::msg::LocalPath &path,
                     const base_msgs::msg::LocalSpeeds &speeds,
                     base_msgs::msg::LocalTrajectory &trajectory);
    };
} // namespace Planning
#endif // LOCAL_TRAJECTORY_COMBINER_H_
