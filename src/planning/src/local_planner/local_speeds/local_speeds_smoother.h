/**
 * @file local_speeds_smoother.h
 * @brief 速度平滑器头文件
 *
 * 定义速度平滑器 LocalSpeedsSmoother，对速度规划结果做轻量平滑。
 */

#ifndef LOCAL_SPEED_SMOOTHER_H_
#define LOCAL_SPEED_SMOOTHER_H_

#include "rclcpp/rclcpp.hpp"              // ROS 2 C++ 客户端库
#include "config_reader.h"                // 配置文件读取器
#include "base_msgs/msg/local_speeds.hpp" // 速度规划消息

namespace Planning
{
    /**
     * @class LocalSpeedsSmoother
     * @brief 速度平滑器
     *
     * 对速度曲线做滑动平均平滑，使速度 / 加速度更加连续。
     */
    class LocalSpeedsSmoother // 速度平滑器
    {
    public:
        LocalSpeedsSmoother();

        /**
         * @brief 平滑速度曲线
         * @param speeds [in,out] 待平滑的速度曲线
         * @return true 成功；false 失败
         */
        bool smooth(base_msgs::msg::LocalSpeeds &speeds);

    private:
        int window_ = 2; // 滑动平均窗口大小（单侧点数）
    };
} // namespace Planning
#endif // LOCAL_SPEED_SMOOTHER_H_
