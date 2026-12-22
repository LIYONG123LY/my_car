/**
 * @file local_path_smoother.h
 * @brief 局部路径平滑器头文件
 *
 * 定义局部路径平滑器 LocalPathSmoother，对局部路径做轻量平滑处理。
 */

#ifndef LOCAL_PATH_SMOOTHER_H_
#define LOCAL_PATH_SMOOTHER_H_

#include "rclcpp/rclcpp.hpp"            // ROS 2 C++ 客户端库
#include "config_reader.h"              // 配置文件读取器
#include "base_msgs/msg/local_path.hpp" // 局部路径消息

namespace Planning
{
    /**
     * @class LocalPathSmoother
     * @brief 局部路径平滑器
     *
     * 对局部路径点做滑动平均平滑，消除潜在的离散化毛刺。
     */
    class LocalPathSmoother // 局部路径平滑器
    {
    public:
        LocalPathSmoother();

        /**
         * @brief 平滑局部路径
         * @param path [in,out] 待平滑的局部路径
         * @return true 成功；false 失败
         */
        bool smooth(base_msgs::msg::LocalPath &path);

    private:
        int window_ = 3; // 滑动平均窗口大小（单侧点数）
    };
} // namespace Planning
#endif // LOCAL_PATH_SMOOTHER_H_
