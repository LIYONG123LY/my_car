/**
 * @file reference_line_creator.h
 * @brief 参考线生成器头文件
 *
 * 定义参考线生成器 ReferencelineCreator，负责将全局路径转换为
 * 参考线（含弧长、航向角、曲率、曲率变化率等属性）。
 */

#ifndef REFERENCE_LINE_CREATOR_H_
#define REFERENCE_LINE_CREATOR_H_

#include "rclcpp/rclcpp.hpp"           // ROS 2 C++ 客户端库
#include "config_reader.h"             // 配置文件读取器
#include "curve.h"                     // 曲线基类
#include "nav_msgs/msg/path.hpp"       // 全局路径消息
#include "base_msgs/msg/referline.hpp" // 参考线消息

namespace Planning
{
    /**
     * @class ReferencelineCreator
     * @brief 参考线生成器
     *
     * 将全局路径（离散点）转换为带弧长 rs、航向角 rtheta、
     * 曲率 rkappa、曲率变化率 rdkappa 的参考线。
     */
    class ReferencelineCreator // 创建参考线
    {
    public:
        ReferencelineCreator() = default;
        ~ReferencelineCreator() = default;

        /**
         * @brief 由全局路径生成参考线
         * @param global_path [in]  全局路径
         * @param referline   [out] 生成的参考线
         * @return true 成功；false 失败
         */
        bool create(const nav_msgs::msg::Path &global_path,
                    base_msgs::msg::Referline &referline);
    };
} // namespace Planning
#endif // REFERENCE_LINE_CREATOR_H_
