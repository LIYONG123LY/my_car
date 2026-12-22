/**
 * @file global_planner_base.h
 * @brief 全局路径规划器基类头文件
 *
 * 定义全局路径规划器的抽象基类 GlobalPlannerBase，
 * 为普通规划、A* 等具体全局规划算法提供统一接口。
 */

#ifndef GLOBAL_PLANNER_BASE_H_
#define GLOBAL_PLANNER_BASE_H_

#include "rclcpp/rclcpp.hpp"         // ROS 2 C++ 客户端库
#include "config_reader.h"           // 配置文件读取器
#include "nav_msgs/msg/path.hpp"     // 全局路径消息
#include "base_msgs/msg/pnc_map.hpp" // PNC 地图消息

namespace Planning
{
    /**
     * @class GlobalPlannerBase
     * @brief 全局路径规划器基类（抽象）
     *
     * 定义全局路径规划的统一接口 plan()：基于 PNC 地图生成
     * 一条可供参考线生成使用的全局路径（nav_msgs::Path）。
     */
    class GlobalPlannerBase // 全局路径规划器基类
    {
    public:
        virtual ~GlobalPlannerBase() = default;

        /**
         * @brief 生成全局路径
         * @param map  [in]  输入 PNC 地图
         * @param path [out] 输出的全局路径
         * @return true 成功；false 失败
         */
        virtual bool plan(const base_msgs::msg::PNCMap &map,
                          nav_msgs::msg::Path &path) = 0;
    };
} // namespace Planning
#endif // GLOBAL_PLANNER_BASE_H_
