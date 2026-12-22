/**
 * @file planning_process.h
 * @brief 规划总流程头文件
 *
 * 定义规划总流程类 PlanningProcess，作为整个规划系统的编排入口，
 * 按 PNC 顺序调用地图、全局规划、参考线、决策、局部规划、轨迹合成等模块。
 */

#ifndef PLANNING_PROCESS_H_
#define PLANNING_PROCESS_H_

#include "rclcpp/rclcpp.hpp"               // ROS 2 C++ 客户端库
#include "config_reader.h"                 // 配置文件读取器
#include "main_car_info.h"                 // 主车信息
#include "obs_car_info.h"                  // 障碍车信息
#include "reference_line_creator.h"        // 参考线生成器
#include "reference_line_smoother.h"       // 参考线平滑器
#include "decision_center.h"               // 决策中心
#include "local_path_planner.h"            // 局部路径规划器
#include "local_speeds_planner.h"          // 速度规划器
#include "local_trajectory_combiner.h"     // 轨迹合成器
#include "pnc_map_creator_straight.h"      // 直道地图创建器
#include "pnc_map_creator_sturn.h"         // S 弯地图创建器
#include "global_planner_normal.h"         // 普通全局规划器

#include "base_msgs/msg/plot_info.hpp"     // 绘图信息消息
#include "base_msgs/msg/referline.hpp"     // 参考线消息
#include "base_msgs/msg/local_trajectory.hpp" // 局部轨迹消息

#include <vector>      // 标准向量容器
#include <memory>      // 智能指针
#include <string>      // 字符串

namespace Planning
{
    /**
     * @class PlanningProcess
     * @brief 规划总流程（节点）
     *
     * 规划系统的核心编排节点，按以下顺序执行一次完整规划：
     * 地图构建 → 全局规划 → 参考线生成/平滑 → 决策 → 局部路径 → 速度规划 → 轨迹合成，
     * 并发布轨迹信息（PlotInfo）与参考线供可视化 / 调试。
     */
    class PlanningProcess : public rclcpp::Node // 规划总流程
    {
    public:
        PlanningProcess();

        /**
         * @brief 执行一次完整规划流程
         * @return true 成功；false 失败
         */
        bool process(); // 总流程

    private:
        std::unique_ptr<ConfigReader> process_config_;   // 配置读取器（独占所有权）

        MainCar main_car_;                               // 主车
        std::vector<ObsCar> obs_cars_;                   // 障碍车集合

        rclcpp::Publisher<base_msgs::msg::PlotInfo>::SharedPtr plot_pub_;       // 绘图信息发布器
        rclcpp::Publisher<base_msgs::msg::Referline>::SharedPtr referline_pub_; // 参考线发布器
        rclcpp::Publisher<base_msgs::msg::LocalTrajectory>::SharedPtr traj_pub_; // 轨迹发布器
        rclcpp::TimerBase::SharedPtr plan_timer_;                                // 周期规划定时器
    };
} // namespace Planning
#endif // PLANNING_PROCESS_H_
