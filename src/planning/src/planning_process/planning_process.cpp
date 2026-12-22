/**
 * @file planning_process.cpp
 * @brief 规划总流程实现
 */

#include "planning_process.h"

#include "base_msgs/msg/obs_info.hpp"      // 障碍物信息消息
#include "base_msgs/msg/pnc_map.hpp"       // PNC 地图消息
#include "nav_msgs/msg/path.hpp"           // 全局路径消息

namespace Planning
{
    /**
     * @brief 构造函数：读取配置、创建主车 / 障碍车与发布器
     */
    PlanningProcess::PlanningProcess() : Node("planning_process") // 规划总流程
    {
        RCLCPP_INFO(this->get_logger(), "planning_process created");

        // 读取规划总流程配置（含地图、全局路径、车辆等依赖）
        process_config_ = std::make_unique<ConfigReader>();
        process_config_->read_planning_process_config();
        auto obs_dis = process_config_->process().obs_dis_;

        // 创建发布器
        plot_pub_ = this->create_publisher<base_msgs::msg::PlotInfo>("plot_info", 10);
        referline_pub_ = this->create_publisher<base_msgs::msg::Referline>("referline", 10);
        traj_pub_ = this->create_publisher<base_msgs::msg::LocalTrajectory>("local_trajectory", 10);

        // 创建周期规划定时器（10Hz）
        plan_timer_ = this->create_wall_timer(
            std::chrono::milliseconds(100),
            std::bind(&PlanningProcess::process, this));

        // 创建三辆障碍车（从配置读取初始状态）
        obs_cars_.emplace_back("obs_car1");
        obs_cars_.emplace_back("obs_car2");
        obs_cars_.emplace_back("obs_car3");

        RCLCPP_INFO(this->get_logger(), "obs_dis: %.2f, %zu obs cars loaded",
                    obs_dis, obs_cars_.size());
    }

    /**
     * @brief 执行一次完整规划流程
     *
     * 依次调用各模块完成一次规划，并发布结果。
     */
    bool PlanningProcess::process() // 总流程
    {
        auto map_cfg = process_config_->pnc_map();

        // ---------- 1. 地图构建 ----------
        base_msgs::msg::PNCMap pnc_map;
        if (map_cfg.type_ == 0)
        {
            PNCMapCreatorStraight creator;
            creator.create(map_cfg, pnc_map);
        }
        else
        {
            PNCMapCreatorSTurn creator;
            creator.create(map_cfg, pnc_map);
        }

        // ---------- 2. 全局路径规划 ----------
        nav_msgs::msg::Path global_path;
        GlobalPlannerNormal global_planner;
        if (!global_planner.plan(pnc_map, global_path))
        {
            RCLCPP_ERROR(this->get_logger(), "global path planning failed");
            return false;
        }

        // ---------- 3. 参考线生成与平滑 ----------
        ReferencelineCreator rl_creator;
        base_msgs::msg::Referline referline;
        if (!rl_creator.create(global_path, referline))
        {
            RCLCPP_ERROR(this->get_logger(), "reference line creation failed");
            return false;
        }

        ReferenceLineSmoother rl_smoother;
        base_msgs::msg::Referline smoothed_referline;
        if (!rl_smoother.smooth(referline, smoothed_referline))
        {
            RCLCPP_ERROR(this->get_logger(), "reference line smoothing failed");
            return false;
        }

        // ---------- 4. 决策中心 ----------
        DecisionCenter decision;
        std::vector<base_msgs::msg::ObsInfo> obs_infos;
        decision.process(main_car_, obs_cars_, smoothed_referline, obs_infos);

        // ---------- 5. 局部路径规划 ----------
        LocalPathPlanner path_planner;
        base_msgs::msg::LocalPath local_path;
        if (!path_planner.plan(main_car_, smoothed_referline, decision, local_path))
        {
            RCLCPP_ERROR(this->get_logger(), "local path planning failed");
            return false;
        }

        // ---------- 6. 速度规划 ----------
        LocalSpeedsPlanner speed_planner;
        base_msgs::msg::LocalSpeeds local_speeds;
        if (!speed_planner.plan(main_car_, decision, local_path, local_speeds))
        {
            RCLCPP_ERROR(this->get_logger(), "speed planning failed");
            return false;
        }

        // ---------- 7. 轨迹合成 ----------
        LocalTrajectoryCombiner combiner;
        base_msgs::msg::LocalTrajectory trajectory;
        if (!combiner.combine(local_path, local_speeds, trajectory))
        {
            RCLCPP_ERROR(this->get_logger(), "trajectory combining failed");
            return false;
        }

        // ---------- 8. 发布结果 ----------
        base_msgs::msg::PlotInfo plot;
        plot.header = trajectory.header;
        plot.trajectory_info = trajectory;
        plot.obs_info = obs_infos;
        plot_pub_->publish(plot);

        traj_pub_->publish(trajectory);
        referline_pub_->publish(smoothed_referline);

        RCLCPP_INFO(this->get_logger(),
                    "planning done: %zu trajectory points, %zu obstacles",
                    trajectory.local_trajectory.size(), obs_infos.size());
        return true;
    }
} // namespace Planning
