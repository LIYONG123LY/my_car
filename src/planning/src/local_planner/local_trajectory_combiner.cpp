/**
 * @file local_trajectory_combiner.cpp
 * @brief 局部轨迹合成器实现
 */

#include "local_trajectory_combiner.h"

#include "base_msgs/msg/local_trajectory_point.hpp" // 局部轨迹点消息
#include <cmath>                                   // C++ 数学库

namespace Planning
{
    /**
     * @brief 构造函数
     */
    LocalTrajectoryCombiner::LocalTrajectoryCombiner() // 轨迹合成器
    {
        RCLCPP_INFO(rclcpp::get_logger("local_trajectory"), "local_trajectory_combiner created");
    }

    /**
     * @brief 合成局部轨迹
     *
     * 对每个速度点，按弧长 s_2path 在路径中查找最近的点，
     * 将该路径点与速度点组合成一个轨迹点，并回填路径点的速度相关字段。
     */
    bool LocalTrajectoryCombiner::combine(const base_msgs::msg::LocalPath &path,
                                          const base_msgs::msg::LocalSpeeds &speeds,
                                          base_msgs::msg::LocalTrajectory &trajectory)
    {
        if (path.local_path.empty() || speeds.local_speeds.empty())
        {
            return false;
        }

        trajectory.header = path.header;
        trajectory.local_trajectory.clear();
        trajectory.local_trajectory.reserve(speeds.local_speeds.size());

        size_t path_idx = 0; // 路径查找游标（路径点按弧长递增）

        for (const auto &sp : speeds.local_speeds)
        {
            double s_target = sp.s_2path;

            // 推进游标找到弧长最接近 s_target 的路径点
            while (path_idx + 1 < path.local_path.size() &&
                   path.local_path[path_idx + 1].s < s_target)
            {
                ++path_idx;
            }
            const auto &pp = path.local_path[path_idx];

            // 组合轨迹点
            base_msgs::msg::LocalTrajectoryPoint tp;
            tp.path_point = pp;
            tp.speed_point = sp;

            // 回填路径点的速度相关字段
            tp.path_point.ds_dt = sp.ds_dt_2path;
            tp.path_point.dds_dt = sp.dds_dt_2path;
            tp.path_point.dl_dt = pp.dl_ds * sp.ds_dt_2path;
            tp.path_point.ddl_dt = pp.ddl_ds * sp.ds_dt_2path * sp.ds_dt_2path;

            trajectory.local_trajectory.push_back(tp);
        }

        RCLCPP_INFO(rclcpp::get_logger("local_trajectory"),
                    "local_trajectory_combiner combined %zu points",
                    trajectory.local_trajectory.size());
        return true;
    }
} // namespace Planning
