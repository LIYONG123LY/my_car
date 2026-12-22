/**
 * @file global_planner_normal.cpp
 * @brief 普通全局路径规划器实现
 */

#include "global_planner_normal.h"

#include "geometry_msgs/msg/pose_stamped.hpp" // 带时间戳的位姿消息
#include <cmath>                              // C++ 数学库（atan2/sin/cos）

namespace Planning
{
    /**
     * @brief 生成全局路径
     *
     * 将地图中心线（midline Marker）的离散点依次转换为 Path 的位姿点。
     * 每个点的航向角由相邻点差分近似求得。
     */
    bool GlobalPlannerNormal::plan(const base_msgs::msg::PNCMap &map,
                                   nav_msgs::msg::Path &path)
    {
        const auto &pts = map.midline.points;
        if (pts.empty())
        {
            return false;
        }

        path.header.frame_id = map.header.frame_id;
        path.header.stamp = map.header.stamp;

        path.poses.clear();
        const size_t n = pts.size();
        for (size_t i = 0; i < n; ++i)
        {
            geometry_msgs::msg::PoseStamped pose;
            pose.header = path.header;
            pose.pose.position.x = pts[i].x;
            pose.pose.position.y = pts[i].y;
            pose.pose.position.z = pts[i].z;

            // 用前向差分（端点）或中心差分（内部点）近似航向角
            size_t a = (i == 0) ? 0 : i - 1;
            size_t b = (i == n - 1) ? n - 1 : i + 1;
            double dx = pts[b].x - pts[a].x;
            double dy = pts[b].y - pts[a].y;
            double theta = std::atan2(dy, dx);

            // 以单位四元数表示绕 z 轴旋转 theta
            pose.pose.orientation.z = std::sin(theta / 2.0);
            pose.pose.orientation.w = std::cos(theta / 2.0);

            path.poses.push_back(pose);
        }

        RCLCPP_INFO(rclcpp::get_logger("global_path"),
                    "global_planner_normal planned %zu points", n);
        return true;
    }
} // namespace Planning
