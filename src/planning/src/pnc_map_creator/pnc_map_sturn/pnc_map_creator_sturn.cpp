/**
 * @file pnc_map_creator_sturn.cpp
 * @brief S 弯道地图创建器实现
 */

#include "pnc_map_creator_sturn.h"

#include "geometry_msgs/msg/point.hpp"                 // 几何点消息
#include "visualization_msgs/msg/marker.hpp"           // 可视化 Marker 消息
#include <cmath>                                       // C++ 数学库（sin/cos/sqrt）

namespace Planning
{
    /**
     * @brief 生成 S 弯道 PNC 地图
     *
     * 中心线为一条正弦波 S 形曲线：
     *     y = A * sin(2*pi*x / L)，其中 A = road_half_width（振幅）
     * 左右边界由中心线沿其法向偏移 ±road_half_width 得到。
     */
    bool PNCMapCreatorSTurn::create(const PNCMapStruct &config,
                                    base_msgs::msg::PNCMap &map)
    {
        map.header.frame_id = config.frame_;
        map.road_length = config.road_length_;
        map.road_half_width = config.road_half_width_;

        const double seg = config.segment_len_;
        const double L = config.road_length_;
        const double W = config.road_half_width_;
        const double A = W;                    // S 弯振幅
        const double k = 2.0 * 3.14159265358979323846 / L; // 波数（2π/L）

        // 初始化三条 Marker（线状）
        map.midline.type = visualization_msgs::msg::Marker::LINE_STRIP;
        map.left_boundary.type = visualization_msgs::msg::Marker::LINE_STRIP;
        map.right_boundary.type = visualization_msgs::msg::Marker::LINE_STRIP;

        map.midline.ns = "pnc_map";
        map.left_boundary.ns = "pnc_map";
        map.right_boundary.ns = "pnc_map";

        map.midline.color.r = 0.0f;  map.midline.color.g = 1.0f;  map.midline.color.b = 0.0f;  map.midline.color.a = 1.0f;
        map.left_boundary.color.r = 1.0f; map.left_boundary.color.g = 1.0f; map.left_boundary.color.b = 1.0f; map.left_boundary.color.a = 1.0f;
        map.right_boundary.color.r = 1.0f; map.right_boundary.color.g = 1.0f; map.right_boundary.color.b = 1.0f; map.right_boundary.color.a = 1.0f;

        map.midline.scale.x = 0.2;
        map.left_boundary.scale.x = 0.1;
        map.right_boundary.scale.x = 0.1;

        for (double x = 0.0; x <= L + 1e-6; x += seg)
        {
            // 中心线：正弦 S 形曲线
            double yc = A * std::sin(k * x);
            geometry_msgs::msg::Point pm;
            pm.x = x; pm.y = yc; pm.z = 0.0;
            map.midline.points.push_back(pm);

            // 切线方向 (1, dy/dx)，dy/dx = A*k*cos(k*x)
            double dy = A * k * std::cos(k * x);
            // 单位法向量（指向左侧）：n = (-dy, 1) / sqrt(1+dy^2)
            double inv_norm = 1.0 / std::sqrt(1.0 + dy * dy);
            double nx = -dy * inv_norm;
            double ny = 1.0 * inv_norm;

            // 左边界 = 中心 + W * n
            geometry_msgs::msg::Point pl;
            pl.x = x + W * nx;
            pl.y = yc + W * ny;
            pl.z = 0.0;
            map.left_boundary.points.push_back(pl);

            // 右边界 = 中心 - W * n
            geometry_msgs::msg::Point pr;
            pr.x = x - W * nx;
            pr.y = yc - W * ny;
            pr.z = 0.0;
            map.right_boundary.points.push_back(pr);
        }

        return true;
    }
} // namespace Planning
