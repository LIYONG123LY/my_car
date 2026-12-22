/**
 * @file pnc_map_creator_straight.cpp
 * @brief 直道地图创建器实现
 */

#include "pnc_map_creator_straight.h"

#include "geometry_msgs/msg/point.hpp"                 // 几何点消息
#include "visualization_msgs/msg/marker.hpp"           // 可视化 Marker 消息

namespace Planning
{
    /**
     * @brief 生成直道 PNC 地图
     *
     * 道路沿 x 轴从 0 延伸到 road_length：
     * - 中心线：y = 0
     * - 左边界：y = +road_half_width
     * - 右边界：y = -road_half_width
     *
     * 以 segment_len 为步长离散采样，生成三条 LINE_STRIP Marker。
     */
    bool PNCMapCreatorStraight::create(const PNCMapStruct &config,
                                       base_msgs::msg::PNCMap &map)
    {
        map.header.frame_id = config.frame_;              // 地图坐标系
        map.road_length = config.road_length_;            // 道路长度
        map.road_half_width = config.road_half_width_;    // 车道半宽

        const double seg = config.segment_len_;           // 分段步长
        const double L = config.road_length_;             // 道路长度
        const double W = config.road_half_width_;         // 半宽

        // 初始化三条 Marker（线状）
        map.midline.type = visualization_msgs::msg::Marker::LINE_STRIP;
        map.left_boundary.type = visualization_msgs::msg::Marker::LINE_STRIP;
        map.right_boundary.type = visualization_msgs::msg::Marker::LINE_STRIP;

        map.midline.ns = "pnc_map";
        map.left_boundary.ns = "pnc_map";
        map.right_boundary.ns = "pnc_map";

        // 颜色：中线绿色，边界白色
        map.midline.color.r = 0.0f;  map.midline.color.g = 1.0f;  map.midline.color.b = 0.0f;  map.midline.color.a = 1.0f;
        map.left_boundary.color.r = 1.0f; map.left_boundary.color.g = 1.0f; map.left_boundary.color.b = 1.0f; map.left_boundary.color.a = 1.0f;
        map.right_boundary.color.r = 1.0f; map.right_boundary.color.g = 1.0f; map.right_boundary.color.b = 1.0f; map.right_boundary.color.a = 1.0f;

        // 线宽（scale.x）
        map.midline.scale.x = 0.2;
        map.left_boundary.scale.x = 0.1;
        map.right_boundary.scale.x = 0.1;

        // 沿道路长度离散采样
        for (double x = 0.0; x <= L + 1e-6; x += seg)
        {
            // 中线点
            geometry_msgs::msg::Point pm;
            pm.x = x; pm.y = 0.0; pm.z = 0.0;
            map.midline.points.push_back(pm);

            // 左边界点
            geometry_msgs::msg::Point pl;
            pl.x = x; pl.y = W; pl.z = 0.0;
            map.left_boundary.points.push_back(pl);

            // 右边界点
            geometry_msgs::msg::Point pr;
            pr.x = x; pr.y = -W; pr.z = 0.0;
            map.right_boundary.points.push_back(pr);
        }

        return true;
    }
} // namespace Planning
