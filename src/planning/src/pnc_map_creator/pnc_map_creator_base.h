/**
 * @file pnc_map_creator_base.h
 * @brief PNC 地图创建器基类头文件
 *
 * 定义 PNC 地图创建器的抽象基类 PNCMapCreatorBase，
 * 为直道、弯道、S 弯等具体地图类型提供统一的地图生成接口。
 */

#ifndef PNC_MAP_CREATOR_BASE_H_
#define PNC_MAP_CREATOR_BASE_H_

#include "rclcpp/rclcpp.hpp"       // ROS 2 C++ 客户端库
#include "config_reader.h"         // 配置文件读取器（提供地图参数）
#include "base_msgs/msg/pnc_map.hpp" // PNC 地图消息

namespace Planning
{
    /**
     * @class PNCMapCreatorBase
     * @brief PNC 地图创建器基类（抽象）
     *
     * 定义地图生成的统一接口 create()，派生类根据具体道路类型
     * （直道 / 弯道 / S 弯）生成地图的中心线与左右边界。
     */
    class PNCMapCreatorBase // pnc_map创建器基类
    {
    public:
        virtual ~PNCMapCreatorBase() = default;

        /**
         * @brief 生成 PNC 地图
         * @param config [in]  地图配置参数（类型 / 长度 / 半宽 / 分段长度等）
         * @param map    [out] 生成的地图消息（含左右边界与中线 Marker）
         * @return true 成功；false 失败
         */
        virtual bool create(const PNCMapStruct &config,
                            base_msgs::msg::PNCMap &map) = 0;
    };
} // namespace Planning
#endif // PNC_MAP_CREATOR_BASE_H_
