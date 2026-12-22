/**
 * @file pnc_map_creator_straight.h
 * @brief 直道地图创建器头文件
 *
 * 定义直道地图创建器 PNCMapCreatorStraight，用于生成直线道路的 PNC 地图。
 */

#ifndef PNC_MAP_CREATOR_STRAIGHT_H_
#define PNC_MAP_CREATOR_STRAIGHT_H_

#include "pnc_map_creator_base.h" // PNC 地图创建器基类

namespace Planning
{
    /**
     * @class PNCMapCreatorStraight
     * @brief 直道地图创建器
     *
     * 生成沿 x 轴延伸的直线道路：中心线 y=0，左右边界为 y=±half_width。
     */
    class PNCMapCreatorStraight : public PNCMapCreatorBase // 直道地图
    {
    public:
        PNCMapCreatorStraight() = default;
        ~PNCMapCreatorStraight() override = default;

        bool create(const PNCMapStruct &config,
                    base_msgs::msg::PNCMap &map) override;
    };
} // namespace Planning
#endif // PNC_MAP_CREATOR_STRAIGHT_H_
