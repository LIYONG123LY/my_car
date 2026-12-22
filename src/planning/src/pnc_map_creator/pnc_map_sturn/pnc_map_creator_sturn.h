/**
 * @file pnc_map_creator_sturn.h
 * @brief S 弯道地图创建器头文件
 *
 * 定义 S 弯道地图创建器 PNCMapCreatorSTurn，用于生成 S 形道路的 PNC 地图。
 */

#ifndef PNC_MAP_CREATOR_STURN_H_
#define PNC_MAP_CREATOR_STURN_H_

#include "pnc_map_creator_base.h" // PNC 地图创建器基类

namespace Planning
{
    /**
     * @class PNCMapCreatorSTurn
     * @brief S 弯道地图创建器
     *
     * 使用正弦曲线 y = A*sin(2*pi*x/L) 生成 S 形中心线，
     * 并沿中心线法向偏移半宽得到左右边界。
     */
    class PNCMapCreatorSTurn : public PNCMapCreatorBase // S弯道地图
    {
    public:
        PNCMapCreatorSTurn() = default;
        ~PNCMapCreatorSTurn() override = default;

        bool create(const PNCMapStruct &config,
                    base_msgs::msg::PNCMap &map) override;
    };
} // namespace Planning
#endif // PNC_MAP_CREATOR_STURN_H_
