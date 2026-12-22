/**
 * @file global_planner_normal.h
 * @brief 普通全局路径规划器头文件
 *
 * 定义普通全局路径规划器 GlobalPlannerNormal，直接以地图中心线
 * 作为全局路径（最简单的全局规划策略）。
 */

#ifndef GLOBAL_PLANNER_NORMAL_H_
#define GLOBAL_PLANNER_NORMAL_H_

#include "global_planner_base.h" // 全局路径规划器基类

namespace Planning
{
    /**
     * @class GlobalPlannerNormal
     * @brief 普通全局路径规划器
     *
     * 将 PNC 地图的中心线（midline）离散点直接转换为全局路径。
     * 后续可扩展 A* 等更复杂的全局规划算法。
     */
    class GlobalPlannerNormal : public GlobalPlannerBase // 普通全局路径规划器
    {
    public:
        GlobalPlannerNormal() = default;
        ~GlobalPlannerNormal() override = default;

        bool plan(const base_msgs::msg::PNCMap &map,
                  nav_msgs::msg::Path &path) override;
    };
} // namespace Planning
#endif // GLOBAL_PLANNER_NORMAL_H_
