/**
 * @file local_speeds_planner.h
 * @brief 速度规划器头文件
 *
 * 定义速度规划器 LocalSpeedsPlanner，基于五次多项式沿局部路径
 * 规划速度曲线（速度 / 加速度 / 加加速度随弧长的变化）。
 */

#ifndef LOCAL_SPEED_PLANNER_H_
#define LOCAL_SPEED_PLANNER_H_

#include "rclcpp/rclcpp.hpp"            // ROS 2 C++ 客户端库
#include "config_reader.h"              // 配置文件读取器
#include "polynomial_curve.h"           // 多项式曲线
#include "decision_center.h"            // 决策中心
#include "main_car_info.h"              // 主车信息
#include "local_speeds_smoother.h"      // 速度平滑器
#include "base_msgs/msg/local_path.hpp" // 局部路径消息
#include "base_msgs/msg/local_speeds.hpp"// 速度规划消息

namespace Planning
{
    /**
     * @class LocalSpeedsPlanner
     * @brief 速度规划器
     *
     * 根据限速与前方障碍物情况，规划 s(t) 五次多项式速度曲线：
     * - 无障碍：巡航至限速；
     * - 有障碍：在障碍物前安全距离处平稳停车。
     */
    class LocalSpeedsPlanner // 速度规划器
    {
    public:
        LocalSpeedsPlanner();

        /**
         * @brief 规划速度曲线
         * @param main_car  [in]  主车
         * @param decision  [in]  决策结果
         * @param path      [in]  局部路径
         * @param speeds    [out] 速度规划结果
         * @return true 成功；false 失败
         */
        bool plan(const MainCar &main_car,
                  const DecisionCenter &decision,
                  const base_msgs::msg::LocalPath &path,
                  base_msgs::msg::LocalSpeeds &speeds);

    private:
        LocalSpeedsStruct speeds_config_;   // 速度规划参数
        double speed_limit_ = 1.0;          // 道路限速
        LocalSpeedsSmoother smoother_;      // 速度平滑器
    };
} // namespace Planning
#endif // LOCAL_SPEED_PLANNER_H_
