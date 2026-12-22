/**
 * @file local_path_planner.h
 * @brief 局部路径规划器头文件
 *
 * 定义局部路径规划器 LocalPathPlanner，基于 Frenet 坐标系下的五次多项式
 * 生成主车附近平滑的局部路径。
 */

#ifndef LOCAL_PATH_PLANNER_H_
#define LOCAL_PATH_PLANNER_H_

#include "rclcpp/rclcpp.hpp"           // ROS 2 C++ 客户端库
#include "config_reader.h"             // 配置文件读取器
#include "curve.h"                     // 曲线基类
#include "polynomial_curve.h"          // 多项式曲线
#include "main_car_info.h"             // 主车信息
#include "decision_center.h"           // 决策中心
#include "local_path_smoother.h"       // 局部路径平滑器
#include "base_msgs/msg/referline.hpp" // 参考线消息
#include "base_msgs/msg/local_path.hpp"// 局部路径消息

namespace Planning
{
    /**
     * @class LocalPathPlanner
     * @brief 局部路径规划器
     *
     * 在 Frenet 坐标系下，以横向偏移 l 关于弧长 s 的五次多项式
     * 拟合局部路径，再映射回笛卡尔坐标系输出局部路径。
     */
    class LocalPathPlanner // 局部路径规划器
    {
    public:
        LocalPathPlanner();

        /**
         * @brief 规划局部路径
         * @param main_car  [in]  主车
         * @param referline [in]  参考线
         * @param decision  [in]  决策结果
         * @param path      [out] 局部路径
         * @return true 成功；false 失败
         */
        bool plan(const MainCar &main_car,
                  const base_msgs::msg::Referline &referline,
                  const DecisionCenter &decision,
                  base_msgs::msg::LocalPath &path);

    private:
        LocalPathStruct local_path_config_; // 局部路径参数（曲线类型 / 点数）
        LocalPathSmoother smoother_;        // 局部路径平滑器
    };
} // namespace Planning
#endif // LOCAL_PATH_PLANNER_H_
