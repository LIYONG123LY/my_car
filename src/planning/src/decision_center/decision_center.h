/**
 * @file decision_center.h
 * @brief 决策中心头文件
 *
 * 定义决策中心类 DecisionCenter，负责障碍物检测、Frenet 投影与
 * 安全距离判断，为局部路径 / 速度规划提供决策依据。
 */

#ifndef DECISION_CENTER_H_
#define DECISION_CENTER_H_

#include "rclcpp/rclcpp.hpp"            // ROS 2 C++ 客户端库
#include "config_reader.h"              // 配置文件读取器（提供决策参数）
#include "main_car_info.h"              // 主车信息
#include "obs_car_info.h"               // 障碍车信息
#include "base_msgs/msg/referline.hpp"  // 参考线消息
#include "base_msgs/msg/obs_info.hpp"   // 障碍物信息消息
#include <vector>                       // 标准向量容器

namespace Planning
{
    /**
     * @class DecisionCenter
     * @brief 决策中心
     *
     * 将障碍车投影到参考线（Frenet 坐标），得到其 s/l 信息，
     * 并判断主车前方车道内是否存在障碍物，输出决策结果供规划使用。
     */
    class DecisionCenter // 决策中心
    {
    public:
        DecisionCenter();

        /**
         * @brief 执行决策：投影障碍物并生成障碍物信息
         * @param main_car   [in]  主车
         * @param obs_cars   [in]  障碍车集合
         * @param referline  [in]  参考线
         * @param obs_infos  [out] 障碍物信息（含 Frenet 投影结果）
         * @return true 成功；false 失败
         */
        bool process(const MainCar &main_car,
                     const std::vector<ObsCar> &obs_cars,
                     const base_msgs::msg::Referline &referline,
                     std::vector<base_msgs::msg::ObsInfo> &obs_infos);

        /**
         * @brief 前方车道内是否存在障碍物
         */
        bool obstacle_ahead() const { return obstacle_ahead_; }

        /**
         * @brief 前方最近障碍物的纵向弧长 s
         */
        double obstacle_s() const { return obstacle_s_; }

        /**
         * @brief 前方最近障碍物的横向偏移 l
         */
        double obstacle_l() const { return obstacle_l_; }

        /**
         * @brief 纵向安全距离（Frenet s 方向）
         */
        double safe_dis_s() const { return decision_.safe_dis_s_; }

    private:
        DecisionStruct decision_;      // 决策参数（安全距离等）
        bool obstacle_ahead_ = false;  // 前方是否有障碍物
        double obstacle_s_ = 1e9;      // 前方最近障碍物的 s
        double obstacle_l_ = 0.0;      // 前方最近障碍物的 l
    };
} // namespace Planning
#endif // DECISION_CENTER_H_
