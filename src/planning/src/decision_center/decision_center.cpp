/**
 * @file decision_center.cpp
 * @brief 决策中心实现
 */

#include "decision_center.h"

#include <cmath>      // C++ 数学库
#include <algorithm>  // 标准算法库
#include <limits>     // 数值极限

namespace Planning
{
    /**
     * @brief 构造函数：读取决策参数
     */
    DecisionCenter::DecisionCenter()
    {
        ConfigReader reader;
        reader.read_decision_config();
        decision_ = reader.decision();

        RCLCPP_INFO(rclcpp::get_logger("decision_center"),
                    "decision_center created (safe_dis_l=%.2f, safe_dis_s=%.2f)",
                    decision_.safe_dis_l_, decision_.safe_dis_s_);
    }

    /**
     * @brief 执行决策
     *
     * 对每辆障碍车：
     * 1. 在参考线上寻找最近点作为投影点，得到 rs 与横向偏移 l；
     * 2. 填充 ObsInfo（尺寸、s、l、速度等）；
     * 3. 判断是否为前方车道内障碍物（s>0 且 |l| 在安全阈值内）。
     */
    bool DecisionCenter::process(const MainCar &main_car,
                                 const std::vector<ObsCar> &obs_cars,
                                 const base_msgs::msg::Referline &referline,
                                 std::vector<base_msgs::msg::ObsInfo> &obs_infos)
    {
        if (referline.refer_line.empty())
        {
            return false;
        }

        obs_infos.clear();
        obstacle_ahead_ = false;
        obstacle_s_ = 1e9;
        obstacle_l_ = 0.0;

        // 将主车投影到参考线，得到主车纵向弧长 main_s，用于判断“前方”
        double main_s = 0.0;
        {
            size_t best = 0;
            double best_dist = std::numeric_limits<double>::max();
            for (size_t i = 0; i < referline.refer_line.size(); ++i)
            {
                double dx = referline.refer_line[i].pose.pose.position.x - main_car.x();
                double dy = referline.refer_line[i].pose.pose.position.y - main_car.y();
                double d2 = dx * dx + dy * dy;
                if (d2 < best_dist)
                {
                    best_dist = d2;
                    best = i;
                }
            }
            main_s = referline.refer_line[best].rs;
        }

        for (const auto &obs : obs_cars)
        {
            double ox = obs.x();
            double oy = obs.y();

            // 在参考线上寻找最近点
            size_t best = 0;
            double best_dist = std::numeric_limits<double>::max();
            for (size_t i = 0; i < referline.refer_line.size(); ++i)
            {
                double dx = referline.refer_line[i].pose.pose.position.x - ox;
                double dy = referline.refer_line[i].pose.pose.position.y - oy;
                double d2 = dx * dx + dy * dy;
                if (d2 < best_dist)
                {
                    best_dist = d2;
                    best = i;
                }
            }

            const auto &rp = referline.refer_line[best];
            double s = rp.rs;                                  // 投影纵向弧长
            double dist = std::sqrt(best_dist);                // 投影距离

            // 符号判断：切线方向与 (obs - 投影点) 的叉积，正为左侧
            double tx = std::cos(rp.rtheta);
            double ty = std::sin(rp.rtheta);
            double rx = ox - rp.pose.pose.position.x;
            double ry = oy - rp.pose.pose.position.y;
            double cross = tx * ry - ty * rx;
            double l = (cross >= 0.0) ? dist : -dist;

            // 填充障碍物信息
            base_msgs::msg::ObsInfo info;
            info.obs_length = obs.config().length_;
            info.obs_width = obs.config().width_;
            info.s = s;
            info.l = l;
            info.s_2path = s;             // 简化：路径弧长与参考线弧长一致
            info.ds_dt_2path = obs.speed();
            info.t_in = 0.0;              // 静态场景下进入/退出时间置 0
            info.t_out = 0.0;
            obs_infos.push_back(info);

            // 判断是否为前方车道内障碍物：位于主车前方，纵向在安全距离内，
            // 且横向偏移小于（半宽 + 安全距离）
            double rel_s = s - main_s; // 相对主车的纵向距离
            double lateral_threshold = decision_.safe_dis_l_ + obs.config().width_ / 2.0;
            if (rel_s > -1.0 && rel_s < decision_.safe_dis_s_ &&
                std::fabs(l) < lateral_threshold)
            {
                if (rel_s < obstacle_s_)
                {
                    obstacle_s_ = rel_s;
                    obstacle_l_ = l;
                    obstacle_ahead_ = true;
                }
            }
        }

        RCLCPP_INFO(rclcpp::get_logger("decision_center"),
                    "processed %zu obstacles, obstacle_ahead=%s (s=%.2f)",
                    obs_infos.size(), obstacle_ahead_ ? "true" : "false",
                    obstacle_ahead_ ? obstacle_s_ : -1.0);
        return true;
    }
} // namespace Planning
