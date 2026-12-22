/**
 * @file local_speeds_planner.cpp
 * @brief 速度规划器实现
 */

#include "local_speeds_planner.h"

#include "base_msgs/msg/local_speeds_point.hpp" // 速度点消息
#include <cmath>                               // C++ 数学库
#include <algorithm>                           // 标准算法库（min/max）

namespace Planning
{
    /**
     * @brief 构造函数：读取速度规划参数与道路限速
     */
    LocalSpeedsPlanner::LocalSpeedsPlanner() // 速度规划器
    {
        ConfigReader reader;
        reader.read_local_speeds_config();
        speeds_config_ = reader.local_speeds();
        speed_limit_ = reader.pnc_map().speed_limit_;

        RCLCPP_INFO(rclcpp::get_logger("local_speed"), "local_speeds_planner created");
    }

    /**
     * @brief 规划速度曲线
     *
     * 使用五次多项式 s(t)（起点 s=0, v=v0, a=0 → 终点 s=S, v=vT, a=0）。
     * - 前方有障碍：在障碍物前安全距离处停车（vT=0, S=障碍s-安全距离）；
     * - 无障碍：巡航至限速（vT=限速, S=路径总长）。
     */
    bool LocalSpeedsPlanner::plan(const MainCar &main_car,
                                  const DecisionCenter &decision,
                                  const base_msgs::msg::LocalPath &path,
                                  base_msgs::msg::LocalSpeeds &speeds)
    {
        if (path.local_path.empty())
        {
            return false;
        }

        const int speed_size = std::max(2, speeds_config_.speed_size_);
        const double v0 = std::max(0.0, main_car.speed()); // 起点速度
        const double total_len = path.local_path.back().s; // 路径总弧长

        double S = total_len;      // 速度规划的纵向范围
        double vT = speed_limit_;  // 终点速度（默认巡航到限速）

        // 前方有障碍物：规划在障碍物前安全距离处停车
        if (decision.obstacle_ahead())
        {
            double stop_s = decision.obstacle_s() - decision.safe_dis_s();
            if (stop_s < 1.0)
            {
                stop_s = 1.0; // 至少保留 1m 停车余量
            }
            S = std::min(S, stop_s);
            vT = 0.0;
        }

        // 终点速度不超过限速，且不小于 0
        vT = std::max(0.0, std::min(vT, speed_limit_));

        // 估计总时长：梯形 / 平均速度估计 T = 2S/(v0+vT)
        double T = 0.0;
        if (v0 + vT > 1e-6)
        {
            T = 2.0 * S / (v0 + vT);
        }
        else
        {
            T = 1.0; // 全程停车，取 1s 占位
        }

        // 拟合五次多项式 s(t)
        PolynomialCurve lon_curve;
        lon_curve.set_coeff(
            PolynomialCurve::fit_quintic(0.0, v0, 0.0, S, vT, 0.0, T));

        speeds.header = path.header;
        speeds.local_speeds.clear();
        speeds.local_speeds.reserve(speed_size);

        double t_step = T / static_cast<double>(speed_size - 1);
        for (int i = 0; i < speed_size; ++i)
        {
            double t = t_step * i;
            double s = lon_curve.evaluate(t);
            double v = lon_curve.evaluate_derivative(t, 1);
            double a = lon_curve.evaluate_derivative(t, 2);
            double j = lon_curve.evaluate_derivative(t, 3);

            base_msgs::msg::LocalSpeedsPoint pt;
            pt.t = t;
            pt.s_2path = s;
            pt.ds_dt_2path = v;
            pt.dds_dt_2path = a;
            pt.speed = v;
            pt.acceleration = a;
            pt.dacceleration = j;

            speeds.local_speeds.push_back(pt);
        }

        // 轻量平滑后输出
        smoother_.smooth(speeds);

        RCLCPP_INFO(rclcpp::get_logger("local_speed"),
                    "local_speeds_planner planned %d points (v0=%.2f -> vT=%.2f, S=%.2f)",
                    speed_size, v0, vT, S);
        return true;
    }
} // namespace Planning
