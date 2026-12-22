/**
 * @file reference_line_creator.cpp
 * @brief 参考线生成器实现
 */

#include "reference_line_creator.h"

#include "base_msgs/msg/referline_point.hpp" // 参考线点消息

namespace Planning
{
    /**
     * @brief 由全局路径生成参考线
     *
     * 遍历全局路径点，计算每个点的：
     * - rs：累计弧长
     * - rtheta：航向角（内部点用中心差分，端点用前/后向差分）
     * - rkappa：曲率（离散差分 x'y''-y'x'' / (x'^2+y'^2)^(3/2)）
     * - rdkappa：曲率变化率（曲率的中心差分）
     */
    bool ReferencelineCreator::create(const nav_msgs::msg::Path &global_path,
                                      base_msgs::msg::Referline &referline)
    {
        const auto &poses = global_path.poses;
        const size_t n = poses.size();
        if (n < 2)
        {
            return false;
        }

        // 提取笛卡尔坐标
        std::vector<double> xs(n), ys(n);
        for (size_t i = 0; i < n; ++i)
        {
            xs[i] = poses[i].pose.position.x;
            ys[i] = poses[i].pose.position.y;
        }

        // 相邻点间距（用于差分步长），近似取平均段长
        double ds = 0.0;
        for (size_t i = 1; i < n; ++i)
        {
            ds += std::hypot(xs[i] - xs[i - 1], ys[i] - ys[i - 1]);
        }
        ds /= static_cast<double>(n - 1);
        if (ds < 1e-6)
        {
            ds = 1e-6; // 防止除零
        }

        referline.header = global_path.header;
        referline.refer_line.clear();
        referline.refer_line.reserve(n);

        double s_acc = 0.0;  // 累计弧长
        for (size_t i = 0; i < n; ++i)
        {
            if (i > 0)
            {
                s_acc += std::hypot(xs[i] - xs[i - 1], ys[i] - ys[i - 1]);
            }

            // 差分下标（端点退化为前 / 后向差分）
            size_t a = (i == 0) ? 0 : i - 1;
            size_t b = (i == n - 1) ? n - 1 : i + 1;
            double h = ds * static_cast<double>(b - a); // 中心差分步长为 2ds

            double dx = (xs[b] - xs[a]) / h;
            double dy = (ys[b] - ys[a]) / h;

            // 二阶差分
            double ddx = (xs[b] - 2.0 * xs[i] + xs[a]) / (h * h);
            double ddy = (ys[b] - 2.0 * ys[i] + ys[a]) / (h * h);

            double theta = std::atan2(dy, dx);

            // 曲率 kappa = (x'y'' - y'x'') / (x'^2 + y'^2)^(3/2)
            double denom = std::pow(dx * dx + dy * dy, 1.5);
            double kappa = (denom < 1e-9) ? 0.0 : (dx * ddy - dy * ddx) / denom;

            base_msgs::msg::ReferlinePoint pt;
            pt.pose.header = global_path.header;
            pt.pose.pose = poses[i].pose;
            pt.rs = s_acc;
            pt.rtheta = theta;
            pt.rkappa = kappa;
            pt.rdkappa = 0.0; // 曲率变化率在曲率差分阶段补算

            referline.refer_line.push_back(pt);
        }

        // 补算曲率变化率（中心差分）
        for (size_t i = 0; i < n; ++i)
        {
            size_t a = (i == 0) ? 0 : i - 1;
            size_t b = (i == n - 1) ? n - 1 : i + 1;
            double ds_ab = referline.refer_line[b].rs - referline.refer_line[a].rs;
            if (ds_ab > 1e-6)
            {
                referline.refer_line[i].rdkappa =
                    (referline.refer_line[b].rkappa - referline.refer_line[a].rkappa) / ds_ab;
            }
        }

        RCLCPP_INFO(rclcpp::get_logger("reference_line"),
                    "reference_line_creator created %zu points", n);
        return true;
    }
} // namespace Planning
