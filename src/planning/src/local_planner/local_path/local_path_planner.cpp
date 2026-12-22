/**
 * @file local_path_planner.cpp
 * @brief 局部路径规划器实现
 */

#include "local_path_planner.h"

#include "base_msgs/msg/local_path_point.hpp" // 局部路径点消息
#include <cmath>                             // C++ 数学库
#include <algorithm>                         // 标准算法库（min/max）

namespace Planning
{
    /**
     * @brief 构造函数：读取局部路径配置
     */
    LocalPathPlanner::LocalPathPlanner() // 局部路径规划器
    {
        ConfigReader reader;
        reader.read_local_path_config();
        local_path_config_ = reader.local_path();

        RCLCPP_INFO(rclcpp::get_logger("local_path"), "local_path_planner created");
    }

    /**
     * @brief 规划局部路径
     *
     * 流程：
     * 1. 根据决策结果确定目标横向偏移 l1（有前方障碍则换道，否则保持在车道内）；
     * 2. 拟合 l(s) 五次多项式（起点 l0=0, dl0=0, ddl0=0 → 终点 l1, 0, 0）；
     * 3. 沿弧长 s 采样，将 (s, l) 映射回笛卡尔坐标，填充路径点。
     */
    bool LocalPathPlanner::plan(const MainCar &main_car,
                                const base_msgs::msg::Referline &referline,
                                const DecisionCenter &decision,
                                base_msgs::msg::LocalPath &path)
    {
        // 当前实现从参考线起点（即主车初始位置）开始规划，
        // 主车位姿已在规划总流程中与参考线起点对齐，此处暂不额外使用。
        (void)main_car;

        if (referline.refer_line.size() < 2)
        {
            return false;
        }

        const int path_size = std::max(2, local_path_config_.path_size_);
        const double total_len = referline.refer_line.back().rs;

        // 规划横向目标：若前方有障碍物则向左侧换道，否则保持在车道内
        double l1 = 0.0;
        if (decision.obstacle_ahead())
        {
            // 换道偏移量取约一个车道宽，方向取障碍物 l 的反向（避开障碍物）
            double offset = 4.0; // 默认换道横向偏移（约一个车道宽）
            l1 = (decision.obstacle_l() >= 0.0) ? -offset : offset;
        }

        // 局部路径纵向范围：取参考线总长与 80m 的较小值
        const double horizon = std::min(total_len, 80.0);

        // 拟合五次多项式 l(s)：起点(0,0,0)，终点(l1,0,0)
        PolynomialCurve lat_curve;
        lat_curve.set_coeff(
            PolynomialCurve::fit_quintic(0.0, 0.0, 0.0, l1, 0.0, 0.0, horizon));

        path.header = referline.header;
        path.local_path.clear();
        path.local_path.reserve(path_size);

        double s_step = horizon / static_cast<double>(path_size - 1);
        size_t ref_idx = 0; // 参考线查找游标（参考点按弧长递增）

        for (int i = 0; i < path_size; ++i)
        {
            double s = s_step * i;
            double l = lat_curve.evaluate(s);
            double dl_ds = lat_curve.evaluate_derivative(s, 1);
            double ddl_ds = lat_curve.evaluate_derivative(s, 2);

            // 在参考线上找到弧长最接近 s 的点（利用递增性质推进游标）
            while (ref_idx + 1 < referline.refer_line.size() &&
                   referline.refer_line[ref_idx + 1].rs < s)
            {
                ++ref_idx;
            }
            const auto &rp = referline.refer_line[ref_idx];

            // Frenet → 笛卡尔（l 向左为正）
            double x = rp.pose.pose.position.x - l * std::sin(rp.rtheta);
            double y = rp.pose.pose.position.y + l * std::cos(rp.rtheta);

            // 航向角与曲率（考虑横向偏移的贡献）
            double theta = rp.rtheta + std::atan(dl_ds);
            double kappa = rp.rkappa + ddl_ds / std::pow(1.0 + dl_ds * dl_ds, 1.5);

            base_msgs::msg::LocalPathPoint pt;
            pt.pose.header = path.header;
            pt.pose.pose.position.x = x;
            pt.pose.pose.position.y = y;
            pt.pose.pose.position.z = 0.0;
            pt.pose.pose.orientation.z = std::sin(theta / 2.0);
            pt.pose.pose.orientation.w = std::cos(theta / 2.0);

            pt.s = s;
            pt.l = l;
            pt.dl_ds = dl_ds;
            pt.ddl_ds = ddl_ds;
            pt.theta = theta;
            pt.kappa = kappa;
            pt.dkappa = 0.0;
            pt.rs = rp.rs;
            pt.rtheta = rp.rtheta;
            pt.rkappa = rp.rkappa;
            pt.rdkappa = rp.rdkappa;
            // 速度相关字段由速度规划阶段填充

            path.local_path.push_back(pt);
        }

        // 轻量平滑后输出
        smoother_.smooth(path);

        RCLCPP_INFO(rclcpp::get_logger("local_path"),
                    "local_path_planner planned %d points (l1=%.2f)", path_size, l1);
        return true;
    }
} // namespace Planning
