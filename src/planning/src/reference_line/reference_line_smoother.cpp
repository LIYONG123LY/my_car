/**
 * @file reference_line_smoother.cpp
 * @brief 参考线平滑器实现
 */

#include "reference_line_smoother.h"

#include "base_msgs/msg/referline_point.hpp" // 参考线点消息

namespace Planning
{
    /**
     * @brief 构造函数：设置平滑权重
     */
    ReferenceLineSmoother::ReferenceLineSmoother() // 参考线平滑
        : w_ref_(10.0), w_smooth_(100.0)
    {
        RCLCPP_INFO(rclcpp::get_logger("reference_line"), "reference_line_smoother created");
    }

    /**
     * @brief 平滑参考线（OsqpEigen 二次规划）
     *
     * 优化变量 z = [x_0..x_{n-1}, y_0..y_{n-1}]（共 2n 个）。
     * 通过稀疏 Hessian 构建二次型，固定首尾点，求解最小化问题。
     */
    bool ReferenceLineSmoother::smooth(const base_msgs::msg::Referline &input,
                                       base_msgs::msg::Referline &output)
    {
        const auto &pts = input.refer_line;
        const int n = static_cast<int>(pts.size());
        if (n < 3)
        {
            output = input; // 点数太少无需平滑
            return true;
        }

        const int nvar = 2 * n; // 变量数：x、y 各 n 个

        // 提取原始坐标
        std::vector<double> xref(n), yref(n);
        for (int i = 0; i < n; ++i)
        {
            xref[i] = pts[i].pose.pose.position.x;
            yref[i] = pts[i].pose.pose.position.y;
        }

        // ---------- 构建稀疏 Hessian（P）与梯度（q） ----------
        std::vector<Eigen::Triplet<double>> triplets;
        Eigen::VectorXd gradient = Eigen::VectorXd::Zero(nvar);

        // 贴合项：w_ref * Σ(x-xref)² + w_ref * Σ(y-yref)²
        for (int i = 0; i < n; ++i)
        {
            triplets.emplace_back(i, i, 2.0 * w_ref_);         // x 对角
            triplets.emplace_back(n + i, n + i, 2.0 * w_ref_); // y 对角
            gradient(i) = -2.0 * w_ref_ * xref[i];
            gradient(n + i) = -2.0 * w_ref_ * yref[i];
        }

        // 平滑项：w_smooth * Σ[(x_i-2x_{i-1}+x_{i-2})² + (y_i-2y_{i-1}+y_{i-2})²]
        // 对二阶差分展开后的系数贡献（x 与 y 各自独立且结构相同）
        auto add_smooth_block = [&](int offset) {
            for (int i = 2; i < n; ++i)
            {
                triplets.emplace_back(offset + i, offset + i, 2.0 * w_smooth_);
                triplets.emplace_back(offset + i - 1, offset + i - 1, 8.0 * w_smooth_);
                triplets.emplace_back(offset + i - 2, offset + i - 2, 2.0 * w_smooth_);
                triplets.emplace_back(offset + i, offset + i - 1, -4.0 * w_smooth_);
                triplets.emplace_back(offset + i - 1, offset + i, -4.0 * w_smooth_);
                triplets.emplace_back(offset + i, offset + i - 2, 2.0 * w_smooth_);
                triplets.emplace_back(offset + i - 2, offset + i, 2.0 * w_smooth_);
                triplets.emplace_back(offset + i - 1, offset + i - 2, -4.0 * w_smooth_);
                triplets.emplace_back(offset + i - 2, offset + i - 1, -4.0 * w_smooth_);
            }
        };
        add_smooth_block(0);     // x 部分（索引 0..n-1）
        add_smooth_block(n);     // y 部分（索引 n..2n-1）

        Eigen::SparseMatrix<double> hessian(nvar, nvar);
        hessian.setFromTriplets(triplets.begin(), triplets.end());

        // ---------- 等式约束：固定首尾点 ----------
        const int nconst = 4; // x0, y0, x_{n-1}, y_{n-1}
        Eigen::SparseMatrix<double> A(nconst, nvar);
        std::vector<Eigen::Triplet<double>> a_triplets;
        // 首点
        a_triplets.emplace_back(0, 0, 1.0);             // x0
        a_triplets.emplace_back(1, n, 1.0);             // y0
        // 尾点
        a_triplets.emplace_back(2, n - 1, 1.0);         // x_{n-1}
        a_triplets.emplace_back(3, n + n - 1, 1.0);     // y_{n-1}
        A.setFromTriplets(a_triplets.begin(), a_triplets.end());

        Eigen::VectorXd lb(nconst), ub(nconst);
        lb << xref[0], yref[0], xref[n - 1], yref[n - 1];
        ub = lb;

        // ---------- 求解 ----------
        OsqpEigen::Solver solver;
        solver.settings()->setVerbosity(false);
        solver.settings()->setWarmStart(true);
        solver.data()->setNumberOfVariables(nvar);
        solver.data()->setNumberOfConstraints(nconst);
        if (!solver.data()->setHessianMatrix(hessian)) return false;
        if (!solver.data()->setGradient(gradient)) return false;
        if (!solver.data()->setLinearConstraintsMatrix(A)) return false;
        if (!solver.data()->setLowerBound(lb)) return false;
        if (!solver.data()->setUpperBound(ub)) return false;

        if (!solver.initSolver()) return false;
        if (solver.solveProblem() != OsqpEigen::ErrorExitFlag::NoError)
        {
            return false;
        }

        Eigen::VectorXd solution = solver.getSolution();

        // ---------- 输出平滑结果并重算属性 ----------
        output.header = input.header;
        output.refer_line.clear();
        output.refer_line.reserve(n);

        // 先填充坐标
        std::vector<double> xs(n), ys(n);
        for (int i = 0; i < n; ++i)
        {
            xs[i] = solution(i);
            ys[i] = solution(n + i);
        }

        double ds = 0.0;
        for (int i = 1; i < n; ++i)
        {
            ds += std::hypot(xs[i] - xs[i - 1], ys[i] - ys[i - 1]);
        }
        ds /= static_cast<double>(n - 1);
        if (ds < 1e-6) ds = 1e-6;

        double s_acc = 0.0;
        for (int i = 0; i < n; ++i)
        {
            if (i > 0) s_acc += std::hypot(xs[i] - xs[i - 1], ys[i] - ys[i - 1]);

            int a = (i == 0) ? 0 : i - 1;
            int b = (i == n - 1) ? n - 1 : i + 1;
            double h = ds * static_cast<double>(b - a);

            double dx = (xs[b] - xs[a]) / h;
            double dy = (ys[b] - ys[a]) / h;
            double ddx = (xs[b] - 2.0 * xs[i] + xs[a]) / (h * h);
            double ddy = (ys[b] - 2.0 * ys[i] + ys[a]) / (h * h);

            double theta = std::atan2(dy, dx);
            double denom = std::pow(dx * dx + dy * dy, 1.5);
            double kappa = (denom < 1e-9) ? 0.0 : (dx * ddy - dy * ddx) / denom;

            base_msgs::msg::ReferlinePoint pt;
            pt.pose.header = output.header;
            pt.pose.pose.position.x = xs[i];
            pt.pose.pose.position.y = ys[i];
            pt.pose.pose.position.z = 0.0;
            pt.pose.pose.orientation.z = std::sin(theta / 2.0);
            pt.pose.pose.orientation.w = std::cos(theta / 2.0);
            pt.rs = s_acc;
            pt.rtheta = theta;
            pt.rkappa = kappa;
            pt.rdkappa = 0.0;
            output.refer_line.push_back(pt);
        }

        RCLCPP_INFO(rclcpp::get_logger("reference_line"),
                    "reference_line_smoother smoothed %d points", n);
        return true;
    }
} // namespace Planning
