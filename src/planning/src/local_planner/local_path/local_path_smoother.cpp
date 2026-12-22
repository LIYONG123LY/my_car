/**
 * @file local_path_smoother.cpp
 * @brief 局部路径平滑器实现
 */

#include "local_path_smoother.h"

#include <vector>     // 标准向量容器
#include <algorithm>  // 标准算法库（min/max）

namespace Planning
{
    /**
     * @brief 构造函数
     */
    LocalPathSmoother::LocalPathSmoother() // 局部路径平滑器
    {
        RCLCPP_INFO(rclcpp::get_logger("local_path"), "local_path_smoother created");
    }

    /**
     * @brief 平滑局部路径
     *
     * 对路径点的笛卡尔 x、y 坐标做滑动平均（窗口 window_），
     * 消除可能存在的离散化毛刺，其余属性保持不变。
     */
    bool LocalPathSmoother::smooth(base_msgs::msg::LocalPath &path)
    {
        const int n = static_cast<int>(path.local_path.size());
        if (n < 3)
        {
            return true; // 点数太少无需平滑
        }

        // 先备份原始坐标
        std::vector<double> xs(n), ys(n);
        for (int i = 0; i < n; ++i)
        {
            xs[i] = path.local_path[i].pose.pose.position.x;
            ys[i] = path.local_path[i].pose.pose.position.y;
        }

        // 滑动平均
        for (int i = 0; i < n; ++i)
        {
            int lo = std::max(0, i - window_);
            int hi = std::min(n - 1, i + window_);
            double sx = 0.0, sy = 0.0;
            for (int j = lo; j <= hi; ++j)
            {
                sx += xs[j];
                sy += ys[j];
            }
            int cnt = hi - lo + 1;
            path.local_path[i].pose.pose.position.x = sx / cnt;
            path.local_path[i].pose.pose.position.y = sy / cnt;
        }

        return true;
    }
} // namespace Planning
