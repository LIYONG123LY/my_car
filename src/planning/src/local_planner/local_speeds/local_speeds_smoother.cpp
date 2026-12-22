/**
 * @file local_speeds_smoother.cpp
 * @brief 速度平滑器实现
 */

#include "local_speeds_smoother.h"

#include <vector>     // 标准向量容器
#include <algorithm>  // 标准算法库（min/max）

namespace Planning
{
    /**
     * @brief 构造函数
     */
    LocalSpeedsSmoother::LocalSpeedsSmoother() // 速度平滑器
    {
        RCLCPP_INFO(rclcpp::get_logger("local_speed"), "local_speeds_smoother created");
    }

    /**
     * @brief 平滑速度曲线
     *
     * 对速度点的 speed 与 acceleration 做滑动平均，平滑速度曲线。
     */
    bool LocalSpeedsSmoother::smooth(base_msgs::msg::LocalSpeeds &speeds)
    {
        const int n = static_cast<int>(speeds.local_speeds.size());
        if (n < 3)
        {
            return true;
        }

        // 备份原始速度与加速度
        std::vector<double> vs(n), as(n);
        for (int i = 0; i < n; ++i)
        {
            vs[i] = speeds.local_speeds[i].speed;
            as[i] = speeds.local_speeds[i].acceleration;
        }

        for (int i = 0; i < n; ++i)
        {
            int lo = std::max(0, i - window_);
            int hi = std::min(n - 1, i + window_);
            double sv = 0.0, sa = 0.0;
            for (int j = lo; j <= hi; ++j)
            {
                sv += vs[j];
                sa += as[j];
            }
            int cnt = hi - lo + 1;
            double v_avg = sv / cnt;
            double a_avg = sa / cnt;
            speeds.local_speeds[i].speed = v_avg;
            speeds.local_speeds[i].ds_dt_2path = v_avg;
            speeds.local_speeds[i].acceleration = a_avg;
            speeds.local_speeds[i].dds_dt_2path = a_avg;
        }

        return true;
    }
} // namespace Planning
