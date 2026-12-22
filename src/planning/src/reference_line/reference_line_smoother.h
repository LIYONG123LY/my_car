/**
 * @file reference_line_smoother.h
 * @brief 参考线平滑器头文件
 *
 * 定义参考线平滑器 ReferenceLineSmoother，基于 OsqpEigen 二次规划
 * 对参考线进行平滑优化，使参考线更加平顺、曲率连续。
 */

#ifndef REFERENCE_LINE_SMOOTHER_H_
#define REFERENCE_LINE_SMOOTHER_H_

#include "rclcpp/rclcpp.hpp"                 // ROS 2 C++ 客户端库
#include "config_reader.h"                   // 配置文件读取器
#include "base_msgs/msg/referline.hpp"       // 参考线消息
#include <Eigen/Dense>                       // Eigen 线性代数库
#include <Eigen/Sparse>                      // Eigen 稀疏矩阵
#include <OsqpEigen/OsqpEigen.h>             // OsqpEigen 二次规划求解器
#include <cmath>                             // C++ 数学库
#include <vector>                            // 标准向量容器

namespace Planning
{
    /**
     * @class ReferenceLineSmoother
     * @brief 参考线平滑器
     *
     * 二次规划建模（对每个参考线点的 x、y 坐标）：
     *   min  w_ref * Σ[(x-x_ref)² + (y-y_ref)²]        （贴合原始点）
     *      + w_smooth * Σ[(x_i-2x_{i-1}+x_{i-2})²     （二阶差分平滑）
     *                    + (y_i-2y_{i-1}+y_{i-2})²]
     *   s.t. 首尾点固定（等式约束）
     */
    class ReferenceLineSmoother // 参考线平滑
    {
    public:
        ReferenceLineSmoother();

        /**
         * @brief 平滑参考线
         * @param input  [in]  原始参考线
         * @param output [out] 平滑后的参考线（重算 rs/theta/kappa）
         * @return true 成功；false 失败
         */
        bool smooth(const base_msgs::msg::Referline &input,
                    base_msgs::msg::Referline &output);

    private:
        double w_ref_;     // 贴合权重
        double w_smooth_;  // 平滑权重
    };
} // namespace Planning
#endif // REFERENCE_LINE_SMOOTHER_H_
