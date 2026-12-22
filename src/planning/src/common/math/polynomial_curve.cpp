/**
 * @file polynomial_curve.cpp
 * @brief 多项式曲线实现
 *
 * 实现 PolynomialCurve 的求值、求导与五次多项式系数求解。
 */

#include "polynomial_curve.h"

namespace Planning
{
    // 用系数向量构造多项式
    PolynomialCurve::PolynomialCurve(const std::vector<double> &coeff)
        : coeff_(coeff)
    {
    }

    // 设置多项式系数
    void PolynomialCurve::set_coeff(const std::vector<double> &coeff)
    {
        coeff_ = coeff;
    }

    // 获取多项式次数
    int PolynomialCurve::degree() const
    {
        return coeff_.empty() ? 0 : static_cast<int>(coeff_.size()) - 1;
    }

    // 求值：f(x) = sum(ai * x^i)
    double PolynomialCurve::evaluate(double x) const
    {
        double result = 0.0;
        double x_pow = 1.0; // 维护 x^i
        for (double c : coeff_)
        {
            result += c * x_pow;
            x_pow *= x;
        }
        return result;
    }

    // 求 n 阶导数：f^(n)(x) = sum_{i>=n} ai * (i!/(i-n)!) * x^(i-n)
    double PolynomialCurve::evaluate_derivative(double x, int order) const
    {
        if (order <= 0)
        {
            return evaluate(x); // 0 阶导数即函数值本身
        }
        if (order > degree())
        {
            return 0.0; // 阶数超过次数时导数为 0
        }

        double result = 0.0;
        for (int i = order; i <= degree(); ++i)
        {
            double factor = coeff_[i];
            // 计算 i*(i-1)*...*(i-order+1)
            for (int j = 0; j < order; ++j)
            {
                factor *= (i - j);
            }
            result += factor * std::pow(x, i - order);
        }
        return result;
    }

    // 五次多项式系数求解（见头文件说明）
    std::vector<double> PolynomialCurve::fit_quintic(double x0, double v0, double a0,
                                                     double xT, double vT, double aT,
                                                     double T)
    {
        // 防止除零（区间长度须大于 0）
        if (T <= 1e-6)
        {
            T = 1e-6;
        }

        double T2 = T * T;
        double T3 = T2 * T;
        double T4 = T3 * T;
        double T5 = T4 * T;
        double dx = xT - x0; // 位移

        std::vector<double> c(6, 0.0);
        c[0] = x0;
        c[1] = v0;
        c[2] = a0 / 2.0;
        c[3] = (20.0 * dx - (8.0 * vT + 12.0 * v0) * T - (3.0 * a0 - aT) * T2) / (2.0 * T3);
        c[4] = (-30.0 * dx + (14.0 * vT + 16.0 * v0) * T + (3.0 * a0 - 2.0 * aT) * T2) / (2.0 * T4);
        c[5] = (12.0 * dx - 6.0 * (vT + v0) * T - (a0 - aT) * T2) / (2.0 * T5);
        return c;
    }
} // namespace Planning
