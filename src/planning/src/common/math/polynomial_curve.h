/**
 * @file polynomial_curve.h
 * @brief 多项式曲线头文件
 *
 * 定义多项式曲线类 PolynomialCurve，继承自 Curve。
 * 用于局部路径规划（l(s) 横向多项式）与速度规划（s(t) 纵向多项式）的
 * 拟合、求值与求导，并支持五次多项式边界条件求解。
 */

#ifndef POLYNOMIAL_CURVE_H_
#define POLYNOMIAL_CURVE_H_

#include "curve.h"      // 曲线基类
#include <vector>       // 标准向量容器
#include <cmath>        // C++ 数学库

namespace Planning
{
    /**
     * @class PolynomialCurve
     * @brief 多项式曲线
     *
     * 以系数向量 coeff_ = [a0, a1, ..., an] 表示多项式：
     *     f(x) = a0 + a1*x + a2*x^2 + ... + an*x^n
     * 提供求值、任意阶求导，以及根据边界条件求解五次多项式系数的静态方法。
     */
    class PolynomialCurve : public Curve
    {
    public:
        PolynomialCurve() = default;                                  // 默认构造函数（零次多项式）
        explicit PolynomialCurve(const std::vector<double> &coeff);   // 用系数构造
        ~PolynomialCurve() override = default;

        /**
         * @brief 设置多项式系数
         * @param coeff 系数向量（从常数项到最高次项）
         */
        void set_coeff(const std::vector<double> &coeff);

        /**
         * @brief 获取多项式系数（只读）
         */
        const std::vector<double> &coeff() const { return coeff_; }

        /**
         * @brief 获取多项式次数
         * @return 最高次幂（系数向量长度减 1，空向量返回 0）
         */
        int degree() const;

        double evaluate(double x) const override;                       // 求值
        double evaluate_derivative(double x, int order) const override; // 求 n 阶导数

        /**
         * @brief 五次多项式系数求解
         *
         * 根据起点 / 终点处的位置、速度、加速度边界条件，
         * 求解五次多项式 f(t) 的 6 个系数：
         *     f(0)=x0, f'(0)=v0, f''(0)=a0
         *     f(T)=xT, f'(T)=vT, f''(T)=aT
         *
         * @param x0 起点位置
         * @param v0 起点速度（一阶导）
         * @param a0 起点加速度（二阶导）
         * @param xT 终点位置
         * @param vT 终点速度
         * @param aT 终点加速度
         * @param T  时间 / 弧长区间长度（须大于 0）
         * @return 6 个系数 [a0, a1, a2, a3, a4, a5]
         */
        static std::vector<double> fit_quintic(double x0, double v0, double a0,
                                               double xT, double vT, double aT,
                                               double T);

    private:
        std::vector<double> coeff_; // 多项式系数（从常数项到最高次项）
    };
} // namespace Planning
#endif // POLYNOMIAL_CURVE_H_
