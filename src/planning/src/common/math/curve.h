/**
 * @file curve.h
 * @brief 曲线基类头文件
 *
 * 定义所有曲线的抽象基类 Curve，为多项式曲线、样条曲线等
 * 具体曲线类型提供统一的求值 / 求导接口。
 */

#ifndef CURVE_H_
#define CURVE_H_

#include <cmath>   // C++ 数学库（std::pow 等）

namespace Planning
{
    /**
     * @class Curve
     * @brief 曲线基类（抽象）
     *
     * 作为所有曲线（多项式曲线、样条曲线等）的统一基类，
     * 定义曲线求值与各阶导数求取的纯虚接口，派生类须实现。
     */
    class Curve // 曲线
    {
    public:
        Curve() = default;
        virtual ~Curve() = default;

        /**
         * @brief 求曲线在某点处的值
         * @param x 自变量
         * @return 函数值 f(x)
         */
        virtual double evaluate(double x) const = 0;

        /**
         * @brief 求曲线在某点处的 n 阶导数值
         * @param x     自变量
         * @param order 导数阶数（0 表示函数值本身）
         * @return n 阶导数值
         */
        virtual double evaluate_derivative(double x, int order) const = 0;
    };
} // namespace Planning
#endif // CURVE_H_
