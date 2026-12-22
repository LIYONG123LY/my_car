/**
 * @file vehicle_info_base.h
 * @brief 车辆信息基类头文件
 *
 * 定义车辆基类 VehicleBase，封装车辆的尺寸参数、位姿与速度状态，
 * 并提供基于自行车模型的运动学更新接口，供主车与障碍车继承使用。
 */

#ifndef VEHICLE_BASE_H_
#define VEHICLE_BASE_H_

#include "config_reader.h" // 配置文件读取器（提供车辆参数结构体）
#include "curve.h"         // 曲线基类

namespace Planning
{
    /**
     * @class VehicleBase
     * @brief 车辆基类
     *
     * 存储车辆的配置参数与运动状态（x, y, 航向角, 速度），
     * 并基于简化的自行车运动学模型进行位姿更新。
     * 主车 MainCar 与障碍车 ObsCar 均继承自本类。
     */
    class VehicleBase // 车辆基类
    {
    public:
        VehicleBase() = default;
        virtual ~VehicleBase() = default;

        // ---------------- 配置 ----------------
        /** @brief 设置车辆配置参数 */
        void set_config(const VehicleStruct &config) { config_ = config; }
        /** @brief 获取车辆配置参数（只读） */
        const VehicleStruct &config() const { return config_; }

        // ---------------- 位姿 ----------------
        /** @brief 设置车辆位姿（x, y, 航向角） */
        void set_pose(double x, double y, double theta)
        {
            x_ = x;
            y_ = y;
            theta_ = theta;
        }
        double x() const { return x_; }         // 获取 x 坐标
        double y() const { return y_; }         // 获取 y 坐标
        double theta() const { return theta_; } // 获取航向角

        // ---------------- 速度 ----------------
        void set_speed(double v) { speed_ = v; } // 设置速度
        double speed() const { return speed_; }  // 获取速度

        /**
         * @brief 运动学更新（自行车模型简化版）
         *
         * 沿当前航向匀速运动 dt 秒，更新 x、y。
         * 此处简化未考虑转向（航向角保持不变），
         * 派生类可重写以实现转向等更复杂的运动学。
         *
         * @param dt 时间步长（单位：s）
         */
        virtual void update(double dt)
        {
            x_ += speed_ * std::cos(theta_) * dt;
            y_ += speed_ * std::sin(theta_) * dt;
        }

    protected:
        VehicleStruct config_; // 车辆配置参数
        double x_ = 0.0;       // 当前 x 坐标
        double y_ = 0.0;       // 当前 y 坐标
        double theta_ = 0.0;   // 当前航向角
        double speed_ = 0.0;   // 当前速度
    };
} // namespace Planning
#endif // VEHICLE_BASE_H_
