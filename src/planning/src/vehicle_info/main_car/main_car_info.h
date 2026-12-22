/**
 * @file main_car_info.h
 * @brief 主车信息类头文件
 *
 * 定义主车类 MainCar，继承自 VehicleBase，从配置读取主车参数并初始化状态。
 */

#ifndef MAIN_CAR_BASE_H_
#define MAIN_CAR_BASE_H_

#include "vehicle_info_base.h" // 车辆基类

namespace Planning
{
    /**
     * @class MainCar
     * @brief 主车（自车）
     *
     * 表示被控的自动驾驶主车。构造函数从配置文件中读取
     * 主车参数，并初始化位姿与速度。
     */
    class MainCar : public VehicleBase // 主车
    {
    public:
        /**
         * @brief 构造函数：读取主车配置并初始化位姿 / 速度
         */
        MainCar();
    };
} // namespace Planning
#endif // MAIN_CAR_BASE_H_
