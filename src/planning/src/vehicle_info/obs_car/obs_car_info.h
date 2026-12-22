/**
 * @file obs_car_info.h
 * @brief 障碍车信息类头文件
 *
 * 定义障碍车类 ObsCar，继承自 VehicleBase，从配置读取指定障碍车参数。
 */

#ifndef OBS_CAR_BASE_H_
#define OBS_CAR_BASE_H_

#include "vehicle_info_base.h" // 车辆基类

namespace Planning
{
    /**
     * @class ObsCar
     * @brief 障碍车
     *
     * 表示道路上需要避让的障碍物车辆。构造函数根据键名
     * （如 "obs_car1"）从配置读取参数并初始化状态。
     */
    class ObsCar : public VehicleBase // 障碍车
    {
    public:
        /**
         * @brief 构造函数：读取指定障碍车配置并初始化
         * @param name 障碍车在配置中的键名（默认 "obs_car1"）
         */
        explicit ObsCar(const std::string &name = "obs_car1");
    };
} // namespace Planning
#endif // OBS_CAR_BASE_H_
