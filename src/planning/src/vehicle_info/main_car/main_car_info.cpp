/**
 * @file main_car_info.cpp
 * @brief 主车信息类实现
 */

#include "main_car_info.h"

namespace Planning
{
    /**
     * @brief 构造函数：读取主车配置并初始化
     *
     * 1. 创建 ConfigReader 并读取主车（"main_car"）参数；
     * 2. 保存配置，并用配置中的初始位姿 / 初速度初始化状态。
     */
    MainCar::MainCar() // 主车信息
    {
        ConfigReader reader;
        VehicleStruct cfg;
        reader.read_vehicle_config(cfg, "main_car");

        set_config(cfg);
        set_pose(cfg.pose_x_, cfg.pose_y_, cfg.pose_theta_);
        set_speed(cfg.speed_ori_);

        RCLCPP_INFO(rclcpp::get_logger("vehicle"), "main_car created at (%.2f, %.2f)",
                    x_, y_);
    }
} // namespace Planning
