/**
 * @file obs_car_info.cpp
 * @brief 障碍车信息类实现
 */

#include "obs_car_info.h"

namespace Planning
{
    /**
     * @brief 构造函数：读取指定障碍车配置并初始化
     */
    ObsCar::ObsCar(const std::string &name) // 障碍物信息
    {
        ConfigReader reader;
        VehicleStruct cfg;
        reader.read_vehicle_config(cfg, name);

        set_config(cfg);
        set_pose(cfg.pose_x_, cfg.pose_y_, cfg.pose_theta_);
        set_speed(cfg.speed_ori_);

        RCLCPP_INFO(rclcpp::get_logger("vehicle"), "obs_car '%s' created at (%.2f, %.2f)",
                    name.c_str(), x_, y_);
    }
} // namespace Planning
