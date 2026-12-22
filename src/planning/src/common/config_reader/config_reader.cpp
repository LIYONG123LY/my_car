/**
 * @file config_reader.cpp
 * @brief 配置文件读取器实现
 *
 * 实现 ConfigReader 类的构造函数与各模块参数读取方法。
 * 参数统一从 YAML 配置文件中解析，并对解析过程进行异常捕获，
 * 避免因配置缺失或类型错误导致节点崩溃。
 */

#include "config_reader.h"

namespace Planning
{
    /**
     * @brief 构造函数：定位并加载配置文件
     *
     * 1. 通过 ament_index_cpp 获取 planning 包在 install 目录下的 share 路径；
     * 2. 拼接 config 子目录下默认的 planning_static_obs_config.yaml 配置文件；
     * 3. 使用 yaml-cpp 将文件内容加载到 YAML 节点中缓存。
     */
    ConfigReader::ConfigReader() // 配置文件读取器
    {
        // 获取 workspace/install/planning/share/planning/ 目录路径
        std::string planning_share_directory = ament_index_cpp::get_package_share_directory("planning");

        // 加载默认配置文件（静态障碍物场景）
        planning_config = YAML::LoadFile(planning_share_directory + "/config/planning_static_obs_config.yaml");
    }

    /************vehicle*************/
    /**
     * @brief 读取单辆车的配置
     *
     * 从 YAML 的 vehicle 节点下按 name 读取该车的全部字段。
     * 若读取的是障碍车（name 不是 "main_car"），
     * 则同时将其按 id 存入 obs_pair_ 集合，方便后续按 id 快速查找。
     */
    void ConfigReader::read_vehicle_config(VehicleStruct &vehicle, const std::string &name)
    {
        vehicle.id_ = planning_config["vehicle"][name]["id"].as<int>();                    // 序号
        vehicle.frame_ = planning_config["vehicle"][name]["frame"].as<std::string>();      // 坐标系
        vehicle.length_ = planning_config["vehicle"][name]["length"].as<double>();         // 车长
        vehicle.width_ = planning_config["vehicle"][name]["width"].as<double>();           // 车宽
        vehicle.pose_x_ = planning_config["vehicle"][name]["pose_x"].as<double>();         // 初始 x
        vehicle.pose_y_ = planning_config["vehicle"][name]["pose_y"].as<double>();         // 初始 y
        vehicle.pose_theta_ = planning_config["vehicle"][name]["pose_theta"].as<double>(); // 初始航向角
        vehicle.speed_ori_ = planning_config["vehicle"][name]["speed_ori"].as<double>();   // 初速度

        // 主车不放入障碍车集合，仅障碍车需要登记
        if (name != "main_car")
        {
            obs_pair_.emplace(vehicle.id_, vehicle);
        }
    }

    /**
     * @brief 读取全部车辆配置
     *
     * 依次读取主车与三辆障碍车的配置，并对整个读取过程做异常捕获。
     * 注意：先调用 read_pnc_map_config() 是为保证读取顺序符合依赖关系。
     */
    void ConfigReader::read_vehicles_config()
    {
        try
        {
            read_pnc_map_config();                 // 读取地图配置（作为车辆读取的依赖前置）
            read_vehicle_config(main_car_, "main_car");  // 读取主车
            read_vehicle_config(obs_car1_, "obs_car1");  // 读取障碍车1
            read_vehicle_config(obs_car2_, "obs_car2");  // 读取障碍车2
            read_vehicle_config(obs_car3_, "obs_car3");  // 读取障碍车3
        }
        catch (const YAML::Exception &e)
        {
            // 配置解析失败时打印错误日志，避免节点直接崩溃
            RCLCPP_ERROR(rclcpp::get_logger("config"), "Failed to load vehicles config: %s", e.what());
        }
    }

    /************pnc_map*************/
    /**
     * @brief 读取 PNC 地图配置
     */
    void ConfigReader::read_pnc_map_config()
    {
        try
        {
            pnc_map_.frame_ = planning_config["pnc_map"]["frame"].as<std::string>();          // 地图坐标系
            pnc_map_.type_ = planning_config["pnc_map"]["type"].as<int>();                    // 地图类型
            pnc_map_.road_length_ = planning_config["pnc_map"]["road_length"].as<double>();   // 道路长度
            pnc_map_.road_half_width_ = planning_config["pnc_map"]["road_half_width"].as<double>(); // 车道半宽
            pnc_map_.segment_len_ = planning_config["pnc_map"]["segment_len"].as<double>();   // 分段长度
            pnc_map_.speed_limit_ = planning_config["pnc_map"]["speed_limit"].as<double>();   // 道路限速
        }
        catch (const YAML::Exception &e)
        {
            RCLCPP_ERROR(rclcpp::get_logger("config"), "Failed to load pnc_map config: %s", e.what());
        }
    }

    /************global_path*************/
    /**
     * @brief 读取全局路径配置
     */
    void ConfigReader::read_global_path_config()
    {
        try
        {
            global_path_.type_ = planning_config["global_path"]["type"].as<int>(); // 全局规划器类型
        }
        catch (const YAML::Exception &e)
        {
            RCLCPP_ERROR(rclcpp::get_logger("config"), "Failed to load global_path config: %s", e.what());
        }
    }

    /************reference_line*************/
    /**
     * @brief 读取参考线配置
     */
    void ConfigReader::read_reference_line_config()
    {
        try
        {
            read_pnc_map_config(); // 参考线生成依赖地图信息，先读取地图
            refer_line_.type_ = planning_config["reference_line"]["type"].as<int>();               // 参考线类型
            refer_line_.front_size_ = planning_config["reference_line"]["front_size"].as<int>();   // 前方点数
            refer_line_.back_size_ = planning_config["reference_line"]["back_size"].as<int>();     // 后方点数
        }
        catch (const YAML::Exception &e)
        {
            RCLCPP_ERROR(rclcpp::get_logger("config"), "Failed to load reference_line config: %s", e.what());
        }
    }

    /************local_path*************/
    /**
     * @brief 读取局部路径配置
     */
    void ConfigReader::read_local_path_config()
    {
        try
        {
            read_pnc_map_config();         // 局部路径规划依赖地图信息
            read_reference_line_config();  // 局部路径规划依赖参考线
            local_path_.curve_type_ = planning_config["local_path"]["curve_type"].as<int>(); // 曲线类型
            local_path_.path_size_ = planning_config["local_path"]["path_size"].as<int>();   // 路径点数
        }
        catch (const YAML::Exception &e)
        {
            RCLCPP_ERROR(rclcpp::get_logger("config"), "Failed to load local_path config: %s", e.what());
        }
    }

    /************local_speeds*************/
    /**
     * @brief 读取速度规划配置
     */
    void ConfigReader::read_local_speeds_config()
    {
        try
        {
            read_pnc_map_config(); // 速度规划依赖地图限速等信息
            local_speeds_.speed_size_ = planning_config["local_speed"]["speed_size"].as<int>(); // 速度点数
        }
        catch (const YAML::Exception &e)
        {
            RCLCPP_ERROR(rclcpp::get_logger("config"), "Failed to load local_speeds config: %s", e.what());
        }
    }

    /************decision*************/
    /**
     * @brief 读取决策中心配置
     */
    void ConfigReader::read_decision_config()
    {
        try
        {
            read_pnc_map_config();         // 决策依赖地图信息
            read_reference_line_config();  // 决策依赖参考线
            read_local_path_config();      // 决策依赖局部路径
            read_local_speeds_config();    // 决策依赖速度规划结果
            decision_.safe_dis_l_ = planning_config["decision"]["safe_dis_l"].as<double>(); // 横向安全距离
            decision_.safe_dis_s_ = planning_config["decision"]["safe_dis_s"].as<double>(); // 纵向安全距离
        }
        catch (const YAML::Exception &e)
        {
            RCLCPP_ERROR(rclcpp::get_logger("config"), "Failed to load decision config: %s", e.what());
        }
    }

    /************planning_process*************/
    /**
     * @brief 读取规划总流程配置
     */
    void ConfigReader::read_planning_process_config()
    {
        try
        {
            read_pnc_map_config();          // 总流程依赖地图
            read_global_path_config();      // 总流程依赖全局路径
            read_vehicles_config();         // 总流程依赖车辆信息
            process_.obs_dis_ = planning_config["planning_process"]["obs_dis"].as<double>(); // 障碍物检测半径
        }
        catch (const YAML::Exception &e)
        {
            RCLCPP_ERROR(rclcpp::get_logger("config"), "Failed to load planning_process config: %s", e.what());
        }
    }

    /************move_cmd*************/
    /**
     * @brief 读取运动指令配置
     *
     * 当前仅读取地图配置作为前置依赖，运动指令具体参数预留待扩展。
     */
    void ConfigReader::read_move_cmd_config()
    {
        try
        {
            read_pnc_map_config(); // 运动指令依赖地图信息
        }
        catch (const YAML::Exception &e)
        {
            RCLCPP_ERROR(rclcpp::get_logger("config"), "Failed to load move_cmd config: %s", e.what());
        }
    }
} // namespace Planning
