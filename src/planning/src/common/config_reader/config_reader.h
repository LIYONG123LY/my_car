/**
 * @file config_reader.h
 * @brief 配置文件读取器头文件
 *
 * 本模块负责从 YAML 配置文件中读取规划系统所需的全部参数，
 * 包括车辆信息、PNC 地图、全局路径、参考线、局部路径、速度、决策与总流程等。
 * 通过封装成 ConfigReader 类，向上层各模块提供统一、只读的参数访问接口，
 * 避免参数散落、硬编码，便于多场景切换（如静态 / 动态 / 车道内障碍物场景）。
 */

#ifndef CONFIG_READER_H_
#define CONFIG_READER_H_

#include "rclcpp/rclcpp.hpp"                                        // ROS 2 C++ 客户端库（日志等）
#include <yaml-cpp/yaml.h>                                          // YAML 解析库
#include <ament_index_cpp/get_package_share_directory.hpp>          // 定位 ROS 2 功能包共享目录
#include <unordered_map>                                            // 无序映射（用于按 id 索引障碍车）

namespace Planning
{
    /**
     * @struct VehicleStruct
     * @brief 车辆参数结构体（主车与障碍车通用）
     *
     * 存储一辆车的 id、坐标系名称、几何尺寸、初始位姿与初速度。
     */
    struct VehicleStruct // 车辆
    {
        int id_ = 0;              // 序号（唯一标识，主车为 0，障碍车为 1/2/3）
        std::string frame_ = "";  // 坐标系名称（对应 URDF 中的 link）
        double length_ = 0.0;     // 车长（单位：m）
        double width_ = 0.0;      // 车宽（单位：m）
        double pose_x_ = 0.0;     // 初始 x 坐标（单位：m）
        double pose_y_ = 0.0;     // 初始 y 坐标（单位：m）
        double pose_theta_ = 0.0; // 初始航向角（单位：rad）
        double speed_ori_ = 0.0;  // 初速度（单位：m/帧）
    };

    /**
     * @struct PNCMapStruct
     * @brief PNC 地图参数结构体
     *
     * 描述道路的基本几何与限速信息，是地图构建、全局规划与参考线生成的输入。
     */
    struct PNCMapStruct // 地图
    {
        std::string frame_ = "";       // 地图坐标系名称（通常为 "map"）
        int type_ = 0;                 // 地图类型（0:直道, 1:弯道, 2:S弯 等）
        double road_length_ = 0.0;     // 道路总长度（单位：m）
        double road_half_width_ = 0.0; // 车道半宽（单位：m）
        double segment_len_ = 0.0;     // 道路分段长度（离散化步长，单位：m）
        double speed_limit_ = 0.0;     // 道路限速（单位：m/帧）
    };

    /**
     * @struct GlobalPathStruct
     * @brief 全局路径参数结构体
     */
    struct GlobalPathStruct // 全局路径
    {
        int type_ = 0; // 全局规划器类型（0:普通规划, 1:A*）
    };

    /**
     * @struct ReferLineStruct
     * @brief 参考线参数结构体
     */
    struct ReferLineStruct // 参考线
    {
        int type_ = 0;       // 参考线类型（0:普通, 1:拼接）
        int front_size_ = 0; // 参考线前方采样点数
        int back_size_ = 0;  // 参考线后方采样点数
    };

    /**
     * @struct LocalPathStruct
     * @brief 局部路径参数结构体
     */
    struct LocalPathStruct // 局部路径
    {
        int curve_type_ = 0; // 多项式曲线类型（0:一次, 1:三次, 2:五次）
        int path_size_ = 0;  // 局部路径采样点数
    };

    /**
     * @struct LocalSpeedsStruct
     * @brief 速度规划参数结构体
     */
    struct LocalSpeedsStruct // 速度
    {
        int speed_size_ = 0; // 速度规划采样点数
    };

    /**
     * @struct DecisionStruct
     * @brief 决策中心参数结构体
     */
    struct DecisionStruct // 决策
    {
        double safe_dis_l_ = 0.0; // 横向安全距离（Frenet 坐标系 l 方向，单位：m）
        double safe_dis_s_ = 0.0; // 纵向安全距离（Frenet 坐标系 s 方向，单位：m）
    };

    /**
     * @struct ProcessStruct
     * @brief 规划总流程参数结构体
     */
    struct ProcessStruct // 总流程
    {
        double obs_dis_ = 0.0; // 考虑障碍物的检测半径范围（单位：m）
    };

    /**
     * @class ConfigReader
     * @brief 配置文件读取器
     *
     * 构造时加载 YAML 配置文件，并提供一系列 read_xxx_config() 方法按需读取
     * 各模块参数，同时提供只读的 getter 方法供上层模块获取参数。
     * 所有参数均以结构体形式缓存，读取方法内部做异常捕获并打印错误日志。
     */
    class ConfigReader
    {
    public:
        /**
         * @brief 构造函数：加载默认配置文件
         *
         * 通过 ament_index 定位 planning 包的 share 目录，
         * 加载默认的 planning_static_obs_config.yaml 配置文件。
         */
        ConfigReader(); // 配置文件读取器

        // ---------------- 车辆相关 ----------------
        /**
         * @brief 读取单辆车的配置
         * @param vehicle [out] 输出参数，保存读取到的车辆参数
         * @param name    [in]  车辆在配置中的键名（如 "main_car"、"obs_car1"）
         *
         * 若 name 不是主车，则将该车按 id 存入 obs_pair_ 障碍车集合。
         */
        void read_vehicle_config(VehicleStruct &vehicle, const std::string &name);

        /**
         * @brief 读取全部车辆配置（主车 + 3 辆障碍车）
         */
        void read_vehicles_config();

        // 以下内联 getter 均返回成员变量的拷贝，保证外部只能读取、不能修改，
        // 从而保护 ConfigReader 内部数据的封装性与安全性。
        inline VehicleStruct main_car() const { return main_car_; }  // 获取主车参数
        inline VehicleStruct obs_car1() const { return obs_car1_; }  // 获取障碍车1参数
        inline VehicleStruct obs_car2() const { return obs_car2_; }  // 获取障碍车2参数
        inline VehicleStruct obs_car3() const { return obs_car3_; }  // 获取障碍车3参数
        inline std::unordered_map<int, VehicleStruct> obs_pair() const { return obs_pair_; } // 获取障碍车集合（按 id 索引）

        // ---------------- PNC 地图 ----------------
        /**
         * @brief 读取 PNC 地图配置
         */
        void read_pnc_map_config(); // 读取数据
        inline PNCMapStruct pnc_map() const { return pnc_map_; } // 获取 PNC 地图参数

        // ---------------- 全局路径 ----------------
        /**
         * @brief 读取全局路径配置
         */
        void read_global_path_config();
        inline GlobalPathStruct global_path() const { return global_path_; } // 获取全局路径参数

        // ---------------- 参考线 ----------------
        /**
         * @brief 读取参考线配置
         */
        void read_reference_line_config();
        inline ReferLineStruct refer_line() const { return refer_line_; } // 获取参考线参数

        // ---------------- 局部路径 ----------------
        /**
         * @brief 读取局部路径配置
         */
        void read_local_path_config();
        inline LocalPathStruct local_path() const { return local_path_; } // 获取局部路径参数

        // ---------------- 速度规划 ----------------
        /**
         * @brief 读取速度规划配置
         */
        void read_local_speeds_config();
        inline LocalSpeedsStruct local_speeds() const { return local_speeds_; } // 获取速度规划参数

        // ---------------- 决策中心 ----------------
        /**
         * @brief 读取决策中心配置
         */
        void read_decision_config();
        inline DecisionStruct decision() const { return decision_; } // 获取决策参数

        // ---------------- 规划总流程 ----------------
        /**
         * @brief 读取规划总流程配置
         */
        void read_planning_process_config();
        inline ProcessStruct process() const { return process_; } // 获取总流程参数

        // ---------------- 运动指令 ----------------
        /**
         * @brief 读取运动指令配置（当前仅读取地图相关依赖，预留扩展）
         */
        void read_move_cmd_config();

    private:
        YAML::Node planning_config; // 已加载的 YAML 配置根节点

        // ---------------- 车辆 ----------------
        VehicleStruct main_car_;                                        // 主车参数
        VehicleStruct obs_car1_;                                        // 障碍车1参数
        VehicleStruct obs_car2_;                                        // 障碍车2参数
        VehicleStruct obs_car3_;                                        // 障碍车3参数
        std::unordered_map<int, VehicleStruct> obs_pair_;               // 障碍车集合（key=id, value=参数）

        // ---------------- PNC 地图 ----------------
        PNCMapStruct pnc_map_;

        // ---------------- 全局路径 ----------------
        GlobalPathStruct global_path_;

        // ---------------- 参考线 ----------------
        ReferLineStruct refer_line_;

        // ---------------- 局部路径 ----------------
        LocalPathStruct local_path_;

        // ---------------- 速度规划 ----------------
        LocalSpeedsStruct local_speeds_;

        // ---------------- 决策中心 ----------------
        DecisionStruct decision_;

        // ---------------- 规划总流程 ----------------
        ProcessStruct process_;
    };

} // namespace Planning

#endif
