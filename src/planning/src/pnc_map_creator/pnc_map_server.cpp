/**
 * @file pnc_map_server.cpp
 * @brief PNC 地图服务器实现
 */

#include "pnc_map_server.h"

namespace Planning
{
    /**
     * @brief 构造函数：创建地图服务器节点并注册服务
     */
    PNCMapServer::PNCMapServer() : Node("pnc_map_server_node") // 地图服务器
    {
        // 注册地图服务
        map_service_ = this->create_service<base_msgs::srv::PNCMapService>(
            "pnc_map_service",
            std::bind(&PNCMapServer::handle_map_request, this,
                      std::placeholders::_1, std::placeholders::_2));

        RCLCPP_INFO(this->get_logger(), "pnc_map_server_node created");
    }

    /**
     * @brief 地图服务回调
     *
     * 1. 读取地图配置（道路长度 / 半宽 / 分段长度 / 坐标系）；
     * 2. 用请求的地图类型覆盖配置类型；
     * 3. 根据类型选择直道或 S 弯创建器生成地图。
     */
    void PNCMapServer::handle_map_request(
        const std::shared_ptr<base_msgs::srv::PNCMapService::Request> request,
        std::shared_ptr<base_msgs::srv::PNCMapService::Response> response)
    {
        // 读取地图配置
        ConfigReader reader;
        reader.read_pnc_map_config();
        PNCMapStruct cfg = reader.pnc_map();
        cfg.type_ = request->map_type; // 用请求的地图类型覆盖

        bool ok = false;
        if (cfg.type_ == 0)
        {
            // 直道地图
            PNCMapCreatorStraight creator;
            ok = creator.create(cfg, response->pnc_map);
        }
        else
        {
            // S 弯地图（含其他非直道类型）
            PNCMapCreatorSTurn creator;
            ok = creator.create(cfg, response->pnc_map);
        }

        if (!ok)
        {
            RCLCPP_ERROR(this->get_logger(), "failed to create pnc_map (type=%d)", cfg.type_);
        }
        else
        {
            RCLCPP_INFO(this->get_logger(), "pnc_map created (type=%d, length=%.2f)",
                        cfg.type_, response->pnc_map.road_length);
        }
    }
} // namespace Planning

/**
 * @brief 节点主函数
 */
int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);                                   // 初始化 ROS 2
    auto node = std::make_shared<Planning::PNCMapServer>();     // 创建节点
    rclcpp::spin(node);                                         // 循环处理回调
    rclcpp::shutdown();                                         // 关闭 ROS 2
    return 0;
}
