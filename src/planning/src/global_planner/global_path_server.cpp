/**
 * @file global_path_server.cpp
 * @brief 全局路径服务器实现
 */

#include "global_path_server.h"

namespace Planning
{
    /**
     * @brief 构造函数：创建全局路径服务器节点并注册服务
     */
    GlobalPathServer::GlobalPathServer() : Node("global_path_server_node") // 全局路径服务器
    {
        // 注册全局路径服务
        path_service_ = this->create_service<base_msgs::srv::GlobalPathService>(
            "global_path_service",
            std::bind(&GlobalPathServer::handle_path_request, this,
                      std::placeholders::_1, std::placeholders::_2));

        RCLCPP_INFO(this->get_logger(), "global_path_server_node created");
    }

    /**
     * @brief 全局路径服务回调
     *
     * 根据请求的规划器类型选择全局规划器生成路径。
     * 当前仅实现普通规划（类型 0），其他类型预留扩展。
     */
    void GlobalPathServer::handle_path_request(
        const std::shared_ptr<base_msgs::srv::GlobalPathService::Request> request,
        std::shared_ptr<base_msgs::srv::GlobalPathService::Response> response)
    {
        bool ok = false;
        if (request->global_planner_type == 0)
        {
            // 普通全局规划：以地图中心线作为全局路径
            GlobalPlannerNormal planner;
            ok = planner.plan(request->pnc_map, response->global_path);
        }
        else
        {
            RCLCPP_WARN(this->get_logger(),
                        "unsupported global_planner_type=%d", request->global_planner_type);
        }

        if (!ok)
        {
            RCLCPP_ERROR(this->get_logger(), "failed to plan global path");
        }
        else
        {
            RCLCPP_INFO(this->get_logger(), "global path planned (%zu points)",
                        response->global_path.poses.size());
        }
    }
} // namespace Planning

/**
 * @brief 节点主函数
 */
int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);                                  // 初始化 ROS 2
    auto node = std::make_shared<Planning::GlobalPathServer>();// 创建节点
    rclcpp::spin(node);                                        // 循环处理回调
    rclcpp::shutdown();                                        // 关闭 ROS 2
    return 0;
}
