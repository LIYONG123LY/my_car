/**
 * @file global_path_server.h
 * @brief 全局路径服务器头文件
 *
 * 定义全局路径服务器节点 GlobalPathServer，通过 GlobalPathService 服务
 * 对外提供全局路径。
 */

#ifndef GLOBAL_PATH_SERVER_H_
#define GLOBAL_PATH_SERVER_H_

#include "rclcpp/rclcpp.hpp"                           // ROS 2 C++ 客户端库
#include "global_planner_normal.h"                     // 普通全局规划器
#include "base_msgs/srv/global_path_service.hpp"       // 全局路径服务

namespace Planning
{
    /**
     * @class GlobalPathServer
     * @brief 全局路径服务器节点
     *
     * 提供 GlobalPathService 服务，根据请求的规划器类型调用对应规划器
     * 生成全局路径。
     */
    class GlobalPathServer : public rclcpp::Node
    {
    public:
        GlobalPathServer();

    private:
        /**
         * @brief 全局路径服务回调
         * @param request  请求（含规划器类型与 PNC 地图）
         * @param response 响应（含全局路径）
         */
        void handle_path_request(
            const std::shared_ptr<base_msgs::srv::GlobalPathService::Request> request,
            std::shared_ptr<base_msgs::srv::GlobalPathService::Response> response);

        rclcpp::Service<base_msgs::srv::GlobalPathService>::SharedPtr path_service_; // 全局路径服务端
    };
} // namespace Planning
#endif // GLOBAL_PATH_SERVER_H_
