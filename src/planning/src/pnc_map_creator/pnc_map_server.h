/**
 * @file pnc_map_server.h
 * @brief PNC 地图服务器头文件
 *
 * 定义 PNC 地图服务器节点 PNCMapServer，通过 PNCMapService 服务
 * 对外提供 PNC 地图。
 */

#ifndef PNC_MAP_SERVER_H_
#define PNC_MAP_SERVER_H_

#include "rclcpp/rclcpp.hpp"                       // ROS 2 C++ 客户端库
#include "pnc_map_creator_straight.h"              // 直道地图创建器
#include "pnc_map_creator_sturn.h"                 // S 弯地图创建器
#include "base_msgs/srv/pnc_map_service.hpp"       // PNC 地图服务

namespace Planning
{
    /**
     * @class PNCMapServer
     * @brief PNC 地图服务器节点
     *
     * 提供 PNCMapService 服务，根据请求的地图类型调用对应创建器生成地图。
     */
    class PNCMapServer : public rclcpp::Node
    {
    public:
        PNCMapServer();

    private:
        /**
         * @brief 地图服务回调
         * @param request  请求（含地图类型）
         * @param response 响应（含 PNC 地图）
         */
        void handle_map_request(
            const std::shared_ptr<base_msgs::srv::PNCMapService::Request> request,
            std::shared_ptr<base_msgs::srv::PNCMapService::Response> response);

        rclcpp::Service<base_msgs::srv::PNCMapService>::SharedPtr map_service_; // 地图服务端
    };
} // namespace Planning
#endif // PNC_MAP_SERVER_H_
