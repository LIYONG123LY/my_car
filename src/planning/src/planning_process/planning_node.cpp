/**
 * @file planning_node.cpp
 * @brief 规划节点入口
 *
 * 规划系统的主入口 main 函数：创建 PlanningProcess 节点，
 * 执行初始化流程，然后进入 spin 循环。
 */

#include "planning_process.h"

/**
 * @brief 规划节点主函数
 *
 * 1. 初始化 rclcpp；
 * 2. 创建 PlanningProcess 节点实例；
 * 3. 调用 process() 执行初始化 / 首次规划流程，失败则报错退出；
 * 4. 进入 spin 循环处理回调；
 * 5. 退出时关闭 rclcpp。
 *
 * @return 0 正常退出；1 规划流程失败
 */
int main(int argc, char *argv[])
{
  rclcpp::init(argc, argv);                                        // 初始化 ROS 2
  RCLCPP_INFO(rclcpp::get_logger("planning_node"), "Planning starting...");

  auto node = std::make_shared<Planning::PlanningProcess>();       // 创建规划总流程节点
  if(!node->process())                                             // 执行初始化流程
  {
    // 流程失败：打印错误日志并直接关闭
    RCLCPP_ERROR(rclcpp::get_logger("planning_node"), "Planning process failed.");
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::spin(node);   // 循环处理回调
  rclcpp::shutdown();   // 关闭 ROS 2
  return 0;
}
