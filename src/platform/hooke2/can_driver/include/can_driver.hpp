#pragma once

#include <atomic>
#include <memory>
#include <string>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "can_msgs/msg/frame.hpp"

namespace can_driver
{

class CanClient;

class CanDriver : public rclcpp::Node
{
public:
  explicit CanDriver(const rclcpp::NodeOptions & node_options);
  ~CanDriver();

private:
  static void can_rx_thread_callback(CanDriver * can_driver);

  std::string frame_id_;

  std::string can_rx_topic_;
  std::string can_tx_topic_;

  std::unique_ptr<CanClient> can_client_;

  rclcpp::Publisher<can_msgs::msg::Frame>::SharedPtr can_pub_;
  rclcpp::Subscription<can_msgs::msg::Frame>::SharedPtr can_sub_;

  std::thread can_rx_thread_;
  std::atomic<bool> is_running_;
};
}  // namespace can_driver
