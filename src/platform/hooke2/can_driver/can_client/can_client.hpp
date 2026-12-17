#pragma once

#include "rclcpp/rclcpp.hpp"
#include "can_msgs/msg/frame.hpp"

#define CAN_ID_MASK 0x1FFFF800U  // can_filter mask
#define MAX_CAN_RECV_FRAME_LEN 10
#define MAX_CAN_SEND_FRAME_LEN 10

namespace can_driver {

enum CanInterface : uint32_t {
  NATIVE = 0,
  VIRTUAL = 1,
  SLCAN = 2
};

class CanClient
{
public:
  CanClient(rclcpp::Node * node, uint32_t channel_id, uint32_t interface)
  : node_(node), channel_id_(channel_id), interface_(static_cast<CanInterface>(interface)),
    is_started_(false) {}

  virtual ~CanClient() = default;
  virtual bool init() = 0;
  virtual void stop() = 0;
  virtual bool send(const std::vector<can_msgs::msg::Frame>& frames, int32_t const frame_num) = 0;
  virtual bool recv(std::vector<can_msgs::msg::Frame>& frames, int32_t const frame_num) = 0;

protected:
  rclcpp::Node* node_;

  uint32_t channel_id_;
  CanInterface interface_;
  bool is_started_;
};

}  // namespace can_driver
