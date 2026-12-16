//
// Created by ch on 24-11-23.
//
#pragma once

#include <cstdint>
#include <ros/ros.h>

#include "rm_vt/common/data.h"
#include "rm_vt/video_transmission_sender.h"
#include "std_msgs/Float32.h"
#include "std_msgs/String.h"

namespace rm_vt
{
class VideoTransmission
{
public:
  explicit VideoTransmission(ros::NodeHandle& nh, Base& base) : base_(base), last_get_data_time_(ros::Time::now())
  {
    ROS_INFO("Video transmission load.");
    vt_receiver_control_pub_ = nh.advertise<rm_msgs::VTReceiverControlData>("receiver_control_data", 1);
    robot_to_custom_terminal_data_pub_ =
        nh.advertise<rm_msgs::RobotToCustomTerminalData>("robo_to_custom_terminal_data", 1);
    custom_terminal_cmd_pub_ = nh.advertise<rm_msgs::CustomTerminalCmdData>("custom_terminal_cmd_data", 1);
  }
  void read();
  void clearRxBuffer()
  {
    rx_buffer_.clear();
    rx_len_ = 0;
  }

  ros::Publisher vt_receiver_control_pub_;
  ros::Publisher robot_to_custom_terminal_data_pub_, custom_terminal_cmd_pub_;

  Base& base_;
  std::vector<uint8_t> rx_buffer_;
  int rx_len_{};

private:
  int unpack(uint8_t* rx_data, int remain_len);
  int control_data_unpack(uint8_t* rx_data, int remain_len);
  ros::Time last_get_data_time_;
  const int k_frame_length_ = 309, k_header_length_ = 5, k_cmd_id_length_ = 2, k_tail_length_ = 2;
  uint8_t unpack_buffer_[256]{};
  const int k_unpack_buffer_capacity_ = 256;
  int unpack_buffer_length_ = 0;
};
}  // namespace rm_vt
