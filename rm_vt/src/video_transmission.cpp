//
// Created by ch on 24-11-23.
//
#include "rm_vt/video_transmission.h"

namespace rm_vt
{
void VideoTransmission::read()
{
  int avail = static_cast<int>(base_.serial_.available());
  if (avail > 0)
    rx_len_ = static_cast<int>(base_.serial_.read(rx_buffer_, avail));
  else
    return;
  int frame_len = -1;
  if (ros::Time::now() - last_get_data_time_ > ros::Duration(0.1))
    base_.video_transmission_is_online_ = false;

  if (rx_len_ > k_unpack_buffer_capacity_)
  {
    memmove(rx_buffer_.data(), rx_buffer_.data() + (rx_len_ - k_unpack_buffer_capacity_), k_unpack_buffer_capacity_);
    rx_len_ = k_unpack_buffer_capacity_;
    unpack_buffer_len_ = 0;
  }
  else if (unpack_buffer_len_ + rx_len_ > k_unpack_buffer_capacity_)
  {
    ROS_WARN("VT RX buffer overflow.");
    unpack_buffer_len_ = 0;
  }
  memcpy(unpack_buffer_ + unpack_buffer_len_, rx_buffer_.data(), rx_len_);
  unpack_buffer_len_ += rx_len_;

  int k_i = 0;
  while (k_i < unpack_buffer_len_)
  {
    int remain_buffer_len = unpack_buffer_len_ - k_i;
    if (unpack_buffer_[k_i] == 0xA5)
    {
      frame_len = unpack(&unpack_buffer_[k_i], remain_buffer_len);
      if (frame_len > 0)
      {
        k_i += frame_len;
        continue;
      }
      else if (frame_len == -2)
        break;
    }
    if (unpack_buffer_[k_i] == 0xA9)
    {
      if (remain_buffer_len < 2)
        break;
      if (unpack_buffer_[k_i + 1] != 0x53)
      {
        k_i++;
        continue;
      }
      frame_len = control_data_unpack(&unpack_buffer_[k_i], remain_buffer_len);
      if (frame_len > 0)
      {
        k_i += frame_len;
        continue;
      }
      else if (frame_len == -2)
        break;
    }
    k_i++;
  }

  if (k_i > 0)
  {
    memmove(unpack_buffer_, unpack_buffer_ + k_i, unpack_buffer_len_ - k_i);
    unpack_buffer_len_ -= k_i;
  }
  clearRxBuffer();
}

int VideoTransmission::unpack(uint8_t* rx_data, int remain_len)
{
  uint16_t cmd_id;
  int frame_len;
  rm_vt::FrameHeader frame_header;
  if (k_header_length_ > remain_len)
    return -2;
  memcpy(&frame_header, rx_data, k_header_length_);
  if (static_cast<bool>(base_.verifyCRC8CheckSum(rx_data, k_header_length_)))
  {
    if (frame_header.data_length > 512)  // temporary and inaccurate value
    {
      ROS_INFO("discard possible wrong frames, data length: %d", frame_header.data_length);
      return 0;
    }
    frame_len = frame_header.data_length + k_header_length_ + k_cmd_id_length_ + k_tail_length_;
    if (frame_len > remain_len)
      return -2;
    if (base_.verifyCRC16CheckSum(rx_data, frame_len) == 1)
    {
      cmd_id = (rx_data[6] << 8 | rx_data[5]);
      switch (cmd_id)
      {
        case rm_vt::CUSTOM_CONTROLLER_CMD:
        {
          rm_vt::CustomControllerData custom_controller_ref;
          rm_msgs::CustomControllerData custom_controller_data;
          memcpy(&custom_controller_ref, rx_data + 7, sizeof(rm_vt::CustomControllerData));
          custom_controller_data.encoder_data[0] = 3.14 *
                                                   ((uint16_t)(custom_controller_ref.encoder1_data[0] << 8) |
                                                    (uint16_t)custom_controller_ref.encoder1_data[1]) /
                                                   18000.0;
          custom_controller_data.encoder_data[1] = 3.14 *
                                                   ((uint16_t)(custom_controller_ref.encoder2_data[0] << 8) |
                                                    (uint16_t)custom_controller_ref.encoder2_data[1]) /
                                                   18000.0;
          custom_controller_data.encoder_data[5] = 3.14 *
                                                   ((uint16_t)(custom_controller_ref.encoder3_data[0] << 8) |
                                                    (uint16_t)custom_controller_ref.encoder3_data[1]) /
                                                   18000.0;
          custom_controller_data.encoder_data[3] = 3.14 *
                                                   ((uint16_t)(custom_controller_ref.encoder4_data[0] << 8) |
                                                    (uint16_t)custom_controller_ref.encoder4_data[1]) /
                                                   18000.0;
          custom_controller_data.encoder_data[4] = 3.14 *
                                                   ((uint16_t)(custom_controller_ref.encoder5_data[0] << 8) |
                                                    (uint16_t)custom_controller_ref.encoder5_data[1]) /
                                                   18000.0;
          custom_controller_data.encoder_data[2] = 3.14 *
                                                   ((uint16_t)(custom_controller_ref.encoder6_data[0] << 8) |
                                                    (uint16_t)custom_controller_ref.encoder6_data[1]) /
                                                   18000.0;
          custom_controller_data.joystick_l_y_data = ((uint16_t)(custom_controller_ref.joystick_l_x_data[0] << 8) |
                                                      (uint16_t)custom_controller_ref.joystick_l_x_data[1]);
          custom_controller_data.joystick_l_x_data = ((uint16_t)(custom_controller_ref.joystick_l_y_data[0] << 8) |
                                                      (uint16_t)custom_controller_ref.joystick_l_y_data[1]);
          custom_controller_data.joystick_r_y_data = ((uint16_t)(custom_controller_ref.joystick_r_x_data[0] << 8) |
                                                      (uint16_t)custom_controller_ref.joystick_r_x_data[1]);
          custom_controller_data.joystick_r_x_data = ((uint16_t)(custom_controller_ref.joystick_r_y_data[0] << 8) |
                                                      (uint16_t)custom_controller_ref.joystick_r_y_data[1]);
          custom_controller_data.button_data[0] = custom_controller_ref.button1_data;
          custom_controller_data.button_data[1] = custom_controller_ref.button2_data;
          custom_controller_data.button_data[2] = custom_controller_ref.button3_data;
          custom_controller_data.button_data[3] = custom_controller_ref.button4_data;
          custom_controller_cmd_pub_.publish(custom_controller_data);
          break;
        }
        case rm_vt::KEYBOARD_MOUSE_CMD:
        {
          rm_vt::CustomClientData custom_client_ref;
          rm_msgs::VTKeyboardMouseData keyboard_mouse_data;
          memcpy(&custom_client_ref, rx_data + 7, sizeof(rm_vt::CustomClientData));

          const uint8_t key_1 = static_cast<uint8_t>(custom_client_ref.key_value & 0x00FFu);
          const uint8_t key_2 = static_cast<uint8_t>((custom_client_ref.key_value >> 8) & 0x00FFu);
          auto key_pressed = [&](uint8_t key_code) { return key_1 == key_code || key_2 == key_code; };
          constexpr uint8_t kVkShift = 0x10;
          constexpr uint8_t kVkControl = 0x11;

          keyboard_mouse_data.mouse_x = static_cast<int16_t>(custom_client_ref.x_position);
          keyboard_mouse_data.mouse_y = static_cast<int16_t>(custom_client_ref.y_position);
          keyboard_mouse_data.mouse_z = 0;
          keyboard_mouse_data.left_button_down = custom_client_ref.mouse_left == 1;
          keyboard_mouse_data.right_button_down = custom_client_ref.mouse_right == 1;
          keyboard_mouse_data.key_w = key_pressed('W');
          keyboard_mouse_data.key_s = key_pressed('S');
          keyboard_mouse_data.key_a = key_pressed('A');
          keyboard_mouse_data.key_d = key_pressed('D');
          keyboard_mouse_data.key_shift = key_pressed(kVkShift);
          keyboard_mouse_data.key_ctrl = key_pressed(kVkControl);
          keyboard_mouse_data.key_q = key_pressed('Q');
          keyboard_mouse_data.key_e = key_pressed('E');
          keyboard_mouse_data.key_r = key_pressed('R');
          keyboard_mouse_data.key_f = key_pressed('F');
          keyboard_mouse_data.key_g = key_pressed('G');
          keyboard_mouse_data.key_z = key_pressed('Z');
          keyboard_mouse_data.key_x = key_pressed('X');
          keyboard_mouse_data.key_c = key_pressed('C');
          keyboard_mouse_data.key_v = key_pressed('V');
          keyboard_mouse_data.key_b = key_pressed('B');
          vt_keyboard_mouse_pub_.publish(keyboard_mouse_data);
          break;
        }
        case rm_vt::ROBOT_TO_CUSTOM_CONTROLLER_CMD:
        {
          rm_vt::RobotToCustomData robot_custom_ref;
          rm_msgs::RobotCustomData robot_custom_data;
          memcpy(&robot_custom_ref, rx_data + 7, sizeof(rm_vt::RobotToCustomData));
          for (int i = 0; i < 30; ++i)
            robot_custom_data.data[i] = robot_custom_ref.data[i];
          robot_custom_data.stamp = last_get_data_time_;
          robot_custom_data_pub_.publish(robot_custom_data);
          break;
        }
        case rm_vt::ROBOT_TO_CUSTOM_CLIENT_CMD:
        {
          rm_vt::RobotToCustomData2 robot_custom_ref;
          rm_msgs::RobotCustomData2 robot_custom_data;
          memcpy(&robot_custom_ref, rx_data + 7, sizeof(rm_vt::RobotToCustomData2));
          for (int i = 0; i < 300; ++i)
            robot_custom_data.data[i] = robot_custom_ref.data[i];
          robot_custom_data.stamp = last_get_data_time_;
          robot_custom_data_2_pub_.publish(robot_custom_data);
          break;
        }
        case rm_vt::CUSTOM_CLIENT_TO_ROBOT_CMD:
        {
          rm_vt::CustomClientCmdData custom_client_cmd_ref;
          rm_msgs::CustomClientCmdData custom_client_cmd_data;
          memcpy(&custom_client_cmd_ref, rx_data + 7, sizeof(rm_vt::CustomClientCmdData));
          for (int i = 0; i < 30; ++i)
            custom_client_cmd_data.data[i] = custom_client_cmd_ref.data[i];
          custom_client_cmd_data.stamp = last_get_data_time_;
          custom_client_cmd_pub_.publish(custom_client_cmd_data);
          break;
        }
        default:
          ROS_WARN("Referee command ID %d not found.", cmd_id);
          break;
      }
      base_.video_transmission_is_online_ = true;
      last_get_data_time_ = ros::Time::now();
      return frame_len;
    }
  }
  return -1;
}

int VideoTransmission::control_data_unpack(uint8_t* rx_data, int remain_len)
{
  int frame_len = 21;
  if (frame_len > remain_len)
    return -2;
  if (base_.verifyCRC16CheckSum(rx_data, frame_len) == 1)
  {
    rm_vt::ControlData control_ref;
    rm_msgs::VTReceiverControlData control_data;
    memcpy(&control_ref, rx_data + 2, sizeof(rm_vt::ControlData));
    control_data.joystick_r_x = (control_ref.joystick_r_x - 1024.0) / 660.0;
    control_data.joystick_r_y = (control_ref.joystick_r_y - 1024.0) / 660.0;
    control_data.joystick_l_y = (control_ref.joystick_l_y - 1024.0) / 660.0;
    control_data.joystick_l_x = (control_ref.joystick_l_x - 1024.0) / 660.0;
    control_data.mode_switch = control_ref.mode_switch;
    control_data.pause_button = control_ref.pause_button;
    control_data.custom_button_l = control_ref.custom_button_l;
    control_data.custom_button_r = control_ref.custom_button_r;
    control_data.wheel = (control_ref.wheel - 1024.0) / 660.0;
    control_data.trigger = control_ref.trigger;
    control_data.mouse_x = control_ref.mouse_x;
    control_data.mouse_y = control_ref.mouse_y;
    control_data.mouse_wheel = control_ref.mouse_wheel;
    control_data.mouse_left_down = control_ref.mouse_left_down;
    control_data.mouse_right_down = control_ref.mouse_right_down;
    control_data.mouse_mid_down = control_ref.mouse_mid_down;
    control_data.key_w = control_ref.key_w;
    control_data.key_s = control_ref.key_s;
    control_data.key_a = control_ref.key_a;
    control_data.key_d = control_ref.key_d;
    control_data.key_shift = control_ref.key_shift;
    control_data.key_ctrl = control_ref.key_ctrl;
    control_data.key_q = control_ref.key_q;
    control_data.key_e = control_ref.key_e;
    control_data.key_r = control_ref.key_r;
    control_data.key_f = control_ref.key_f;
    control_data.key_g = control_ref.key_g;
    control_data.key_z = control_ref.key_z;
    control_data.key_x = control_ref.key_x;
    control_data.key_c = control_ref.key_c;
    control_data.key_v = control_ref.key_v;
    control_data.key_b = control_ref.key_b;
    vt_receiver_control_pub_.publish(control_data);

    base_.video_transmission_is_online_ = true;
    last_get_data_time_ = ros::Time::now();
    return frame_len;
  }
  return -1;
}
}  // namespace rm_vt
