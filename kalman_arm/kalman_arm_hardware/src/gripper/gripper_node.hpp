#pragma once

#include <atomic>
#include <memory>
#include <mutex>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/int16_multi_array.hpp"
#include "std_msgs/msg/u_int16.hpp"
#include "std_msgs/msg/u_int16_multi_array.hpp"
#include "std_msgs/msg/u_int8.hpp"
#include "std_msgs/msg/u_int8_multi_array.hpp"
#include "std_srvs/srv/trigger.hpp"

#include "can/i_can_interface.hpp"
#include "common/limits.hpp"
#include "gripper/gripper_can_protocol.hpp"

namespace kalman_arm::gripper {

class GripperNode : public rclcpp::Node {
public:
  explicit GripperNode(std::unique_ptr<can::ICanInterface> can_iface);
  ~GripperNode() override;

private:
  template <typename T>
  struct Dual {
    T upper{};
    T lower{};
  };

  void onCanFrame(const can::CanFrame& frame);
  double degToUrdfRad(int16_t value_deg, const Limits<int16_t>& limits) const;

  std::unique_ptr<can::ICanInterface> can_;
  std::string can_iface_name_;
  std::string upper_joint_name_;
  std::string lower_joint_name_;

  mutable std::mutex limits_mutex_;
  Dual<Limits<int16_t>> limits_{{900, 1800}, {900, 1800}};

  Limits<double> urdf_limits_{-0.10, 1.57};
  bool block_cmd_during_calib_{true};

  std::atomic<uint8_t> calib_status_{0};

  rclcpp::TimerBase::SharedPtr vel_ctrl_timer_;
  std::mutex vel_ctrl_mutex_;
  Dual<double> measured_pos_01deg_{0.0, 0.0};
  Dual<double> target_pos_01deg_{0.0, 0.0};
  Dual<int16_t> requested_vel_01deg_s_{0, 0};
  bool target_initialized_{false};
  rclcpp::Time last_vel_cmd_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_ctrl_time_{0, 0, RCL_ROS_TIME};
  double vel_ctrl_rate_hz_{50.0};
  double vel_cmd_timeout_s_{0.18};
  double vel_track_kp_{4.0};
  int vel_cmd_limit_01deg_s_{500};

  // Publishers
  rclcpp::Publisher<std_msgs::msg::Int16MultiArray>::SharedPtr pos_dual_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8MultiArray>::SharedPtr temp_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt16MultiArray>::SharedPtr torque_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr calib_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
  
  // Subscribers and services
  rclcpp::Subscription<std_msgs::msg::Int16MultiArray>::SharedPtr cmd_vel_dual_sub_;
  rclcpp::Subscription<std_msgs::msg::Int16MultiArray>::SharedPtr cmd_pos_dual_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt16>::SharedPtr torque_limit_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt16MultiArray>::SharedPtr torque_limit_dual_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr autoclick_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr calib_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr soft_reset_srv_;
};

}  // namespace kalman_arm::gripper