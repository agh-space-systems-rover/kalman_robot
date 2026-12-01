#include "gripper/gripper_node.hpp"

#include <algorithm>
#include <stdexcept>
#include <cmath>

namespace kalman_arm::gripper {

GripperNode::GripperNode(std::unique_ptr<can::ICanInterface> can_iface)
: Node("gripper_node"), can_(std::move(can_iface)) {
  can_iface_name_         = declare_parameter<std::string>("can_interface", "can0");
  upper_joint_name_       = declare_parameter<std::string>("upper_joint_name", "gripper_right_joint");
  lower_joint_name_       = declare_parameter<std::string>("lower_joint_name", "gripper_left_joint");
  limits_.upper.min       = static_cast<int16_t>(declare_parameter<int>("upper_min_deg", 900));
  limits_.upper.max       = static_cast<int16_t>(declare_parameter<int>("upper_max_deg", 1800));
  limits_.lower.min       = static_cast<int16_t>(declare_parameter<int>("lower_min_deg", 900));
  limits_.lower.max       = static_cast<int16_t>(declare_parameter<int>("lower_max_deg", 1800));
  urdf_limits_.min        = declare_parameter<double>("min_urdf_rad", -0.10);
  urdf_limits_.max        = declare_parameter<double>("max_urdf_rad", 1.57);
  block_cmd_during_calib_ = declare_parameter<bool>("block_cmd_during_calib", true);

  // Telemetry and RViz publishers
  pos_pub_      = create_publisher<std_msgs::msg::Int16>("/gripper/position", 10);
  pos_dual_pub_ = create_publisher<std_msgs::msg::Int16MultiArray>("/gripper/position_dual", 10);
  temp_pub_     = create_publisher<std_msgs::msg::UInt8MultiArray>("/gripper/temperature", 10);
  torque_pub_   = create_publisher<std_msgs::msg::UInt16MultiArray>("/gripper/torque", 10);
  calib_pub_    = create_publisher<std_msgs::msg::UInt8>("/gripper/calibration_status", 10);
  joint_pub_    = create_publisher<sensor_msgs::msg::JointState>("/joint_states", 10);

  // Per-servo command [upper_deg, lower_deg] -> 0xE1
  cmd_pos_dual_sub_ = create_subscription<std_msgs::msg::Int16MultiArray>(
    "/gripper/command_position_dual", 10,
    [this](const std_msgs::msg::Int16MultiArray::SharedPtr msg) {
      if (msg->data.size() != 2) {
        RCLCPP_WARN(get_logger(), "command_position_dual requires 2 values [upper_deg, lower_deg]");
        return;
      }
      if (block_cmd_during_calib_ &&
          calib_status_.load() == static_cast<uint8_t>(CalibrationStatus::InProgress)) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                             "Ignoring 0xE1: gripper calibration in progress");
        return;
      }
      
      Dual<int16_t> cmd{};
      {
        std::lock_guard<std::mutex> lock(limits_mutex_);
        cmd.upper = limits_.upper.clamp(msg->data[0]);
        cmd.lower = limits_.lower.clamp(msg->data[1]);
      }
      {
        std::lock_guard<std::mutex> lock(vel_mutex_);
        vel_01deg_s_        = {0, 0};
        target_01deg_       = {static_cast<double>(cmd.upper), static_cast<double>(cmd.lower)};
        target_initialized_ = true;
      }

      can_->send(GripperCanProtocol::encodeSetPosition(cmd.upper, cmd.lower));
    });

    
  // Per-servo velocity [upper_deg_s, lower_deg_s] -> integrated to 0xE1 @ 10 Hz
  last_vel_cmd_time_ = now();
  cmd_vel_dual_sub_ = create_subscription<std_msgs::msg::Int16MultiArray>(
    "/gripper/command_velocity_dual", 10,
    [this](const std_msgs::msg::Int16MultiArray::SharedPtr msg) {
      if (msg->data.size() != 2) {
        RCLCPP_WARN(get_logger(), "command_velocity_dual requires 2 values [upper_deg_s, lower_deg_s]");
        return;
      }
      std::lock_guard<std::mutex> lock(vel_mutex_);
      vel_01deg_s_.upper = msg->data[0];
      vel_01deg_s_.lower = msg->data[1];
      last_vel_cmd_time_ = now();
    });

  // Shared torque limit (0..1000) -> 0xE7
  torque_limit_sub_ = create_subscription<std_msgs::msg::UInt16>(
    "/gripper/torque_limit", 10,
    [this](const std_msgs::msg::UInt16::SharedPtr msg) {
      can_->send(GripperCanProtocol::encodeSetTorqueLimit(msg->data, msg->data));
    });

  // Per-servo torque limit [upper, lower] -> 0xE7
  torque_limit_dual_sub_ = create_subscription<std_msgs::msg::UInt16MultiArray>(
    "/gripper/torque_limit_dual", 10,
    [this](const std_msgs::msg::UInt16MultiArray::SharedPtr msg) {
      if (msg->data.size() != 2) {
        RCLCPP_WARN(get_logger(), "torque_limit_dual requires 2 values [upper, lower]");
        return;
      }
      can_->send(GripperCanProtocol::encodeSetTorqueLimit(msg->data[0], msg->data[1]));
    });

  // Autoclick PWM position (0..180 deg) -> 0xE3
  autoclick_sub_ = create_subscription<std_msgs::msg::UInt8>(
    "/gripper/autoclick_position", 10,
    [this](const std_msgs::msg::UInt8::SharedPtr msg) {
      can_->send(GripperCanProtocol::encodeAutoclickPos(msg->data));
    });

  // Torque calibration -> 0xEC
  calib_srv_ = create_service<std_srvs::srv::Trigger>(
    "/gripper/calibrate",
    [this](const std_srvs::srv::Trigger::Request::SharedPtr,
           std_srvs::srv::Trigger::Response::SharedPtr res) {
      res->success = can_->send(GripperCanProtocol::encodeCalibrate());
      res->message = res->success ? "Calibration command sent (0xEC)" : "CAN send failed";
    });

  // Feetech servo soft reset -> 0xE2
  soft_reset_srv_ = create_service<std_srvs::srv::Trigger>(
    "/gripper/soft_reset",
    [this](const std_srvs::srv::Trigger::Request::SharedPtr,
           std_srvs::srv::Trigger::Response::SharedPtr res) {
      res->success = can_->send(GripperCanProtocol::encodeSoftReset());
      res->message = res->success ? "Soft reset command sent (0xE2)" : "CAN send failed";
    });

  // Linux kernel filters: only gripper TX frames (including CAN FD 0xED)
  const std::vector<uint32_t> rx_filters = {
    GripperCanProtocol::ID_RETURN_POS,
    GripperCanProtocol::ID_RETURN_TEMP,
    GripperCanProtocol::ID_CALIB_STATUS,
    GripperCanProtocol::ID_RETURN_TORQUE
  };

  if (!can_->open(can_iface_name_, rx_filters, true)) {
    throw std::runtime_error("Failed to open CAN interface: " + can_iface_name_);
  }

  can_->startReceive([this](const can::CanFrame& frame) { onCanFrame(frame); });
  
  constexpr double dt = 0.1;  // 10 Hz (100 ms)
  vel_timer_ = create_wall_timer(std::chrono::milliseconds(100), [this]() {
    if (block_cmd_during_calib_ &&
        calib_status_.load() == static_cast<uint8_t>(CalibrationStatus::InProgress)) {
      return;
    }

    Dual<Limits<int16_t>> lim{};
    {
      std::lock_guard<std::mutex> lock(limits_mutex_);
      lim = limits_;
    }

    Dual<int16_t> cmd{};
    {
      std::lock_guard<std::mutex> lock(vel_mutex_);

      if ((now() - last_vel_cmd_time_).seconds() > 0.3) {
        vel_01deg_s_ = {0, 0};
      }

      if ((vel_01deg_s_.upper == 0 && vel_01deg_s_.lower == 0) || !target_initialized_) {
        return;
      }

      target_01deg_.upper += static_cast<double>(vel_01deg_s_.upper) * dt;
      target_01deg_.lower += static_cast<double>(vel_01deg_s_.lower) * dt;

      cmd.upper = lim.upper.clamp(static_cast<int16_t>(std::lround(target_01deg_.upper)));
      cmd.lower = lim.lower.clamp(static_cast<int16_t>(std::lround(target_01deg_.lower)));

      target_01deg_.upper = static_cast<double>(cmd.upper);
      target_01deg_.lower = static_cast<double>(cmd.lower);
    }
    can_->send(GripperCanProtocol::encodeSetPosition(cmd.upper, cmd.lower));
  });
  RCLCPP_INFO(get_logger(), "GripperNode started on %s", can_iface_name_.c_str());
}

GripperNode::~GripperNode() {
  if (vel_timer_) {
    vel_timer_->cancel();
  }
  if (init_mode_timer_) {
    init_mode_timer_->cancel();
  }
  if (can_) {
    can_->stopReceive();
    can_->close();
  }
}

double GripperNode::degToUrdfRad(int16_t value_deg, const Limits<int16_t>& limits) const {
  double clamped = std::clamp(static_cast<double>(value_deg), static_cast<double>(limits.min), static_cast<double>(limits.max));
  double span    = std::max(1.0, static_cast<double>(limits.max - limits.min));
  double ratio   = (clamped - static_cast<double>(limits.min)) / span;
  return urdf_limits_.min + ratio * (urdf_limits_.max - urdf_limits_.min);
}
void GripperNode::onCanFrame(const can::CanFrame& frame) {
  if (auto pos = GripperCanProtocol::decodePosition(frame)) {
    {
      std::lock_guard<std::mutex> lock(vel_mutex_);
      if (!target_initialized_ || (vel_01deg_s_.upper == 0 && vel_01deg_s_.lower == 0)) {
        target_01deg_.upper = static_cast<double>(pos->upper);
        target_01deg_.lower = static_cast<double>(pos->lower);
        target_initialized_ = true;
      }
    }

    int16_t avg = static_cast<int16_t>((static_cast<int32_t>(pos->upper) + pos->lower) / 2);

    std_msgs::msg::Int16 pos_msg;
    pos_msg.data = avg;
    pos_pub_->publish(pos_msg);

    std_msgs::msg::Int16MultiArray dual_msg;
    dual_msg.data = {pos->upper, pos->lower};
    pos_dual_pub_->publish(dual_msg);

    Dual<Limits<int16_t>> lim{};
    {
      std::lock_guard<std::mutex> lock(limits_mutex_);
      lim = limits_;
    }

    sensor_msgs::msg::JointState js;
    js.header.stamp = now();
    js.name         = {upper_joint_name_, lower_joint_name_};
    js.position     = {
      degToUrdfRad(pos->upper, lim.upper),
      degToUrdfRad(pos->lower, lim.lower)
    };
    joint_pub_->publish(js);
    return;
  }

  if (auto temp = GripperCanProtocol::decodeTemperature(frame)) {
    std_msgs::msg::UInt8MultiArray msg;
    msg.data = {temp->upper, temp->lower};
    temp_pub_->publish(msg);
    return;
  }

  if (auto torque = GripperCanProtocol::decodeTorque(frame)) {
    std_msgs::msg::UInt16MultiArray msg;
    msg.data = {torque->upper, torque->lower};
    torque_pub_->publish(msg);
    return;
  }

  if (auto report = GripperCanProtocol::decodeCalibrationStatus(frame)) {
    uint8_t status_val = static_cast<uint8_t>(report->status);
    calib_status_.store(status_val);

    if (report->status == CalibrationStatus::Ok &&
        report->upper_max_deg > report->upper_min_deg &&
        report->lower_max_deg > report->lower_min_deg) {
      std::lock_guard<std::mutex> lock(limits_mutex_);
      limits_.upper.min = report->upper_min_deg;
      limits_.upper.max = report->upper_max_deg;
      limits_.lower.min = report->lower_min_deg;
      limits_.lower.max = report->lower_max_deg;
      RCLCPP_INFO(get_logger(),
                  "Calibration OK. New limits: upper=[%d, %d] deg, lower=[%d, %d] deg",
                  limits_.upper.min, limits_.upper.max, limits_.lower.min, limits_.lower.max);
    }

    std_msgs::msg::UInt8 st_msg;
    st_msg.data = status_val;
    calib_pub_->publish(st_msg);
  }
}

}  // namespace kalman_arm::gripper
