#include "gripper/gripper_node.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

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
  vel_ctrl_rate_hz_       = declare_parameter<double>("vel_ctrl_rate_hz", 50.0);
  vel_cmd_timeout_s_      = declare_parameter<double>("vel_cmd_timeout_s", 0.18);
  vel_track_kp_           = declare_parameter<double>("vel_track_kp", 4.0);
  vel_cmd_limit_01deg_s_  = declare_parameter<int>("vel_cmd_limit_01deg_s", 500);

  // Telemetry and RViz publishers
  pos_dual_pub_ = create_publisher<std_msgs::msg::Int16MultiArray>("/gripper/position_dual", 10);
  temp_pub_     = create_publisher<std_msgs::msg::UInt8MultiArray>("/gripper/temperature", 10);
  torque_pub_   = create_publisher<std_msgs::msg::UInt16MultiArray>("/gripper/torque", 10);
  calib_pub_    = create_publisher<std_msgs::msg::UInt8>("/gripper/calibration_status", 10);
  joint_pub_    = create_publisher<sensor_msgs::msg::JointState>("/joint_states", 10);

  // Per-servo position [upper_deg, lower_deg] in 0.1 deg -> 0xE2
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
                             "Ignoring 0xE2: gripper calibration in progress");
        return;
      }

      Dual<int16_t> cmd{};
      {
        std::lock_guard<std::mutex> lock(limits_mutex_);
        cmd.upper = limits_.upper.clamp(msg->data[0]);
        cmd.lower = limits_.lower.clamp(msg->data[1]);
      }
      can_->send(GripperCanProtocol::encodeSetPosition(cmd.upper, cmd.lower));
    });

  // Per-servo velocity [upper, lower] in 0.1 deg/s -> 0xE1
  cmd_vel_dual_sub_ = create_subscription<std_msgs::msg::Int16MultiArray>(
    "/gripper/command_velocity_dual", 10,
    [this](const std_msgs::msg::Int16MultiArray::SharedPtr msg) {
      if (msg->data.size() != 2) {
        RCLCPP_WARN(get_logger(), "command_velocity_dual requires 2 values [upper_0.1deg_s, lower_0.1deg_s]");
        return;
      }
      if (block_cmd_during_calib_ &&
          calib_status_.load() == static_cast<uint8_t>(CalibrationStatus::InProgress)) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                             "Ignoring 0xE1: gripper calibration in progress");
        return;
      }

      {
        std::lock_guard<std::mutex> lock(vel_ctrl_mutex_);
        requested_vel_01deg_s_.upper = msg->data[0];
        requested_vel_01deg_s_.lower = msg->data[1];
        last_vel_cmd_time_ = now();
      }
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

  // Feetech servo soft reset -> 0xEE
  soft_reset_srv_ = create_service<std_srvs::srv::Trigger>(
    "/gripper/soft_reset",
    [this](const std_srvs::srv::Trigger::Request::SharedPtr,
           std_srvs::srv::Trigger::Response::SharedPtr res) {
      res->success = can_->send(GripperCanProtocol::encodeSoftReset());
      res->message = res->success ? "Soft reset command sent (0xEE)" : "CAN send failed";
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

  const auto period_ms = std::max<int64_t>(1, static_cast<int64_t>(std::llround(1000.0 / vel_ctrl_rate_hz_)));
  vel_ctrl_timer_ = create_wall_timer(std::chrono::milliseconds(period_ms), [this]() {
    if (block_cmd_during_calib_ &&
        calib_status_.load() == static_cast<uint8_t>(CalibrationStatus::InProgress)) {
      return;
    }

    const auto now_t = now();
    Dual<int16_t> cmd_vel{0, 0};
    {
      std::lock_guard<std::mutex> lock(vel_ctrl_mutex_);

      const bool fresh_vel = (now_t - last_vel_cmd_time_).seconds() < vel_cmd_timeout_s_;

      if (!target_initialized_) {
        if (fresh_vel) {
          cmd_vel.upper = requested_vel_01deg_s_.upper;
          cmd_vel.lower = requested_vel_01deg_s_.lower;
        }
      } else {
        double dt = 0.0;
        if (last_ctrl_time_.nanoseconds() != 0) {
          dt = (now_t - last_ctrl_time_).seconds();
        }
        dt = std::clamp(dt, 0.0, 0.2);

        if (fresh_vel) {
          target_pos_01deg_.upper += static_cast<double>(requested_vel_01deg_s_.upper) * dt;
          target_pos_01deg_.lower += static_cast<double>(requested_vel_01deg_s_.lower) * dt;
        }

        Dual<Limits<int16_t>> lim{};
        {
          std::lock_guard<std::mutex> lim_lock(limits_mutex_);
          lim = limits_;
        }
        target_pos_01deg_.upper = std::clamp(target_pos_01deg_.upper,
                                             static_cast<double>(lim.upper.min),
                                             static_cast<double>(lim.upper.max));
        target_pos_01deg_.lower = std::clamp(target_pos_01deg_.lower,
                                             static_cast<double>(lim.lower.min),
                                             static_cast<double>(lim.lower.max));

        const double err_upper = target_pos_01deg_.upper - measured_pos_01deg_.upper;
        const double err_lower = target_pos_01deg_.lower - measured_pos_01deg_.lower;

        cmd_vel.upper = static_cast<int16_t>(std::clamp(
          static_cast<int>(std::lround(vel_track_kp_ * err_upper)),
          -vel_cmd_limit_01deg_s_,
          vel_cmd_limit_01deg_s_));
        cmd_vel.lower = static_cast<int16_t>(std::clamp(
          static_cast<int>(std::lround(vel_track_kp_ * err_lower)),
          -vel_cmd_limit_01deg_s_,
          vel_cmd_limit_01deg_s_));
      }

      last_ctrl_time_ = now_t;
    }

    can_->send(GripperCanProtocol::encodeSetVelocity(cmd_vel.upper, cmd_vel.lower));
  });

  RCLCPP_INFO(get_logger(), "GripperNode started on %s", can_iface_name_.c_str());
}

GripperNode::~GripperNode() {
  if (vel_ctrl_timer_) {
    vel_ctrl_timer_->cancel();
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
      std::lock_guard<std::mutex> lock(vel_ctrl_mutex_);
      measured_pos_01deg_.upper = static_cast<double>(pos->upper);
      measured_pos_01deg_.lower = static_cast<double>(pos->lower);
      if (!target_initialized_) {
        target_pos_01deg_ = measured_pos_01deg_;
        target_initialized_ = true;
      }
    }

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
