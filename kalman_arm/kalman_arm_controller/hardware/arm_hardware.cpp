#include "kalman_arm_controller/arm_hardware.hpp"
#include "hardware_interface/system_interface.hpp"
#include "kalman_arm_controller/can_libs/can_driver.hpp"
#include "kalman_arm_controller/can_libs/can_vars.hpp"
#include <future>
#include <hardware_interface/types/hardware_interface_return_values.hpp>
#include <math.h>
#include <rclcpp/logging.hpp>
#include <string>
#include <algorithm>
#include <chrono>

const double      MAX_POS_DIFF       = 0.1;
const std::string CAN_INTERFACE      = "can0";
const std::string CONTROL_TYPE_TOPIC = "/change_control_type";

constexpr auto STATUS_TIMEOUT  = std::chrono::milliseconds(300);
constexpr auto VEL_CMD_TIMEOUT = std::chrono::milliseconds(250);
constexpr double VEL_EPS       = 1e-5;


namespace kalman_arm_controller {
CallbackReturn
ArmSystem::on_init(const hardware_interface::HardwareInfo &info) {
	last_vel_cmd_.assign(6, 0.0);
	last_vel_change_time_ = std::chrono::steady_clock::now();
	if (hardware_interface::SystemInterface::on_init(info) !=
	    CallbackReturn::SUCCESS) {
		return CallbackReturn::ERROR;
	}

	// robot has 6 joints and 2 interfaces
	joint_position_.assign(6, 0);
	joint_velocities_.assign(6, 0);
	joint_position_command_.assign(6, 0);
	joint_velocities_command_.assign(6, 0);

	for (const auto &joint : info_.joints) {
		for (const auto &interface : joint.state_interfaces) {
			joint_interfaces[interface.name].push_back(joint.name);
		}
	}

	CAN_driver::init(&CAN_driver::arm_driver, CAN_INTERFACE.c_str());
	CAN_driver::startArmRead();

	node_ = rclcpp::Node::make_shared("arm_hardware_node");

	control_type_subscriber_ = node_->create_subscription<std_msgs::msg::UInt8>(
	    CONTROL_TYPE_TOPIC, 10, [&](std_msgs::msg::UInt8::SharedPtr msg) {
		    switch (msg->data) {
		    case 0:
			    current_control_type.store(ControlType::position);
			    break;
		    case 1:
			    current_control_type.store(ControlType::posvel);
			    break;
		    }
	    }
	);

	node_future_ = std::async([&]() {
		rclcpp::spin(node_);
	});

	return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface>
ArmSystem::export_state_interfaces() {
	std::vector<hardware_interface::StateInterface> state_interfaces;

	int ind = 0;
	for (const auto &joint_name : joint_interfaces["position"]) {
		state_interfaces.emplace_back(
		    joint_name, "position", &joint_position_[ind++]
		);
	}

	ind = 0;
	for (const auto &joint_name : joint_interfaces["velocity"]) {
		state_interfaces.emplace_back(
		    joint_name, "velocity", &joint_velocities_[ind++]
		);
	}

	return state_interfaces;
}

std::vector<hardware_interface::CommandInterface>
ArmSystem::export_command_interfaces() {
	std::vector<hardware_interface::CommandInterface> command_interfaces;

	int ind = 0;
	for (const auto &joint_name : joint_interfaces["position"]) {
		command_interfaces.emplace_back(
		    joint_name, "position", &joint_position_command_[ind++]
		);
	}

	ind = 0;
	for (const auto &joint_name : joint_interfaces["velocity"]) {
		command_interfaces.emplace_back(
		    joint_name, "velocity", &joint_velocities_command_[ind++]
		);
	}

	return command_interfaces;
}

return_type
ArmSystem::read(const rclcpp::Time & /*time*/, const rclcpp::Duration &period) {
	return read_joint_states();
	// if (current_control_type == ControlType::posvel)
	// {
	//     joint_velocities_ = joint_velocities_command_;
	//     for (int i = 0; i < 6; i++)
	//     {
	//         joint_position_[i] += joint_velocities_[i] * period.seconds();
	//     }
	// }
	// else
	// {
	//     joint_position_ = joint_position_command_;
	//     joint_velocities_ = joint_velocities_command_;
	// }

	// return return_type::OK;
}

return_type ArmSystem::write(const rclcpp::Time &, const rclcpp::Duration &) {
	return write_joint_commands();
	// return return_type::OK;
}

return_type ArmSystem::read_joint_states() {
	std::lock_guard<std::mutex> lock(CAN_driver::arm_driver.m_read);
	const auto now = std::chrono::steady_clock::now();

	bool all_fresh = true;
	for (int i = 0; i < 6; i++) {
		const bool fresh = CAN_vars::received_joint_status[i] &&
		                   (now - CAN_vars::last_joint_status_time[i]) <= STATUS_TIMEOUT;
		if (!fresh) {
			CAN_vars::received_joint_status[i] = false;
			all_fresh = false;
		}
		joint_position_[i] =
		    CAN_vars::joints[i].moveStatus.position_deg * M_PI / 180.0f;
		joint_velocities_[i] =
		    CAN_vars::joints[i].moveStatus.velocity_deg_s * M_PI / 180.0f;
	}

	// Flip joint 1 (base)
	joint_position_[0]   = -joint_position_[0];
	joint_velocities_[0] = -joint_velocities_[0];

	if (!all_fresh) {
		if (was_online_) {
			RCLCPP_WARN(node_->get_logger(),
			            "Arm CAN status lost; clearing commands");
		}
		zero_commands();
		was_online_ = false;
	} else if (!was_online_) {
		// Pierwszy komplet świeżych ramek po starcie / powrocie zasilania
		zero_commands();
		was_online_ = true;
		RCLCPP_INFO(node_->get_logger(),
		            "Arm CAN status restored; commands re-seeded");
	}

	already_read_ = all_fresh;
	return return_type::OK;
}

return_type ArmSystem::write_joint_commands() {
	if (writer.valid() &&
	    writer.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
		return return_type::OK;
	}

	// Nie wysyłaj nic, jeśli stawy są offline
	if (!already_read_) {
		return return_type::OK;
	}

	const auto now = std::chrono::steady_clock::now();
	bool vel_changed = false;
	for (int i = 0; i < 6; i++) {
		if (std::abs(joint_velocities_command_[i] - last_vel_cmd_[i]) > VEL_EPS) {
			vel_changed = true;
			last_vel_cmd_[i] = joint_velocities_command_[i];
		}
	}
	if (vel_changed) {
		last_vel_change_time_ = now;
	}

	const bool vel_timed_out = (now - last_vel_change_time_) > VEL_CMD_TIMEOUT;
	const ControlType mode = current_control_type.load();

	bool pos_too_far = false;
	for (int i = 0; i < 6; i++) {
		if (std::abs(joint_position_command_[i] - joint_position_[i]) > MAX_POS_DIFF) {
			pos_too_far = true;
			break;
		}
	}

	if (mode == ControlType::posvel ||
	    (mode == ControlType::position && !pos_too_far)) {
		std::lock_guard<std::mutex> lock(CAN_driver::arm_driver.m_write);
		for (int i = 0; i < 4; i++) {
			const double vel = vel_timed_out ? 0.0 : joint_velocities_command_[i];
			CAN_vars::joints[i].moveSetpoint.position_deg =
			    joint_position_command_[i] * 180.0f / M_PI;
			CAN_vars::joints[i].moveSetpoint.velocity_deg_s = vel * 180.0f / M_PI;
			CAN_vars::joints[i].moveSetpoint.torque_Nm = 0x02fa;
			CAN_vars::joints[i].moveSetpoint.acceleration_deg_ss = 0xffff;
		}
		for (int i = 4; i < 6; i++) {
			const double vel = vel_timed_out ? 0.0 : joint_velocities_command_[i];
			CAN_vars::joints[i].moveSetpointDiff.position_deg =
			    joint_position_command_[i] * 180.0f / M_PI;
			CAN_vars::joints[i].moveSetpointDiff.velocity_deg_s = vel * 180.0f / M_PI;
			CAN_vars::joints[i].moveSetpointDiff.torque_Nm = 0x02fa;
			CAN_vars::joints[i].moveSetpointDiff.acceleration_deg_ss = 0xffff;
		}

		// Flip joint 1 (base)
		CAN_vars::joints[0].moveSetpoint.position_deg =
		    -CAN_vars::joints[0].moveSetpoint.position_deg;
		CAN_vars::joints[0].moveSetpoint.velocity_deg_s =
		    -CAN_vars::joints[0].moveSetpoint.velocity_deg_s;

		writer = std::async(std::launch::async, [mode] {
			CAN_driver::arm_write(mode);
		});
	}

	return return_type::OK;
}

void ArmSystem::zero_commands() {
	std::fill(joint_velocities_command_.begin(), joint_velocities_command_.end(), 0.0);
	std::fill(last_vel_cmd_.begin(), last_vel_cmd_.end(), 0.0);
	joint_position_command_ = joint_position_;
	last_vel_change_time_   = std::chrono::steady_clock::now();
}

CallbackReturn ArmSystem::on_activate(const rclcpp_lifecycle::State &) {
	zero_commands();
	was_online_ = false;
	return CallbackReturn::SUCCESS;
}

CallbackReturn ArmSystem::on_deactivate(const rclcpp_lifecycle::State &) {
	zero_commands();
	return CallbackReturn::SUCCESS;
}

ArmSystem::~ArmSystem() {
	CAN_driver::close(&CAN_driver::arm_driver);
}

} // namespace kalman_arm_controller

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(
    kalman_arm_controller::ArmSystem, hardware_interface::SystemInterface
)
