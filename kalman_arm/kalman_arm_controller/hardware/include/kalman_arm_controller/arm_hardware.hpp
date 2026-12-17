#ifndef KALMAN_ARM_CONTROLLER__ARM_HARDWARE_HPP_
#define KALMAN_ARM_CONTROLLER__ARM_HARDWARE_HPP_

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/u_int16.hpp"
#include "std_msgs/msg/u_int8.hpp"
#include <future>
#include <string>
#include <unordered_map>
#include <vector>
#include <atomic>
#include <chrono>

#include "can_libs/can_types.hpp"

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"

using hardware_interface::return_type;

namespace kalman_arm_controller {
using CallbackReturn =
    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

class ArmSystem : public hardware_interface::SystemInterface {
public:
	CallbackReturn
	on_init(const hardware_interface::HardwareInfo &info) override;

	std::vector<hardware_interface::StateInterface>
	export_state_interfaces() override;

	std::vector<hardware_interface::CommandInterface>
	export_command_interfaces() override;

	hardware_interface::return_type read(const rclcpp::Time &time, const rclcpp::Duration &period) override;

	hardware_interface::return_type write(
	    const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/
	) override;

	~ArmSystem() override;

	CallbackReturn on_activate(const rclcpp_lifecycle::State &previous_state) override;
	CallbackReturn on_deactivate(const rclcpp_lifecycle::State &previous_state) override;
protected:
	void zero_commands();

	bool                     was_online_{false};
	std::vector<double>      last_vel_cmd_;
	std::chrono::steady_clock::time_point last_vel_change_time_{};
	/// The size of this vector is (standard_interfaces_.size() x nr_joints)
	std::vector<double> joint_position_command_;
	std::vector<double> joint_velocities_command_;
	std::vector<double> joint_position_;
	std::vector<double> joint_velocities_;

	bool already_read_ = false;

	rclcpp::Node::SharedPtr node_;
	rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr
	    control_type_subscriber_;

	std::future<void> writer;

	std::future<void> node_future_;

	std::atomic<ControlType> current_control_type{ControlType::posvel};

	std::unordered_map<std::string, std::vector<std::string>> joint_interfaces =
	    {{"position", {}}, {"velocity", {}}};

	return_type read_joint_states();
	return_type write_joint_commands();
};

} // namespace kalman_arm_controller

#endif // KALMAN_ARM_CONTROLLER__ARM_HARDWARE_HPP_
