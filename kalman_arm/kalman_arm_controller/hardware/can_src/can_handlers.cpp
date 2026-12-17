#include "kalman_arm_controller/can_libs/can_handlers.hpp"
#include "kalman_arm_controller/can_libs/can_messages.hpp"
#include "kalman_arm_controller/can_libs/can_vars.hpp"
#include <cstring>
#include <linux/can.h>

#define UNUSED(x) (void)(x)

namespace CAN_handlers {
// Define the command handler array
const std::unordered_map<uint8_t, canCmdHandler_t> HANDLES = {
    {CMD_JOINT_STATUS,
     {CMD_JOINT_STATUS, sizeof(jointMotorStatus_t), handle_joint_status}},
    {CMD_JOINT_FAST_STATUS,
     {CMD_JOINT_FAST_STATUS,
      sizeof(jointMotorFastStatus_t),
      handle_joint_fast_status}}
};

/**
 * @brief Handle the joint status command.
 *
 * Updates the global joint status.
 */
int handle_joint_status(uint32_t identifier, uint8_t *data, uint8_t len) {
	const auto joint_id = identifier >> 7;
	if ((identifier & ~CAN_SFF_MASK) != 0 || joint_id < 1 || joint_id > 6 ||
	    (identifier & 0x7f) != CMD_JOINT_STATUS || !data ||
	    len != sizeof(jointMotorStatus_t)) {
		return 1;
	}

	// Update the joint status
	std::memcpy(&CAN_vars::joints[joint_id - 1].status, data, sizeof(jointMotorStatus_t));
	return 0;
}

/**
 * @brief Handle the joint fast status (pos and vel) command.
 *
 * Updates the global joint fast status.
 */
int handle_joint_fast_status(uint32_t identifier, uint8_t *data, uint8_t len) {
	const auto joint_id = identifier >> 7;
	if ((identifier & ~CAN_SFF_MASK) != 0 || joint_id < 1 || joint_id > 6 ||
	    (identifier & 0x7f) != CMD_JOINT_FAST_STATUS || !data ||
	    len != sizeof(jointMotorFastStatus_t)) {
		return 1;
	}

	std::memcpy(&CAN_vars::joints[joint_id - 1].fastStatus, data,
	            sizeof(jointMotorFastStatus_t));
	CAN_vars::received_joint_status[joint_id - 1] = true;
	CAN_vars::last_joint_status_time[joint_id - 1] =
	    std::chrono::steady_clock::now();
	return 0;
}

int handle_gripper_status(uint32_t identifier, uint8_t *data, uint8_t len) {
	UNUSED(identifier);
	if (!data || len != sizeof(CAN_vars::gripper_position)) {
		return 1;
	}
	std::memcpy(&CAN_vars::gripper_position, data, sizeof(CAN_vars::gripper_position));
	return 0;
}

} // namespace CAN_handlers
