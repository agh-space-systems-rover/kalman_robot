#include "kalman_arm_controller/can_libs/can_driver.hpp"
#include "kalman_arm_controller/can_libs/arm_config.hpp"
#include "kalman_arm_controller/can_libs/can_handlers.hpp"
#include "kalman_arm_controller/can_libs/can_messages.hpp"
#include "kalman_arm_controller/can_libs/can_vars.hpp"
#include "rclcpp/rclcpp.hpp"
#include <cerrno>
#include <cstring>
#include <mutex>
#include <poll.h>

CAN_driver::DriverVars_t CAN_driver::arm_driver = {};

/**
 * @brief Initialize the CAN driver.
 *
 * Initializes the CAN driver and binds the socket to the can0 interface
 *
 * @return int 0 on success, 1 on failure
 */
extern "C" {
int CAN_driver::init(DriverVars_t *driver_vars, const char *can_interface) {
	printf("In CAN_driver::init\r\n");

	// Load default configuration
	arm_config::load_default_config();

	// Get socket connection
	if ((driver_vars->sock = socket(PF_CAN, SOCK_RAW, CAN_RAW)) < 0) {
		perror("Socket");
		return 1;
	}

	// Enable FD frames
	int enable_fd_frames = 1;
	setsockopt(
	    driver_vars->sock,
	    SOL_CAN_RAW,
	    CAN_RAW_FD_FRAMES,
	    &enable_fd_frames,
	    sizeof(enable_fd_frames)
	);

	// Set up the can interface
	strcpy(driver_vars->ifr.ifr_name, can_interface);
	ioctl(driver_vars->sock, SIOCGIFINDEX, &driver_vars->ifr);

	driver_vars->addr.can_family  = AF_CAN;
	driver_vars->addr.can_ifindex = driver_vars->ifr.ifr_ifindex;

	// Bind the socket
	if (bind(
	        driver_vars->sock,
	        (struct sockaddr *)&driver_vars->addr,
	        sizeof(driver_vars->addr)
	    ) < 0) {
		perror("Bind");
		return 1;
	}

	// Set timeout for reading
	struct timeval tv;
	tv.tv_sec  = 0;
	tv.tv_usec = 1;
	setsockopt(
	    driver_vars->sock, SOL_SOCKET, SO_RCVTIMEO, (const char *)&tv, sizeof tv
	);

	printf("Finished CAN init! \r\n");
	return 0;
}
}
int CAN_driver::startArmRead() {
	arm_driver.reader = std::thread(CAN_driver::armRead);
	return 0;
}

int CAN_driver::armRead() {
	while (arm_driver.should_run) {
		struct canfd_frame frame = {};
		ssize_t num_bytes =
		    recv(arm_driver.sock, &frame, sizeof(frame), MSG_DONTWAIT | MSG_TRUNC);

		if (num_bytes < 0) {
			if (errno == EAGAIN || errno == EWOULDBLOCK) {
				// there was nothing to read (recv MSG_DONTWAIT flag docs)
				std::this_thread::sleep_for(std::chrono::milliseconds{1});
				continue;
			} else {
				RCLCPP_FATAL(
				    rclcpp::get_logger("my_logger"),
				    "CAN_driver::armRead: recv failed due to: %s\r\n",
				    std::strerror(errno)
				);
				exit(EXIT_FAILURE);
			}
		}

		// SocketCAN delivers either a complete classical or a complete FD frame.
		// MSG_TRUNC also exposes oversized datagrams instead of accepting a prefix.
		if ((num_bytes != CAN_MTU && num_bytes != CANFD_MTU) ||
		    (num_bytes == CAN_MTU && frame.len > CAN_MAX_DLEN) ||
		    frame.len > CANFD_MAX_DLEN) {
			continue;
		}

		// We don't need to lock the recv invocation
		std::lock_guard<std::mutex> lock(arm_driver.m_read); // Yay for RAII
		if (handle_frame(frame, &CAN_handlers::HANDLES) == 0) {
			CAN_vars::update_joint_status();
		}
	}
	return 0;
}

/**
 * @brief Handle a received frame.
 *
 * Decodes the frame and calls the appropriate handler function.
 *
 * @param frame The frame to handle
 * @return int 0 on success, 1 on failure
 */
int CAN_driver::handle_frame(
    canfd_frame                                         frame,
    const std::unordered_map<uint8_t, canCmdHandler_t> *handles
) {
	// This protocol uses only standard data frames with joint IDs 1 through 6.
	if (!handles || (frame.can_id & ~CAN_SFF_MASK) != 0 ||
	    frame.len > CANFD_MAX_DLEN) {
		return 1;
	}
	const auto joint_id = frame.can_id >> 7;
	const auto command = static_cast<uint8_t>(frame.can_id & 0x7f);
	if (joint_id < 1 || joint_id > 6) {
		return 1;
	}
	try {
		const auto handler = handles->find(command);
		if (handler == handles->end() || !handler->second.func ||
		    frame.len != handler->second.len) {
			return 1;
		}
		return handler->second.func(frame.can_id, frame.data, frame.len);
	} catch (const std::exception &e) {
		RCLCPP_INFO(
		    rclcpp::get_logger("my_logger"),
		    "Caught exception: %s\r\n",
		    e.what()
		);
		return 1;
	}
	return 0;
}

int CAN_driver::arm_write(ControlType controlType) {
	std::lock_guard<std::mutex> lock(CAN_driver::arm_driver.m_write);

	CAN_vars::update_joint_setpoint();
	write_control_type(controlType);
	std::this_thread::sleep_for(std::chrono::microseconds(1000));

	// Write data from global joints
	for (int i = 0; i < 6; i++) {
		switch (controlType) {
		case ControlType::position:
			write_joint_setpoint(i);
			break;

		case ControlType::posvel:
			write_joint_posvel(i);
			break;
		}
		std::this_thread::sleep_for(std::chrono::microseconds(1000));
	}

	return 0;
}

int CAN_driver::write_control_type(ControlType controlType) {
	jointCmdControlType_t data;
	switch (controlType) {
	case ControlType::position:
		data.controlMode = controlMode_t::CONTROL_MODE_POSITION;
		break;

	case ControlType::posvel:
		data.controlMode = controlMode_t::CONTROL_MODE_LEGACY;
		break;
	}

	uint16_t can_id = CMD_CONTROL_TYPE;
	return write_data(
	    &arm_driver, can_id, (uint8_t *)&data, LEN_CMD_CONTROL_TYPE
	);
}

int CAN_driver::write_joint_setpoint(uint8_t joint_id) {
	// Write data from a single joint
	joint_id += 1;

	uint16_t can_id = (joint_id << 7) + CMD_SETPOINT;
	if (1 <= joint_id && joint_id <= 6) {
		return write_data(
		    &arm_driver,
		    can_id,
		    (uint8_t *)&CAN_vars::joints[joint_id - 1].setpoint,
		    sizeof(jointCmdSetpoint_t)
		);
	}
	return 1;
}

int CAN_driver::write_joint_posvel(uint8_t joint_id) {
	joint_id += 1;

	uint16_t can_id = (joint_id << 7) + CMD_VELOCITY;
	if (1 <= joint_id && joint_id <= 6) {
		return write_data(
		    &arm_driver,
		    can_id,
		    (uint8_t *)&CAN_vars::joints[joint_id - 1].velSetpoint,
		    sizeof(jointCmdVelocity_t)
		);
	}
	return 1;
}

extern "C" {
int CAN_driver::write_gripper_position(
    DriverVars_t *driver_vars, uint16_t position
) {
	cmdSetGripper_t data;
	data.gripperPosition = position;
	uint16_t can_id      = CMD_SET_GRIPPER;
	return write_data(
	    driver_vars, can_id, (uint8_t *)&data, LEN_CMD_SET_GRIPPER
	);
}

int CAN_driver::write_fastclick(DriverVars_t *driver_vars, uint8_t position) {
	cmdSetFastclick_t data;
	data.position   = position;
	uint16_t can_id = CMD_SET_FASTCLICK;
	return write_data(
	    driver_vars, can_id, (uint8_t *)&data, LEN_CMD_SET_FASTCLICK
	);
}
}

int CAN_driver::write_data(
    DriverVars_t *driver_vars, uint16_t can_id, uint8_t *data, uint8_t len
) {
	struct canfd_frame frame;
	frame.can_id = can_id;
	frame.len    = len;
	frame.flags  = 0;
	memcpy(frame.data, data, len);
	if (::write(driver_vars->sock, &frame, sizeof(frame)) < 0) {
		perror("Write");
		return 1;
	}
	return 0;
}

int CAN_driver::close(DriverVars_t *driver_vars) {
	driver_vars->should_run = false;
	if (driver_vars->reader.joinable()) {
        driver_vars->reader.join();
    }
    if (driver_vars->sock >= 0) {
        return (::close(driver_vars->sock) < 0);
    }
	return (::close(driver_vars->sock) < 0);
}
