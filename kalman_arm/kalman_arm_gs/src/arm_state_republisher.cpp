#include "builtin_interfaces/msg/time.hpp"
#include "kalman_interfaces/msg/arm_state.hpp"
#include "kalman_interfaces/msg/master_message.hpp"
#include "kdl/chain.hpp"
#include "kdl/chainjnttojacdotsolver.hpp"
#include "kdl/jacobian.hpp"
#include "kdl/jntarray.hpp"
#include "kdl/tree.hpp"
#include "kdl_parser/kdl_parser.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include "std_msgs/msg/int8.hpp"
#include <Eigen/SVD>
#include <kdl/chainjnttojacsolver.hpp>
#include <limits>
#include <memory>
#include <rclcpp/logging.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/subscription.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/detail/string__struct.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/string.hpp>

class ArmStateRepublisher : public rclcpp::Node {
public:
	ArmStateRepublisher() : Node("arm_state_republisher") {
		this->declare_parameter<double>("rate", 10.0);
		this->get_parameter("rate", rate_);

		last_time_ = rclcpp::Clock().now();

		joint_state_pub_ = this->create_publisher<sensor_msgs::msg::JointState>(
		    "/arm_controllers/joint_states", 10
		);

		condition_number_pub_ = this->create_publisher<std_msgs::msg::Float32>(
		    "/station/arm/condition_number", 10
		);

		arm_state_sub_ =
		    this->create_subscription<kalman_interfaces::msg::ArmState>(
		        "arm_state",
		        10,
		        [this](kalman_interfaces::msg::ArmState::SharedPtr msg) {
			        sub_callback(msg);
		        }
		    );

		auto qos =
		    rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();

		urdf_sub_ = this->create_subscription<std_msgs::msg::String>(
		    "/robot_description",
		    qos,
		    [this](const std_msgs::msg::String::SharedPtr msg) {
			    urdf_callback(msg);
		    }
		);
	}

private:
	void sub_callback(const kalman_interfaces::msg::ArmState::SharedPtr msg) {
		auto now = rclcpp::Clock().now();
		if (now - last_time_ > rclcpp::Duration::from_seconds(1.0 / rate_)) {
			last_time_     = now;
			auto joint_msg = sensor_msgs::msg::JointState();

			joint_msg.header.stamp = now;

			joint_msg.name = {
			    "arm_joint_1",
			    "arm_joint_2",
			    "arm_joint_3",
			    "arm_joint_4",
			    "arm_joint_5",
			    "arm_joint_6",
			    "arm_joint_jaw"
			};
			joint_msg.position.resize(7, 0);
			joint_msg.position[0] = msg->joint_1;
			joint_msg.position[1] = msg->joint_2;
			joint_msg.position[2] = msg->joint_3;
			joint_msg.position[3] = msg->joint_4;
			joint_msg.position[4] = msg->joint_5;
			joint_msg.position[5] = msg->joint_6;
			joint_msg.position[6] = 0;

			joint_state_pub_->publish(joint_msg);

			if (is_kdl_ready_) {
				std_msgs::msg::Float32 cond_msg;
				cond_msg.data = 1.0 / get_condition_number(joint_msg);
				condition_number_pub_->publish(cond_msg);
			}
		}
	}

	void urdf_callback(const std_msgs::msg::String::SharedPtr msg) {
		KDL::Tree tree;
		if (!kdl_parser::treeFromString(msg->data, tree)) {
			RCLCPP_ERROR(
			    this->get_logger(),
			    "Couldn't parse the URDF tree in arm_state_republisher.cpp"
			);
			return;
		}
		if (!tree.getChain("arm_link", "arm_link_end", kdl_chain_)) {
			RCLCPP_ERROR(
			    this->get_logger(),
			    "Couldn't get the KDL chain in arm_state_republisher.cpp"
			);
			return;
		}

		jac_solver_   = std::make_unique<KDL::ChainJntToJacSolver>(kdl_chain_);
		is_kdl_ready_ = true;
	}

	float
	get_condition_number(const sensor_msgs::msg::JointState &joint_state) {
		Eigen::Matrix<double, 6, 6> jacobian;
		if (!is_kdl_ready_) {
			return 0.0f;
		}
		for (size_t i = 0; i < 6; i++) {
			_q(i) = joint_state.position[i];
		}
		jac_solver_->JntToJac(_q, _kdl_jac);
		jacobian = _kdl_jac.data;

		Eigen::JacobiSVD<Eigen::Matrix<double, 6, 6>> svd(jacobian);
		const auto &singular_values = svd.singularValues();

		constexpr double EPS              = 1e-12;
		constexpr int    MIN_REQUIRED_SVs = 6;

		// Check if we have enough singular values
		if (singular_values.size() < MIN_REQUIRED_SVs) {
			RCLCPP_ERROR(
			    this->get_logger(),
			    "Singular value decomposition produced less than %d "
			    "singular "
			    "values",
			    MIN_REQUIRED_SVs
			);
			return std::numeric_limits<float>::quiet_NaN();
		}

		double minimum = singular_values[5]; // Largest index corresponds to
		                                     // smallest singular value
		if (minimum < EPS) {
			return std::numeric_limits<
			    float>::infinity(); // Condition number tends toward infinity
		}

		return singular_values[0] / minimum;
	}

	double       rate_;
	rclcpp::Time last_time_;
	rclcpp::Subscription<kalman_interfaces::msg::ArmState>::SharedPtr
	                                                           arm_state_sub_;
	rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
	rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr condition_number_pub_;
	rclcpp::Subscription<std_msgs::msg::String>::SharedPtr urdf_sub_;

	KDL::Chain                                kdl_chain_;
	std::unique_ptr<KDL::ChainJntToJacSolver> jac_solver_;

	bool is_kdl_ready_ = false;

	KDL::JntArray _q       = KDL::JntArray(6);
	KDL::Jacobian _kdl_jac = KDL::Jacobian(6);
};

int main(int argc, char *argv[]) {
	rclcpp::init(argc, argv);
	auto node = std::make_shared<ArmStateRepublisher>();
	rclcpp::spin(node);
	rclcpp::shutdown();
	return 0;
}
