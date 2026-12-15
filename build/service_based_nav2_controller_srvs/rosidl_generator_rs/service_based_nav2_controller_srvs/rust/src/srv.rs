#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};




// Corresponds to service_based_nav2_controller_srvs__srv__ComputeVelocityCommands_Request

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct ComputeVelocityCommands_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub pose: geometry_msgs::msg::PoseStamped,


    // This member is not documented.
    #[allow(missing_docs)]
    pub velocity: geometry_msgs::msg::Twist,


    // This member is not documented.
    #[allow(missing_docs)]
    pub path: nav_msgs::msg::Path,

}



impl Default for ComputeVelocityCommands_Request {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::ComputeVelocityCommands_Request::default())
  }
}

impl rosidl_runtime_rs::Message for ComputeVelocityCommands_Request {
  type RmwMsg = super::srv::rmw::ComputeVelocityCommands_Request;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        pose: geometry_msgs::msg::PoseStamped::into_rmw_message(std::borrow::Cow::Owned(msg.pose)).into_owned(),
        velocity: geometry_msgs::msg::Twist::into_rmw_message(std::borrow::Cow::Owned(msg.velocity)).into_owned(),
        path: nav_msgs::msg::Path::into_rmw_message(std::borrow::Cow::Owned(msg.path)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        pose: geometry_msgs::msg::PoseStamped::into_rmw_message(std::borrow::Cow::Borrowed(&msg.pose)).into_owned(),
        velocity: geometry_msgs::msg::Twist::into_rmw_message(std::borrow::Cow::Borrowed(&msg.velocity)).into_owned(),
        path: nav_msgs::msg::Path::into_rmw_message(std::borrow::Cow::Borrowed(&msg.path)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      pose: geometry_msgs::msg::PoseStamped::from_rmw_message(msg.pose),
      velocity: geometry_msgs::msg::Twist::from_rmw_message(msg.velocity),
      path: nav_msgs::msg::Path::from_rmw_message(msg.path),
    }
  }
}


// Corresponds to service_based_nav2_controller_srvs__srv__ComputeVelocityCommands_Response

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct ComputeVelocityCommands_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub cmd_vel: geometry_msgs::msg::TwistStamped,

}



impl Default for ComputeVelocityCommands_Response {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::ComputeVelocityCommands_Response::default())
  }
}

impl rosidl_runtime_rs::Message for ComputeVelocityCommands_Response {
  type RmwMsg = super::srv::rmw::ComputeVelocityCommands_Response;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        cmd_vel: geometry_msgs::msg::TwistStamped::into_rmw_message(std::borrow::Cow::Owned(msg.cmd_vel)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        cmd_vel: geometry_msgs::msg::TwistStamped::into_rmw_message(std::borrow::Cow::Borrowed(&msg.cmd_vel)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      cmd_vel: geometry_msgs::msg::TwistStamped::from_rmw_message(msg.cmd_vel),
    }
  }
}






#[link(name = "service_based_nav2_controller_srvs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_service_type_support_handle__service_based_nav2_controller_srvs__srv__ComputeVelocityCommands() -> *const std::ffi::c_void;
}

// Corresponds to service_based_nav2_controller_srvs__srv__ComputeVelocityCommands
#[allow(missing_docs, non_camel_case_types)]
pub struct ComputeVelocityCommands;

impl rosidl_runtime_rs::Service for ComputeVelocityCommands {
    type Request = ComputeVelocityCommands_Request;
    type Response = ComputeVelocityCommands_Response;

    fn get_type_support() -> *const std::ffi::c_void {
        // SAFETY: No preconditions for this function.
        unsafe { rosidl_typesupport_c__get_service_type_support_handle__service_based_nav2_controller_srvs__srv__ComputeVelocityCommands() }
    }
}


