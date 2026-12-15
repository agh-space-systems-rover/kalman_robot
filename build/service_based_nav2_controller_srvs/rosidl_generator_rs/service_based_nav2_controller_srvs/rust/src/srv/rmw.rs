#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};



#[link(name = "service_based_nav2_controller_srvs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__service_based_nav2_controller_srvs__srv__ComputeVelocityCommands_Request() -> *const std::ffi::c_void;
}

#[link(name = "service_based_nav2_controller_srvs__rosidl_generator_c")]
extern "C" {
    fn service_based_nav2_controller_srvs__srv__ComputeVelocityCommands_Request__init(msg: *mut ComputeVelocityCommands_Request) -> bool;
    fn service_based_nav2_controller_srvs__srv__ComputeVelocityCommands_Request__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<ComputeVelocityCommands_Request>, size: usize) -> bool;
    fn service_based_nav2_controller_srvs__srv__ComputeVelocityCommands_Request__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<ComputeVelocityCommands_Request>);
    fn service_based_nav2_controller_srvs__srv__ComputeVelocityCommands_Request__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<ComputeVelocityCommands_Request>, out_seq: *mut rosidl_runtime_rs::Sequence<ComputeVelocityCommands_Request>) -> bool;
}

// Corresponds to service_based_nav2_controller_srvs__srv__ComputeVelocityCommands_Request
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct ComputeVelocityCommands_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub pose: geometry_msgs::msg::rmw::PoseStamped,


    // This member is not documented.
    #[allow(missing_docs)]
    pub velocity: geometry_msgs::msg::rmw::Twist,


    // This member is not documented.
    #[allow(missing_docs)]
    pub path: nav_msgs::msg::rmw::Path,

}



impl Default for ComputeVelocityCommands_Request {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !service_based_nav2_controller_srvs__srv__ComputeVelocityCommands_Request__init(&mut msg as *mut _) {
        panic!("Call to service_based_nav2_controller_srvs__srv__ComputeVelocityCommands_Request__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for ComputeVelocityCommands_Request {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { service_based_nav2_controller_srvs__srv__ComputeVelocityCommands_Request__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { service_based_nav2_controller_srvs__srv__ComputeVelocityCommands_Request__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { service_based_nav2_controller_srvs__srv__ComputeVelocityCommands_Request__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for ComputeVelocityCommands_Request {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for ComputeVelocityCommands_Request where Self: Sized {
  const TYPE_NAME: &'static str = "service_based_nav2_controller_srvs/srv/ComputeVelocityCommands_Request";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__service_based_nav2_controller_srvs__srv__ComputeVelocityCommands_Request() }
  }
}


#[link(name = "service_based_nav2_controller_srvs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__service_based_nav2_controller_srvs__srv__ComputeVelocityCommands_Response() -> *const std::ffi::c_void;
}

#[link(name = "service_based_nav2_controller_srvs__rosidl_generator_c")]
extern "C" {
    fn service_based_nav2_controller_srvs__srv__ComputeVelocityCommands_Response__init(msg: *mut ComputeVelocityCommands_Response) -> bool;
    fn service_based_nav2_controller_srvs__srv__ComputeVelocityCommands_Response__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<ComputeVelocityCommands_Response>, size: usize) -> bool;
    fn service_based_nav2_controller_srvs__srv__ComputeVelocityCommands_Response__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<ComputeVelocityCommands_Response>);
    fn service_based_nav2_controller_srvs__srv__ComputeVelocityCommands_Response__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<ComputeVelocityCommands_Response>, out_seq: *mut rosidl_runtime_rs::Sequence<ComputeVelocityCommands_Response>) -> bool;
}

// Corresponds to service_based_nav2_controller_srvs__srv__ComputeVelocityCommands_Response
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct ComputeVelocityCommands_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub cmd_vel: geometry_msgs::msg::rmw::TwistStamped,

}



impl Default for ComputeVelocityCommands_Response {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !service_based_nav2_controller_srvs__srv__ComputeVelocityCommands_Response__init(&mut msg as *mut _) {
        panic!("Call to service_based_nav2_controller_srvs__srv__ComputeVelocityCommands_Response__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for ComputeVelocityCommands_Response {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { service_based_nav2_controller_srvs__srv__ComputeVelocityCommands_Response__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { service_based_nav2_controller_srvs__srv__ComputeVelocityCommands_Response__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { service_based_nav2_controller_srvs__srv__ComputeVelocityCommands_Response__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for ComputeVelocityCommands_Response {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for ComputeVelocityCommands_Response where Self: Sized {
  const TYPE_NAME: &'static str = "service_based_nav2_controller_srvs/srv/ComputeVelocityCommands_Response";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__service_based_nav2_controller_srvs__srv__ComputeVelocityCommands_Response() }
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


