#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};


#[link(name = "unity_rs_publisher_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__unity_rs_publisher_msgs__msg__CameraMetadata() -> *const std::ffi::c_void;
}

#[link(name = "unity_rs_publisher_msgs__rosidl_generator_c")]
extern "C" {
    fn unity_rs_publisher_msgs__msg__CameraMetadata__init(msg: *mut CameraMetadata) -> bool;
    fn unity_rs_publisher_msgs__msg__CameraMetadata__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<CameraMetadata>, size: usize) -> bool;
    fn unity_rs_publisher_msgs__msg__CameraMetadata__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<CameraMetadata>);
    fn unity_rs_publisher_msgs__msg__CameraMetadata__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<CameraMetadata>, out_seq: *mut rosidl_runtime_rs::Sequence<CameraMetadata>) -> bool;
}

// Corresponds to unity_rs_publisher_msgs__msg__CameraMetadata
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct CameraMetadata {

    // This member is not documented.
    #[allow(missing_docs)]
    pub width: u32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub height: u32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub depth_min: f32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub depth_max: f32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub fx: f32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub fy: f32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub cx: f32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub cy: f32,

}



impl Default for CameraMetadata {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !unity_rs_publisher_msgs__msg__CameraMetadata__init(&mut msg as *mut _) {
        panic!("Call to unity_rs_publisher_msgs__msg__CameraMetadata__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for CameraMetadata {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { unity_rs_publisher_msgs__msg__CameraMetadata__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { unity_rs_publisher_msgs__msg__CameraMetadata__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { unity_rs_publisher_msgs__msg__CameraMetadata__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for CameraMetadata {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for CameraMetadata where Self: Sized {
  const TYPE_NAME: &'static str = "unity_rs_publisher_msgs/msg/CameraMetadata";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__unity_rs_publisher_msgs__msg__CameraMetadata() }
  }
}


