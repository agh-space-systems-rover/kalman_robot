
#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__ArmGotoJointPose_Goal() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__action__ArmGotoJointPose_Goal__init(msg: *mut ArmGotoJointPose_Goal) -> bool;
    fn kalman_interfaces__action__ArmGotoJointPose_Goal__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<ArmGotoJointPose_Goal>, size: usize) -> bool;
    fn kalman_interfaces__action__ArmGotoJointPose_Goal__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<ArmGotoJointPose_Goal>);
    fn kalman_interfaces__action__ArmGotoJointPose_Goal__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<ArmGotoJointPose_Goal>, out_seq: *mut rosidl_runtime_rs::Sequence<ArmGotoJointPose_Goal>) -> bool;
}

// Corresponds to kalman_interfaces__action__ArmGotoJointPose_Goal
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct ArmGotoJointPose_Goal {

    // This member is not documented.
    #[allow(missing_docs)]
    pub target_pos: super::super::msg::rmw::ArmValues,


    // This member is not documented.
    #[allow(missing_docs)]
    pub ignore_mask: u8,

}



impl Default for ArmGotoJointPose_Goal {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__action__ArmGotoJointPose_Goal__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__action__ArmGotoJointPose_Goal__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for ArmGotoJointPose_Goal {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__ArmGotoJointPose_Goal__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__ArmGotoJointPose_Goal__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__ArmGotoJointPose_Goal__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for ArmGotoJointPose_Goal {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for ArmGotoJointPose_Goal where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/action/ArmGotoJointPose_Goal";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__ArmGotoJointPose_Goal() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__ArmGotoJointPose_Result() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__action__ArmGotoJointPose_Result__init(msg: *mut ArmGotoJointPose_Result) -> bool;
    fn kalman_interfaces__action__ArmGotoJointPose_Result__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<ArmGotoJointPose_Result>, size: usize) -> bool;
    fn kalman_interfaces__action__ArmGotoJointPose_Result__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<ArmGotoJointPose_Result>);
    fn kalman_interfaces__action__ArmGotoJointPose_Result__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<ArmGotoJointPose_Result>, out_seq: *mut rosidl_runtime_rs::Sequence<ArmGotoJointPose_Result>) -> bool;
}

// Corresponds to kalman_interfaces__action__ArmGotoJointPose_Result
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct ArmGotoJointPose_Result {

    // This member is not documented.
    #[allow(missing_docs)]
    pub structure_needs_at_least_one_member: u8,

}



impl Default for ArmGotoJointPose_Result {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__action__ArmGotoJointPose_Result__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__action__ArmGotoJointPose_Result__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for ArmGotoJointPose_Result {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__ArmGotoJointPose_Result__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__ArmGotoJointPose_Result__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__ArmGotoJointPose_Result__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for ArmGotoJointPose_Result {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for ArmGotoJointPose_Result where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/action/ArmGotoJointPose_Result";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__ArmGotoJointPose_Result() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__ArmGotoJointPose_Feedback() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__action__ArmGotoJointPose_Feedback__init(msg: *mut ArmGotoJointPose_Feedback) -> bool;
    fn kalman_interfaces__action__ArmGotoJointPose_Feedback__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<ArmGotoJointPose_Feedback>, size: usize) -> bool;
    fn kalman_interfaces__action__ArmGotoJointPose_Feedback__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<ArmGotoJointPose_Feedback>);
    fn kalman_interfaces__action__ArmGotoJointPose_Feedback__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<ArmGotoJointPose_Feedback>, out_seq: *mut rosidl_runtime_rs::Sequence<ArmGotoJointPose_Feedback>) -> bool;
}

// Corresponds to kalman_interfaces__action__ArmGotoJointPose_Feedback
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct ArmGotoJointPose_Feedback {

    // This member is not documented.
    #[allow(missing_docs)]
    pub current_pos: super::super::msg::rmw::ArmValues,

}



impl Default for ArmGotoJointPose_Feedback {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__action__ArmGotoJointPose_Feedback__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__action__ArmGotoJointPose_Feedback__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for ArmGotoJointPose_Feedback {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__ArmGotoJointPose_Feedback__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__ArmGotoJointPose_Feedback__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__ArmGotoJointPose_Feedback__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for ArmGotoJointPose_Feedback {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for ArmGotoJointPose_Feedback where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/action/ArmGotoJointPose_Feedback";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__ArmGotoJointPose_Feedback() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__ArmGotoJointPose_FeedbackMessage() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__action__ArmGotoJointPose_FeedbackMessage__init(msg: *mut ArmGotoJointPose_FeedbackMessage) -> bool;
    fn kalman_interfaces__action__ArmGotoJointPose_FeedbackMessage__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<ArmGotoJointPose_FeedbackMessage>, size: usize) -> bool;
    fn kalman_interfaces__action__ArmGotoJointPose_FeedbackMessage__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<ArmGotoJointPose_FeedbackMessage>);
    fn kalman_interfaces__action__ArmGotoJointPose_FeedbackMessage__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<ArmGotoJointPose_FeedbackMessage>, out_seq: *mut rosidl_runtime_rs::Sequence<ArmGotoJointPose_FeedbackMessage>) -> bool;
}

// Corresponds to kalman_interfaces__action__ArmGotoJointPose_FeedbackMessage
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct ArmGotoJointPose_FeedbackMessage {

    // This member is not documented.
    #[allow(missing_docs)]
    pub goal_id: unique_identifier_msgs::msg::rmw::UUID,


    // This member is not documented.
    #[allow(missing_docs)]
    pub feedback: super::super::action::rmw::ArmGotoJointPose_Feedback,

}



impl Default for ArmGotoJointPose_FeedbackMessage {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__action__ArmGotoJointPose_FeedbackMessage__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__action__ArmGotoJointPose_FeedbackMessage__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for ArmGotoJointPose_FeedbackMessage {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__ArmGotoJointPose_FeedbackMessage__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__ArmGotoJointPose_FeedbackMessage__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__ArmGotoJointPose_FeedbackMessage__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for ArmGotoJointPose_FeedbackMessage {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for ArmGotoJointPose_FeedbackMessage where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/action/ArmGotoJointPose_FeedbackMessage";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__ArmGotoJointPose_FeedbackMessage() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__MoveToPanelPose_Goal() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__action__MoveToPanelPose_Goal__init(msg: *mut MoveToPanelPose_Goal) -> bool;
    fn kalman_interfaces__action__MoveToPanelPose_Goal__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<MoveToPanelPose_Goal>, size: usize) -> bool;
    fn kalman_interfaces__action__MoveToPanelPose_Goal__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<MoveToPanelPose_Goal>);
    fn kalman_interfaces__action__MoveToPanelPose_Goal__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<MoveToPanelPose_Goal>, out_seq: *mut rosidl_runtime_rs::Sequence<MoveToPanelPose_Goal>) -> bool;
}

// Corresponds to kalman_interfaces__action__MoveToPanelPose_Goal
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct MoveToPanelPose_Goal {

    // This member is not documented.
    #[allow(missing_docs)]
    pub target_pose: geometry_msgs::msg::rmw::Pose,

}



impl Default for MoveToPanelPose_Goal {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__action__MoveToPanelPose_Goal__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__action__MoveToPanelPose_Goal__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for MoveToPanelPose_Goal {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__MoveToPanelPose_Goal__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__MoveToPanelPose_Goal__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__MoveToPanelPose_Goal__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for MoveToPanelPose_Goal {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for MoveToPanelPose_Goal where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/action/MoveToPanelPose_Goal";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__MoveToPanelPose_Goal() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__MoveToPanelPose_Result() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__action__MoveToPanelPose_Result__init(msg: *mut MoveToPanelPose_Result) -> bool;
    fn kalman_interfaces__action__MoveToPanelPose_Result__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<MoveToPanelPose_Result>, size: usize) -> bool;
    fn kalman_interfaces__action__MoveToPanelPose_Result__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<MoveToPanelPose_Result>);
    fn kalman_interfaces__action__MoveToPanelPose_Result__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<MoveToPanelPose_Result>, out_seq: *mut rosidl_runtime_rs::Sequence<MoveToPanelPose_Result>) -> bool;
}

// Corresponds to kalman_interfaces__action__MoveToPanelPose_Result
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct MoveToPanelPose_Result {

    // This member is not documented.
    #[allow(missing_docs)]
    pub result: bool,

}



impl Default for MoveToPanelPose_Result {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__action__MoveToPanelPose_Result__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__action__MoveToPanelPose_Result__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for MoveToPanelPose_Result {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__MoveToPanelPose_Result__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__MoveToPanelPose_Result__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__MoveToPanelPose_Result__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for MoveToPanelPose_Result {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for MoveToPanelPose_Result where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/action/MoveToPanelPose_Result";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__MoveToPanelPose_Result() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__MoveToPanelPose_Feedback() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__action__MoveToPanelPose_Feedback__init(msg: *mut MoveToPanelPose_Feedback) -> bool;
    fn kalman_interfaces__action__MoveToPanelPose_Feedback__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<MoveToPanelPose_Feedback>, size: usize) -> bool;
    fn kalman_interfaces__action__MoveToPanelPose_Feedback__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<MoveToPanelPose_Feedback>);
    fn kalman_interfaces__action__MoveToPanelPose_Feedback__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<MoveToPanelPose_Feedback>, out_seq: *mut rosidl_runtime_rs::Sequence<MoveToPanelPose_Feedback>) -> bool;
}

// Corresponds to kalman_interfaces__action__MoveToPanelPose_Feedback
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct MoveToPanelPose_Feedback {

    // This member is not documented.
    #[allow(missing_docs)]
    pub progress: rosidl_runtime_rs::String,

}



impl Default for MoveToPanelPose_Feedback {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__action__MoveToPanelPose_Feedback__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__action__MoveToPanelPose_Feedback__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for MoveToPanelPose_Feedback {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__MoveToPanelPose_Feedback__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__MoveToPanelPose_Feedback__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__MoveToPanelPose_Feedback__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for MoveToPanelPose_Feedback {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for MoveToPanelPose_Feedback where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/action/MoveToPanelPose_Feedback";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__MoveToPanelPose_Feedback() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__MoveToPanelPose_FeedbackMessage() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__action__MoveToPanelPose_FeedbackMessage__init(msg: *mut MoveToPanelPose_FeedbackMessage) -> bool;
    fn kalman_interfaces__action__MoveToPanelPose_FeedbackMessage__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<MoveToPanelPose_FeedbackMessage>, size: usize) -> bool;
    fn kalman_interfaces__action__MoveToPanelPose_FeedbackMessage__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<MoveToPanelPose_FeedbackMessage>);
    fn kalman_interfaces__action__MoveToPanelPose_FeedbackMessage__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<MoveToPanelPose_FeedbackMessage>, out_seq: *mut rosidl_runtime_rs::Sequence<MoveToPanelPose_FeedbackMessage>) -> bool;
}

// Corresponds to kalman_interfaces__action__MoveToPanelPose_FeedbackMessage
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct MoveToPanelPose_FeedbackMessage {

    // This member is not documented.
    #[allow(missing_docs)]
    pub goal_id: unique_identifier_msgs::msg::rmw::UUID,


    // This member is not documented.
    #[allow(missing_docs)]
    pub feedback: super::super::action::rmw::MoveToPanelPose_Feedback,

}



impl Default for MoveToPanelPose_FeedbackMessage {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__action__MoveToPanelPose_FeedbackMessage__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__action__MoveToPanelPose_FeedbackMessage__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for MoveToPanelPose_FeedbackMessage {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__MoveToPanelPose_FeedbackMessage__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__MoveToPanelPose_FeedbackMessage__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__MoveToPanelPose_FeedbackMessage__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for MoveToPanelPose_FeedbackMessage {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for MoveToPanelPose_FeedbackMessage where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/action/MoveToPanelPose_FeedbackMessage";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__MoveToPanelPose_FeedbackMessage() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorGpsArUcoSearch_Goal() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__action__SupervisorGpsArUcoSearch_Goal__init(msg: *mut SupervisorGpsArUcoSearch_Goal) -> bool;
    fn kalman_interfaces__action__SupervisorGpsArUcoSearch_Goal__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsArUcoSearch_Goal>, size: usize) -> bool;
    fn kalman_interfaces__action__SupervisorGpsArUcoSearch_Goal__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsArUcoSearch_Goal>);
    fn kalman_interfaces__action__SupervisorGpsArUcoSearch_Goal__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SupervisorGpsArUcoSearch_Goal>, out_seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsArUcoSearch_Goal>) -> bool;
}

// Corresponds to kalman_interfaces__action__SupervisorGpsArUcoSearch_Goal
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorGpsArUcoSearch_Goal {

    // This member is not documented.
    #[allow(missing_docs)]
    pub initial_location: geographic_msgs::msg::rmw::GeoPoint,


    // This member is not documented.
    #[allow(missing_docs)]
    pub marker_id: u16,

}



impl Default for SupervisorGpsArUcoSearch_Goal {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__action__SupervisorGpsArUcoSearch_Goal__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__action__SupervisorGpsArUcoSearch_Goal__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SupervisorGpsArUcoSearch_Goal {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsArUcoSearch_Goal__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsArUcoSearch_Goal__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsArUcoSearch_Goal__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SupervisorGpsArUcoSearch_Goal {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SupervisorGpsArUcoSearch_Goal where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/action/SupervisorGpsArUcoSearch_Goal";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorGpsArUcoSearch_Goal() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorGpsArUcoSearch_Result() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__action__SupervisorGpsArUcoSearch_Result__init(msg: *mut SupervisorGpsArUcoSearch_Result) -> bool;
    fn kalman_interfaces__action__SupervisorGpsArUcoSearch_Result__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsArUcoSearch_Result>, size: usize) -> bool;
    fn kalman_interfaces__action__SupervisorGpsArUcoSearch_Result__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsArUcoSearch_Result>);
    fn kalman_interfaces__action__SupervisorGpsArUcoSearch_Result__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SupervisorGpsArUcoSearch_Result>, out_seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsArUcoSearch_Result>) -> bool;
}

// Corresponds to kalman_interfaces__action__SupervisorGpsArUcoSearch_Result
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorGpsArUcoSearch_Result {

    // This member is not documented.
    #[allow(missing_docs)]
    pub structure_needs_at_least_one_member: u8,

}



impl Default for SupervisorGpsArUcoSearch_Result {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__action__SupervisorGpsArUcoSearch_Result__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__action__SupervisorGpsArUcoSearch_Result__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SupervisorGpsArUcoSearch_Result {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsArUcoSearch_Result__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsArUcoSearch_Result__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsArUcoSearch_Result__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SupervisorGpsArUcoSearch_Result {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SupervisorGpsArUcoSearch_Result where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/action/SupervisorGpsArUcoSearch_Result";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorGpsArUcoSearch_Result() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorGpsArUcoSearch_Feedback() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__action__SupervisorGpsArUcoSearch_Feedback__init(msg: *mut SupervisorGpsArUcoSearch_Feedback) -> bool;
    fn kalman_interfaces__action__SupervisorGpsArUcoSearch_Feedback__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsArUcoSearch_Feedback>, size: usize) -> bool;
    fn kalman_interfaces__action__SupervisorGpsArUcoSearch_Feedback__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsArUcoSearch_Feedback>);
    fn kalman_interfaces__action__SupervisorGpsArUcoSearch_Feedback__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SupervisorGpsArUcoSearch_Feedback>, out_seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsArUcoSearch_Feedback>) -> bool;
}

// Corresponds to kalman_interfaces__action__SupervisorGpsArUcoSearch_Feedback
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorGpsArUcoSearch_Feedback {

    // This member is not documented.
    #[allow(missing_docs)]
    pub state: rosidl_runtime_rs::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub marker_found: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub marker_location: geographic_msgs::msg::rmw::GeoPoint,

}



impl Default for SupervisorGpsArUcoSearch_Feedback {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__action__SupervisorGpsArUcoSearch_Feedback__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__action__SupervisorGpsArUcoSearch_Feedback__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SupervisorGpsArUcoSearch_Feedback {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsArUcoSearch_Feedback__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsArUcoSearch_Feedback__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsArUcoSearch_Feedback__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SupervisorGpsArUcoSearch_Feedback {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SupervisorGpsArUcoSearch_Feedback where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/action/SupervisorGpsArUcoSearch_Feedback";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorGpsArUcoSearch_Feedback() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorGpsArUcoSearch_FeedbackMessage() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__action__SupervisorGpsArUcoSearch_FeedbackMessage__init(msg: *mut SupervisorGpsArUcoSearch_FeedbackMessage) -> bool;
    fn kalman_interfaces__action__SupervisorGpsArUcoSearch_FeedbackMessage__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsArUcoSearch_FeedbackMessage>, size: usize) -> bool;
    fn kalman_interfaces__action__SupervisorGpsArUcoSearch_FeedbackMessage__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsArUcoSearch_FeedbackMessage>);
    fn kalman_interfaces__action__SupervisorGpsArUcoSearch_FeedbackMessage__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SupervisorGpsArUcoSearch_FeedbackMessage>, out_seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsArUcoSearch_FeedbackMessage>) -> bool;
}

// Corresponds to kalman_interfaces__action__SupervisorGpsArUcoSearch_FeedbackMessage
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorGpsArUcoSearch_FeedbackMessage {

    // This member is not documented.
    #[allow(missing_docs)]
    pub goal_id: unique_identifier_msgs::msg::rmw::UUID,


    // This member is not documented.
    #[allow(missing_docs)]
    pub feedback: super::super::action::rmw::SupervisorGpsArUcoSearch_Feedback,

}



impl Default for SupervisorGpsArUcoSearch_FeedbackMessage {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__action__SupervisorGpsArUcoSearch_FeedbackMessage__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__action__SupervisorGpsArUcoSearch_FeedbackMessage__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SupervisorGpsArUcoSearch_FeedbackMessage {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsArUcoSearch_FeedbackMessage__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsArUcoSearch_FeedbackMessage__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsArUcoSearch_FeedbackMessage__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SupervisorGpsArUcoSearch_FeedbackMessage {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SupervisorGpsArUcoSearch_FeedbackMessage where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/action/SupervisorGpsArUcoSearch_FeedbackMessage";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorGpsArUcoSearch_FeedbackMessage() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorGpsGoal_Goal() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__action__SupervisorGpsGoal_Goal__init(msg: *mut SupervisorGpsGoal_Goal) -> bool;
    fn kalman_interfaces__action__SupervisorGpsGoal_Goal__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsGoal_Goal>, size: usize) -> bool;
    fn kalman_interfaces__action__SupervisorGpsGoal_Goal__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsGoal_Goal>);
    fn kalman_interfaces__action__SupervisorGpsGoal_Goal__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SupervisorGpsGoal_Goal>, out_seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsGoal_Goal>) -> bool;
}

// Corresponds to kalman_interfaces__action__SupervisorGpsGoal_Goal
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorGpsGoal_Goal {

    // This member is not documented.
    #[allow(missing_docs)]
    pub location: geographic_msgs::msg::rmw::GeoPoint,

}



impl Default for SupervisorGpsGoal_Goal {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__action__SupervisorGpsGoal_Goal__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__action__SupervisorGpsGoal_Goal__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SupervisorGpsGoal_Goal {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsGoal_Goal__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsGoal_Goal__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsGoal_Goal__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SupervisorGpsGoal_Goal {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SupervisorGpsGoal_Goal where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/action/SupervisorGpsGoal_Goal";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorGpsGoal_Goal() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorGpsGoal_Result() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__action__SupervisorGpsGoal_Result__init(msg: *mut SupervisorGpsGoal_Result) -> bool;
    fn kalman_interfaces__action__SupervisorGpsGoal_Result__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsGoal_Result>, size: usize) -> bool;
    fn kalman_interfaces__action__SupervisorGpsGoal_Result__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsGoal_Result>);
    fn kalman_interfaces__action__SupervisorGpsGoal_Result__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SupervisorGpsGoal_Result>, out_seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsGoal_Result>) -> bool;
}

// Corresponds to kalman_interfaces__action__SupervisorGpsGoal_Result
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorGpsGoal_Result {

    // This member is not documented.
    #[allow(missing_docs)]
    pub structure_needs_at_least_one_member: u8,

}



impl Default for SupervisorGpsGoal_Result {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__action__SupervisorGpsGoal_Result__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__action__SupervisorGpsGoal_Result__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SupervisorGpsGoal_Result {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsGoal_Result__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsGoal_Result__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsGoal_Result__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SupervisorGpsGoal_Result {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SupervisorGpsGoal_Result where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/action/SupervisorGpsGoal_Result";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorGpsGoal_Result() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorGpsGoal_Feedback() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__action__SupervisorGpsGoal_Feedback__init(msg: *mut SupervisorGpsGoal_Feedback) -> bool;
    fn kalman_interfaces__action__SupervisorGpsGoal_Feedback__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsGoal_Feedback>, size: usize) -> bool;
    fn kalman_interfaces__action__SupervisorGpsGoal_Feedback__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsGoal_Feedback>);
    fn kalman_interfaces__action__SupervisorGpsGoal_Feedback__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SupervisorGpsGoal_Feedback>, out_seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsGoal_Feedback>) -> bool;
}

// Corresponds to kalman_interfaces__action__SupervisorGpsGoal_Feedback
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorGpsGoal_Feedback {

    // This member is not documented.
    #[allow(missing_docs)]
    pub state: rosidl_runtime_rs::String,

}



impl Default for SupervisorGpsGoal_Feedback {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__action__SupervisorGpsGoal_Feedback__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__action__SupervisorGpsGoal_Feedback__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SupervisorGpsGoal_Feedback {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsGoal_Feedback__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsGoal_Feedback__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsGoal_Feedback__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SupervisorGpsGoal_Feedback {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SupervisorGpsGoal_Feedback where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/action/SupervisorGpsGoal_Feedback";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorGpsGoal_Feedback() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorGpsGoal_FeedbackMessage() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__action__SupervisorGpsGoal_FeedbackMessage__init(msg: *mut SupervisorGpsGoal_FeedbackMessage) -> bool;
    fn kalman_interfaces__action__SupervisorGpsGoal_FeedbackMessage__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsGoal_FeedbackMessage>, size: usize) -> bool;
    fn kalman_interfaces__action__SupervisorGpsGoal_FeedbackMessage__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsGoal_FeedbackMessage>);
    fn kalman_interfaces__action__SupervisorGpsGoal_FeedbackMessage__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SupervisorGpsGoal_FeedbackMessage>, out_seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsGoal_FeedbackMessage>) -> bool;
}

// Corresponds to kalman_interfaces__action__SupervisorGpsGoal_FeedbackMessage
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorGpsGoal_FeedbackMessage {

    // This member is not documented.
    #[allow(missing_docs)]
    pub goal_id: unique_identifier_msgs::msg::rmw::UUID,


    // This member is not documented.
    #[allow(missing_docs)]
    pub feedback: super::super::action::rmw::SupervisorGpsGoal_Feedback,

}



impl Default for SupervisorGpsGoal_FeedbackMessage {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__action__SupervisorGpsGoal_FeedbackMessage__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__action__SupervisorGpsGoal_FeedbackMessage__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SupervisorGpsGoal_FeedbackMessage {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsGoal_FeedbackMessage__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsGoal_FeedbackMessage__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsGoal_FeedbackMessage__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SupervisorGpsGoal_FeedbackMessage {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SupervisorGpsGoal_FeedbackMessage where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/action/SupervisorGpsGoal_FeedbackMessage";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorGpsGoal_FeedbackMessage() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorGpsYoloSearch_Goal() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__action__SupervisorGpsYoloSearch_Goal__init(msg: *mut SupervisorGpsYoloSearch_Goal) -> bool;
    fn kalman_interfaces__action__SupervisorGpsYoloSearch_Goal__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsYoloSearch_Goal>, size: usize) -> bool;
    fn kalman_interfaces__action__SupervisorGpsYoloSearch_Goal__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsYoloSearch_Goal>);
    fn kalman_interfaces__action__SupervisorGpsYoloSearch_Goal__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SupervisorGpsYoloSearch_Goal>, out_seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsYoloSearch_Goal>) -> bool;
}

// Corresponds to kalman_interfaces__action__SupervisorGpsYoloSearch_Goal
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorGpsYoloSearch_Goal {

    // This member is not documented.
    #[allow(missing_docs)]
    pub initial_location: geographic_msgs::msg::rmw::GeoPoint,


    // This member is not documented.
    #[allow(missing_docs)]
    pub object_class: rosidl_runtime_rs::String,

}



impl Default for SupervisorGpsYoloSearch_Goal {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__action__SupervisorGpsYoloSearch_Goal__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__action__SupervisorGpsYoloSearch_Goal__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SupervisorGpsYoloSearch_Goal {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsYoloSearch_Goal__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsYoloSearch_Goal__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsYoloSearch_Goal__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SupervisorGpsYoloSearch_Goal {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SupervisorGpsYoloSearch_Goal where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/action/SupervisorGpsYoloSearch_Goal";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorGpsYoloSearch_Goal() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorGpsYoloSearch_Result() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__action__SupervisorGpsYoloSearch_Result__init(msg: *mut SupervisorGpsYoloSearch_Result) -> bool;
    fn kalman_interfaces__action__SupervisorGpsYoloSearch_Result__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsYoloSearch_Result>, size: usize) -> bool;
    fn kalman_interfaces__action__SupervisorGpsYoloSearch_Result__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsYoloSearch_Result>);
    fn kalman_interfaces__action__SupervisorGpsYoloSearch_Result__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SupervisorGpsYoloSearch_Result>, out_seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsYoloSearch_Result>) -> bool;
}

// Corresponds to kalman_interfaces__action__SupervisorGpsYoloSearch_Result
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorGpsYoloSearch_Result {

    // This member is not documented.
    #[allow(missing_docs)]
    pub structure_needs_at_least_one_member: u8,

}



impl Default for SupervisorGpsYoloSearch_Result {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__action__SupervisorGpsYoloSearch_Result__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__action__SupervisorGpsYoloSearch_Result__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SupervisorGpsYoloSearch_Result {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsYoloSearch_Result__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsYoloSearch_Result__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsYoloSearch_Result__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SupervisorGpsYoloSearch_Result {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SupervisorGpsYoloSearch_Result where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/action/SupervisorGpsYoloSearch_Result";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorGpsYoloSearch_Result() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback__init(msg: *mut SupervisorGpsYoloSearch_Feedback) -> bool;
    fn kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsYoloSearch_Feedback>, size: usize) -> bool;
    fn kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsYoloSearch_Feedback>);
    fn kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SupervisorGpsYoloSearch_Feedback>, out_seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsYoloSearch_Feedback>) -> bool;
}

// Corresponds to kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorGpsYoloSearch_Feedback {

    // This member is not documented.
    #[allow(missing_docs)]
    pub state: rosidl_runtime_rs::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub object_found: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub object_location: geographic_msgs::msg::rmw::GeoPoint,

}



impl Default for SupervisorGpsYoloSearch_Feedback {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SupervisorGpsYoloSearch_Feedback {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SupervisorGpsYoloSearch_Feedback {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SupervisorGpsYoloSearch_Feedback where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/action/SupervisorGpsYoloSearch_Feedback";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage__init(msg: *mut SupervisorGpsYoloSearch_FeedbackMessage) -> bool;
    fn kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsYoloSearch_FeedbackMessage>, size: usize) -> bool;
    fn kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsYoloSearch_FeedbackMessage>);
    fn kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SupervisorGpsYoloSearch_FeedbackMessage>, out_seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsYoloSearch_FeedbackMessage>) -> bool;
}

// Corresponds to kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorGpsYoloSearch_FeedbackMessage {

    // This member is not documented.
    #[allow(missing_docs)]
    pub goal_id: unique_identifier_msgs::msg::rmw::UUID,


    // This member is not documented.
    #[allow(missing_docs)]
    pub feedback: super::super::action::rmw::SupervisorGpsYoloSearch_Feedback,

}



impl Default for SupervisorGpsYoloSearch_FeedbackMessage {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SupervisorGpsYoloSearch_FeedbackMessage {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SupervisorGpsYoloSearch_FeedbackMessage {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SupervisorGpsYoloSearch_FeedbackMessage where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/action/SupervisorGpsYoloSearch_FeedbackMessage";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorMappingGoals_Goal() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__action__SupervisorMappingGoals_Goal__init(msg: *mut SupervisorMappingGoals_Goal) -> bool;
    fn kalman_interfaces__action__SupervisorMappingGoals_Goal__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SupervisorMappingGoals_Goal>, size: usize) -> bool;
    fn kalman_interfaces__action__SupervisorMappingGoals_Goal__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SupervisorMappingGoals_Goal>);
    fn kalman_interfaces__action__SupervisorMappingGoals_Goal__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SupervisorMappingGoals_Goal>, out_seq: *mut rosidl_runtime_rs::Sequence<SupervisorMappingGoals_Goal>) -> bool;
}

// Corresponds to kalman_interfaces__action__SupervisorMappingGoals_Goal
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorMappingGoals_Goal {

    // This member is not documented.
    #[allow(missing_docs)]
    pub goals: rosidl_runtime_rs::Sequence<super::super::msg::rmw::SupervisorMappingGoal>,

}



impl Default for SupervisorMappingGoals_Goal {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__action__SupervisorMappingGoals_Goal__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__action__SupervisorMappingGoals_Goal__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SupervisorMappingGoals_Goal {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorMappingGoals_Goal__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorMappingGoals_Goal__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorMappingGoals_Goal__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SupervisorMappingGoals_Goal {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SupervisorMappingGoals_Goal where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/action/SupervisorMappingGoals_Goal";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorMappingGoals_Goal() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorMappingGoals_Result() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__action__SupervisorMappingGoals_Result__init(msg: *mut SupervisorMappingGoals_Result) -> bool;
    fn kalman_interfaces__action__SupervisorMappingGoals_Result__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SupervisorMappingGoals_Result>, size: usize) -> bool;
    fn kalman_interfaces__action__SupervisorMappingGoals_Result__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SupervisorMappingGoals_Result>);
    fn kalman_interfaces__action__SupervisorMappingGoals_Result__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SupervisorMappingGoals_Result>, out_seq: *mut rosidl_runtime_rs::Sequence<SupervisorMappingGoals_Result>) -> bool;
}

// Corresponds to kalman_interfaces__action__SupervisorMappingGoals_Result
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorMappingGoals_Result {

    // This member is not documented.
    #[allow(missing_docs)]
    pub structure_needs_at_least_one_member: u8,

}



impl Default for SupervisorMappingGoals_Result {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__action__SupervisorMappingGoals_Result__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__action__SupervisorMappingGoals_Result__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SupervisorMappingGoals_Result {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorMappingGoals_Result__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorMappingGoals_Result__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorMappingGoals_Result__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SupervisorMappingGoals_Result {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SupervisorMappingGoals_Result where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/action/SupervisorMappingGoals_Result";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorMappingGoals_Result() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorMappingGoals_Feedback() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__action__SupervisorMappingGoals_Feedback__init(msg: *mut SupervisorMappingGoals_Feedback) -> bool;
    fn kalman_interfaces__action__SupervisorMappingGoals_Feedback__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SupervisorMappingGoals_Feedback>, size: usize) -> bool;
    fn kalman_interfaces__action__SupervisorMappingGoals_Feedback__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SupervisorMappingGoals_Feedback>);
    fn kalman_interfaces__action__SupervisorMappingGoals_Feedback__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SupervisorMappingGoals_Feedback>, out_seq: *mut rosidl_runtime_rs::Sequence<SupervisorMappingGoals_Feedback>) -> bool;
}

// Corresponds to kalman_interfaces__action__SupervisorMappingGoals_Feedback
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorMappingGoals_Feedback {

    // This member is not documented.
    #[allow(missing_docs)]
    pub state: rosidl_runtime_rs::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub current_goal: u8,

}



impl Default for SupervisorMappingGoals_Feedback {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__action__SupervisorMappingGoals_Feedback__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__action__SupervisorMappingGoals_Feedback__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SupervisorMappingGoals_Feedback {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorMappingGoals_Feedback__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorMappingGoals_Feedback__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorMappingGoals_Feedback__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SupervisorMappingGoals_Feedback {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SupervisorMappingGoals_Feedback where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/action/SupervisorMappingGoals_Feedback";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorMappingGoals_Feedback() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorMappingGoals_FeedbackMessage() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__action__SupervisorMappingGoals_FeedbackMessage__init(msg: *mut SupervisorMappingGoals_FeedbackMessage) -> bool;
    fn kalman_interfaces__action__SupervisorMappingGoals_FeedbackMessage__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SupervisorMappingGoals_FeedbackMessage>, size: usize) -> bool;
    fn kalman_interfaces__action__SupervisorMappingGoals_FeedbackMessage__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SupervisorMappingGoals_FeedbackMessage>);
    fn kalman_interfaces__action__SupervisorMappingGoals_FeedbackMessage__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SupervisorMappingGoals_FeedbackMessage>, out_seq: *mut rosidl_runtime_rs::Sequence<SupervisorMappingGoals_FeedbackMessage>) -> bool;
}

// Corresponds to kalman_interfaces__action__SupervisorMappingGoals_FeedbackMessage
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorMappingGoals_FeedbackMessage {

    // This member is not documented.
    #[allow(missing_docs)]
    pub goal_id: unique_identifier_msgs::msg::rmw::UUID,


    // This member is not documented.
    #[allow(missing_docs)]
    pub feedback: super::super::action::rmw::SupervisorMappingGoals_Feedback,

}



impl Default for SupervisorMappingGoals_FeedbackMessage {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__action__SupervisorMappingGoals_FeedbackMessage__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__action__SupervisorMappingGoals_FeedbackMessage__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SupervisorMappingGoals_FeedbackMessage {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorMappingGoals_FeedbackMessage__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorMappingGoals_FeedbackMessage__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorMappingGoals_FeedbackMessage__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SupervisorMappingGoals_FeedbackMessage {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SupervisorMappingGoals_FeedbackMessage where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/action/SupervisorMappingGoals_FeedbackMessage";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorMappingGoals_FeedbackMessage() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorTfGoal_Goal() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__action__SupervisorTfGoal_Goal__init(msg: *mut SupervisorTfGoal_Goal) -> bool;
    fn kalman_interfaces__action__SupervisorTfGoal_Goal__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SupervisorTfGoal_Goal>, size: usize) -> bool;
    fn kalman_interfaces__action__SupervisorTfGoal_Goal__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SupervisorTfGoal_Goal>);
    fn kalman_interfaces__action__SupervisorTfGoal_Goal__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SupervisorTfGoal_Goal>, out_seq: *mut rosidl_runtime_rs::Sequence<SupervisorTfGoal_Goal>) -> bool;
}

// Corresponds to kalman_interfaces__action__SupervisorTfGoal_Goal
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorTfGoal_Goal {

    // This member is not documented.
    #[allow(missing_docs)]
    pub location: geometry_msgs::msg::rmw::PointStamped,

}



impl Default for SupervisorTfGoal_Goal {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__action__SupervisorTfGoal_Goal__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__action__SupervisorTfGoal_Goal__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SupervisorTfGoal_Goal {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorTfGoal_Goal__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorTfGoal_Goal__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorTfGoal_Goal__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SupervisorTfGoal_Goal {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SupervisorTfGoal_Goal where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/action/SupervisorTfGoal_Goal";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorTfGoal_Goal() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorTfGoal_Result() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__action__SupervisorTfGoal_Result__init(msg: *mut SupervisorTfGoal_Result) -> bool;
    fn kalman_interfaces__action__SupervisorTfGoal_Result__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SupervisorTfGoal_Result>, size: usize) -> bool;
    fn kalman_interfaces__action__SupervisorTfGoal_Result__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SupervisorTfGoal_Result>);
    fn kalman_interfaces__action__SupervisorTfGoal_Result__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SupervisorTfGoal_Result>, out_seq: *mut rosidl_runtime_rs::Sequence<SupervisorTfGoal_Result>) -> bool;
}

// Corresponds to kalman_interfaces__action__SupervisorTfGoal_Result
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorTfGoal_Result {

    // This member is not documented.
    #[allow(missing_docs)]
    pub structure_needs_at_least_one_member: u8,

}



impl Default for SupervisorTfGoal_Result {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__action__SupervisorTfGoal_Result__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__action__SupervisorTfGoal_Result__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SupervisorTfGoal_Result {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorTfGoal_Result__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorTfGoal_Result__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorTfGoal_Result__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SupervisorTfGoal_Result {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SupervisorTfGoal_Result where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/action/SupervisorTfGoal_Result";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorTfGoal_Result() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorTfGoal_Feedback() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__action__SupervisorTfGoal_Feedback__init(msg: *mut SupervisorTfGoal_Feedback) -> bool;
    fn kalman_interfaces__action__SupervisorTfGoal_Feedback__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SupervisorTfGoal_Feedback>, size: usize) -> bool;
    fn kalman_interfaces__action__SupervisorTfGoal_Feedback__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SupervisorTfGoal_Feedback>);
    fn kalman_interfaces__action__SupervisorTfGoal_Feedback__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SupervisorTfGoal_Feedback>, out_seq: *mut rosidl_runtime_rs::Sequence<SupervisorTfGoal_Feedback>) -> bool;
}

// Corresponds to kalman_interfaces__action__SupervisorTfGoal_Feedback
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorTfGoal_Feedback {

    // This member is not documented.
    #[allow(missing_docs)]
    pub state: rosidl_runtime_rs::String,

}



impl Default for SupervisorTfGoal_Feedback {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__action__SupervisorTfGoal_Feedback__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__action__SupervisorTfGoal_Feedback__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SupervisorTfGoal_Feedback {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorTfGoal_Feedback__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorTfGoal_Feedback__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorTfGoal_Feedback__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SupervisorTfGoal_Feedback {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SupervisorTfGoal_Feedback where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/action/SupervisorTfGoal_Feedback";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorTfGoal_Feedback() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorTfGoal_FeedbackMessage() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__action__SupervisorTfGoal_FeedbackMessage__init(msg: *mut SupervisorTfGoal_FeedbackMessage) -> bool;
    fn kalman_interfaces__action__SupervisorTfGoal_FeedbackMessage__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SupervisorTfGoal_FeedbackMessage>, size: usize) -> bool;
    fn kalman_interfaces__action__SupervisorTfGoal_FeedbackMessage__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SupervisorTfGoal_FeedbackMessage>);
    fn kalman_interfaces__action__SupervisorTfGoal_FeedbackMessage__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SupervisorTfGoal_FeedbackMessage>, out_seq: *mut rosidl_runtime_rs::Sequence<SupervisorTfGoal_FeedbackMessage>) -> bool;
}

// Corresponds to kalman_interfaces__action__SupervisorTfGoal_FeedbackMessage
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorTfGoal_FeedbackMessage {

    // This member is not documented.
    #[allow(missing_docs)]
    pub goal_id: unique_identifier_msgs::msg::rmw::UUID,


    // This member is not documented.
    #[allow(missing_docs)]
    pub feedback: super::super::action::rmw::SupervisorTfGoal_Feedback,

}



impl Default for SupervisorTfGoal_FeedbackMessage {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__action__SupervisorTfGoal_FeedbackMessage__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__action__SupervisorTfGoal_FeedbackMessage__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SupervisorTfGoal_FeedbackMessage {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorTfGoal_FeedbackMessage__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorTfGoal_FeedbackMessage__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorTfGoal_FeedbackMessage__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SupervisorTfGoal_FeedbackMessage {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SupervisorTfGoal_FeedbackMessage where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/action/SupervisorTfGoal_FeedbackMessage";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorTfGoal_FeedbackMessage() }
  }
}




#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__ArmGotoJointPose_SendGoal_Request() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__action__ArmGotoJointPose_SendGoal_Request__init(msg: *mut ArmGotoJointPose_SendGoal_Request) -> bool;
    fn kalman_interfaces__action__ArmGotoJointPose_SendGoal_Request__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<ArmGotoJointPose_SendGoal_Request>, size: usize) -> bool;
    fn kalman_interfaces__action__ArmGotoJointPose_SendGoal_Request__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<ArmGotoJointPose_SendGoal_Request>);
    fn kalman_interfaces__action__ArmGotoJointPose_SendGoal_Request__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<ArmGotoJointPose_SendGoal_Request>, out_seq: *mut rosidl_runtime_rs::Sequence<ArmGotoJointPose_SendGoal_Request>) -> bool;
}

// Corresponds to kalman_interfaces__action__ArmGotoJointPose_SendGoal_Request
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct ArmGotoJointPose_SendGoal_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub goal_id: unique_identifier_msgs::msg::rmw::UUID,


    // This member is not documented.
    #[allow(missing_docs)]
    pub goal: super::super::action::rmw::ArmGotoJointPose_Goal,

}



impl Default for ArmGotoJointPose_SendGoal_Request {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__action__ArmGotoJointPose_SendGoal_Request__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__action__ArmGotoJointPose_SendGoal_Request__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for ArmGotoJointPose_SendGoal_Request {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__ArmGotoJointPose_SendGoal_Request__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__ArmGotoJointPose_SendGoal_Request__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__ArmGotoJointPose_SendGoal_Request__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for ArmGotoJointPose_SendGoal_Request {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for ArmGotoJointPose_SendGoal_Request where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/action/ArmGotoJointPose_SendGoal_Request";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__ArmGotoJointPose_SendGoal_Request() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__ArmGotoJointPose_SendGoal_Response() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__action__ArmGotoJointPose_SendGoal_Response__init(msg: *mut ArmGotoJointPose_SendGoal_Response) -> bool;
    fn kalman_interfaces__action__ArmGotoJointPose_SendGoal_Response__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<ArmGotoJointPose_SendGoal_Response>, size: usize) -> bool;
    fn kalman_interfaces__action__ArmGotoJointPose_SendGoal_Response__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<ArmGotoJointPose_SendGoal_Response>);
    fn kalman_interfaces__action__ArmGotoJointPose_SendGoal_Response__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<ArmGotoJointPose_SendGoal_Response>, out_seq: *mut rosidl_runtime_rs::Sequence<ArmGotoJointPose_SendGoal_Response>) -> bool;
}

// Corresponds to kalman_interfaces__action__ArmGotoJointPose_SendGoal_Response
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct ArmGotoJointPose_SendGoal_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub accepted: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub stamp: builtin_interfaces::msg::rmw::Time,

}



impl Default for ArmGotoJointPose_SendGoal_Response {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__action__ArmGotoJointPose_SendGoal_Response__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__action__ArmGotoJointPose_SendGoal_Response__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for ArmGotoJointPose_SendGoal_Response {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__ArmGotoJointPose_SendGoal_Response__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__ArmGotoJointPose_SendGoal_Response__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__ArmGotoJointPose_SendGoal_Response__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for ArmGotoJointPose_SendGoal_Response {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for ArmGotoJointPose_SendGoal_Response where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/action/ArmGotoJointPose_SendGoal_Response";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__ArmGotoJointPose_SendGoal_Response() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__ArmGotoJointPose_GetResult_Request() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__action__ArmGotoJointPose_GetResult_Request__init(msg: *mut ArmGotoJointPose_GetResult_Request) -> bool;
    fn kalman_interfaces__action__ArmGotoJointPose_GetResult_Request__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<ArmGotoJointPose_GetResult_Request>, size: usize) -> bool;
    fn kalman_interfaces__action__ArmGotoJointPose_GetResult_Request__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<ArmGotoJointPose_GetResult_Request>);
    fn kalman_interfaces__action__ArmGotoJointPose_GetResult_Request__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<ArmGotoJointPose_GetResult_Request>, out_seq: *mut rosidl_runtime_rs::Sequence<ArmGotoJointPose_GetResult_Request>) -> bool;
}

// Corresponds to kalman_interfaces__action__ArmGotoJointPose_GetResult_Request
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct ArmGotoJointPose_GetResult_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub goal_id: unique_identifier_msgs::msg::rmw::UUID,

}



impl Default for ArmGotoJointPose_GetResult_Request {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__action__ArmGotoJointPose_GetResult_Request__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__action__ArmGotoJointPose_GetResult_Request__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for ArmGotoJointPose_GetResult_Request {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__ArmGotoJointPose_GetResult_Request__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__ArmGotoJointPose_GetResult_Request__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__ArmGotoJointPose_GetResult_Request__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for ArmGotoJointPose_GetResult_Request {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for ArmGotoJointPose_GetResult_Request where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/action/ArmGotoJointPose_GetResult_Request";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__ArmGotoJointPose_GetResult_Request() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__ArmGotoJointPose_GetResult_Response() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__action__ArmGotoJointPose_GetResult_Response__init(msg: *mut ArmGotoJointPose_GetResult_Response) -> bool;
    fn kalman_interfaces__action__ArmGotoJointPose_GetResult_Response__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<ArmGotoJointPose_GetResult_Response>, size: usize) -> bool;
    fn kalman_interfaces__action__ArmGotoJointPose_GetResult_Response__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<ArmGotoJointPose_GetResult_Response>);
    fn kalman_interfaces__action__ArmGotoJointPose_GetResult_Response__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<ArmGotoJointPose_GetResult_Response>, out_seq: *mut rosidl_runtime_rs::Sequence<ArmGotoJointPose_GetResult_Response>) -> bool;
}

// Corresponds to kalman_interfaces__action__ArmGotoJointPose_GetResult_Response
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct ArmGotoJointPose_GetResult_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub status: i8,


    // This member is not documented.
    #[allow(missing_docs)]
    pub result: super::super::action::rmw::ArmGotoJointPose_Result,

}



impl Default for ArmGotoJointPose_GetResult_Response {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__action__ArmGotoJointPose_GetResult_Response__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__action__ArmGotoJointPose_GetResult_Response__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for ArmGotoJointPose_GetResult_Response {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__ArmGotoJointPose_GetResult_Response__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__ArmGotoJointPose_GetResult_Response__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__ArmGotoJointPose_GetResult_Response__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for ArmGotoJointPose_GetResult_Response {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for ArmGotoJointPose_GetResult_Response where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/action/ArmGotoJointPose_GetResult_Response";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__ArmGotoJointPose_GetResult_Response() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__MoveToPanelPose_SendGoal_Request() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__action__MoveToPanelPose_SendGoal_Request__init(msg: *mut MoveToPanelPose_SendGoal_Request) -> bool;
    fn kalman_interfaces__action__MoveToPanelPose_SendGoal_Request__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<MoveToPanelPose_SendGoal_Request>, size: usize) -> bool;
    fn kalman_interfaces__action__MoveToPanelPose_SendGoal_Request__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<MoveToPanelPose_SendGoal_Request>);
    fn kalman_interfaces__action__MoveToPanelPose_SendGoal_Request__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<MoveToPanelPose_SendGoal_Request>, out_seq: *mut rosidl_runtime_rs::Sequence<MoveToPanelPose_SendGoal_Request>) -> bool;
}

// Corresponds to kalman_interfaces__action__MoveToPanelPose_SendGoal_Request
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct MoveToPanelPose_SendGoal_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub goal_id: unique_identifier_msgs::msg::rmw::UUID,


    // This member is not documented.
    #[allow(missing_docs)]
    pub goal: super::super::action::rmw::MoveToPanelPose_Goal,

}



impl Default for MoveToPanelPose_SendGoal_Request {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__action__MoveToPanelPose_SendGoal_Request__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__action__MoveToPanelPose_SendGoal_Request__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for MoveToPanelPose_SendGoal_Request {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__MoveToPanelPose_SendGoal_Request__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__MoveToPanelPose_SendGoal_Request__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__MoveToPanelPose_SendGoal_Request__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for MoveToPanelPose_SendGoal_Request {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for MoveToPanelPose_SendGoal_Request where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/action/MoveToPanelPose_SendGoal_Request";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__MoveToPanelPose_SendGoal_Request() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__MoveToPanelPose_SendGoal_Response() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__action__MoveToPanelPose_SendGoal_Response__init(msg: *mut MoveToPanelPose_SendGoal_Response) -> bool;
    fn kalman_interfaces__action__MoveToPanelPose_SendGoal_Response__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<MoveToPanelPose_SendGoal_Response>, size: usize) -> bool;
    fn kalman_interfaces__action__MoveToPanelPose_SendGoal_Response__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<MoveToPanelPose_SendGoal_Response>);
    fn kalman_interfaces__action__MoveToPanelPose_SendGoal_Response__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<MoveToPanelPose_SendGoal_Response>, out_seq: *mut rosidl_runtime_rs::Sequence<MoveToPanelPose_SendGoal_Response>) -> bool;
}

// Corresponds to kalman_interfaces__action__MoveToPanelPose_SendGoal_Response
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct MoveToPanelPose_SendGoal_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub accepted: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub stamp: builtin_interfaces::msg::rmw::Time,

}



impl Default for MoveToPanelPose_SendGoal_Response {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__action__MoveToPanelPose_SendGoal_Response__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__action__MoveToPanelPose_SendGoal_Response__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for MoveToPanelPose_SendGoal_Response {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__MoveToPanelPose_SendGoal_Response__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__MoveToPanelPose_SendGoal_Response__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__MoveToPanelPose_SendGoal_Response__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for MoveToPanelPose_SendGoal_Response {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for MoveToPanelPose_SendGoal_Response where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/action/MoveToPanelPose_SendGoal_Response";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__MoveToPanelPose_SendGoal_Response() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__MoveToPanelPose_GetResult_Request() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__action__MoveToPanelPose_GetResult_Request__init(msg: *mut MoveToPanelPose_GetResult_Request) -> bool;
    fn kalman_interfaces__action__MoveToPanelPose_GetResult_Request__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<MoveToPanelPose_GetResult_Request>, size: usize) -> bool;
    fn kalman_interfaces__action__MoveToPanelPose_GetResult_Request__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<MoveToPanelPose_GetResult_Request>);
    fn kalman_interfaces__action__MoveToPanelPose_GetResult_Request__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<MoveToPanelPose_GetResult_Request>, out_seq: *mut rosidl_runtime_rs::Sequence<MoveToPanelPose_GetResult_Request>) -> bool;
}

// Corresponds to kalman_interfaces__action__MoveToPanelPose_GetResult_Request
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct MoveToPanelPose_GetResult_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub goal_id: unique_identifier_msgs::msg::rmw::UUID,

}



impl Default for MoveToPanelPose_GetResult_Request {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__action__MoveToPanelPose_GetResult_Request__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__action__MoveToPanelPose_GetResult_Request__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for MoveToPanelPose_GetResult_Request {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__MoveToPanelPose_GetResult_Request__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__MoveToPanelPose_GetResult_Request__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__MoveToPanelPose_GetResult_Request__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for MoveToPanelPose_GetResult_Request {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for MoveToPanelPose_GetResult_Request where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/action/MoveToPanelPose_GetResult_Request";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__MoveToPanelPose_GetResult_Request() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__MoveToPanelPose_GetResult_Response() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__action__MoveToPanelPose_GetResult_Response__init(msg: *mut MoveToPanelPose_GetResult_Response) -> bool;
    fn kalman_interfaces__action__MoveToPanelPose_GetResult_Response__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<MoveToPanelPose_GetResult_Response>, size: usize) -> bool;
    fn kalman_interfaces__action__MoveToPanelPose_GetResult_Response__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<MoveToPanelPose_GetResult_Response>);
    fn kalman_interfaces__action__MoveToPanelPose_GetResult_Response__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<MoveToPanelPose_GetResult_Response>, out_seq: *mut rosidl_runtime_rs::Sequence<MoveToPanelPose_GetResult_Response>) -> bool;
}

// Corresponds to kalman_interfaces__action__MoveToPanelPose_GetResult_Response
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct MoveToPanelPose_GetResult_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub status: i8,


    // This member is not documented.
    #[allow(missing_docs)]
    pub result: super::super::action::rmw::MoveToPanelPose_Result,

}



impl Default for MoveToPanelPose_GetResult_Response {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__action__MoveToPanelPose_GetResult_Response__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__action__MoveToPanelPose_GetResult_Response__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for MoveToPanelPose_GetResult_Response {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__MoveToPanelPose_GetResult_Response__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__MoveToPanelPose_GetResult_Response__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__MoveToPanelPose_GetResult_Response__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for MoveToPanelPose_GetResult_Response {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for MoveToPanelPose_GetResult_Response where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/action/MoveToPanelPose_GetResult_Response";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__MoveToPanelPose_GetResult_Response() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Request() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Request__init(msg: *mut SupervisorGpsArUcoSearch_SendGoal_Request) -> bool;
    fn kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Request__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsArUcoSearch_SendGoal_Request>, size: usize) -> bool;
    fn kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Request__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsArUcoSearch_SendGoal_Request>);
    fn kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Request__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SupervisorGpsArUcoSearch_SendGoal_Request>, out_seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsArUcoSearch_SendGoal_Request>) -> bool;
}

// Corresponds to kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Request
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorGpsArUcoSearch_SendGoal_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub goal_id: unique_identifier_msgs::msg::rmw::UUID,


    // This member is not documented.
    #[allow(missing_docs)]
    pub goal: super::super::action::rmw::SupervisorGpsArUcoSearch_Goal,

}



impl Default for SupervisorGpsArUcoSearch_SendGoal_Request {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Request__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Request__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SupervisorGpsArUcoSearch_SendGoal_Request {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Request__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Request__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Request__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SupervisorGpsArUcoSearch_SendGoal_Request {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SupervisorGpsArUcoSearch_SendGoal_Request where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/action/SupervisorGpsArUcoSearch_SendGoal_Request";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Request() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Response() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Response__init(msg: *mut SupervisorGpsArUcoSearch_SendGoal_Response) -> bool;
    fn kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Response__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsArUcoSearch_SendGoal_Response>, size: usize) -> bool;
    fn kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Response__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsArUcoSearch_SendGoal_Response>);
    fn kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Response__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SupervisorGpsArUcoSearch_SendGoal_Response>, out_seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsArUcoSearch_SendGoal_Response>) -> bool;
}

// Corresponds to kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Response
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorGpsArUcoSearch_SendGoal_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub accepted: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub stamp: builtin_interfaces::msg::rmw::Time,

}



impl Default for SupervisorGpsArUcoSearch_SendGoal_Response {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Response__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Response__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SupervisorGpsArUcoSearch_SendGoal_Response {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Response__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Response__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Response__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SupervisorGpsArUcoSearch_SendGoal_Response {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SupervisorGpsArUcoSearch_SendGoal_Response where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/action/SupervisorGpsArUcoSearch_SendGoal_Response";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Response() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Request() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Request__init(msg: *mut SupervisorGpsArUcoSearch_GetResult_Request) -> bool;
    fn kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Request__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsArUcoSearch_GetResult_Request>, size: usize) -> bool;
    fn kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Request__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsArUcoSearch_GetResult_Request>);
    fn kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Request__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SupervisorGpsArUcoSearch_GetResult_Request>, out_seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsArUcoSearch_GetResult_Request>) -> bool;
}

// Corresponds to kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Request
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorGpsArUcoSearch_GetResult_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub goal_id: unique_identifier_msgs::msg::rmw::UUID,

}



impl Default for SupervisorGpsArUcoSearch_GetResult_Request {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Request__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Request__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SupervisorGpsArUcoSearch_GetResult_Request {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Request__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Request__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Request__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SupervisorGpsArUcoSearch_GetResult_Request {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SupervisorGpsArUcoSearch_GetResult_Request where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/action/SupervisorGpsArUcoSearch_GetResult_Request";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Request() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Response() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Response__init(msg: *mut SupervisorGpsArUcoSearch_GetResult_Response) -> bool;
    fn kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Response__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsArUcoSearch_GetResult_Response>, size: usize) -> bool;
    fn kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Response__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsArUcoSearch_GetResult_Response>);
    fn kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Response__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SupervisorGpsArUcoSearch_GetResult_Response>, out_seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsArUcoSearch_GetResult_Response>) -> bool;
}

// Corresponds to kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Response
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorGpsArUcoSearch_GetResult_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub status: i8,


    // This member is not documented.
    #[allow(missing_docs)]
    pub result: super::super::action::rmw::SupervisorGpsArUcoSearch_Result,

}



impl Default for SupervisorGpsArUcoSearch_GetResult_Response {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Response__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Response__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SupervisorGpsArUcoSearch_GetResult_Response {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Response__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Response__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Response__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SupervisorGpsArUcoSearch_GetResult_Response {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SupervisorGpsArUcoSearch_GetResult_Response where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/action/SupervisorGpsArUcoSearch_GetResult_Response";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Response() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorGpsGoal_SendGoal_Request() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__action__SupervisorGpsGoal_SendGoal_Request__init(msg: *mut SupervisorGpsGoal_SendGoal_Request) -> bool;
    fn kalman_interfaces__action__SupervisorGpsGoal_SendGoal_Request__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsGoal_SendGoal_Request>, size: usize) -> bool;
    fn kalman_interfaces__action__SupervisorGpsGoal_SendGoal_Request__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsGoal_SendGoal_Request>);
    fn kalman_interfaces__action__SupervisorGpsGoal_SendGoal_Request__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SupervisorGpsGoal_SendGoal_Request>, out_seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsGoal_SendGoal_Request>) -> bool;
}

// Corresponds to kalman_interfaces__action__SupervisorGpsGoal_SendGoal_Request
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorGpsGoal_SendGoal_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub goal_id: unique_identifier_msgs::msg::rmw::UUID,


    // This member is not documented.
    #[allow(missing_docs)]
    pub goal: super::super::action::rmw::SupervisorGpsGoal_Goal,

}



impl Default for SupervisorGpsGoal_SendGoal_Request {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__action__SupervisorGpsGoal_SendGoal_Request__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__action__SupervisorGpsGoal_SendGoal_Request__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SupervisorGpsGoal_SendGoal_Request {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsGoal_SendGoal_Request__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsGoal_SendGoal_Request__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsGoal_SendGoal_Request__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SupervisorGpsGoal_SendGoal_Request {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SupervisorGpsGoal_SendGoal_Request where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/action/SupervisorGpsGoal_SendGoal_Request";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorGpsGoal_SendGoal_Request() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorGpsGoal_SendGoal_Response() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__action__SupervisorGpsGoal_SendGoal_Response__init(msg: *mut SupervisorGpsGoal_SendGoal_Response) -> bool;
    fn kalman_interfaces__action__SupervisorGpsGoal_SendGoal_Response__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsGoal_SendGoal_Response>, size: usize) -> bool;
    fn kalman_interfaces__action__SupervisorGpsGoal_SendGoal_Response__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsGoal_SendGoal_Response>);
    fn kalman_interfaces__action__SupervisorGpsGoal_SendGoal_Response__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SupervisorGpsGoal_SendGoal_Response>, out_seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsGoal_SendGoal_Response>) -> bool;
}

// Corresponds to kalman_interfaces__action__SupervisorGpsGoal_SendGoal_Response
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorGpsGoal_SendGoal_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub accepted: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub stamp: builtin_interfaces::msg::rmw::Time,

}



impl Default for SupervisorGpsGoal_SendGoal_Response {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__action__SupervisorGpsGoal_SendGoal_Response__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__action__SupervisorGpsGoal_SendGoal_Response__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SupervisorGpsGoal_SendGoal_Response {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsGoal_SendGoal_Response__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsGoal_SendGoal_Response__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsGoal_SendGoal_Response__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SupervisorGpsGoal_SendGoal_Response {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SupervisorGpsGoal_SendGoal_Response where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/action/SupervisorGpsGoal_SendGoal_Response";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorGpsGoal_SendGoal_Response() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorGpsGoal_GetResult_Request() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__action__SupervisorGpsGoal_GetResult_Request__init(msg: *mut SupervisorGpsGoal_GetResult_Request) -> bool;
    fn kalman_interfaces__action__SupervisorGpsGoal_GetResult_Request__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsGoal_GetResult_Request>, size: usize) -> bool;
    fn kalman_interfaces__action__SupervisorGpsGoal_GetResult_Request__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsGoal_GetResult_Request>);
    fn kalman_interfaces__action__SupervisorGpsGoal_GetResult_Request__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SupervisorGpsGoal_GetResult_Request>, out_seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsGoal_GetResult_Request>) -> bool;
}

// Corresponds to kalman_interfaces__action__SupervisorGpsGoal_GetResult_Request
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorGpsGoal_GetResult_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub goal_id: unique_identifier_msgs::msg::rmw::UUID,

}



impl Default for SupervisorGpsGoal_GetResult_Request {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__action__SupervisorGpsGoal_GetResult_Request__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__action__SupervisorGpsGoal_GetResult_Request__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SupervisorGpsGoal_GetResult_Request {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsGoal_GetResult_Request__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsGoal_GetResult_Request__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsGoal_GetResult_Request__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SupervisorGpsGoal_GetResult_Request {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SupervisorGpsGoal_GetResult_Request where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/action/SupervisorGpsGoal_GetResult_Request";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorGpsGoal_GetResult_Request() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorGpsGoal_GetResult_Response() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__action__SupervisorGpsGoal_GetResult_Response__init(msg: *mut SupervisorGpsGoal_GetResult_Response) -> bool;
    fn kalman_interfaces__action__SupervisorGpsGoal_GetResult_Response__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsGoal_GetResult_Response>, size: usize) -> bool;
    fn kalman_interfaces__action__SupervisorGpsGoal_GetResult_Response__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsGoal_GetResult_Response>);
    fn kalman_interfaces__action__SupervisorGpsGoal_GetResult_Response__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SupervisorGpsGoal_GetResult_Response>, out_seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsGoal_GetResult_Response>) -> bool;
}

// Corresponds to kalman_interfaces__action__SupervisorGpsGoal_GetResult_Response
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorGpsGoal_GetResult_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub status: i8,


    // This member is not documented.
    #[allow(missing_docs)]
    pub result: super::super::action::rmw::SupervisorGpsGoal_Result,

}



impl Default for SupervisorGpsGoal_GetResult_Response {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__action__SupervisorGpsGoal_GetResult_Response__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__action__SupervisorGpsGoal_GetResult_Response__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SupervisorGpsGoal_GetResult_Response {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsGoal_GetResult_Response__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsGoal_GetResult_Response__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsGoal_GetResult_Response__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SupervisorGpsGoal_GetResult_Response {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SupervisorGpsGoal_GetResult_Response where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/action/SupervisorGpsGoal_GetResult_Response";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorGpsGoal_GetResult_Response() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request__init(msg: *mut SupervisorGpsYoloSearch_SendGoal_Request) -> bool;
    fn kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsYoloSearch_SendGoal_Request>, size: usize) -> bool;
    fn kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsYoloSearch_SendGoal_Request>);
    fn kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SupervisorGpsYoloSearch_SendGoal_Request>, out_seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsYoloSearch_SendGoal_Request>) -> bool;
}

// Corresponds to kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorGpsYoloSearch_SendGoal_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub goal_id: unique_identifier_msgs::msg::rmw::UUID,


    // This member is not documented.
    #[allow(missing_docs)]
    pub goal: super::super::action::rmw::SupervisorGpsYoloSearch_Goal,

}



impl Default for SupervisorGpsYoloSearch_SendGoal_Request {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SupervisorGpsYoloSearch_SendGoal_Request {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SupervisorGpsYoloSearch_SendGoal_Request {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SupervisorGpsYoloSearch_SendGoal_Request where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/action/SupervisorGpsYoloSearch_SendGoal_Request";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response__init(msg: *mut SupervisorGpsYoloSearch_SendGoal_Response) -> bool;
    fn kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsYoloSearch_SendGoal_Response>, size: usize) -> bool;
    fn kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsYoloSearch_SendGoal_Response>);
    fn kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SupervisorGpsYoloSearch_SendGoal_Response>, out_seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsYoloSearch_SendGoal_Response>) -> bool;
}

// Corresponds to kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorGpsYoloSearch_SendGoal_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub accepted: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub stamp: builtin_interfaces::msg::rmw::Time,

}



impl Default for SupervisorGpsYoloSearch_SendGoal_Response {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SupervisorGpsYoloSearch_SendGoal_Response {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SupervisorGpsYoloSearch_SendGoal_Response {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SupervisorGpsYoloSearch_SendGoal_Response where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/action/SupervisorGpsYoloSearch_SendGoal_Response";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request__init(msg: *mut SupervisorGpsYoloSearch_GetResult_Request) -> bool;
    fn kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsYoloSearch_GetResult_Request>, size: usize) -> bool;
    fn kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsYoloSearch_GetResult_Request>);
    fn kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SupervisorGpsYoloSearch_GetResult_Request>, out_seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsYoloSearch_GetResult_Request>) -> bool;
}

// Corresponds to kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorGpsYoloSearch_GetResult_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub goal_id: unique_identifier_msgs::msg::rmw::UUID,

}



impl Default for SupervisorGpsYoloSearch_GetResult_Request {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SupervisorGpsYoloSearch_GetResult_Request {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SupervisorGpsYoloSearch_GetResult_Request {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SupervisorGpsYoloSearch_GetResult_Request where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/action/SupervisorGpsYoloSearch_GetResult_Request";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response__init(msg: *mut SupervisorGpsYoloSearch_GetResult_Response) -> bool;
    fn kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsYoloSearch_GetResult_Response>, size: usize) -> bool;
    fn kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsYoloSearch_GetResult_Response>);
    fn kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SupervisorGpsYoloSearch_GetResult_Response>, out_seq: *mut rosidl_runtime_rs::Sequence<SupervisorGpsYoloSearch_GetResult_Response>) -> bool;
}

// Corresponds to kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorGpsYoloSearch_GetResult_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub status: i8,


    // This member is not documented.
    #[allow(missing_docs)]
    pub result: super::super::action::rmw::SupervisorGpsYoloSearch_Result,

}



impl Default for SupervisorGpsYoloSearch_GetResult_Response {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SupervisorGpsYoloSearch_GetResult_Response {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SupervisorGpsYoloSearch_GetResult_Response {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SupervisorGpsYoloSearch_GetResult_Response where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/action/SupervisorGpsYoloSearch_GetResult_Response";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Request() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Request__init(msg: *mut SupervisorMappingGoals_SendGoal_Request) -> bool;
    fn kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Request__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SupervisorMappingGoals_SendGoal_Request>, size: usize) -> bool;
    fn kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Request__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SupervisorMappingGoals_SendGoal_Request>);
    fn kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Request__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SupervisorMappingGoals_SendGoal_Request>, out_seq: *mut rosidl_runtime_rs::Sequence<SupervisorMappingGoals_SendGoal_Request>) -> bool;
}

// Corresponds to kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Request
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorMappingGoals_SendGoal_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub goal_id: unique_identifier_msgs::msg::rmw::UUID,


    // This member is not documented.
    #[allow(missing_docs)]
    pub goal: super::super::action::rmw::SupervisorMappingGoals_Goal,

}



impl Default for SupervisorMappingGoals_SendGoal_Request {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Request__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Request__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SupervisorMappingGoals_SendGoal_Request {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Request__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Request__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Request__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SupervisorMappingGoals_SendGoal_Request {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SupervisorMappingGoals_SendGoal_Request where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/action/SupervisorMappingGoals_SendGoal_Request";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Request() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Response() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Response__init(msg: *mut SupervisorMappingGoals_SendGoal_Response) -> bool;
    fn kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Response__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SupervisorMappingGoals_SendGoal_Response>, size: usize) -> bool;
    fn kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Response__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SupervisorMappingGoals_SendGoal_Response>);
    fn kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Response__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SupervisorMappingGoals_SendGoal_Response>, out_seq: *mut rosidl_runtime_rs::Sequence<SupervisorMappingGoals_SendGoal_Response>) -> bool;
}

// Corresponds to kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Response
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorMappingGoals_SendGoal_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub accepted: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub stamp: builtin_interfaces::msg::rmw::Time,

}



impl Default for SupervisorMappingGoals_SendGoal_Response {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Response__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Response__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SupervisorMappingGoals_SendGoal_Response {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Response__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Response__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Response__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SupervisorMappingGoals_SendGoal_Response {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SupervisorMappingGoals_SendGoal_Response where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/action/SupervisorMappingGoals_SendGoal_Response";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Response() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorMappingGoals_GetResult_Request() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__action__SupervisorMappingGoals_GetResult_Request__init(msg: *mut SupervisorMappingGoals_GetResult_Request) -> bool;
    fn kalman_interfaces__action__SupervisorMappingGoals_GetResult_Request__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SupervisorMappingGoals_GetResult_Request>, size: usize) -> bool;
    fn kalman_interfaces__action__SupervisorMappingGoals_GetResult_Request__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SupervisorMappingGoals_GetResult_Request>);
    fn kalman_interfaces__action__SupervisorMappingGoals_GetResult_Request__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SupervisorMappingGoals_GetResult_Request>, out_seq: *mut rosidl_runtime_rs::Sequence<SupervisorMappingGoals_GetResult_Request>) -> bool;
}

// Corresponds to kalman_interfaces__action__SupervisorMappingGoals_GetResult_Request
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorMappingGoals_GetResult_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub goal_id: unique_identifier_msgs::msg::rmw::UUID,

}



impl Default for SupervisorMappingGoals_GetResult_Request {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__action__SupervisorMappingGoals_GetResult_Request__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__action__SupervisorMappingGoals_GetResult_Request__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SupervisorMappingGoals_GetResult_Request {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorMappingGoals_GetResult_Request__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorMappingGoals_GetResult_Request__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorMappingGoals_GetResult_Request__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SupervisorMappingGoals_GetResult_Request {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SupervisorMappingGoals_GetResult_Request where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/action/SupervisorMappingGoals_GetResult_Request";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorMappingGoals_GetResult_Request() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorMappingGoals_GetResult_Response() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__action__SupervisorMappingGoals_GetResult_Response__init(msg: *mut SupervisorMappingGoals_GetResult_Response) -> bool;
    fn kalman_interfaces__action__SupervisorMappingGoals_GetResult_Response__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SupervisorMappingGoals_GetResult_Response>, size: usize) -> bool;
    fn kalman_interfaces__action__SupervisorMappingGoals_GetResult_Response__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SupervisorMappingGoals_GetResult_Response>);
    fn kalman_interfaces__action__SupervisorMappingGoals_GetResult_Response__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SupervisorMappingGoals_GetResult_Response>, out_seq: *mut rosidl_runtime_rs::Sequence<SupervisorMappingGoals_GetResult_Response>) -> bool;
}

// Corresponds to kalman_interfaces__action__SupervisorMappingGoals_GetResult_Response
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorMappingGoals_GetResult_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub status: i8,


    // This member is not documented.
    #[allow(missing_docs)]
    pub result: super::super::action::rmw::SupervisorMappingGoals_Result,

}



impl Default for SupervisorMappingGoals_GetResult_Response {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__action__SupervisorMappingGoals_GetResult_Response__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__action__SupervisorMappingGoals_GetResult_Response__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SupervisorMappingGoals_GetResult_Response {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorMappingGoals_GetResult_Response__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorMappingGoals_GetResult_Response__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorMappingGoals_GetResult_Response__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SupervisorMappingGoals_GetResult_Response {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SupervisorMappingGoals_GetResult_Response where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/action/SupervisorMappingGoals_GetResult_Response";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorMappingGoals_GetResult_Response() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorTfGoal_SendGoal_Request() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__action__SupervisorTfGoal_SendGoal_Request__init(msg: *mut SupervisorTfGoal_SendGoal_Request) -> bool;
    fn kalman_interfaces__action__SupervisorTfGoal_SendGoal_Request__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SupervisorTfGoal_SendGoal_Request>, size: usize) -> bool;
    fn kalman_interfaces__action__SupervisorTfGoal_SendGoal_Request__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SupervisorTfGoal_SendGoal_Request>);
    fn kalman_interfaces__action__SupervisorTfGoal_SendGoal_Request__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SupervisorTfGoal_SendGoal_Request>, out_seq: *mut rosidl_runtime_rs::Sequence<SupervisorTfGoal_SendGoal_Request>) -> bool;
}

// Corresponds to kalman_interfaces__action__SupervisorTfGoal_SendGoal_Request
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorTfGoal_SendGoal_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub goal_id: unique_identifier_msgs::msg::rmw::UUID,


    // This member is not documented.
    #[allow(missing_docs)]
    pub goal: super::super::action::rmw::SupervisorTfGoal_Goal,

}



impl Default for SupervisorTfGoal_SendGoal_Request {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__action__SupervisorTfGoal_SendGoal_Request__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__action__SupervisorTfGoal_SendGoal_Request__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SupervisorTfGoal_SendGoal_Request {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorTfGoal_SendGoal_Request__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorTfGoal_SendGoal_Request__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorTfGoal_SendGoal_Request__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SupervisorTfGoal_SendGoal_Request {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SupervisorTfGoal_SendGoal_Request where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/action/SupervisorTfGoal_SendGoal_Request";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorTfGoal_SendGoal_Request() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorTfGoal_SendGoal_Response() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__action__SupervisorTfGoal_SendGoal_Response__init(msg: *mut SupervisorTfGoal_SendGoal_Response) -> bool;
    fn kalman_interfaces__action__SupervisorTfGoal_SendGoal_Response__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SupervisorTfGoal_SendGoal_Response>, size: usize) -> bool;
    fn kalman_interfaces__action__SupervisorTfGoal_SendGoal_Response__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SupervisorTfGoal_SendGoal_Response>);
    fn kalman_interfaces__action__SupervisorTfGoal_SendGoal_Response__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SupervisorTfGoal_SendGoal_Response>, out_seq: *mut rosidl_runtime_rs::Sequence<SupervisorTfGoal_SendGoal_Response>) -> bool;
}

// Corresponds to kalman_interfaces__action__SupervisorTfGoal_SendGoal_Response
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorTfGoal_SendGoal_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub accepted: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub stamp: builtin_interfaces::msg::rmw::Time,

}



impl Default for SupervisorTfGoal_SendGoal_Response {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__action__SupervisorTfGoal_SendGoal_Response__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__action__SupervisorTfGoal_SendGoal_Response__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SupervisorTfGoal_SendGoal_Response {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorTfGoal_SendGoal_Response__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorTfGoal_SendGoal_Response__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorTfGoal_SendGoal_Response__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SupervisorTfGoal_SendGoal_Response {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SupervisorTfGoal_SendGoal_Response where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/action/SupervisorTfGoal_SendGoal_Response";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorTfGoal_SendGoal_Response() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorTfGoal_GetResult_Request() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__action__SupervisorTfGoal_GetResult_Request__init(msg: *mut SupervisorTfGoal_GetResult_Request) -> bool;
    fn kalman_interfaces__action__SupervisorTfGoal_GetResult_Request__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SupervisorTfGoal_GetResult_Request>, size: usize) -> bool;
    fn kalman_interfaces__action__SupervisorTfGoal_GetResult_Request__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SupervisorTfGoal_GetResult_Request>);
    fn kalman_interfaces__action__SupervisorTfGoal_GetResult_Request__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SupervisorTfGoal_GetResult_Request>, out_seq: *mut rosidl_runtime_rs::Sequence<SupervisorTfGoal_GetResult_Request>) -> bool;
}

// Corresponds to kalman_interfaces__action__SupervisorTfGoal_GetResult_Request
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorTfGoal_GetResult_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub goal_id: unique_identifier_msgs::msg::rmw::UUID,

}



impl Default for SupervisorTfGoal_GetResult_Request {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__action__SupervisorTfGoal_GetResult_Request__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__action__SupervisorTfGoal_GetResult_Request__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SupervisorTfGoal_GetResult_Request {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorTfGoal_GetResult_Request__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorTfGoal_GetResult_Request__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorTfGoal_GetResult_Request__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SupervisorTfGoal_GetResult_Request {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SupervisorTfGoal_GetResult_Request where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/action/SupervisorTfGoal_GetResult_Request";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorTfGoal_GetResult_Request() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorTfGoal_GetResult_Response() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__action__SupervisorTfGoal_GetResult_Response__init(msg: *mut SupervisorTfGoal_GetResult_Response) -> bool;
    fn kalman_interfaces__action__SupervisorTfGoal_GetResult_Response__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SupervisorTfGoal_GetResult_Response>, size: usize) -> bool;
    fn kalman_interfaces__action__SupervisorTfGoal_GetResult_Response__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SupervisorTfGoal_GetResult_Response>);
    fn kalman_interfaces__action__SupervisorTfGoal_GetResult_Response__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SupervisorTfGoal_GetResult_Response>, out_seq: *mut rosidl_runtime_rs::Sequence<SupervisorTfGoal_GetResult_Response>) -> bool;
}

// Corresponds to kalman_interfaces__action__SupervisorTfGoal_GetResult_Response
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorTfGoal_GetResult_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub status: i8,


    // This member is not documented.
    #[allow(missing_docs)]
    pub result: super::super::action::rmw::SupervisorTfGoal_Result,

}



impl Default for SupervisorTfGoal_GetResult_Response {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__action__SupervisorTfGoal_GetResult_Response__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__action__SupervisorTfGoal_GetResult_Response__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SupervisorTfGoal_GetResult_Response {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorTfGoal_GetResult_Response__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorTfGoal_GetResult_Response__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__action__SupervisorTfGoal_GetResult_Response__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SupervisorTfGoal_GetResult_Response {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SupervisorTfGoal_GetResult_Response where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/action/SupervisorTfGoal_GetResult_Response";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__action__SupervisorTfGoal_GetResult_Response() }
  }
}






#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_service_type_support_handle__kalman_interfaces__action__ArmGotoJointPose_SendGoal() -> *const std::ffi::c_void;
}

// Corresponds to kalman_interfaces__action__ArmGotoJointPose_SendGoal
#[allow(missing_docs, non_camel_case_types)]
pub struct ArmGotoJointPose_SendGoal;

impl rosidl_runtime_rs::Service for ArmGotoJointPose_SendGoal {
    type Request = ArmGotoJointPose_SendGoal_Request;
    type Response = ArmGotoJointPose_SendGoal_Response;

    fn get_type_support() -> *const std::ffi::c_void {
        // SAFETY: No preconditions for this function.
        unsafe { rosidl_typesupport_c__get_service_type_support_handle__kalman_interfaces__action__ArmGotoJointPose_SendGoal() }
    }
}




#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_service_type_support_handle__kalman_interfaces__action__ArmGotoJointPose_GetResult() -> *const std::ffi::c_void;
}

// Corresponds to kalman_interfaces__action__ArmGotoJointPose_GetResult
#[allow(missing_docs, non_camel_case_types)]
pub struct ArmGotoJointPose_GetResult;

impl rosidl_runtime_rs::Service for ArmGotoJointPose_GetResult {
    type Request = ArmGotoJointPose_GetResult_Request;
    type Response = ArmGotoJointPose_GetResult_Response;

    fn get_type_support() -> *const std::ffi::c_void {
        // SAFETY: No preconditions for this function.
        unsafe { rosidl_typesupport_c__get_service_type_support_handle__kalman_interfaces__action__ArmGotoJointPose_GetResult() }
    }
}




#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_service_type_support_handle__kalman_interfaces__action__MoveToPanelPose_SendGoal() -> *const std::ffi::c_void;
}

// Corresponds to kalman_interfaces__action__MoveToPanelPose_SendGoal
#[allow(missing_docs, non_camel_case_types)]
pub struct MoveToPanelPose_SendGoal;

impl rosidl_runtime_rs::Service for MoveToPanelPose_SendGoal {
    type Request = MoveToPanelPose_SendGoal_Request;
    type Response = MoveToPanelPose_SendGoal_Response;

    fn get_type_support() -> *const std::ffi::c_void {
        // SAFETY: No preconditions for this function.
        unsafe { rosidl_typesupport_c__get_service_type_support_handle__kalman_interfaces__action__MoveToPanelPose_SendGoal() }
    }
}




#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_service_type_support_handle__kalman_interfaces__action__MoveToPanelPose_GetResult() -> *const std::ffi::c_void;
}

// Corresponds to kalman_interfaces__action__MoveToPanelPose_GetResult
#[allow(missing_docs, non_camel_case_types)]
pub struct MoveToPanelPose_GetResult;

impl rosidl_runtime_rs::Service for MoveToPanelPose_GetResult {
    type Request = MoveToPanelPose_GetResult_Request;
    type Response = MoveToPanelPose_GetResult_Response;

    fn get_type_support() -> *const std::ffi::c_void {
        // SAFETY: No preconditions for this function.
        unsafe { rosidl_typesupport_c__get_service_type_support_handle__kalman_interfaces__action__MoveToPanelPose_GetResult() }
    }
}




#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_service_type_support_handle__kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal() -> *const std::ffi::c_void;
}

// Corresponds to kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal
#[allow(missing_docs, non_camel_case_types)]
pub struct SupervisorGpsArUcoSearch_SendGoal;

impl rosidl_runtime_rs::Service for SupervisorGpsArUcoSearch_SendGoal {
    type Request = SupervisorGpsArUcoSearch_SendGoal_Request;
    type Response = SupervisorGpsArUcoSearch_SendGoal_Response;

    fn get_type_support() -> *const std::ffi::c_void {
        // SAFETY: No preconditions for this function.
        unsafe { rosidl_typesupport_c__get_service_type_support_handle__kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal() }
    }
}




#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_service_type_support_handle__kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult() -> *const std::ffi::c_void;
}

// Corresponds to kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult
#[allow(missing_docs, non_camel_case_types)]
pub struct SupervisorGpsArUcoSearch_GetResult;

impl rosidl_runtime_rs::Service for SupervisorGpsArUcoSearch_GetResult {
    type Request = SupervisorGpsArUcoSearch_GetResult_Request;
    type Response = SupervisorGpsArUcoSearch_GetResult_Response;

    fn get_type_support() -> *const std::ffi::c_void {
        // SAFETY: No preconditions for this function.
        unsafe { rosidl_typesupport_c__get_service_type_support_handle__kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult() }
    }
}




#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_service_type_support_handle__kalman_interfaces__action__SupervisorGpsGoal_SendGoal() -> *const std::ffi::c_void;
}

// Corresponds to kalman_interfaces__action__SupervisorGpsGoal_SendGoal
#[allow(missing_docs, non_camel_case_types)]
pub struct SupervisorGpsGoal_SendGoal;

impl rosidl_runtime_rs::Service for SupervisorGpsGoal_SendGoal {
    type Request = SupervisorGpsGoal_SendGoal_Request;
    type Response = SupervisorGpsGoal_SendGoal_Response;

    fn get_type_support() -> *const std::ffi::c_void {
        // SAFETY: No preconditions for this function.
        unsafe { rosidl_typesupport_c__get_service_type_support_handle__kalman_interfaces__action__SupervisorGpsGoal_SendGoal() }
    }
}




#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_service_type_support_handle__kalman_interfaces__action__SupervisorGpsGoal_GetResult() -> *const std::ffi::c_void;
}

// Corresponds to kalman_interfaces__action__SupervisorGpsGoal_GetResult
#[allow(missing_docs, non_camel_case_types)]
pub struct SupervisorGpsGoal_GetResult;

impl rosidl_runtime_rs::Service for SupervisorGpsGoal_GetResult {
    type Request = SupervisorGpsGoal_GetResult_Request;
    type Response = SupervisorGpsGoal_GetResult_Response;

    fn get_type_support() -> *const std::ffi::c_void {
        // SAFETY: No preconditions for this function.
        unsafe { rosidl_typesupport_c__get_service_type_support_handle__kalman_interfaces__action__SupervisorGpsGoal_GetResult() }
    }
}




#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_service_type_support_handle__kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal() -> *const std::ffi::c_void;
}

// Corresponds to kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal
#[allow(missing_docs, non_camel_case_types)]
pub struct SupervisorGpsYoloSearch_SendGoal;

impl rosidl_runtime_rs::Service for SupervisorGpsYoloSearch_SendGoal {
    type Request = SupervisorGpsYoloSearch_SendGoal_Request;
    type Response = SupervisorGpsYoloSearch_SendGoal_Response;

    fn get_type_support() -> *const std::ffi::c_void {
        // SAFETY: No preconditions for this function.
        unsafe { rosidl_typesupport_c__get_service_type_support_handle__kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal() }
    }
}




#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_service_type_support_handle__kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult() -> *const std::ffi::c_void;
}

// Corresponds to kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult
#[allow(missing_docs, non_camel_case_types)]
pub struct SupervisorGpsYoloSearch_GetResult;

impl rosidl_runtime_rs::Service for SupervisorGpsYoloSearch_GetResult {
    type Request = SupervisorGpsYoloSearch_GetResult_Request;
    type Response = SupervisorGpsYoloSearch_GetResult_Response;

    fn get_type_support() -> *const std::ffi::c_void {
        // SAFETY: No preconditions for this function.
        unsafe { rosidl_typesupport_c__get_service_type_support_handle__kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult() }
    }
}




#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_service_type_support_handle__kalman_interfaces__action__SupervisorMappingGoals_SendGoal() -> *const std::ffi::c_void;
}

// Corresponds to kalman_interfaces__action__SupervisorMappingGoals_SendGoal
#[allow(missing_docs, non_camel_case_types)]
pub struct SupervisorMappingGoals_SendGoal;

impl rosidl_runtime_rs::Service for SupervisorMappingGoals_SendGoal {
    type Request = SupervisorMappingGoals_SendGoal_Request;
    type Response = SupervisorMappingGoals_SendGoal_Response;

    fn get_type_support() -> *const std::ffi::c_void {
        // SAFETY: No preconditions for this function.
        unsafe { rosidl_typesupport_c__get_service_type_support_handle__kalman_interfaces__action__SupervisorMappingGoals_SendGoal() }
    }
}




#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_service_type_support_handle__kalman_interfaces__action__SupervisorMappingGoals_GetResult() -> *const std::ffi::c_void;
}

// Corresponds to kalman_interfaces__action__SupervisorMappingGoals_GetResult
#[allow(missing_docs, non_camel_case_types)]
pub struct SupervisorMappingGoals_GetResult;

impl rosidl_runtime_rs::Service for SupervisorMappingGoals_GetResult {
    type Request = SupervisorMappingGoals_GetResult_Request;
    type Response = SupervisorMappingGoals_GetResult_Response;

    fn get_type_support() -> *const std::ffi::c_void {
        // SAFETY: No preconditions for this function.
        unsafe { rosidl_typesupport_c__get_service_type_support_handle__kalman_interfaces__action__SupervisorMappingGoals_GetResult() }
    }
}




#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_service_type_support_handle__kalman_interfaces__action__SupervisorTfGoal_SendGoal() -> *const std::ffi::c_void;
}

// Corresponds to kalman_interfaces__action__SupervisorTfGoal_SendGoal
#[allow(missing_docs, non_camel_case_types)]
pub struct SupervisorTfGoal_SendGoal;

impl rosidl_runtime_rs::Service for SupervisorTfGoal_SendGoal {
    type Request = SupervisorTfGoal_SendGoal_Request;
    type Response = SupervisorTfGoal_SendGoal_Response;

    fn get_type_support() -> *const std::ffi::c_void {
        // SAFETY: No preconditions for this function.
        unsafe { rosidl_typesupport_c__get_service_type_support_handle__kalman_interfaces__action__SupervisorTfGoal_SendGoal() }
    }
}




#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_service_type_support_handle__kalman_interfaces__action__SupervisorTfGoal_GetResult() -> *const std::ffi::c_void;
}

// Corresponds to kalman_interfaces__action__SupervisorTfGoal_GetResult
#[allow(missing_docs, non_camel_case_types)]
pub struct SupervisorTfGoal_GetResult;

impl rosidl_runtime_rs::Service for SupervisorTfGoal_GetResult {
    type Request = SupervisorTfGoal_GetResult_Request;
    type Response = SupervisorTfGoal_GetResult_Response;

    fn get_type_support() -> *const std::ffi::c_void {
        // SAFETY: No preconditions for this function.
        unsafe { rosidl_typesupport_c__get_service_type_support_handle__kalman_interfaces__action__SupervisorTfGoal_GetResult() }
    }
}


