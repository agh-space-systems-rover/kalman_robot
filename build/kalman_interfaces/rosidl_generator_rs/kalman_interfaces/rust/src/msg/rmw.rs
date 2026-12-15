#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__msg__ArcRscpRequest() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__msg__ArcRscpRequest__init(msg: *mut ArcRscpRequest) -> bool;
    fn kalman_interfaces__msg__ArcRscpRequest__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<ArcRscpRequest>, size: usize) -> bool;
    fn kalman_interfaces__msg__ArcRscpRequest__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<ArcRscpRequest>);
    fn kalman_interfaces__msg__ArcRscpRequest__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<ArcRscpRequest>, out_seq: *mut rosidl_runtime_rs::Sequence<ArcRscpRequest>) -> bool;
}

// Corresponds to kalman_interfaces__msg__ArcRscpRequest
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct ArcRscpRequest {

    // This member is not documented.
    #[allow(missing_docs)]
    pub type_: i32,

    /// ARM_DISARM
    pub arm: bool,

    /// SET_STAGE
    pub stage: u32,

    /// NAV_TO_GPS
    pub latitude: f64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub longitude: f64,

    /// SEARCH_AREA
    /// Reuse center from NAV_TO_GPS
    /// The radius (in meters).
    pub radius: f32,

}

impl ArcRscpRequest {

    // This constant is not documented.
    #[allow(missing_docs)]
    pub const ARM_DISARM: i32 = 0;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const SET_STAGE: i32 = 1;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const NAV_TO_GPS: i32 = 2;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const SEARCH_AREA: i32 = 3;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const START_EXPLORATION: i32 = 4;

}


impl Default for ArcRscpRequest {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__msg__ArcRscpRequest__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__msg__ArcRscpRequest__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for ArcRscpRequest {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__ArcRscpRequest__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__ArcRscpRequest__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__ArcRscpRequest__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for ArcRscpRequest {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for ArcRscpRequest where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/msg/ArcRscpRequest";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__msg__ArcRscpRequest() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__msg__ArcRscpResponse() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__msg__ArcRscpResponse__init(msg: *mut ArcRscpResponse) -> bool;
    fn kalman_interfaces__msg__ArcRscpResponse__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<ArcRscpResponse>, size: usize) -> bool;
    fn kalman_interfaces__msg__ArcRscpResponse__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<ArcRscpResponse>);
    fn kalman_interfaces__msg__ArcRscpResponse__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<ArcRscpResponse>, out_seq: *mut rosidl_runtime_rs::Sequence<ArcRscpResponse>) -> bool;
}

// Corresponds to kalman_interfaces__msg__ArcRscpResponse
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct ArcRscpResponse {

    // This member is not documented.
    #[allow(missing_docs)]
    pub type_: i32,

    /// ACK
    /// empty
    /// TASK_FINISHED
    /// empty
    /// GPS_COORDINATE
    pub latitude: f64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub longitude: f64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub altitude: f32,

    /// DISTANCE
    pub distance: f64,

    /// MESSAGE
    pub message: rosidl_runtime_rs::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub rover_state: i32,

    /// coordinate - reuse from GPS_COORDINATE
    pub heading: f64,

    /// battey state
    /// in volts
    pub voltage: f32,

    /// in amperes
    pub current: f32,

    /// Value between 0.0 and 1.0
    pub state_of_charge: f32,

}

impl ArcRscpResponse {

    // This constant is not documented.
    #[allow(missing_docs)]
    pub const ACK: i32 = 0;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const TASK_FINISHED: i32 = 1;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const GPS_COORDINATE: i32 = 2;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const DISTANCE: i32 = 3;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const MESSAGE: i32 = 4;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const ROVER_STATUS: i32 = 5;

    /// ROVER_STATUS
    /// Rover state
    pub const ROVER_STATE_DISARMED: i32 = 0;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const ROVER_STATE_AUTONOMOUS: i32 = 1;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const ROVER_STATE_MANUAL: i32 = 2;

}


impl Default for ArcRscpResponse {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__msg__ArcRscpResponse__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__msg__ArcRscpResponse__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for ArcRscpResponse {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__ArcRscpResponse__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__ArcRscpResponse__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__ArcRscpResponse__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for ArcRscpResponse {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for ArcRscpResponse where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/msg/ArcRscpResponse";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__msg__ArcRscpResponse() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__msg__ArmAxesLocks() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__msg__ArmAxesLocks__init(msg: *mut ArmAxesLocks) -> bool;
    fn kalman_interfaces__msg__ArmAxesLocks__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<ArmAxesLocks>, size: usize) -> bool;
    fn kalman_interfaces__msg__ArmAxesLocks__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<ArmAxesLocks>);
    fn kalman_interfaces__msg__ArmAxesLocks__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<ArmAxesLocks>, out_seq: *mut rosidl_runtime_rs::Sequence<ArmAxesLocks>) -> bool;
}

// Corresponds to kalman_interfaces__msg__ArmAxesLocks
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct ArmAxesLocks {

    // This member is not documented.
    #[allow(missing_docs)]
    pub x: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub y: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub z: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub roll: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub pitch: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub yaw: bool,

}



impl Default for ArmAxesLocks {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__msg__ArmAxesLocks__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__msg__ArmAxesLocks__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for ArmAxesLocks {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__ArmAxesLocks__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__ArmAxesLocks__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__ArmAxesLocks__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for ArmAxesLocks {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for ArmAxesLocks where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/msg/ArmAxesLocks";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__msg__ArmAxesLocks() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__msg__Camera2Dof() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__msg__Camera2Dof__init(msg: *mut Camera2Dof) -> bool;
    fn kalman_interfaces__msg__Camera2Dof__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<Camera2Dof>, size: usize) -> bool;
    fn kalman_interfaces__msg__Camera2Dof__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<Camera2Dof>);
    fn kalman_interfaces__msg__Camera2Dof__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<Camera2Dof>, out_seq: *mut rosidl_runtime_rs::Sequence<Camera2Dof>) -> bool;
}

// Corresponds to kalman_interfaces__msg__Camera2Dof
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct Camera2Dof {
    /// selects which camera (used to resolve servo IDs on the driver side)
    pub camera_id: u8,

    /// degrees
    pub yaw: f32,

    /// degrees
    pub pitch: f32,

}



impl Default for Camera2Dof {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__msg__Camera2Dof__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__msg__Camera2Dof__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for Camera2Dof {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__Camera2Dof__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__Camera2Dof__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__Camera2Dof__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for Camera2Dof {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for Camera2Dof where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/msg/Camera2Dof";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__msg__Camera2Dof() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__msg__ArmCompressed() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__msg__ArmCompressed__init(msg: *mut ArmCompressed) -> bool;
    fn kalman_interfaces__msg__ArmCompressed__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<ArmCompressed>, size: usize) -> bool;
    fn kalman_interfaces__msg__ArmCompressed__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<ArmCompressed>);
    fn kalman_interfaces__msg__ArmCompressed__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<ArmCompressed>, out_seq: *mut rosidl_runtime_rs::Sequence<ArmCompressed>) -> bool;
}

// Corresponds to kalman_interfaces__msg__ArmCompressed
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]

/// bit mask of joints which are sent in this command. LSB bit is joint 1, etc. If 1 then joint is sent, if 0 then joint is not sent

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct ArmCompressed {

    // This member is not documented.
    #[allow(missing_docs)]
    pub joints_mask: u8,

    /// joint speed from 0 to 200 (corresponding to -1 to 1 of gamepad axis)
    pub joints_data: rosidl_runtime_rs::Sequence<u8>,

}



impl Default for ArmCompressed {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__msg__ArmCompressed__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__msg__ArmCompressed__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for ArmCompressed {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__ArmCompressed__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__ArmCompressed__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__ArmCompressed__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for ArmCompressed {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for ArmCompressed where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/msg/ArmCompressed";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__msg__ArmCompressed() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__msg__ArmFkCommand() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__msg__ArmFkCommand__init(msg: *mut ArmFkCommand) -> bool;
    fn kalman_interfaces__msg__ArmFkCommand__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<ArmFkCommand>, size: usize) -> bool;
    fn kalman_interfaces__msg__ArmFkCommand__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<ArmFkCommand>);
    fn kalman_interfaces__msg__ArmFkCommand__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<ArmFkCommand>, out_seq: *mut rosidl_runtime_rs::Sequence<ArmFkCommand>) -> bool;
}

// Corresponds to kalman_interfaces__msg__ArmFkCommand
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct ArmFkCommand {

    // This member is not documented.
    #[allow(missing_docs)]
    pub gripper: f64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub joint_1: f64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub joint_2: f64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub joint_3: f64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub joint_4: f64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub joint_5: f64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub joint_6: f64,

}



impl Default for ArmFkCommand {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__msg__ArmFkCommand__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__msg__ArmFkCommand__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for ArmFkCommand {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__ArmFkCommand__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__ArmFkCommand__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__ArmFkCommand__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for ArmFkCommand {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for ArmFkCommand where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/msg/ArmFkCommand";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__msg__ArmFkCommand() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__msg__ArmGoalStatus() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__msg__ArmGoalStatus__init(msg: *mut ArmGoalStatus) -> bool;
    fn kalman_interfaces__msg__ArmGoalStatus__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<ArmGoalStatus>, size: usize) -> bool;
    fn kalman_interfaces__msg__ArmGoalStatus__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<ArmGoalStatus>);
    fn kalman_interfaces__msg__ArmGoalStatus__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<ArmGoalStatus>, out_seq: *mut rosidl_runtime_rs::Sequence<ArmGoalStatus>) -> bool;
}

// Corresponds to kalman_interfaces__msg__ArmGoalStatus
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct ArmGoalStatus {
    /// status id
    pub status: u8,

}

impl ArmGoalStatus {
    /// The goal was achieved successfully.
    pub const SUCCESS: u8 = 0;

    /// Sent cancel request to the action server, which is still processing the goal.
    pub const CANCELLING: u8 = 1;

    /// The goal was successfully cancelled.
    pub const CANCEL_SUCCESS: u8 = 2;

    /// The goal could not be cancelled
    pub const CANCEL_FAILED: u8 = 3;

    /// Received an abort request
    pub const ABORT_RECEIVED: u8 = 4;

    /// The goal was accepted by the action server
    pub const GOAL_ACCEPTED: u8 = 5;

    /// The goal was rejected by the action server
    pub const GOAL_REJECTED: u8 = 6;

    /// Failed to achieve the goal
    pub const FAILED: u8 = 7;

    /// Sent preempt request because another goal was received
    pub const PREEMPTING: u8 = 8;

    /// The goal ID is invalid
    pub const INVALID_ID: u8 = 9;

    /// uint8 TOO_FAR = 10 # The start of goal is too far from the current position
    /// An exception occurred
    pub const EXCEPTION: u8 = 11;

    /// The goal is being sent to the action server
    pub const GOAL_SENDING: u8 = 12;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const IDLE: u8 = 255;

}


impl Default for ArmGoalStatus {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__msg__ArmGoalStatus__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__msg__ArmGoalStatus__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for ArmGoalStatus {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__ArmGoalStatus__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__ArmGoalStatus__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__ArmGoalStatus__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for ArmGoalStatus {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for ArmGoalStatus where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/msg/ArmGoalStatus";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__msg__ArmGoalStatus() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__msg__ArmValues() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__msg__ArmValues__init(msg: *mut ArmValues) -> bool;
    fn kalman_interfaces__msg__ArmValues__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<ArmValues>, size: usize) -> bool;
    fn kalman_interfaces__msg__ArmValues__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<ArmValues>);
    fn kalman_interfaces__msg__ArmValues__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<ArmValues>, out_seq: *mut rosidl_runtime_rs::Sequence<ArmValues>) -> bool;
}

// Corresponds to kalman_interfaces__msg__ArmValues
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]

/// any kind of values for the arm
/// like angle or angular velocity

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct ArmValues {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::rmw::Header,

    /// rad or rad/s
    pub joints: [f32; 6],

    /// rad or rad/s
    pub jaw: f32,

}



impl Default for ArmValues {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__msg__ArmValues__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__msg__ArmValues__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for ArmValues {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__ArmValues__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__ArmValues__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__ArmValues__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for ArmValues {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for ArmValues where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/msg/ArmValues";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__msg__ArmValues() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__msg__ArmPoseSelect() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__msg__ArmPoseSelect__init(msg: *mut ArmPoseSelect) -> bool;
    fn kalman_interfaces__msg__ArmPoseSelect__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<ArmPoseSelect>, size: usize) -> bool;
    fn kalman_interfaces__msg__ArmPoseSelect__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<ArmPoseSelect>);
    fn kalman_interfaces__msg__ArmPoseSelect__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<ArmPoseSelect>, out_seq: *mut rosidl_runtime_rs::Sequence<ArmPoseSelect>) -> bool;
}

// Corresponds to kalman_interfaces__msg__ArmPoseSelect
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct ArmPoseSelect {
    /// pose number to execute
    pub pose_id: u8,

}

impl ArmPoseSelect {

    // This constant is not documented.
    #[allow(missing_docs)]
    pub const RESET_4_AND_6: u8 = 0;

}


impl Default for ArmPoseSelect {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__msg__ArmPoseSelect__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__msg__ArmPoseSelect__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for ArmPoseSelect {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__ArmPoseSelect__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__ArmPoseSelect__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__ArmPoseSelect__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for ArmPoseSelect {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for ArmPoseSelect where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/msg/ArmPoseSelect";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__msg__ArmPoseSelect() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__msg__ArmState() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__msg__ArmState__init(msg: *mut ArmState) -> bool;
    fn kalman_interfaces__msg__ArmState__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<ArmState>, size: usize) -> bool;
    fn kalman_interfaces__msg__ArmState__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<ArmState>);
    fn kalman_interfaces__msg__ArmState__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<ArmState>, out_seq: *mut rosidl_runtime_rs::Sequence<ArmState>) -> bool;
}

// Corresponds to kalman_interfaces__msg__ArmState
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct ArmState {

    // This member is not documented.
    #[allow(missing_docs)]
    pub servo_status: rosidl_runtime_rs::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub joint_1: f64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub joint_2: f64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub joint_3: f64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub joint_4: f64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub joint_5: f64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub joint_6: f64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub gripper_moving_joint: f64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub collision_velocity_factor: f64,

}



impl Default for ArmState {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__msg__ArmState__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__msg__ArmState__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for ArmState {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__ArmState__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__ArmState__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__ArmState__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for ArmState {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for ArmState where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/msg/ArmState";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__msg__ArmState() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__msg__ArmTrajectorySelect() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__msg__ArmTrajectorySelect__init(msg: *mut ArmTrajectorySelect) -> bool;
    fn kalman_interfaces__msg__ArmTrajectorySelect__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<ArmTrajectorySelect>, size: usize) -> bool;
    fn kalman_interfaces__msg__ArmTrajectorySelect__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<ArmTrajectorySelect>);
    fn kalman_interfaces__msg__ArmTrajectorySelect__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<ArmTrajectorySelect>, out_seq: *mut rosidl_runtime_rs::Sequence<ArmTrajectorySelect>) -> bool;
}

// Corresponds to kalman_interfaces__msg__ArmTrajectorySelect
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct ArmTrajectorySelect {
    /// trajectory number
    pub trajectory_id: u8,

}

impl ArmTrajectorySelect {

    // This constant is not documented.
    #[allow(missing_docs)]
    pub const GOAL: u8 = 0;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const SCIENCE_GOAL: u8 = 1;

}


impl Default for ArmTrajectorySelect {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__msg__ArmTrajectorySelect__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__msg__ArmTrajectorySelect__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for ArmTrajectorySelect {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__ArmTrajectorySelect__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__ArmTrajectorySelect__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__ArmTrajectorySelect__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for ArmTrajectorySelect {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for ArmTrajectorySelect where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/msg/ArmTrajectorySelect";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__msg__ArmTrajectorySelect() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__msg__Drill() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__msg__Drill__init(msg: *mut Drill) -> bool;
    fn kalman_interfaces__msg__Drill__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<Drill>, size: usize) -> bool;
    fn kalman_interfaces__msg__Drill__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<Drill>);
    fn kalman_interfaces__msg__Drill__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<Drill>, out_seq: *mut rosidl_runtime_rs::Sequence<Drill>) -> bool;
}

// Corresponds to kalman_interfaces__msg__Drill
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]

/// float32 arm # [-1, 1]; positive = down
/// ^ From an old ERC 2025 drill prototype.

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct Drill {
    /// [-1, 1]; positive = down
    pub rack: f32,

    /// [-1, 1]; positive = CCW rotation
    pub drill: f32,

}



impl Default for Drill {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__msg__Drill__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__msg__Drill__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for Drill {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__Drill__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__Drill__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__Drill__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for Drill {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for Drill where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/msg/Drill";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__msg__Drill() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__msg__DrillTelemetry() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__msg__DrillTelemetry__init(msg: *mut DrillTelemetry) -> bool;
    fn kalman_interfaces__msg__DrillTelemetry__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<DrillTelemetry>, size: usize) -> bool;
    fn kalman_interfaces__msg__DrillTelemetry__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<DrillTelemetry>);
    fn kalman_interfaces__msg__DrillTelemetry__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<DrillTelemetry>, out_seq: *mut rosidl_runtime_rs::Sequence<DrillTelemetry>) -> bool;
}

// Corresponds to kalman_interfaces__msg__DrillTelemetry
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct DrillTelemetry {

    // This member is not documented.
    #[allow(missing_docs)]
    pub depth_mm: f32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub rack_current: f32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub drill_current: f32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub flags: u8,


    // This member is not documented.
    #[allow(missing_docs)]
    pub upper_limit_pressed: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub lower_limit_pressed: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub autonomy_active: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub based: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub autonomy_state: u8,

}



impl Default for DrillTelemetry {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__msg__DrillTelemetry__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__msg__DrillTelemetry__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for DrillTelemetry {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__DrillTelemetry__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__DrillTelemetry__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__DrillTelemetry__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for DrillTelemetry {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for DrillTelemetry where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/msg/DrillTelemetry";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__msg__DrillTelemetry() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__msg__Drive() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__msg__Drive__init(msg: *mut Drive) -> bool;
    fn kalman_interfaces__msg__Drive__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<Drive>, size: usize) -> bool;
    fn kalman_interfaces__msg__Drive__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<Drive>);
    fn kalman_interfaces__msg__Drive__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<Drive>, out_seq: *mut rosidl_runtime_rs::Sequence<Drive>) -> bool;
}

// Corresponds to kalman_interfaces__msg__Drive
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct Drive {
    /// m/s; maximum wheel speed
    pub speed: f32,

    /// 1/m; turn radius; + = left, - = right
    pub inv_radius: f32,

    /// [-1, 1]; translational wheel angle; + = left, - = right; Values outside of [-1, 1] might be interpreted as over-translation - the wheels will collectively turn over 90 degrees by arcsin(2 - abs(sin_angle)) degrees. In this case inv_radius will be smoothly reduced to zero.
    pub sin_angle: f32,

    /// rad/s; in-place rotation speed; if non-zero, other fields are ignored; + = left, - = right
    pub rotation: f32,

}



impl Default for Drive {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__msg__Drive__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__msg__Drive__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for Drive {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__Drive__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__Drive__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__Drive__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for Drive {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for Drive where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/msg/Drive";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__msg__Drive() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__msg__GeoPath() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__msg__GeoPath__init(msg: *mut GeoPath) -> bool;
    fn kalman_interfaces__msg__GeoPath__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<GeoPath>, size: usize) -> bool;
    fn kalman_interfaces__msg__GeoPath__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<GeoPath>);
    fn kalman_interfaces__msg__GeoPath__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<GeoPath>, out_seq: *mut rosidl_runtime_rs::Sequence<GeoPath>) -> bool;
}

// Corresponds to kalman_interfaces__msg__GeoPath
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct GeoPath {
    /// lat,long vertices along a path
    pub points: rosidl_runtime_rs::Sequence<geographic_msgs::msg::rmw::GeoPoint>,

}



impl Default for GeoPath {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__msg__GeoPath__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__msg__GeoPath__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for GeoPath {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__GeoPath__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__GeoPath__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__GeoPath__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for GeoPath {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for GeoPath where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/msg/GeoPath";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__msg__GeoPath() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__msg__PixelPoint() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__msg__PixelPoint__init(msg: *mut PixelPoint) -> bool;
    fn kalman_interfaces__msg__PixelPoint__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<PixelPoint>, size: usize) -> bool;
    fn kalman_interfaces__msg__PixelPoint__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<PixelPoint>);
    fn kalman_interfaces__msg__PixelPoint__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<PixelPoint>, out_seq: *mut rosidl_runtime_rs::Sequence<PixelPoint>) -> bool;
}

// Corresponds to kalman_interfaces__msg__PixelPoint
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct PixelPoint {

    // This member is not documented.
    #[allow(missing_docs)]
    pub x: i32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub y: i32,

}



impl Default for PixelPoint {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__msg__PixelPoint__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__msg__PixelPoint__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for PixelPoint {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__PixelPoint__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__PixelPoint__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__PixelPoint__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for PixelPoint {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for PixelPoint where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/msg/PixelPoint";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__msg__PixelPoint() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__msg__InstanceContour() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__msg__InstanceContour__init(msg: *mut InstanceContour) -> bool;
    fn kalman_interfaces__msg__InstanceContour__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<InstanceContour>, size: usize) -> bool;
    fn kalman_interfaces__msg__InstanceContour__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<InstanceContour>);
    fn kalman_interfaces__msg__InstanceContour__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<InstanceContour>, out_seq: *mut rosidl_runtime_rs::Sequence<InstanceContour>) -> bool;
}

// Corresponds to kalman_interfaces__msg__InstanceContour
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct InstanceContour {

    // This member is not documented.
    #[allow(missing_docs)]
    pub id: rosidl_runtime_rs::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub class_id: rosidl_runtime_rs::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub score: f32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub points: rosidl_runtime_rs::Sequence<super::super::msg::rmw::PixelPoint>,

}



impl Default for InstanceContour {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__msg__InstanceContour__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__msg__InstanceContour__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for InstanceContour {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__InstanceContour__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__InstanceContour__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__InstanceContour__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for InstanceContour {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for InstanceContour where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/msg/InstanceContour";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__msg__InstanceContour() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__msg__InstanceContourArray() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__msg__InstanceContourArray__init(msg: *mut InstanceContourArray) -> bool;
    fn kalman_interfaces__msg__InstanceContourArray__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<InstanceContourArray>, size: usize) -> bool;
    fn kalman_interfaces__msg__InstanceContourArray__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<InstanceContourArray>);
    fn kalman_interfaces__msg__InstanceContourArray__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<InstanceContourArray>, out_seq: *mut rosidl_runtime_rs::Sequence<InstanceContourArray>) -> bool;
}

// Corresponds to kalman_interfaces__msg__InstanceContourArray
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct InstanceContourArray {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::rmw::Header,


    // This member is not documented.
    #[allow(missing_docs)]
    pub image_width: u32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub image_height: u32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub instances: rosidl_runtime_rs::Sequence<super::super::msg::rmw::InstanceContour>,

}



impl Default for InstanceContourArray {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__msg__InstanceContourArray__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__msg__InstanceContourArray__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for InstanceContourArray {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__InstanceContourArray__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__InstanceContourArray__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__InstanceContourArray__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for InstanceContourArray {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for InstanceContourArray where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/msg/InstanceContourArray";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__msg__InstanceContourArray() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__msg__MasterMessage() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__msg__MasterMessage__init(msg: *mut MasterMessage) -> bool;
    fn kalman_interfaces__msg__MasterMessage__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<MasterMessage>, size: usize) -> bool;
    fn kalman_interfaces__msg__MasterMessage__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<MasterMessage>);
    fn kalman_interfaces__msg__MasterMessage__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<MasterMessage>, out_seq: *mut rosidl_runtime_rs::Sequence<MasterMessage>) -> bool;
}

// Corresponds to kalman_interfaces__msg__MasterMessage
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct MasterMessage {
    /// command number
    pub cmd: u8,

    /// command data
    pub data: rosidl_runtime_rs::Sequence<u8>,

}

impl MasterMessage {

    // This constant is not documented.
    #[allow(missing_docs)]
    pub const AUTONOMY_SWITCH: u8 = 32;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const MOTOR_SET_WHEELS: u8 = 64;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const MOTOR_GET_TEMPERATURE: u8 = 66;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const MOTOR_SET_ESTOP: u8 = 67;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const MOTOR_GET_ESTOP: u8 = 69;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const MOTOR_GET_WHEELS: u8 = 79;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const SERVO_SET: u8 = 80;

    /// uint8 DRILL_DRILL = 0x51
    pub const SAND_STORAGE_CMD: u8 = 83;

    /// uint8 DRILL_RACK = 0x53
    pub const PH_RAIL: u8 = 83;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const SCALE_REQ: u8 = 87;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const PH_RES: u8 = 92;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const SCALE_RES: u8 = 91;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const PH_REQ: u8 = 89;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const LASER_DIST: u8 = 90;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const TO_UNIVERSAL: u8 = 94;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const UEUOS_SET_STATE: u8 = 112;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const UEUOS_SET_COLOR: u8 = 113;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const UEUOS_SET_EFFECT: u8 = 114;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const GS_TO_PC: u8 = 128;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const PC_TO_GS: u8 = 129;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const GS_TO_ESP: u8 = 132;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const ESP_TO_GS: u8 = 133;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const GS_TO_ARM: u8 = 134;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const ARM_TO_GS: u8 = 135;

    /// No ARM_TO_PC and PC_TO_ARM because they are not needed.
    pub const FEED_SET_CAMERA: u8 = 177;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const FEED_SET_CHANNEL: u8 = 178;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const FEED_SET_POWER: u8 = 179;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const ARM_SEND_SPACEMOUSE: u8 = 180;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const CAM_2DOF_SET: u8 = 191;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const DRILL_ARM: u8 = 208;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const DRILL_B_BRIDGE_SET: u8 = 209;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const DRILL_C_BRIDGE_SET: u8 = 210;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const DRILL_SET_DRILL_GEAR: u8 = 211;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const DRILL_AUTONOMY: u8 = 213;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const DRILL_TELEMETRY: u8 = 214;

}


impl Default for MasterMessage {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__msg__MasterMessage__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__msg__MasterMessage__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for MasterMessage {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__MasterMessage__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__MasterMessage__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__MasterMessage__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for MasterMessage {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for MasterMessage where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/msg/MasterMessage";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__msg__MasterMessage() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__msg__SupervisorMappingGoal() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__msg__SupervisorMappingGoal__init(msg: *mut SupervisorMappingGoal) -> bool;
    fn kalman_interfaces__msg__SupervisorMappingGoal__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SupervisorMappingGoal>, size: usize) -> bool;
    fn kalman_interfaces__msg__SupervisorMappingGoal__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SupervisorMappingGoal>);
    fn kalman_interfaces__msg__SupervisorMappingGoal__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SupervisorMappingGoal>, out_seq: *mut rosidl_runtime_rs::Sequence<SupervisorMappingGoal>) -> bool;
}

// Corresponds to kalman_interfaces__msg__SupervisorMappingGoal
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorMappingGoal {

    // This member is not documented.
    #[allow(missing_docs)]
    pub type_: u8,


    // This member is not documented.
    #[allow(missing_docs)]
    pub location: geometry_msgs::msg::rmw::Point,

}

impl SupervisorMappingGoal {

    // This constant is not documented.
    #[allow(missing_docs)]
    pub const NAVIGATE_TO_PRECISE_LOCATION: u8 = 0;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const NAVIGATE_TO_ROUGH_LOCATION: u8 = 1;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const ATTEMPT_LOOP_CLOSURE: u8 = 2;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const TAKE_PHOTOS: u8 = 3;

}


impl Default for SupervisorMappingGoal {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__msg__SupervisorMappingGoal__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__msg__SupervisorMappingGoal__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SupervisorMappingGoal {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__SupervisorMappingGoal__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__SupervisorMappingGoal__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__SupervisorMappingGoal__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SupervisorMappingGoal {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SupervisorMappingGoal where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/msg/SupervisorMappingGoal";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__msg__SupervisorMappingGoal() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__msg__WheelState() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__msg__WheelState__init(msg: *mut WheelState) -> bool;
    fn kalman_interfaces__msg__WheelState__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<WheelState>, size: usize) -> bool;
    fn kalman_interfaces__msg__WheelState__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<WheelState>);
    fn kalman_interfaces__msg__WheelState__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<WheelState>, out_seq: *mut rosidl_runtime_rs::Sequence<WheelState>) -> bool;
}

// Corresponds to kalman_interfaces__msg__WheelState
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]

/// linear velocity in m/s

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct WheelState {

    // This member is not documented.
    #[allow(missing_docs)]
    pub velocity: f32,

    /// radians; 0 is forward; pi/2 is left; -pi/2 is right
    pub angle: f32,

}



impl Default for WheelState {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__msg__WheelState__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__msg__WheelState__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for WheelState {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__WheelState__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__WheelState__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__WheelState__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for WheelState {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for WheelState where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/msg/WheelState";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__msg__WheelState() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__msg__WheelStates() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__msg__WheelStates__init(msg: *mut WheelStates) -> bool;
    fn kalman_interfaces__msg__WheelStates__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<WheelStates>, size: usize) -> bool;
    fn kalman_interfaces__msg__WheelStates__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<WheelStates>);
    fn kalman_interfaces__msg__WheelStates__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<WheelStates>, out_seq: *mut rosidl_runtime_rs::Sequence<WheelStates>) -> bool;
}

// Corresponds to kalman_interfaces__msg__WheelStates
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct WheelStates {

    // This member is not documented.
    #[allow(missing_docs)]
    pub front_left: super::super::msg::rmw::WheelState,


    // This member is not documented.
    #[allow(missing_docs)]
    pub front_right: super::super::msg::rmw::WheelState,


    // This member is not documented.
    #[allow(missing_docs)]
    pub back_left: super::super::msg::rmw::WheelState,


    // This member is not documented.
    #[allow(missing_docs)]
    pub back_right: super::super::msg::rmw::WheelState,

}



impl Default for WheelStates {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__msg__WheelStates__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__msg__WheelStates__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for WheelStates {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__WheelStates__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__WheelStates__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__WheelStates__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for WheelStates {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for WheelStates where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/msg/WheelStates";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__msg__WheelStates() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__msg__WheelTemperature() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__msg__WheelTemperature__init(msg: *mut WheelTemperature) -> bool;
    fn kalman_interfaces__msg__WheelTemperature__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<WheelTemperature>, size: usize) -> bool;
    fn kalman_interfaces__msg__WheelTemperature__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<WheelTemperature>);
    fn kalman_interfaces__msg__WheelTemperature__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<WheelTemperature>, out_seq: *mut rosidl_runtime_rs::Sequence<WheelTemperature>) -> bool;
}

// Corresponds to kalman_interfaces__msg__WheelTemperature
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]

/// wheel motor temperature in Kelvin

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct WheelTemperature {

    // This member is not documented.
    #[allow(missing_docs)]
    pub motor: f32,

    /// swivel motor temperature in Kelvin
    pub swivel: f32,

}



impl Default for WheelTemperature {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__msg__WheelTemperature__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__msg__WheelTemperature__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for WheelTemperature {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__WheelTemperature__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__WheelTemperature__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__WheelTemperature__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for WheelTemperature {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for WheelTemperature where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/msg/WheelTemperature";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__msg__WheelTemperature() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__msg__WheelTemperatures() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__msg__WheelTemperatures__init(msg: *mut WheelTemperatures) -> bool;
    fn kalman_interfaces__msg__WheelTemperatures__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<WheelTemperatures>, size: usize) -> bool;
    fn kalman_interfaces__msg__WheelTemperatures__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<WheelTemperatures>);
    fn kalman_interfaces__msg__WheelTemperatures__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<WheelTemperatures>, out_seq: *mut rosidl_runtime_rs::Sequence<WheelTemperatures>) -> bool;
}

// Corresponds to kalman_interfaces__msg__WheelTemperatures
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct WheelTemperatures {

    // This member is not documented.
    #[allow(missing_docs)]
    pub front_left: super::super::msg::rmw::WheelTemperature,


    // This member is not documented.
    #[allow(missing_docs)]
    pub front_right: super::super::msg::rmw::WheelTemperature,


    // This member is not documented.
    #[allow(missing_docs)]
    pub back_left: super::super::msg::rmw::WheelTemperature,


    // This member is not documented.
    #[allow(missing_docs)]
    pub back_right: super::super::msg::rmw::WheelTemperature,

}



impl Default for WheelTemperatures {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__msg__WheelTemperatures__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__msg__WheelTemperatures__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for WheelTemperatures {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__WheelTemperatures__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__WheelTemperatures__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__msg__WheelTemperatures__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for WheelTemperatures {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for WheelTemperatures where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/msg/WheelTemperatures";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__msg__WheelTemperatures() }
  }
}


