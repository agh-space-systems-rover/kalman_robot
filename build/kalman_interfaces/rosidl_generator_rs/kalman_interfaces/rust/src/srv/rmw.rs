#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};



#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__srv__ReadPkgConfigFile_Request() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__srv__ReadPkgConfigFile_Request__init(msg: *mut ReadPkgConfigFile_Request) -> bool;
    fn kalman_interfaces__srv__ReadPkgConfigFile_Request__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<ReadPkgConfigFile_Request>, size: usize) -> bool;
    fn kalman_interfaces__srv__ReadPkgConfigFile_Request__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<ReadPkgConfigFile_Request>);
    fn kalman_interfaces__srv__ReadPkgConfigFile_Request__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<ReadPkgConfigFile_Request>, out_seq: *mut rosidl_runtime_rs::Sequence<ReadPkgConfigFile_Request>) -> bool;
}

// Corresponds to kalman_interfaces__srv__ReadPkgConfigFile_Request
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct ReadPkgConfigFile_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub pkg: rosidl_runtime_rs::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub path: rosidl_runtime_rs::String,

}



impl Default for ReadPkgConfigFile_Request {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__srv__ReadPkgConfigFile_Request__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__srv__ReadPkgConfigFile_Request__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for ReadPkgConfigFile_Request {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__srv__ReadPkgConfigFile_Request__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__srv__ReadPkgConfigFile_Request__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__srv__ReadPkgConfigFile_Request__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for ReadPkgConfigFile_Request {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for ReadPkgConfigFile_Request where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/srv/ReadPkgConfigFile_Request";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__srv__ReadPkgConfigFile_Request() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__srv__ReadPkgConfigFile_Response() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__srv__ReadPkgConfigFile_Response__init(msg: *mut ReadPkgConfigFile_Response) -> bool;
    fn kalman_interfaces__srv__ReadPkgConfigFile_Response__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<ReadPkgConfigFile_Response>, size: usize) -> bool;
    fn kalman_interfaces__srv__ReadPkgConfigFile_Response__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<ReadPkgConfigFile_Response>);
    fn kalman_interfaces__srv__ReadPkgConfigFile_Response__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<ReadPkgConfigFile_Response>, out_seq: *mut rosidl_runtime_rs::Sequence<ReadPkgConfigFile_Response>) -> bool;
}

// Corresponds to kalman_interfaces__srv__ReadPkgConfigFile_Response
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct ReadPkgConfigFile_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub content: rosidl_runtime_rs::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub success: bool,

}



impl Default for ReadPkgConfigFile_Response {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__srv__ReadPkgConfigFile_Response__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__srv__ReadPkgConfigFile_Response__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for ReadPkgConfigFile_Response {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__srv__ReadPkgConfigFile_Response__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__srv__ReadPkgConfigFile_Response__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__srv__ReadPkgConfigFile_Response__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for ReadPkgConfigFile_Response {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for ReadPkgConfigFile_Response where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/srv/ReadPkgConfigFile_Response";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__srv__ReadPkgConfigFile_Response() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__srv__SetFeed_Request() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__srv__SetFeed_Request__init(msg: *mut SetFeed_Request) -> bool;
    fn kalman_interfaces__srv__SetFeed_Request__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SetFeed_Request>, size: usize) -> bool;
    fn kalman_interfaces__srv__SetFeed_Request__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SetFeed_Request>);
    fn kalman_interfaces__srv__SetFeed_Request__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SetFeed_Request>, out_seq: *mut rosidl_runtime_rs::Sequence<SetFeed_Request>) -> bool;
}

// Corresponds to kalman_interfaces__srv__SetFeed_Request
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SetFeed_Request {
    /// 1 or 2
    pub feed: u8,

    /// 1 to 8; 0 = unchanged
    pub camera: u8,

    /// 1 to 40; 0 = unchanged
    pub channel: u8,

    /// 1 to 4; 0 = unchanged
    pub power: u8,

}



impl Default for SetFeed_Request {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__srv__SetFeed_Request__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__srv__SetFeed_Request__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SetFeed_Request {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__srv__SetFeed_Request__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__srv__SetFeed_Request__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__srv__SetFeed_Request__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SetFeed_Request {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SetFeed_Request where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/srv/SetFeed_Request";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__srv__SetFeed_Request() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__srv__SetFeed_Response() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__srv__SetFeed_Response__init(msg: *mut SetFeed_Response) -> bool;
    fn kalman_interfaces__srv__SetFeed_Response__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SetFeed_Response>, size: usize) -> bool;
    fn kalman_interfaces__srv__SetFeed_Response__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SetFeed_Response>);
    fn kalman_interfaces__srv__SetFeed_Response__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SetFeed_Response>, out_seq: *mut rosidl_runtime_rs::Sequence<SetFeed_Response>) -> bool;
}

// Corresponds to kalman_interfaces__srv__SetFeed_Response
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SetFeed_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub structure_needs_at_least_one_member: u8,

}



impl Default for SetFeed_Response {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__srv__SetFeed_Response__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__srv__SetFeed_Response__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SetFeed_Response {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__srv__SetFeed_Response__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__srv__SetFeed_Response__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__srv__SetFeed_Response__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SetFeed_Response {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SetFeed_Response where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/srv/SetFeed_Response";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__srv__SetFeed_Response() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__srv__SetUeuosColor_Request() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__srv__SetUeuosColor_Request__init(msg: *mut SetUeuosColor_Request) -> bool;
    fn kalman_interfaces__srv__SetUeuosColor_Request__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SetUeuosColor_Request>, size: usize) -> bool;
    fn kalman_interfaces__srv__SetUeuosColor_Request__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SetUeuosColor_Request>);
    fn kalman_interfaces__srv__SetUeuosColor_Request__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SetUeuosColor_Request>, out_seq: *mut rosidl_runtime_rs::Sequence<SetUeuosColor_Request>) -> bool;
}

// Corresponds to kalman_interfaces__srv__SetUeuosColor_Request
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SetUeuosColor_Request {
    /// Alpha is unused.
    pub color: std_msgs::msg::rmw::ColorRGBA,

}



impl Default for SetUeuosColor_Request {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__srv__SetUeuosColor_Request__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__srv__SetUeuosColor_Request__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SetUeuosColor_Request {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__srv__SetUeuosColor_Request__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__srv__SetUeuosColor_Request__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__srv__SetUeuosColor_Request__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SetUeuosColor_Request {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SetUeuosColor_Request where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/srv/SetUeuosColor_Request";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__srv__SetUeuosColor_Request() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__srv__SetUeuosColor_Response() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__srv__SetUeuosColor_Response__init(msg: *mut SetUeuosColor_Response) -> bool;
    fn kalman_interfaces__srv__SetUeuosColor_Response__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SetUeuosColor_Response>, size: usize) -> bool;
    fn kalman_interfaces__srv__SetUeuosColor_Response__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SetUeuosColor_Response>);
    fn kalman_interfaces__srv__SetUeuosColor_Response__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SetUeuosColor_Response>, out_seq: *mut rosidl_runtime_rs::Sequence<SetUeuosColor_Response>) -> bool;
}

// Corresponds to kalman_interfaces__srv__SetUeuosColor_Response
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SetUeuosColor_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub structure_needs_at_least_one_member: u8,

}



impl Default for SetUeuosColor_Response {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__srv__SetUeuosColor_Response__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__srv__SetUeuosColor_Response__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SetUeuosColor_Response {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__srv__SetUeuosColor_Response__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__srv__SetUeuosColor_Response__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__srv__SetUeuosColor_Response__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SetUeuosColor_Response {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SetUeuosColor_Response where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/srv/SetUeuosColor_Response";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__srv__SetUeuosColor_Response() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__srv__SetUeuosEffect_Request() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__srv__SetUeuosEffect_Request__init(msg: *mut SetUeuosEffect_Request) -> bool;
    fn kalman_interfaces__srv__SetUeuosEffect_Request__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SetUeuosEffect_Request>, size: usize) -> bool;
    fn kalman_interfaces__srv__SetUeuosEffect_Request__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SetUeuosEffect_Request>);
    fn kalman_interfaces__srv__SetUeuosEffect_Request__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SetUeuosEffect_Request>, out_seq: *mut rosidl_runtime_rs::Sequence<SetUeuosEffect_Request>) -> bool;
}

// Corresponds to kalman_interfaces__srv__SetUeuosEffect_Request
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SetUeuosEffect_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub effect: u8,

}

impl SetUeuosEffect_Request {

    // This constant is not documented.
    #[allow(missing_docs)]
    pub const BOOT: u8 = 0;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const RAINBOW: u8 = 1;

}


impl Default for SetUeuosEffect_Request {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__srv__SetUeuosEffect_Request__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__srv__SetUeuosEffect_Request__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SetUeuosEffect_Request {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__srv__SetUeuosEffect_Request__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__srv__SetUeuosEffect_Request__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__srv__SetUeuosEffect_Request__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SetUeuosEffect_Request {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SetUeuosEffect_Request where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/srv/SetUeuosEffect_Request";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__srv__SetUeuosEffect_Request() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__srv__SetUeuosEffect_Response() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__srv__SetUeuosEffect_Response__init(msg: *mut SetUeuosEffect_Response) -> bool;
    fn kalman_interfaces__srv__SetUeuosEffect_Response__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SetUeuosEffect_Response>, size: usize) -> bool;
    fn kalman_interfaces__srv__SetUeuosEffect_Response__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SetUeuosEffect_Response>);
    fn kalman_interfaces__srv__SetUeuosEffect_Response__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SetUeuosEffect_Response>, out_seq: *mut rosidl_runtime_rs::Sequence<SetUeuosEffect_Response>) -> bool;
}

// Corresponds to kalman_interfaces__srv__SetUeuosEffect_Response
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SetUeuosEffect_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub structure_needs_at_least_one_member: u8,

}



impl Default for SetUeuosEffect_Response {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__srv__SetUeuosEffect_Response__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__srv__SetUeuosEffect_Response__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SetUeuosEffect_Response {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__srv__SetUeuosEffect_Response__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__srv__SetUeuosEffect_Response__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__srv__SetUeuosEffect_Response__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SetUeuosEffect_Response {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SetUeuosEffect_Response where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/srv/SetUeuosEffect_Response";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__srv__SetUeuosEffect_Response() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__srv__SetUeuosState_Request() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__srv__SetUeuosState_Request__init(msg: *mut SetUeuosState_Request) -> bool;
    fn kalman_interfaces__srv__SetUeuosState_Request__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SetUeuosState_Request>, size: usize) -> bool;
    fn kalman_interfaces__srv__SetUeuosState_Request__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SetUeuosState_Request>);
    fn kalman_interfaces__srv__SetUeuosState_Request__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SetUeuosState_Request>, out_seq: *mut rosidl_runtime_rs::Sequence<SetUeuosState_Request>) -> bool;
}

// Corresponds to kalman_interfaces__srv__SetUeuosState_Request
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SetUeuosState_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub state: u8,

}

impl SetUeuosState_Request {

    // This constant is not documented.
    #[allow(missing_docs)]
    pub const OFF: u8 = 0;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const AUTONOMY: u8 = 1;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const TELEOP: u8 = 2;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const FINISHED: u8 = 3;

}


impl Default for SetUeuosState_Request {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__srv__SetUeuosState_Request__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__srv__SetUeuosState_Request__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SetUeuosState_Request {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__srv__SetUeuosState_Request__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__srv__SetUeuosState_Request__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__srv__SetUeuosState_Request__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SetUeuosState_Request {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SetUeuosState_Request where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/srv/SetUeuosState_Request";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__srv__SetUeuosState_Request() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__srv__SetUeuosState_Response() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__srv__SetUeuosState_Response__init(msg: *mut SetUeuosState_Response) -> bool;
    fn kalman_interfaces__srv__SetUeuosState_Response__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SetUeuosState_Response>, size: usize) -> bool;
    fn kalman_interfaces__srv__SetUeuosState_Response__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SetUeuosState_Response>);
    fn kalman_interfaces__srv__SetUeuosState_Response__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SetUeuosState_Response>, out_seq: *mut rosidl_runtime_rs::Sequence<SetUeuosState_Response>) -> bool;
}

// Corresponds to kalman_interfaces__srv__SetUeuosState_Response
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SetUeuosState_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub structure_needs_at_least_one_member: u8,

}



impl Default for SetUeuosState_Response {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__srv__SetUeuosState_Response__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__srv__SetUeuosState_Response__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SetUeuosState_Response {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__srv__SetUeuosState_Response__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__srv__SetUeuosState_Response__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__srv__SetUeuosState_Response__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SetUeuosState_Response {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SetUeuosState_Response where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/srv/SetUeuosState_Response";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__srv__SetUeuosState_Response() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__srv__SpoofGps_Request() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__srv__SpoofGps_Request__init(msg: *mut SpoofGps_Request) -> bool;
    fn kalman_interfaces__srv__SpoofGps_Request__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SpoofGps_Request>, size: usize) -> bool;
    fn kalman_interfaces__srv__SpoofGps_Request__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SpoofGps_Request>);
    fn kalman_interfaces__srv__SpoofGps_Request__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SpoofGps_Request>, out_seq: *mut rosidl_runtime_rs::Sequence<SpoofGps_Request>) -> bool;
}

// Corresponds to kalman_interfaces__srv__SpoofGps_Request
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SpoofGps_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub location: geographic_msgs::msg::rmw::GeoPoint,

}



impl Default for SpoofGps_Request {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__srv__SpoofGps_Request__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__srv__SpoofGps_Request__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SpoofGps_Request {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__srv__SpoofGps_Request__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__srv__SpoofGps_Request__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__srv__SpoofGps_Request__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SpoofGps_Request {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SpoofGps_Request where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/srv/SpoofGps_Request";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__srv__SpoofGps_Request() }
  }
}


#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__srv__SpoofGps_Response() -> *const std::ffi::c_void;
}

#[link(name = "kalman_interfaces__rosidl_generator_c")]
extern "C" {
    fn kalman_interfaces__srv__SpoofGps_Response__init(msg: *mut SpoofGps_Response) -> bool;
    fn kalman_interfaces__srv__SpoofGps_Response__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SpoofGps_Response>, size: usize) -> bool;
    fn kalman_interfaces__srv__SpoofGps_Response__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SpoofGps_Response>);
    fn kalman_interfaces__srv__SpoofGps_Response__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SpoofGps_Response>, out_seq: *mut rosidl_runtime_rs::Sequence<SpoofGps_Response>) -> bool;
}

// Corresponds to kalman_interfaces__srv__SpoofGps_Response
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SpoofGps_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub structure_needs_at_least_one_member: u8,

}



impl Default for SpoofGps_Response {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !kalman_interfaces__srv__SpoofGps_Response__init(&mut msg as *mut _) {
        panic!("Call to kalman_interfaces__srv__SpoofGps_Response__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SpoofGps_Response {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__srv__SpoofGps_Response__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__srv__SpoofGps_Response__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { kalman_interfaces__srv__SpoofGps_Response__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SpoofGps_Response {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SpoofGps_Response where Self: Sized {
  const TYPE_NAME: &'static str = "kalman_interfaces/srv/SpoofGps_Response";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__kalman_interfaces__srv__SpoofGps_Response() }
  }
}






#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_service_type_support_handle__kalman_interfaces__srv__ReadPkgConfigFile() -> *const std::ffi::c_void;
}

// Corresponds to kalman_interfaces__srv__ReadPkgConfigFile
#[allow(missing_docs, non_camel_case_types)]
pub struct ReadPkgConfigFile;

impl rosidl_runtime_rs::Service for ReadPkgConfigFile {
    type Request = ReadPkgConfigFile_Request;
    type Response = ReadPkgConfigFile_Response;

    fn get_type_support() -> *const std::ffi::c_void {
        // SAFETY: No preconditions for this function.
        unsafe { rosidl_typesupport_c__get_service_type_support_handle__kalman_interfaces__srv__ReadPkgConfigFile() }
    }
}




#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_service_type_support_handle__kalman_interfaces__srv__SetFeed() -> *const std::ffi::c_void;
}

// Corresponds to kalman_interfaces__srv__SetFeed
#[allow(missing_docs, non_camel_case_types)]
pub struct SetFeed;

impl rosidl_runtime_rs::Service for SetFeed {
    type Request = SetFeed_Request;
    type Response = SetFeed_Response;

    fn get_type_support() -> *const std::ffi::c_void {
        // SAFETY: No preconditions for this function.
        unsafe { rosidl_typesupport_c__get_service_type_support_handle__kalman_interfaces__srv__SetFeed() }
    }
}




#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_service_type_support_handle__kalman_interfaces__srv__SetUeuosColor() -> *const std::ffi::c_void;
}

// Corresponds to kalman_interfaces__srv__SetUeuosColor
#[allow(missing_docs, non_camel_case_types)]
pub struct SetUeuosColor;

impl rosidl_runtime_rs::Service for SetUeuosColor {
    type Request = SetUeuosColor_Request;
    type Response = SetUeuosColor_Response;

    fn get_type_support() -> *const std::ffi::c_void {
        // SAFETY: No preconditions for this function.
        unsafe { rosidl_typesupport_c__get_service_type_support_handle__kalman_interfaces__srv__SetUeuosColor() }
    }
}




#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_service_type_support_handle__kalman_interfaces__srv__SetUeuosEffect() -> *const std::ffi::c_void;
}

// Corresponds to kalman_interfaces__srv__SetUeuosEffect
#[allow(missing_docs, non_camel_case_types)]
pub struct SetUeuosEffect;

impl rosidl_runtime_rs::Service for SetUeuosEffect {
    type Request = SetUeuosEffect_Request;
    type Response = SetUeuosEffect_Response;

    fn get_type_support() -> *const std::ffi::c_void {
        // SAFETY: No preconditions for this function.
        unsafe { rosidl_typesupport_c__get_service_type_support_handle__kalman_interfaces__srv__SetUeuosEffect() }
    }
}




#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_service_type_support_handle__kalman_interfaces__srv__SetUeuosState() -> *const std::ffi::c_void;
}

// Corresponds to kalman_interfaces__srv__SetUeuosState
#[allow(missing_docs, non_camel_case_types)]
pub struct SetUeuosState;

impl rosidl_runtime_rs::Service for SetUeuosState {
    type Request = SetUeuosState_Request;
    type Response = SetUeuosState_Response;

    fn get_type_support() -> *const std::ffi::c_void {
        // SAFETY: No preconditions for this function.
        unsafe { rosidl_typesupport_c__get_service_type_support_handle__kalman_interfaces__srv__SetUeuosState() }
    }
}




#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_service_type_support_handle__kalman_interfaces__srv__SpoofGps() -> *const std::ffi::c_void;
}

// Corresponds to kalman_interfaces__srv__SpoofGps
#[allow(missing_docs, non_camel_case_types)]
pub struct SpoofGps;

impl rosidl_runtime_rs::Service for SpoofGps {
    type Request = SpoofGps_Request;
    type Response = SpoofGps_Response;

    fn get_type_support() -> *const std::ffi::c_void {
        // SAFETY: No preconditions for this function.
        unsafe { rosidl_typesupport_c__get_service_type_support_handle__kalman_interfaces__srv__SpoofGps() }
    }
}


