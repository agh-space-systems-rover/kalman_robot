#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};




// Corresponds to kalman_interfaces__srv__ReadPkgConfigFile_Request

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct ReadPkgConfigFile_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub pkg: std::string::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub path: std::string::String,

}



impl Default for ReadPkgConfigFile_Request {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::ReadPkgConfigFile_Request::default())
  }
}

impl rosidl_runtime_rs::Message for ReadPkgConfigFile_Request {
  type RmwMsg = super::srv::rmw::ReadPkgConfigFile_Request;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        pkg: msg.pkg.as_str().into(),
        path: msg.path.as_str().into(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        pkg: msg.pkg.as_str().into(),
        path: msg.path.as_str().into(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      pkg: msg.pkg.to_string(),
      path: msg.path.to_string(),
    }
  }
}


// Corresponds to kalman_interfaces__srv__ReadPkgConfigFile_Response

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct ReadPkgConfigFile_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub content: std::string::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub success: bool,

}



impl Default for ReadPkgConfigFile_Response {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::ReadPkgConfigFile_Response::default())
  }
}

impl rosidl_runtime_rs::Message for ReadPkgConfigFile_Response {
  type RmwMsg = super::srv::rmw::ReadPkgConfigFile_Response;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        content: msg.content.as_str().into(),
        success: msg.success,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        content: msg.content.as_str().into(),
      success: msg.success,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      content: msg.content.to_string(),
      success: msg.success,
    }
  }
}


// Corresponds to kalman_interfaces__srv__SetFeed_Request

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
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
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::SetFeed_Request::default())
  }
}

impl rosidl_runtime_rs::Message for SetFeed_Request {
  type RmwMsg = super::srv::rmw::SetFeed_Request;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        feed: msg.feed,
        camera: msg.camera,
        channel: msg.channel,
        power: msg.power,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      feed: msg.feed,
      camera: msg.camera,
      channel: msg.channel,
      power: msg.power,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      feed: msg.feed,
      camera: msg.camera,
      channel: msg.channel,
      power: msg.power,
    }
  }
}


// Corresponds to kalman_interfaces__srv__SetFeed_Response

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SetFeed_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub structure_needs_at_least_one_member: u8,

}



impl Default for SetFeed_Response {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::SetFeed_Response::default())
  }
}

impl rosidl_runtime_rs::Message for SetFeed_Response {
  type RmwMsg = super::srv::rmw::SetFeed_Response;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        structure_needs_at_least_one_member: msg.structure_needs_at_least_one_member,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      structure_needs_at_least_one_member: msg.structure_needs_at_least_one_member,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      structure_needs_at_least_one_member: msg.structure_needs_at_least_one_member,
    }
  }
}


// Corresponds to kalman_interfaces__srv__SetUeuosColor_Request

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SetUeuosColor_Request {
    /// Alpha is unused.
    pub color: std_msgs::msg::ColorRGBA,

}



impl Default for SetUeuosColor_Request {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::SetUeuosColor_Request::default())
  }
}

impl rosidl_runtime_rs::Message for SetUeuosColor_Request {
  type RmwMsg = super::srv::rmw::SetUeuosColor_Request;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        color: std_msgs::msg::ColorRGBA::into_rmw_message(std::borrow::Cow::Owned(msg.color)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        color: std_msgs::msg::ColorRGBA::into_rmw_message(std::borrow::Cow::Borrowed(&msg.color)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      color: std_msgs::msg::ColorRGBA::from_rmw_message(msg.color),
    }
  }
}


// Corresponds to kalman_interfaces__srv__SetUeuosColor_Response

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SetUeuosColor_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub structure_needs_at_least_one_member: u8,

}



impl Default for SetUeuosColor_Response {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::SetUeuosColor_Response::default())
  }
}

impl rosidl_runtime_rs::Message for SetUeuosColor_Response {
  type RmwMsg = super::srv::rmw::SetUeuosColor_Response;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        structure_needs_at_least_one_member: msg.structure_needs_at_least_one_member,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      structure_needs_at_least_one_member: msg.structure_needs_at_least_one_member,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      structure_needs_at_least_one_member: msg.structure_needs_at_least_one_member,
    }
  }
}


// Corresponds to kalman_interfaces__srv__SetUeuosEffect_Request

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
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
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::SetUeuosEffect_Request::default())
  }
}

impl rosidl_runtime_rs::Message for SetUeuosEffect_Request {
  type RmwMsg = super::srv::rmw::SetUeuosEffect_Request;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        effect: msg.effect,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      effect: msg.effect,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      effect: msg.effect,
    }
  }
}


// Corresponds to kalman_interfaces__srv__SetUeuosEffect_Response

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SetUeuosEffect_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub structure_needs_at_least_one_member: u8,

}



impl Default for SetUeuosEffect_Response {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::SetUeuosEffect_Response::default())
  }
}

impl rosidl_runtime_rs::Message for SetUeuosEffect_Response {
  type RmwMsg = super::srv::rmw::SetUeuosEffect_Response;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        structure_needs_at_least_one_member: msg.structure_needs_at_least_one_member,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      structure_needs_at_least_one_member: msg.structure_needs_at_least_one_member,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      structure_needs_at_least_one_member: msg.structure_needs_at_least_one_member,
    }
  }
}


// Corresponds to kalman_interfaces__srv__SetUeuosState_Request

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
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
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::SetUeuosState_Request::default())
  }
}

impl rosidl_runtime_rs::Message for SetUeuosState_Request {
  type RmwMsg = super::srv::rmw::SetUeuosState_Request;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        state: msg.state,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      state: msg.state,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      state: msg.state,
    }
  }
}


// Corresponds to kalman_interfaces__srv__SetUeuosState_Response

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SetUeuosState_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub structure_needs_at_least_one_member: u8,

}



impl Default for SetUeuosState_Response {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::SetUeuosState_Response::default())
  }
}

impl rosidl_runtime_rs::Message for SetUeuosState_Response {
  type RmwMsg = super::srv::rmw::SetUeuosState_Response;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        structure_needs_at_least_one_member: msg.structure_needs_at_least_one_member,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      structure_needs_at_least_one_member: msg.structure_needs_at_least_one_member,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      structure_needs_at_least_one_member: msg.structure_needs_at_least_one_member,
    }
  }
}


// Corresponds to kalman_interfaces__srv__SpoofGps_Request

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SpoofGps_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub location: geographic_msgs::msg::GeoPoint,

}



impl Default for SpoofGps_Request {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::SpoofGps_Request::default())
  }
}

impl rosidl_runtime_rs::Message for SpoofGps_Request {
  type RmwMsg = super::srv::rmw::SpoofGps_Request;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        location: geographic_msgs::msg::GeoPoint::into_rmw_message(std::borrow::Cow::Owned(msg.location)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        location: geographic_msgs::msg::GeoPoint::into_rmw_message(std::borrow::Cow::Borrowed(&msg.location)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      location: geographic_msgs::msg::GeoPoint::from_rmw_message(msg.location),
    }
  }
}


// Corresponds to kalman_interfaces__srv__SpoofGps_Response

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SpoofGps_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub structure_needs_at_least_one_member: u8,

}



impl Default for SpoofGps_Response {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::SpoofGps_Response::default())
  }
}

impl rosidl_runtime_rs::Message for SpoofGps_Response {
  type RmwMsg = super::srv::rmw::SpoofGps_Response;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        structure_needs_at_least_one_member: msg.structure_needs_at_least_one_member,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      structure_needs_at_least_one_member: msg.structure_needs_at_least_one_member,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      structure_needs_at_least_one_member: msg.structure_needs_at_least_one_member,
    }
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


