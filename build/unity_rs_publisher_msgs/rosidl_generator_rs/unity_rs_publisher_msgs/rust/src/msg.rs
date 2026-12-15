#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};



// Corresponds to unity_rs_publisher_msgs__msg__CameraMetadata

// This struct is not documented.
#[allow(missing_docs)]

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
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
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::CameraMetadata::default())
  }
}

impl rosidl_runtime_rs::Message for CameraMetadata {
  type RmwMsg = super::msg::rmw::CameraMetadata;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        width: msg.width,
        height: msg.height,
        depth_min: msg.depth_min,
        depth_max: msg.depth_max,
        fx: msg.fx,
        fy: msg.fy,
        cx: msg.cx,
        cy: msg.cy,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      width: msg.width,
      height: msg.height,
      depth_min: msg.depth_min,
      depth_max: msg.depth_max,
      fx: msg.fx,
      fy: msg.fy,
      cx: msg.cx,
      cy: msg.cy,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      width: msg.width,
      height: msg.height,
      depth_min: msg.depth_min,
      depth_max: msg.depth_max,
      fx: msg.fx,
      fy: msg.fy,
      cx: msg.cx,
      cy: msg.cy,
    }
  }
}


