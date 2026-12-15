
#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};



// Corresponds to kalman_interfaces__action__ArmGotoJointPose_Goal

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct ArmGotoJointPose_Goal {

    // This member is not documented.
    #[allow(missing_docs)]
    pub target_pos: super::msg::ArmValues,


    // This member is not documented.
    #[allow(missing_docs)]
    pub ignore_mask: u8,

}



impl Default for ArmGotoJointPose_Goal {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::ArmGotoJointPose_Goal::default())
  }
}

impl rosidl_runtime_rs::Message for ArmGotoJointPose_Goal {
  type RmwMsg = super::action::rmw::ArmGotoJointPose_Goal;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        target_pos: super::msg::ArmValues::into_rmw_message(std::borrow::Cow::Owned(msg.target_pos)).into_owned(),
        ignore_mask: msg.ignore_mask,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        target_pos: super::msg::ArmValues::into_rmw_message(std::borrow::Cow::Borrowed(&msg.target_pos)).into_owned(),
      ignore_mask: msg.ignore_mask,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      target_pos: super::msg::ArmValues::from_rmw_message(msg.target_pos),
      ignore_mask: msg.ignore_mask,
    }
  }
}


// Corresponds to kalman_interfaces__action__ArmGotoJointPose_Result

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct ArmGotoJointPose_Result {

    // This member is not documented.
    #[allow(missing_docs)]
    pub structure_needs_at_least_one_member: u8,

}



impl Default for ArmGotoJointPose_Result {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::ArmGotoJointPose_Result::default())
  }
}

impl rosidl_runtime_rs::Message for ArmGotoJointPose_Result {
  type RmwMsg = super::action::rmw::ArmGotoJointPose_Result;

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


// Corresponds to kalman_interfaces__action__ArmGotoJointPose_Feedback

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct ArmGotoJointPose_Feedback {

    // This member is not documented.
    #[allow(missing_docs)]
    pub current_pos: super::msg::ArmValues,

}



impl Default for ArmGotoJointPose_Feedback {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::ArmGotoJointPose_Feedback::default())
  }
}

impl rosidl_runtime_rs::Message for ArmGotoJointPose_Feedback {
  type RmwMsg = super::action::rmw::ArmGotoJointPose_Feedback;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        current_pos: super::msg::ArmValues::into_rmw_message(std::borrow::Cow::Owned(msg.current_pos)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        current_pos: super::msg::ArmValues::into_rmw_message(std::borrow::Cow::Borrowed(&msg.current_pos)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      current_pos: super::msg::ArmValues::from_rmw_message(msg.current_pos),
    }
  }
}


// Corresponds to kalman_interfaces__action__ArmGotoJointPose_FeedbackMessage

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct ArmGotoJointPose_FeedbackMessage {

    // This member is not documented.
    #[allow(missing_docs)]
    pub goal_id: unique_identifier_msgs::msg::UUID,


    // This member is not documented.
    #[allow(missing_docs)]
    pub feedback: super::action::ArmGotoJointPose_Feedback,

}



impl Default for ArmGotoJointPose_FeedbackMessage {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::ArmGotoJointPose_FeedbackMessage::default())
  }
}

impl rosidl_runtime_rs::Message for ArmGotoJointPose_FeedbackMessage {
  type RmwMsg = super::action::rmw::ArmGotoJointPose_FeedbackMessage;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        goal_id: unique_identifier_msgs::msg::UUID::into_rmw_message(std::borrow::Cow::Owned(msg.goal_id)).into_owned(),
        feedback: super::action::ArmGotoJointPose_Feedback::into_rmw_message(std::borrow::Cow::Owned(msg.feedback)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        goal_id: unique_identifier_msgs::msg::UUID::into_rmw_message(std::borrow::Cow::Borrowed(&msg.goal_id)).into_owned(),
        feedback: super::action::ArmGotoJointPose_Feedback::into_rmw_message(std::borrow::Cow::Borrowed(&msg.feedback)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      goal_id: unique_identifier_msgs::msg::UUID::from_rmw_message(msg.goal_id),
      feedback: super::action::ArmGotoJointPose_Feedback::from_rmw_message(msg.feedback),
    }
  }
}


// Corresponds to kalman_interfaces__action__MoveToPanelPose_Goal

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct MoveToPanelPose_Goal {

    // This member is not documented.
    #[allow(missing_docs)]
    pub target_pose: geometry_msgs::msg::Pose,

}



impl Default for MoveToPanelPose_Goal {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::MoveToPanelPose_Goal::default())
  }
}

impl rosidl_runtime_rs::Message for MoveToPanelPose_Goal {
  type RmwMsg = super::action::rmw::MoveToPanelPose_Goal;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        target_pose: geometry_msgs::msg::Pose::into_rmw_message(std::borrow::Cow::Owned(msg.target_pose)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        target_pose: geometry_msgs::msg::Pose::into_rmw_message(std::borrow::Cow::Borrowed(&msg.target_pose)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      target_pose: geometry_msgs::msg::Pose::from_rmw_message(msg.target_pose),
    }
  }
}


// Corresponds to kalman_interfaces__action__MoveToPanelPose_Result

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct MoveToPanelPose_Result {

    // This member is not documented.
    #[allow(missing_docs)]
    pub result: bool,

}



impl Default for MoveToPanelPose_Result {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::MoveToPanelPose_Result::default())
  }
}

impl rosidl_runtime_rs::Message for MoveToPanelPose_Result {
  type RmwMsg = super::action::rmw::MoveToPanelPose_Result;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        result: msg.result,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      result: msg.result,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      result: msg.result,
    }
  }
}


// Corresponds to kalman_interfaces__action__MoveToPanelPose_Feedback

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct MoveToPanelPose_Feedback {

    // This member is not documented.
    #[allow(missing_docs)]
    pub progress: std::string::String,

}



impl Default for MoveToPanelPose_Feedback {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::MoveToPanelPose_Feedback::default())
  }
}

impl rosidl_runtime_rs::Message for MoveToPanelPose_Feedback {
  type RmwMsg = super::action::rmw::MoveToPanelPose_Feedback;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        progress: msg.progress.as_str().into(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        progress: msg.progress.as_str().into(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      progress: msg.progress.to_string(),
    }
  }
}


// Corresponds to kalman_interfaces__action__MoveToPanelPose_FeedbackMessage

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct MoveToPanelPose_FeedbackMessage {

    // This member is not documented.
    #[allow(missing_docs)]
    pub goal_id: unique_identifier_msgs::msg::UUID,


    // This member is not documented.
    #[allow(missing_docs)]
    pub feedback: super::action::MoveToPanelPose_Feedback,

}



impl Default for MoveToPanelPose_FeedbackMessage {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::MoveToPanelPose_FeedbackMessage::default())
  }
}

impl rosidl_runtime_rs::Message for MoveToPanelPose_FeedbackMessage {
  type RmwMsg = super::action::rmw::MoveToPanelPose_FeedbackMessage;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        goal_id: unique_identifier_msgs::msg::UUID::into_rmw_message(std::borrow::Cow::Owned(msg.goal_id)).into_owned(),
        feedback: super::action::MoveToPanelPose_Feedback::into_rmw_message(std::borrow::Cow::Owned(msg.feedback)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        goal_id: unique_identifier_msgs::msg::UUID::into_rmw_message(std::borrow::Cow::Borrowed(&msg.goal_id)).into_owned(),
        feedback: super::action::MoveToPanelPose_Feedback::into_rmw_message(std::borrow::Cow::Borrowed(&msg.feedback)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      goal_id: unique_identifier_msgs::msg::UUID::from_rmw_message(msg.goal_id),
      feedback: super::action::MoveToPanelPose_Feedback::from_rmw_message(msg.feedback),
    }
  }
}


// Corresponds to kalman_interfaces__action__SupervisorGpsArUcoSearch_Goal

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorGpsArUcoSearch_Goal {

    // This member is not documented.
    #[allow(missing_docs)]
    pub initial_location: geographic_msgs::msg::GeoPoint,


    // This member is not documented.
    #[allow(missing_docs)]
    pub marker_id: u16,

}



impl Default for SupervisorGpsArUcoSearch_Goal {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::SupervisorGpsArUcoSearch_Goal::default())
  }
}

impl rosidl_runtime_rs::Message for SupervisorGpsArUcoSearch_Goal {
  type RmwMsg = super::action::rmw::SupervisorGpsArUcoSearch_Goal;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        initial_location: geographic_msgs::msg::GeoPoint::into_rmw_message(std::borrow::Cow::Owned(msg.initial_location)).into_owned(),
        marker_id: msg.marker_id,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        initial_location: geographic_msgs::msg::GeoPoint::into_rmw_message(std::borrow::Cow::Borrowed(&msg.initial_location)).into_owned(),
      marker_id: msg.marker_id,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      initial_location: geographic_msgs::msg::GeoPoint::from_rmw_message(msg.initial_location),
      marker_id: msg.marker_id,
    }
  }
}


// Corresponds to kalman_interfaces__action__SupervisorGpsArUcoSearch_Result

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorGpsArUcoSearch_Result {

    // This member is not documented.
    #[allow(missing_docs)]
    pub structure_needs_at_least_one_member: u8,

}



impl Default for SupervisorGpsArUcoSearch_Result {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::SupervisorGpsArUcoSearch_Result::default())
  }
}

impl rosidl_runtime_rs::Message for SupervisorGpsArUcoSearch_Result {
  type RmwMsg = super::action::rmw::SupervisorGpsArUcoSearch_Result;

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


// Corresponds to kalman_interfaces__action__SupervisorGpsArUcoSearch_Feedback

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorGpsArUcoSearch_Feedback {

    // This member is not documented.
    #[allow(missing_docs)]
    pub state: std::string::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub marker_found: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub marker_location: geographic_msgs::msg::GeoPoint,

}



impl Default for SupervisorGpsArUcoSearch_Feedback {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::SupervisorGpsArUcoSearch_Feedback::default())
  }
}

impl rosidl_runtime_rs::Message for SupervisorGpsArUcoSearch_Feedback {
  type RmwMsg = super::action::rmw::SupervisorGpsArUcoSearch_Feedback;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        state: msg.state.as_str().into(),
        marker_found: msg.marker_found,
        marker_location: geographic_msgs::msg::GeoPoint::into_rmw_message(std::borrow::Cow::Owned(msg.marker_location)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        state: msg.state.as_str().into(),
      marker_found: msg.marker_found,
        marker_location: geographic_msgs::msg::GeoPoint::into_rmw_message(std::borrow::Cow::Borrowed(&msg.marker_location)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      state: msg.state.to_string(),
      marker_found: msg.marker_found,
      marker_location: geographic_msgs::msg::GeoPoint::from_rmw_message(msg.marker_location),
    }
  }
}


// Corresponds to kalman_interfaces__action__SupervisorGpsArUcoSearch_FeedbackMessage

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorGpsArUcoSearch_FeedbackMessage {

    // This member is not documented.
    #[allow(missing_docs)]
    pub goal_id: unique_identifier_msgs::msg::UUID,


    // This member is not documented.
    #[allow(missing_docs)]
    pub feedback: super::action::SupervisorGpsArUcoSearch_Feedback,

}



impl Default for SupervisorGpsArUcoSearch_FeedbackMessage {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::SupervisorGpsArUcoSearch_FeedbackMessage::default())
  }
}

impl rosidl_runtime_rs::Message for SupervisorGpsArUcoSearch_FeedbackMessage {
  type RmwMsg = super::action::rmw::SupervisorGpsArUcoSearch_FeedbackMessage;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        goal_id: unique_identifier_msgs::msg::UUID::into_rmw_message(std::borrow::Cow::Owned(msg.goal_id)).into_owned(),
        feedback: super::action::SupervisorGpsArUcoSearch_Feedback::into_rmw_message(std::borrow::Cow::Owned(msg.feedback)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        goal_id: unique_identifier_msgs::msg::UUID::into_rmw_message(std::borrow::Cow::Borrowed(&msg.goal_id)).into_owned(),
        feedback: super::action::SupervisorGpsArUcoSearch_Feedback::into_rmw_message(std::borrow::Cow::Borrowed(&msg.feedback)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      goal_id: unique_identifier_msgs::msg::UUID::from_rmw_message(msg.goal_id),
      feedback: super::action::SupervisorGpsArUcoSearch_Feedback::from_rmw_message(msg.feedback),
    }
  }
}


// Corresponds to kalman_interfaces__action__SupervisorGpsGoal_Goal

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorGpsGoal_Goal {

    // This member is not documented.
    #[allow(missing_docs)]
    pub location: geographic_msgs::msg::GeoPoint,

}



impl Default for SupervisorGpsGoal_Goal {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::SupervisorGpsGoal_Goal::default())
  }
}

impl rosidl_runtime_rs::Message for SupervisorGpsGoal_Goal {
  type RmwMsg = super::action::rmw::SupervisorGpsGoal_Goal;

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


// Corresponds to kalman_interfaces__action__SupervisorGpsGoal_Result

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorGpsGoal_Result {

    // This member is not documented.
    #[allow(missing_docs)]
    pub structure_needs_at_least_one_member: u8,

}



impl Default for SupervisorGpsGoal_Result {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::SupervisorGpsGoal_Result::default())
  }
}

impl rosidl_runtime_rs::Message for SupervisorGpsGoal_Result {
  type RmwMsg = super::action::rmw::SupervisorGpsGoal_Result;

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


// Corresponds to kalman_interfaces__action__SupervisorGpsGoal_Feedback

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorGpsGoal_Feedback {

    // This member is not documented.
    #[allow(missing_docs)]
    pub state: std::string::String,

}



impl Default for SupervisorGpsGoal_Feedback {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::SupervisorGpsGoal_Feedback::default())
  }
}

impl rosidl_runtime_rs::Message for SupervisorGpsGoal_Feedback {
  type RmwMsg = super::action::rmw::SupervisorGpsGoal_Feedback;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        state: msg.state.as_str().into(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        state: msg.state.as_str().into(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      state: msg.state.to_string(),
    }
  }
}


// Corresponds to kalman_interfaces__action__SupervisorGpsGoal_FeedbackMessage

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorGpsGoal_FeedbackMessage {

    // This member is not documented.
    #[allow(missing_docs)]
    pub goal_id: unique_identifier_msgs::msg::UUID,


    // This member is not documented.
    #[allow(missing_docs)]
    pub feedback: super::action::SupervisorGpsGoal_Feedback,

}



impl Default for SupervisorGpsGoal_FeedbackMessage {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::SupervisorGpsGoal_FeedbackMessage::default())
  }
}

impl rosidl_runtime_rs::Message for SupervisorGpsGoal_FeedbackMessage {
  type RmwMsg = super::action::rmw::SupervisorGpsGoal_FeedbackMessage;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        goal_id: unique_identifier_msgs::msg::UUID::into_rmw_message(std::borrow::Cow::Owned(msg.goal_id)).into_owned(),
        feedback: super::action::SupervisorGpsGoal_Feedback::into_rmw_message(std::borrow::Cow::Owned(msg.feedback)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        goal_id: unique_identifier_msgs::msg::UUID::into_rmw_message(std::borrow::Cow::Borrowed(&msg.goal_id)).into_owned(),
        feedback: super::action::SupervisorGpsGoal_Feedback::into_rmw_message(std::borrow::Cow::Borrowed(&msg.feedback)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      goal_id: unique_identifier_msgs::msg::UUID::from_rmw_message(msg.goal_id),
      feedback: super::action::SupervisorGpsGoal_Feedback::from_rmw_message(msg.feedback),
    }
  }
}


// Corresponds to kalman_interfaces__action__SupervisorGpsYoloSearch_Goal

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorGpsYoloSearch_Goal {

    // This member is not documented.
    #[allow(missing_docs)]
    pub initial_location: geographic_msgs::msg::GeoPoint,


    // This member is not documented.
    #[allow(missing_docs)]
    pub object_class: std::string::String,

}



impl Default for SupervisorGpsYoloSearch_Goal {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::SupervisorGpsYoloSearch_Goal::default())
  }
}

impl rosidl_runtime_rs::Message for SupervisorGpsYoloSearch_Goal {
  type RmwMsg = super::action::rmw::SupervisorGpsYoloSearch_Goal;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        initial_location: geographic_msgs::msg::GeoPoint::into_rmw_message(std::borrow::Cow::Owned(msg.initial_location)).into_owned(),
        object_class: msg.object_class.as_str().into(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        initial_location: geographic_msgs::msg::GeoPoint::into_rmw_message(std::borrow::Cow::Borrowed(&msg.initial_location)).into_owned(),
        object_class: msg.object_class.as_str().into(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      initial_location: geographic_msgs::msg::GeoPoint::from_rmw_message(msg.initial_location),
      object_class: msg.object_class.to_string(),
    }
  }
}


// Corresponds to kalman_interfaces__action__SupervisorGpsYoloSearch_Result

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorGpsYoloSearch_Result {

    // This member is not documented.
    #[allow(missing_docs)]
    pub structure_needs_at_least_one_member: u8,

}



impl Default for SupervisorGpsYoloSearch_Result {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::SupervisorGpsYoloSearch_Result::default())
  }
}

impl rosidl_runtime_rs::Message for SupervisorGpsYoloSearch_Result {
  type RmwMsg = super::action::rmw::SupervisorGpsYoloSearch_Result;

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


// Corresponds to kalman_interfaces__action__SupervisorGpsYoloSearch_Feedback

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorGpsYoloSearch_Feedback {

    // This member is not documented.
    #[allow(missing_docs)]
    pub state: std::string::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub object_found: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub object_location: geographic_msgs::msg::GeoPoint,

}



impl Default for SupervisorGpsYoloSearch_Feedback {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::SupervisorGpsYoloSearch_Feedback::default())
  }
}

impl rosidl_runtime_rs::Message for SupervisorGpsYoloSearch_Feedback {
  type RmwMsg = super::action::rmw::SupervisorGpsYoloSearch_Feedback;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        state: msg.state.as_str().into(),
        object_found: msg.object_found,
        object_location: geographic_msgs::msg::GeoPoint::into_rmw_message(std::borrow::Cow::Owned(msg.object_location)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        state: msg.state.as_str().into(),
      object_found: msg.object_found,
        object_location: geographic_msgs::msg::GeoPoint::into_rmw_message(std::borrow::Cow::Borrowed(&msg.object_location)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      state: msg.state.to_string(),
      object_found: msg.object_found,
      object_location: geographic_msgs::msg::GeoPoint::from_rmw_message(msg.object_location),
    }
  }
}


// Corresponds to kalman_interfaces__action__SupervisorGpsYoloSearch_FeedbackMessage

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorGpsYoloSearch_FeedbackMessage {

    // This member is not documented.
    #[allow(missing_docs)]
    pub goal_id: unique_identifier_msgs::msg::UUID,


    // This member is not documented.
    #[allow(missing_docs)]
    pub feedback: super::action::SupervisorGpsYoloSearch_Feedback,

}



impl Default for SupervisorGpsYoloSearch_FeedbackMessage {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::SupervisorGpsYoloSearch_FeedbackMessage::default())
  }
}

impl rosidl_runtime_rs::Message for SupervisorGpsYoloSearch_FeedbackMessage {
  type RmwMsg = super::action::rmw::SupervisorGpsYoloSearch_FeedbackMessage;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        goal_id: unique_identifier_msgs::msg::UUID::into_rmw_message(std::borrow::Cow::Owned(msg.goal_id)).into_owned(),
        feedback: super::action::SupervisorGpsYoloSearch_Feedback::into_rmw_message(std::borrow::Cow::Owned(msg.feedback)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        goal_id: unique_identifier_msgs::msg::UUID::into_rmw_message(std::borrow::Cow::Borrowed(&msg.goal_id)).into_owned(),
        feedback: super::action::SupervisorGpsYoloSearch_Feedback::into_rmw_message(std::borrow::Cow::Borrowed(&msg.feedback)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      goal_id: unique_identifier_msgs::msg::UUID::from_rmw_message(msg.goal_id),
      feedback: super::action::SupervisorGpsYoloSearch_Feedback::from_rmw_message(msg.feedback),
    }
  }
}


// Corresponds to kalman_interfaces__action__SupervisorMappingGoals_Goal

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorMappingGoals_Goal {

    // This member is not documented.
    #[allow(missing_docs)]
    pub goals: Vec<super::msg::SupervisorMappingGoal>,

}



impl Default for SupervisorMappingGoals_Goal {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::SupervisorMappingGoals_Goal::default())
  }
}

impl rosidl_runtime_rs::Message for SupervisorMappingGoals_Goal {
  type RmwMsg = super::action::rmw::SupervisorMappingGoals_Goal;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        goals: msg.goals
          .into_iter()
          .map(|elem| super::msg::SupervisorMappingGoal::into_rmw_message(std::borrow::Cow::Owned(elem)).into_owned())
          .collect(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        goals: msg.goals
          .iter()
          .map(|elem| super::msg::SupervisorMappingGoal::into_rmw_message(std::borrow::Cow::Borrowed(elem)).into_owned())
          .collect(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      goals: msg.goals
          .into_iter()
          .map(super::msg::SupervisorMappingGoal::from_rmw_message)
          .collect(),
    }
  }
}


// Corresponds to kalman_interfaces__action__SupervisorMappingGoals_Result

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorMappingGoals_Result {

    // This member is not documented.
    #[allow(missing_docs)]
    pub structure_needs_at_least_one_member: u8,

}



impl Default for SupervisorMappingGoals_Result {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::SupervisorMappingGoals_Result::default())
  }
}

impl rosidl_runtime_rs::Message for SupervisorMappingGoals_Result {
  type RmwMsg = super::action::rmw::SupervisorMappingGoals_Result;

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


// Corresponds to kalman_interfaces__action__SupervisorMappingGoals_Feedback

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorMappingGoals_Feedback {

    // This member is not documented.
    #[allow(missing_docs)]
    pub state: std::string::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub current_goal: u8,

}



impl Default for SupervisorMappingGoals_Feedback {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::SupervisorMappingGoals_Feedback::default())
  }
}

impl rosidl_runtime_rs::Message for SupervisorMappingGoals_Feedback {
  type RmwMsg = super::action::rmw::SupervisorMappingGoals_Feedback;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        state: msg.state.as_str().into(),
        current_goal: msg.current_goal,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        state: msg.state.as_str().into(),
      current_goal: msg.current_goal,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      state: msg.state.to_string(),
      current_goal: msg.current_goal,
    }
  }
}


// Corresponds to kalman_interfaces__action__SupervisorMappingGoals_FeedbackMessage

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorMappingGoals_FeedbackMessage {

    // This member is not documented.
    #[allow(missing_docs)]
    pub goal_id: unique_identifier_msgs::msg::UUID,


    // This member is not documented.
    #[allow(missing_docs)]
    pub feedback: super::action::SupervisorMappingGoals_Feedback,

}



impl Default for SupervisorMappingGoals_FeedbackMessage {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::SupervisorMappingGoals_FeedbackMessage::default())
  }
}

impl rosidl_runtime_rs::Message for SupervisorMappingGoals_FeedbackMessage {
  type RmwMsg = super::action::rmw::SupervisorMappingGoals_FeedbackMessage;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        goal_id: unique_identifier_msgs::msg::UUID::into_rmw_message(std::borrow::Cow::Owned(msg.goal_id)).into_owned(),
        feedback: super::action::SupervisorMappingGoals_Feedback::into_rmw_message(std::borrow::Cow::Owned(msg.feedback)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        goal_id: unique_identifier_msgs::msg::UUID::into_rmw_message(std::borrow::Cow::Borrowed(&msg.goal_id)).into_owned(),
        feedback: super::action::SupervisorMappingGoals_Feedback::into_rmw_message(std::borrow::Cow::Borrowed(&msg.feedback)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      goal_id: unique_identifier_msgs::msg::UUID::from_rmw_message(msg.goal_id),
      feedback: super::action::SupervisorMappingGoals_Feedback::from_rmw_message(msg.feedback),
    }
  }
}


// Corresponds to kalman_interfaces__action__SupervisorTfGoal_Goal

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorTfGoal_Goal {

    // This member is not documented.
    #[allow(missing_docs)]
    pub location: geometry_msgs::msg::PointStamped,

}



impl Default for SupervisorTfGoal_Goal {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::SupervisorTfGoal_Goal::default())
  }
}

impl rosidl_runtime_rs::Message for SupervisorTfGoal_Goal {
  type RmwMsg = super::action::rmw::SupervisorTfGoal_Goal;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        location: geometry_msgs::msg::PointStamped::into_rmw_message(std::borrow::Cow::Owned(msg.location)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        location: geometry_msgs::msg::PointStamped::into_rmw_message(std::borrow::Cow::Borrowed(&msg.location)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      location: geometry_msgs::msg::PointStamped::from_rmw_message(msg.location),
    }
  }
}


// Corresponds to kalman_interfaces__action__SupervisorTfGoal_Result

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorTfGoal_Result {

    // This member is not documented.
    #[allow(missing_docs)]
    pub structure_needs_at_least_one_member: u8,

}



impl Default for SupervisorTfGoal_Result {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::SupervisorTfGoal_Result::default())
  }
}

impl rosidl_runtime_rs::Message for SupervisorTfGoal_Result {
  type RmwMsg = super::action::rmw::SupervisorTfGoal_Result;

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


// Corresponds to kalman_interfaces__action__SupervisorTfGoal_Feedback

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorTfGoal_Feedback {

    // This member is not documented.
    #[allow(missing_docs)]
    pub state: std::string::String,

}



impl Default for SupervisorTfGoal_Feedback {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::SupervisorTfGoal_Feedback::default())
  }
}

impl rosidl_runtime_rs::Message for SupervisorTfGoal_Feedback {
  type RmwMsg = super::action::rmw::SupervisorTfGoal_Feedback;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        state: msg.state.as_str().into(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        state: msg.state.as_str().into(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      state: msg.state.to_string(),
    }
  }
}


// Corresponds to kalman_interfaces__action__SupervisorTfGoal_FeedbackMessage

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorTfGoal_FeedbackMessage {

    // This member is not documented.
    #[allow(missing_docs)]
    pub goal_id: unique_identifier_msgs::msg::UUID,


    // This member is not documented.
    #[allow(missing_docs)]
    pub feedback: super::action::SupervisorTfGoal_Feedback,

}



impl Default for SupervisorTfGoal_FeedbackMessage {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::SupervisorTfGoal_FeedbackMessage::default())
  }
}

impl rosidl_runtime_rs::Message for SupervisorTfGoal_FeedbackMessage {
  type RmwMsg = super::action::rmw::SupervisorTfGoal_FeedbackMessage;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        goal_id: unique_identifier_msgs::msg::UUID::into_rmw_message(std::borrow::Cow::Owned(msg.goal_id)).into_owned(),
        feedback: super::action::SupervisorTfGoal_Feedback::into_rmw_message(std::borrow::Cow::Owned(msg.feedback)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        goal_id: unique_identifier_msgs::msg::UUID::into_rmw_message(std::borrow::Cow::Borrowed(&msg.goal_id)).into_owned(),
        feedback: super::action::SupervisorTfGoal_Feedback::into_rmw_message(std::borrow::Cow::Borrowed(&msg.feedback)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      goal_id: unique_identifier_msgs::msg::UUID::from_rmw_message(msg.goal_id),
      feedback: super::action::SupervisorTfGoal_Feedback::from_rmw_message(msg.feedback),
    }
  }
}






// Corresponds to kalman_interfaces__action__ArmGotoJointPose_SendGoal_Request

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct ArmGotoJointPose_SendGoal_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub goal_id: unique_identifier_msgs::msg::UUID,


    // This member is not documented.
    #[allow(missing_docs)]
    pub goal: super::action::ArmGotoJointPose_Goal,

}



impl Default for ArmGotoJointPose_SendGoal_Request {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::ArmGotoJointPose_SendGoal_Request::default())
  }
}

impl rosidl_runtime_rs::Message for ArmGotoJointPose_SendGoal_Request {
  type RmwMsg = super::action::rmw::ArmGotoJointPose_SendGoal_Request;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        goal_id: unique_identifier_msgs::msg::UUID::into_rmw_message(std::borrow::Cow::Owned(msg.goal_id)).into_owned(),
        goal: super::action::ArmGotoJointPose_Goal::into_rmw_message(std::borrow::Cow::Owned(msg.goal)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        goal_id: unique_identifier_msgs::msg::UUID::into_rmw_message(std::borrow::Cow::Borrowed(&msg.goal_id)).into_owned(),
        goal: super::action::ArmGotoJointPose_Goal::into_rmw_message(std::borrow::Cow::Borrowed(&msg.goal)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      goal_id: unique_identifier_msgs::msg::UUID::from_rmw_message(msg.goal_id),
      goal: super::action::ArmGotoJointPose_Goal::from_rmw_message(msg.goal),
    }
  }
}


// Corresponds to kalman_interfaces__action__ArmGotoJointPose_SendGoal_Response

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct ArmGotoJointPose_SendGoal_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub accepted: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub stamp: builtin_interfaces::msg::Time,

}



impl Default for ArmGotoJointPose_SendGoal_Response {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::ArmGotoJointPose_SendGoal_Response::default())
  }
}

impl rosidl_runtime_rs::Message for ArmGotoJointPose_SendGoal_Response {
  type RmwMsg = super::action::rmw::ArmGotoJointPose_SendGoal_Response;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        accepted: msg.accepted,
        stamp: builtin_interfaces::msg::Time::into_rmw_message(std::borrow::Cow::Owned(msg.stamp)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      accepted: msg.accepted,
        stamp: builtin_interfaces::msg::Time::into_rmw_message(std::borrow::Cow::Borrowed(&msg.stamp)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      accepted: msg.accepted,
      stamp: builtin_interfaces::msg::Time::from_rmw_message(msg.stamp),
    }
  }
}


// Corresponds to kalman_interfaces__action__ArmGotoJointPose_GetResult_Request

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct ArmGotoJointPose_GetResult_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub goal_id: unique_identifier_msgs::msg::UUID,

}



impl Default for ArmGotoJointPose_GetResult_Request {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::ArmGotoJointPose_GetResult_Request::default())
  }
}

impl rosidl_runtime_rs::Message for ArmGotoJointPose_GetResult_Request {
  type RmwMsg = super::action::rmw::ArmGotoJointPose_GetResult_Request;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        goal_id: unique_identifier_msgs::msg::UUID::into_rmw_message(std::borrow::Cow::Owned(msg.goal_id)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        goal_id: unique_identifier_msgs::msg::UUID::into_rmw_message(std::borrow::Cow::Borrowed(&msg.goal_id)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      goal_id: unique_identifier_msgs::msg::UUID::from_rmw_message(msg.goal_id),
    }
  }
}


// Corresponds to kalman_interfaces__action__ArmGotoJointPose_GetResult_Response

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct ArmGotoJointPose_GetResult_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub status: i8,


    // This member is not documented.
    #[allow(missing_docs)]
    pub result: super::action::ArmGotoJointPose_Result,

}



impl Default for ArmGotoJointPose_GetResult_Response {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::ArmGotoJointPose_GetResult_Response::default())
  }
}

impl rosidl_runtime_rs::Message for ArmGotoJointPose_GetResult_Response {
  type RmwMsg = super::action::rmw::ArmGotoJointPose_GetResult_Response;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        status: msg.status,
        result: super::action::ArmGotoJointPose_Result::into_rmw_message(std::borrow::Cow::Owned(msg.result)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      status: msg.status,
        result: super::action::ArmGotoJointPose_Result::into_rmw_message(std::borrow::Cow::Borrowed(&msg.result)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      status: msg.status,
      result: super::action::ArmGotoJointPose_Result::from_rmw_message(msg.result),
    }
  }
}


// Corresponds to kalman_interfaces__action__MoveToPanelPose_SendGoal_Request

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct MoveToPanelPose_SendGoal_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub goal_id: unique_identifier_msgs::msg::UUID,


    // This member is not documented.
    #[allow(missing_docs)]
    pub goal: super::action::MoveToPanelPose_Goal,

}



impl Default for MoveToPanelPose_SendGoal_Request {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::MoveToPanelPose_SendGoal_Request::default())
  }
}

impl rosidl_runtime_rs::Message for MoveToPanelPose_SendGoal_Request {
  type RmwMsg = super::action::rmw::MoveToPanelPose_SendGoal_Request;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        goal_id: unique_identifier_msgs::msg::UUID::into_rmw_message(std::borrow::Cow::Owned(msg.goal_id)).into_owned(),
        goal: super::action::MoveToPanelPose_Goal::into_rmw_message(std::borrow::Cow::Owned(msg.goal)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        goal_id: unique_identifier_msgs::msg::UUID::into_rmw_message(std::borrow::Cow::Borrowed(&msg.goal_id)).into_owned(),
        goal: super::action::MoveToPanelPose_Goal::into_rmw_message(std::borrow::Cow::Borrowed(&msg.goal)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      goal_id: unique_identifier_msgs::msg::UUID::from_rmw_message(msg.goal_id),
      goal: super::action::MoveToPanelPose_Goal::from_rmw_message(msg.goal),
    }
  }
}


// Corresponds to kalman_interfaces__action__MoveToPanelPose_SendGoal_Response

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct MoveToPanelPose_SendGoal_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub accepted: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub stamp: builtin_interfaces::msg::Time,

}



impl Default for MoveToPanelPose_SendGoal_Response {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::MoveToPanelPose_SendGoal_Response::default())
  }
}

impl rosidl_runtime_rs::Message for MoveToPanelPose_SendGoal_Response {
  type RmwMsg = super::action::rmw::MoveToPanelPose_SendGoal_Response;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        accepted: msg.accepted,
        stamp: builtin_interfaces::msg::Time::into_rmw_message(std::borrow::Cow::Owned(msg.stamp)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      accepted: msg.accepted,
        stamp: builtin_interfaces::msg::Time::into_rmw_message(std::borrow::Cow::Borrowed(&msg.stamp)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      accepted: msg.accepted,
      stamp: builtin_interfaces::msg::Time::from_rmw_message(msg.stamp),
    }
  }
}


// Corresponds to kalman_interfaces__action__MoveToPanelPose_GetResult_Request

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct MoveToPanelPose_GetResult_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub goal_id: unique_identifier_msgs::msg::UUID,

}



impl Default for MoveToPanelPose_GetResult_Request {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::MoveToPanelPose_GetResult_Request::default())
  }
}

impl rosidl_runtime_rs::Message for MoveToPanelPose_GetResult_Request {
  type RmwMsg = super::action::rmw::MoveToPanelPose_GetResult_Request;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        goal_id: unique_identifier_msgs::msg::UUID::into_rmw_message(std::borrow::Cow::Owned(msg.goal_id)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        goal_id: unique_identifier_msgs::msg::UUID::into_rmw_message(std::borrow::Cow::Borrowed(&msg.goal_id)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      goal_id: unique_identifier_msgs::msg::UUID::from_rmw_message(msg.goal_id),
    }
  }
}


// Corresponds to kalman_interfaces__action__MoveToPanelPose_GetResult_Response

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct MoveToPanelPose_GetResult_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub status: i8,


    // This member is not documented.
    #[allow(missing_docs)]
    pub result: super::action::MoveToPanelPose_Result,

}



impl Default for MoveToPanelPose_GetResult_Response {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::MoveToPanelPose_GetResult_Response::default())
  }
}

impl rosidl_runtime_rs::Message for MoveToPanelPose_GetResult_Response {
  type RmwMsg = super::action::rmw::MoveToPanelPose_GetResult_Response;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        status: msg.status,
        result: super::action::MoveToPanelPose_Result::into_rmw_message(std::borrow::Cow::Owned(msg.result)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      status: msg.status,
        result: super::action::MoveToPanelPose_Result::into_rmw_message(std::borrow::Cow::Borrowed(&msg.result)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      status: msg.status,
      result: super::action::MoveToPanelPose_Result::from_rmw_message(msg.result),
    }
  }
}


// Corresponds to kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Request

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorGpsArUcoSearch_SendGoal_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub goal_id: unique_identifier_msgs::msg::UUID,


    // This member is not documented.
    #[allow(missing_docs)]
    pub goal: super::action::SupervisorGpsArUcoSearch_Goal,

}



impl Default for SupervisorGpsArUcoSearch_SendGoal_Request {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::SupervisorGpsArUcoSearch_SendGoal_Request::default())
  }
}

impl rosidl_runtime_rs::Message for SupervisorGpsArUcoSearch_SendGoal_Request {
  type RmwMsg = super::action::rmw::SupervisorGpsArUcoSearch_SendGoal_Request;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        goal_id: unique_identifier_msgs::msg::UUID::into_rmw_message(std::borrow::Cow::Owned(msg.goal_id)).into_owned(),
        goal: super::action::SupervisorGpsArUcoSearch_Goal::into_rmw_message(std::borrow::Cow::Owned(msg.goal)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        goal_id: unique_identifier_msgs::msg::UUID::into_rmw_message(std::borrow::Cow::Borrowed(&msg.goal_id)).into_owned(),
        goal: super::action::SupervisorGpsArUcoSearch_Goal::into_rmw_message(std::borrow::Cow::Borrowed(&msg.goal)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      goal_id: unique_identifier_msgs::msg::UUID::from_rmw_message(msg.goal_id),
      goal: super::action::SupervisorGpsArUcoSearch_Goal::from_rmw_message(msg.goal),
    }
  }
}


// Corresponds to kalman_interfaces__action__SupervisorGpsArUcoSearch_SendGoal_Response

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorGpsArUcoSearch_SendGoal_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub accepted: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub stamp: builtin_interfaces::msg::Time,

}



impl Default for SupervisorGpsArUcoSearch_SendGoal_Response {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::SupervisorGpsArUcoSearch_SendGoal_Response::default())
  }
}

impl rosidl_runtime_rs::Message for SupervisorGpsArUcoSearch_SendGoal_Response {
  type RmwMsg = super::action::rmw::SupervisorGpsArUcoSearch_SendGoal_Response;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        accepted: msg.accepted,
        stamp: builtin_interfaces::msg::Time::into_rmw_message(std::borrow::Cow::Owned(msg.stamp)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      accepted: msg.accepted,
        stamp: builtin_interfaces::msg::Time::into_rmw_message(std::borrow::Cow::Borrowed(&msg.stamp)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      accepted: msg.accepted,
      stamp: builtin_interfaces::msg::Time::from_rmw_message(msg.stamp),
    }
  }
}


// Corresponds to kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Request

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorGpsArUcoSearch_GetResult_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub goal_id: unique_identifier_msgs::msg::UUID,

}



impl Default for SupervisorGpsArUcoSearch_GetResult_Request {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::SupervisorGpsArUcoSearch_GetResult_Request::default())
  }
}

impl rosidl_runtime_rs::Message for SupervisorGpsArUcoSearch_GetResult_Request {
  type RmwMsg = super::action::rmw::SupervisorGpsArUcoSearch_GetResult_Request;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        goal_id: unique_identifier_msgs::msg::UUID::into_rmw_message(std::borrow::Cow::Owned(msg.goal_id)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        goal_id: unique_identifier_msgs::msg::UUID::into_rmw_message(std::borrow::Cow::Borrowed(&msg.goal_id)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      goal_id: unique_identifier_msgs::msg::UUID::from_rmw_message(msg.goal_id),
    }
  }
}


// Corresponds to kalman_interfaces__action__SupervisorGpsArUcoSearch_GetResult_Response

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorGpsArUcoSearch_GetResult_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub status: i8,


    // This member is not documented.
    #[allow(missing_docs)]
    pub result: super::action::SupervisorGpsArUcoSearch_Result,

}



impl Default for SupervisorGpsArUcoSearch_GetResult_Response {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::SupervisorGpsArUcoSearch_GetResult_Response::default())
  }
}

impl rosidl_runtime_rs::Message for SupervisorGpsArUcoSearch_GetResult_Response {
  type RmwMsg = super::action::rmw::SupervisorGpsArUcoSearch_GetResult_Response;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        status: msg.status,
        result: super::action::SupervisorGpsArUcoSearch_Result::into_rmw_message(std::borrow::Cow::Owned(msg.result)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      status: msg.status,
        result: super::action::SupervisorGpsArUcoSearch_Result::into_rmw_message(std::borrow::Cow::Borrowed(&msg.result)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      status: msg.status,
      result: super::action::SupervisorGpsArUcoSearch_Result::from_rmw_message(msg.result),
    }
  }
}


// Corresponds to kalman_interfaces__action__SupervisorGpsGoal_SendGoal_Request

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorGpsGoal_SendGoal_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub goal_id: unique_identifier_msgs::msg::UUID,


    // This member is not documented.
    #[allow(missing_docs)]
    pub goal: super::action::SupervisorGpsGoal_Goal,

}



impl Default for SupervisorGpsGoal_SendGoal_Request {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::SupervisorGpsGoal_SendGoal_Request::default())
  }
}

impl rosidl_runtime_rs::Message for SupervisorGpsGoal_SendGoal_Request {
  type RmwMsg = super::action::rmw::SupervisorGpsGoal_SendGoal_Request;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        goal_id: unique_identifier_msgs::msg::UUID::into_rmw_message(std::borrow::Cow::Owned(msg.goal_id)).into_owned(),
        goal: super::action::SupervisorGpsGoal_Goal::into_rmw_message(std::borrow::Cow::Owned(msg.goal)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        goal_id: unique_identifier_msgs::msg::UUID::into_rmw_message(std::borrow::Cow::Borrowed(&msg.goal_id)).into_owned(),
        goal: super::action::SupervisorGpsGoal_Goal::into_rmw_message(std::borrow::Cow::Borrowed(&msg.goal)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      goal_id: unique_identifier_msgs::msg::UUID::from_rmw_message(msg.goal_id),
      goal: super::action::SupervisorGpsGoal_Goal::from_rmw_message(msg.goal),
    }
  }
}


// Corresponds to kalman_interfaces__action__SupervisorGpsGoal_SendGoal_Response

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorGpsGoal_SendGoal_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub accepted: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub stamp: builtin_interfaces::msg::Time,

}



impl Default for SupervisorGpsGoal_SendGoal_Response {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::SupervisorGpsGoal_SendGoal_Response::default())
  }
}

impl rosidl_runtime_rs::Message for SupervisorGpsGoal_SendGoal_Response {
  type RmwMsg = super::action::rmw::SupervisorGpsGoal_SendGoal_Response;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        accepted: msg.accepted,
        stamp: builtin_interfaces::msg::Time::into_rmw_message(std::borrow::Cow::Owned(msg.stamp)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      accepted: msg.accepted,
        stamp: builtin_interfaces::msg::Time::into_rmw_message(std::borrow::Cow::Borrowed(&msg.stamp)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      accepted: msg.accepted,
      stamp: builtin_interfaces::msg::Time::from_rmw_message(msg.stamp),
    }
  }
}


// Corresponds to kalman_interfaces__action__SupervisorGpsGoal_GetResult_Request

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorGpsGoal_GetResult_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub goal_id: unique_identifier_msgs::msg::UUID,

}



impl Default for SupervisorGpsGoal_GetResult_Request {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::SupervisorGpsGoal_GetResult_Request::default())
  }
}

impl rosidl_runtime_rs::Message for SupervisorGpsGoal_GetResult_Request {
  type RmwMsg = super::action::rmw::SupervisorGpsGoal_GetResult_Request;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        goal_id: unique_identifier_msgs::msg::UUID::into_rmw_message(std::borrow::Cow::Owned(msg.goal_id)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        goal_id: unique_identifier_msgs::msg::UUID::into_rmw_message(std::borrow::Cow::Borrowed(&msg.goal_id)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      goal_id: unique_identifier_msgs::msg::UUID::from_rmw_message(msg.goal_id),
    }
  }
}


// Corresponds to kalman_interfaces__action__SupervisorGpsGoal_GetResult_Response

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorGpsGoal_GetResult_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub status: i8,


    // This member is not documented.
    #[allow(missing_docs)]
    pub result: super::action::SupervisorGpsGoal_Result,

}



impl Default for SupervisorGpsGoal_GetResult_Response {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::SupervisorGpsGoal_GetResult_Response::default())
  }
}

impl rosidl_runtime_rs::Message for SupervisorGpsGoal_GetResult_Response {
  type RmwMsg = super::action::rmw::SupervisorGpsGoal_GetResult_Response;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        status: msg.status,
        result: super::action::SupervisorGpsGoal_Result::into_rmw_message(std::borrow::Cow::Owned(msg.result)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      status: msg.status,
        result: super::action::SupervisorGpsGoal_Result::into_rmw_message(std::borrow::Cow::Borrowed(&msg.result)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      status: msg.status,
      result: super::action::SupervisorGpsGoal_Result::from_rmw_message(msg.result),
    }
  }
}


// Corresponds to kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Request

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorGpsYoloSearch_SendGoal_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub goal_id: unique_identifier_msgs::msg::UUID,


    // This member is not documented.
    #[allow(missing_docs)]
    pub goal: super::action::SupervisorGpsYoloSearch_Goal,

}



impl Default for SupervisorGpsYoloSearch_SendGoal_Request {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::SupervisorGpsYoloSearch_SendGoal_Request::default())
  }
}

impl rosidl_runtime_rs::Message for SupervisorGpsYoloSearch_SendGoal_Request {
  type RmwMsg = super::action::rmw::SupervisorGpsYoloSearch_SendGoal_Request;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        goal_id: unique_identifier_msgs::msg::UUID::into_rmw_message(std::borrow::Cow::Owned(msg.goal_id)).into_owned(),
        goal: super::action::SupervisorGpsYoloSearch_Goal::into_rmw_message(std::borrow::Cow::Owned(msg.goal)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        goal_id: unique_identifier_msgs::msg::UUID::into_rmw_message(std::borrow::Cow::Borrowed(&msg.goal_id)).into_owned(),
        goal: super::action::SupervisorGpsYoloSearch_Goal::into_rmw_message(std::borrow::Cow::Borrowed(&msg.goal)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      goal_id: unique_identifier_msgs::msg::UUID::from_rmw_message(msg.goal_id),
      goal: super::action::SupervisorGpsYoloSearch_Goal::from_rmw_message(msg.goal),
    }
  }
}


// Corresponds to kalman_interfaces__action__SupervisorGpsYoloSearch_SendGoal_Response

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorGpsYoloSearch_SendGoal_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub accepted: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub stamp: builtin_interfaces::msg::Time,

}



impl Default for SupervisorGpsYoloSearch_SendGoal_Response {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::SupervisorGpsYoloSearch_SendGoal_Response::default())
  }
}

impl rosidl_runtime_rs::Message for SupervisorGpsYoloSearch_SendGoal_Response {
  type RmwMsg = super::action::rmw::SupervisorGpsYoloSearch_SendGoal_Response;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        accepted: msg.accepted,
        stamp: builtin_interfaces::msg::Time::into_rmw_message(std::borrow::Cow::Owned(msg.stamp)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      accepted: msg.accepted,
        stamp: builtin_interfaces::msg::Time::into_rmw_message(std::borrow::Cow::Borrowed(&msg.stamp)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      accepted: msg.accepted,
      stamp: builtin_interfaces::msg::Time::from_rmw_message(msg.stamp),
    }
  }
}


// Corresponds to kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Request

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorGpsYoloSearch_GetResult_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub goal_id: unique_identifier_msgs::msg::UUID,

}



impl Default for SupervisorGpsYoloSearch_GetResult_Request {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::SupervisorGpsYoloSearch_GetResult_Request::default())
  }
}

impl rosidl_runtime_rs::Message for SupervisorGpsYoloSearch_GetResult_Request {
  type RmwMsg = super::action::rmw::SupervisorGpsYoloSearch_GetResult_Request;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        goal_id: unique_identifier_msgs::msg::UUID::into_rmw_message(std::borrow::Cow::Owned(msg.goal_id)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        goal_id: unique_identifier_msgs::msg::UUID::into_rmw_message(std::borrow::Cow::Borrowed(&msg.goal_id)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      goal_id: unique_identifier_msgs::msg::UUID::from_rmw_message(msg.goal_id),
    }
  }
}


// Corresponds to kalman_interfaces__action__SupervisorGpsYoloSearch_GetResult_Response

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorGpsYoloSearch_GetResult_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub status: i8,


    // This member is not documented.
    #[allow(missing_docs)]
    pub result: super::action::SupervisorGpsYoloSearch_Result,

}



impl Default for SupervisorGpsYoloSearch_GetResult_Response {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::SupervisorGpsYoloSearch_GetResult_Response::default())
  }
}

impl rosidl_runtime_rs::Message for SupervisorGpsYoloSearch_GetResult_Response {
  type RmwMsg = super::action::rmw::SupervisorGpsYoloSearch_GetResult_Response;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        status: msg.status,
        result: super::action::SupervisorGpsYoloSearch_Result::into_rmw_message(std::borrow::Cow::Owned(msg.result)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      status: msg.status,
        result: super::action::SupervisorGpsYoloSearch_Result::into_rmw_message(std::borrow::Cow::Borrowed(&msg.result)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      status: msg.status,
      result: super::action::SupervisorGpsYoloSearch_Result::from_rmw_message(msg.result),
    }
  }
}


// Corresponds to kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Request

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorMappingGoals_SendGoal_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub goal_id: unique_identifier_msgs::msg::UUID,


    // This member is not documented.
    #[allow(missing_docs)]
    pub goal: super::action::SupervisorMappingGoals_Goal,

}



impl Default for SupervisorMappingGoals_SendGoal_Request {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::SupervisorMappingGoals_SendGoal_Request::default())
  }
}

impl rosidl_runtime_rs::Message for SupervisorMappingGoals_SendGoal_Request {
  type RmwMsg = super::action::rmw::SupervisorMappingGoals_SendGoal_Request;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        goal_id: unique_identifier_msgs::msg::UUID::into_rmw_message(std::borrow::Cow::Owned(msg.goal_id)).into_owned(),
        goal: super::action::SupervisorMappingGoals_Goal::into_rmw_message(std::borrow::Cow::Owned(msg.goal)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        goal_id: unique_identifier_msgs::msg::UUID::into_rmw_message(std::borrow::Cow::Borrowed(&msg.goal_id)).into_owned(),
        goal: super::action::SupervisorMappingGoals_Goal::into_rmw_message(std::borrow::Cow::Borrowed(&msg.goal)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      goal_id: unique_identifier_msgs::msg::UUID::from_rmw_message(msg.goal_id),
      goal: super::action::SupervisorMappingGoals_Goal::from_rmw_message(msg.goal),
    }
  }
}


// Corresponds to kalman_interfaces__action__SupervisorMappingGoals_SendGoal_Response

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorMappingGoals_SendGoal_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub accepted: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub stamp: builtin_interfaces::msg::Time,

}



impl Default for SupervisorMappingGoals_SendGoal_Response {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::SupervisorMappingGoals_SendGoal_Response::default())
  }
}

impl rosidl_runtime_rs::Message for SupervisorMappingGoals_SendGoal_Response {
  type RmwMsg = super::action::rmw::SupervisorMappingGoals_SendGoal_Response;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        accepted: msg.accepted,
        stamp: builtin_interfaces::msg::Time::into_rmw_message(std::borrow::Cow::Owned(msg.stamp)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      accepted: msg.accepted,
        stamp: builtin_interfaces::msg::Time::into_rmw_message(std::borrow::Cow::Borrowed(&msg.stamp)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      accepted: msg.accepted,
      stamp: builtin_interfaces::msg::Time::from_rmw_message(msg.stamp),
    }
  }
}


// Corresponds to kalman_interfaces__action__SupervisorMappingGoals_GetResult_Request

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorMappingGoals_GetResult_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub goal_id: unique_identifier_msgs::msg::UUID,

}



impl Default for SupervisorMappingGoals_GetResult_Request {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::SupervisorMappingGoals_GetResult_Request::default())
  }
}

impl rosidl_runtime_rs::Message for SupervisorMappingGoals_GetResult_Request {
  type RmwMsg = super::action::rmw::SupervisorMappingGoals_GetResult_Request;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        goal_id: unique_identifier_msgs::msg::UUID::into_rmw_message(std::borrow::Cow::Owned(msg.goal_id)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        goal_id: unique_identifier_msgs::msg::UUID::into_rmw_message(std::borrow::Cow::Borrowed(&msg.goal_id)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      goal_id: unique_identifier_msgs::msg::UUID::from_rmw_message(msg.goal_id),
    }
  }
}


// Corresponds to kalman_interfaces__action__SupervisorMappingGoals_GetResult_Response

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorMappingGoals_GetResult_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub status: i8,


    // This member is not documented.
    #[allow(missing_docs)]
    pub result: super::action::SupervisorMappingGoals_Result,

}



impl Default for SupervisorMappingGoals_GetResult_Response {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::SupervisorMappingGoals_GetResult_Response::default())
  }
}

impl rosidl_runtime_rs::Message for SupervisorMappingGoals_GetResult_Response {
  type RmwMsg = super::action::rmw::SupervisorMappingGoals_GetResult_Response;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        status: msg.status,
        result: super::action::SupervisorMappingGoals_Result::into_rmw_message(std::borrow::Cow::Owned(msg.result)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      status: msg.status,
        result: super::action::SupervisorMappingGoals_Result::into_rmw_message(std::borrow::Cow::Borrowed(&msg.result)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      status: msg.status,
      result: super::action::SupervisorMappingGoals_Result::from_rmw_message(msg.result),
    }
  }
}


// Corresponds to kalman_interfaces__action__SupervisorTfGoal_SendGoal_Request

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorTfGoal_SendGoal_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub goal_id: unique_identifier_msgs::msg::UUID,


    // This member is not documented.
    #[allow(missing_docs)]
    pub goal: super::action::SupervisorTfGoal_Goal,

}



impl Default for SupervisorTfGoal_SendGoal_Request {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::SupervisorTfGoal_SendGoal_Request::default())
  }
}

impl rosidl_runtime_rs::Message for SupervisorTfGoal_SendGoal_Request {
  type RmwMsg = super::action::rmw::SupervisorTfGoal_SendGoal_Request;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        goal_id: unique_identifier_msgs::msg::UUID::into_rmw_message(std::borrow::Cow::Owned(msg.goal_id)).into_owned(),
        goal: super::action::SupervisorTfGoal_Goal::into_rmw_message(std::borrow::Cow::Owned(msg.goal)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        goal_id: unique_identifier_msgs::msg::UUID::into_rmw_message(std::borrow::Cow::Borrowed(&msg.goal_id)).into_owned(),
        goal: super::action::SupervisorTfGoal_Goal::into_rmw_message(std::borrow::Cow::Borrowed(&msg.goal)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      goal_id: unique_identifier_msgs::msg::UUID::from_rmw_message(msg.goal_id),
      goal: super::action::SupervisorTfGoal_Goal::from_rmw_message(msg.goal),
    }
  }
}


// Corresponds to kalman_interfaces__action__SupervisorTfGoal_SendGoal_Response

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorTfGoal_SendGoal_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub accepted: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub stamp: builtin_interfaces::msg::Time,

}



impl Default for SupervisorTfGoal_SendGoal_Response {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::SupervisorTfGoal_SendGoal_Response::default())
  }
}

impl rosidl_runtime_rs::Message for SupervisorTfGoal_SendGoal_Response {
  type RmwMsg = super::action::rmw::SupervisorTfGoal_SendGoal_Response;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        accepted: msg.accepted,
        stamp: builtin_interfaces::msg::Time::into_rmw_message(std::borrow::Cow::Owned(msg.stamp)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      accepted: msg.accepted,
        stamp: builtin_interfaces::msg::Time::into_rmw_message(std::borrow::Cow::Borrowed(&msg.stamp)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      accepted: msg.accepted,
      stamp: builtin_interfaces::msg::Time::from_rmw_message(msg.stamp),
    }
  }
}


// Corresponds to kalman_interfaces__action__SupervisorTfGoal_GetResult_Request

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorTfGoal_GetResult_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub goal_id: unique_identifier_msgs::msg::UUID,

}



impl Default for SupervisorTfGoal_GetResult_Request {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::SupervisorTfGoal_GetResult_Request::default())
  }
}

impl rosidl_runtime_rs::Message for SupervisorTfGoal_GetResult_Request {
  type RmwMsg = super::action::rmw::SupervisorTfGoal_GetResult_Request;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        goal_id: unique_identifier_msgs::msg::UUID::into_rmw_message(std::borrow::Cow::Owned(msg.goal_id)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        goal_id: unique_identifier_msgs::msg::UUID::into_rmw_message(std::borrow::Cow::Borrowed(&msg.goal_id)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      goal_id: unique_identifier_msgs::msg::UUID::from_rmw_message(msg.goal_id),
    }
  }
}


// Corresponds to kalman_interfaces__action__SupervisorTfGoal_GetResult_Response

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorTfGoal_GetResult_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub status: i8,


    // This member is not documented.
    #[allow(missing_docs)]
    pub result: super::action::SupervisorTfGoal_Result,

}



impl Default for SupervisorTfGoal_GetResult_Response {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::action::rmw::SupervisorTfGoal_GetResult_Response::default())
  }
}

impl rosidl_runtime_rs::Message for SupervisorTfGoal_GetResult_Response {
  type RmwMsg = super::action::rmw::SupervisorTfGoal_GetResult_Response;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        status: msg.status,
        result: super::action::SupervisorTfGoal_Result::into_rmw_message(std::borrow::Cow::Owned(msg.result)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      status: msg.status,
        result: super::action::SupervisorTfGoal_Result::into_rmw_message(std::borrow::Cow::Borrowed(&msg.result)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      status: msg.status,
      result: super::action::SupervisorTfGoal_Result::from_rmw_message(msg.result),
    }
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






#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_action_type_support_handle__kalman_interfaces__action__ArmGotoJointPose() -> *const std::ffi::c_void;
}

// Corresponds to kalman_interfaces__action__ArmGotoJointPose
#[allow(missing_docs, non_camel_case_types)]
pub struct ArmGotoJointPose;

impl rosidl_runtime_rs::Action for ArmGotoJointPose {
  // --- Associated types for client library users ---
  /// The goal message defined in the action definition.
  type Goal = ArmGotoJointPose_Goal;

  /// The result message defined in the action definition.
  type Result = ArmGotoJointPose_Result;

  /// The feedback message defined in the action definition.
  type Feedback = ArmGotoJointPose_Feedback;

  // --- Associated types for client library implementation ---
  /// The feedback message with generic fields which wraps the feedback message.
  type FeedbackMessage = super::action::ArmGotoJointPose_FeedbackMessage;

  /// The send_goal service using a wrapped version of the goal message as a request.
  type SendGoalService = super::action::ArmGotoJointPose_SendGoal;

  /// The generic service to cancel a goal.
  type CancelGoalService = action_msgs::srv::rmw::CancelGoal;

  /// The get_result service using a wrapped version of the result message as a response.
  type GetResultService = super::action::ArmGotoJointPose_GetResult;

  // --- Methods for client library implementation ---
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_action_type_support_handle__kalman_interfaces__action__ArmGotoJointPose() }
  }

  fn create_goal_request(
    goal_id: &[u8; 16],
    goal: super::action::rmw::ArmGotoJointPose_Goal,
  ) -> super::action::rmw::ArmGotoJointPose_SendGoal_Request {
   super::action::rmw::ArmGotoJointPose_SendGoal_Request {
      goal_id: unique_identifier_msgs::msg::rmw::UUID { uuid: *goal_id },
      goal,
    }
  }

  fn split_goal_request(
    request: super::action::rmw::ArmGotoJointPose_SendGoal_Request,
  ) -> (
    [u8; 16],
   super::action::rmw::ArmGotoJointPose_Goal,
  ) {
    (request.goal_id.uuid, request.goal)
  }

  fn create_goal_response(
    accepted: bool,
    stamp: (i32, u32),
  ) -> super::action::rmw::ArmGotoJointPose_SendGoal_Response {
   super::action::rmw::ArmGotoJointPose_SendGoal_Response {
      accepted,
      stamp: builtin_interfaces::msg::rmw::Time {
        sec: stamp.0,
        nanosec: stamp.1,
      },
    }
  }

  fn get_goal_response_accepted(
    response: &super::action::rmw::ArmGotoJointPose_SendGoal_Response,
  ) -> bool {
    response.accepted
  }

  fn get_goal_response_stamp(
    response: &super::action::rmw::ArmGotoJointPose_SendGoal_Response,
  ) -> (i32, u32) {
    (response.stamp.sec, response.stamp.nanosec)
  }

  fn create_feedback_message(
    goal_id: &[u8; 16],
    feedback: super::action::rmw::ArmGotoJointPose_Feedback,
  ) -> super::action::rmw::ArmGotoJointPose_FeedbackMessage {
    let mut message = super::action::rmw::ArmGotoJointPose_FeedbackMessage::default();
    message.goal_id.uuid = *goal_id;
    message.feedback = feedback;
    message
  }

  fn split_feedback_message(
    feedback: super::action::rmw::ArmGotoJointPose_FeedbackMessage,
  ) -> (
    [u8; 16],
   super::action::rmw::ArmGotoJointPose_Feedback,
  ) {
    (feedback.goal_id.uuid, feedback.feedback)
  }

  fn create_result_request(
    goal_id: &[u8; 16],
  ) -> super::action::rmw::ArmGotoJointPose_GetResult_Request {
   super::action::rmw::ArmGotoJointPose_GetResult_Request {
      goal_id: unique_identifier_msgs::msg::rmw::UUID { uuid: *goal_id },
    }
  }

  fn get_result_request_uuid(
    request: &super::action::rmw::ArmGotoJointPose_GetResult_Request,
  ) -> &[u8; 16] {
    &request.goal_id.uuid
  }

  fn create_result_response(
    status: i8,
    result: super::action::rmw::ArmGotoJointPose_Result,
  ) -> super::action::rmw::ArmGotoJointPose_GetResult_Response {
   super::action::rmw::ArmGotoJointPose_GetResult_Response {
      status,
      result,
    }
  }

  fn split_result_response(
    response: super::action::rmw::ArmGotoJointPose_GetResult_Response
  ) -> (
    i8,
   super::action::rmw::ArmGotoJointPose_Result,
  ) {
    (response.status, response.result)
  }
}




#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_action_type_support_handle__kalman_interfaces__action__MoveToPanelPose() -> *const std::ffi::c_void;
}

// Corresponds to kalman_interfaces__action__MoveToPanelPose
#[allow(missing_docs, non_camel_case_types)]
pub struct MoveToPanelPose;

impl rosidl_runtime_rs::Action for MoveToPanelPose {
  // --- Associated types for client library users ---
  /// The goal message defined in the action definition.
  type Goal = MoveToPanelPose_Goal;

  /// The result message defined in the action definition.
  type Result = MoveToPanelPose_Result;

  /// The feedback message defined in the action definition.
  type Feedback = MoveToPanelPose_Feedback;

  // --- Associated types for client library implementation ---
  /// The feedback message with generic fields which wraps the feedback message.
  type FeedbackMessage = super::action::MoveToPanelPose_FeedbackMessage;

  /// The send_goal service using a wrapped version of the goal message as a request.
  type SendGoalService = super::action::MoveToPanelPose_SendGoal;

  /// The generic service to cancel a goal.
  type CancelGoalService = action_msgs::srv::rmw::CancelGoal;

  /// The get_result service using a wrapped version of the result message as a response.
  type GetResultService = super::action::MoveToPanelPose_GetResult;

  // --- Methods for client library implementation ---
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_action_type_support_handle__kalman_interfaces__action__MoveToPanelPose() }
  }

  fn create_goal_request(
    goal_id: &[u8; 16],
    goal: super::action::rmw::MoveToPanelPose_Goal,
  ) -> super::action::rmw::MoveToPanelPose_SendGoal_Request {
   super::action::rmw::MoveToPanelPose_SendGoal_Request {
      goal_id: unique_identifier_msgs::msg::rmw::UUID { uuid: *goal_id },
      goal,
    }
  }

  fn split_goal_request(
    request: super::action::rmw::MoveToPanelPose_SendGoal_Request,
  ) -> (
    [u8; 16],
   super::action::rmw::MoveToPanelPose_Goal,
  ) {
    (request.goal_id.uuid, request.goal)
  }

  fn create_goal_response(
    accepted: bool,
    stamp: (i32, u32),
  ) -> super::action::rmw::MoveToPanelPose_SendGoal_Response {
   super::action::rmw::MoveToPanelPose_SendGoal_Response {
      accepted,
      stamp: builtin_interfaces::msg::rmw::Time {
        sec: stamp.0,
        nanosec: stamp.1,
      },
    }
  }

  fn get_goal_response_accepted(
    response: &super::action::rmw::MoveToPanelPose_SendGoal_Response,
  ) -> bool {
    response.accepted
  }

  fn get_goal_response_stamp(
    response: &super::action::rmw::MoveToPanelPose_SendGoal_Response,
  ) -> (i32, u32) {
    (response.stamp.sec, response.stamp.nanosec)
  }

  fn create_feedback_message(
    goal_id: &[u8; 16],
    feedback: super::action::rmw::MoveToPanelPose_Feedback,
  ) -> super::action::rmw::MoveToPanelPose_FeedbackMessage {
    let mut message = super::action::rmw::MoveToPanelPose_FeedbackMessage::default();
    message.goal_id.uuid = *goal_id;
    message.feedback = feedback;
    message
  }

  fn split_feedback_message(
    feedback: super::action::rmw::MoveToPanelPose_FeedbackMessage,
  ) -> (
    [u8; 16],
   super::action::rmw::MoveToPanelPose_Feedback,
  ) {
    (feedback.goal_id.uuid, feedback.feedback)
  }

  fn create_result_request(
    goal_id: &[u8; 16],
  ) -> super::action::rmw::MoveToPanelPose_GetResult_Request {
   super::action::rmw::MoveToPanelPose_GetResult_Request {
      goal_id: unique_identifier_msgs::msg::rmw::UUID { uuid: *goal_id },
    }
  }

  fn get_result_request_uuid(
    request: &super::action::rmw::MoveToPanelPose_GetResult_Request,
  ) -> &[u8; 16] {
    &request.goal_id.uuid
  }

  fn create_result_response(
    status: i8,
    result: super::action::rmw::MoveToPanelPose_Result,
  ) -> super::action::rmw::MoveToPanelPose_GetResult_Response {
   super::action::rmw::MoveToPanelPose_GetResult_Response {
      status,
      result,
    }
  }

  fn split_result_response(
    response: super::action::rmw::MoveToPanelPose_GetResult_Response
  ) -> (
    i8,
   super::action::rmw::MoveToPanelPose_Result,
  ) {
    (response.status, response.result)
  }
}




#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_action_type_support_handle__kalman_interfaces__action__SupervisorGpsArUcoSearch() -> *const std::ffi::c_void;
}

// Corresponds to kalman_interfaces__action__SupervisorGpsArUcoSearch
#[allow(missing_docs, non_camel_case_types)]
pub struct SupervisorGpsArUcoSearch;

impl rosidl_runtime_rs::Action for SupervisorGpsArUcoSearch {
  // --- Associated types for client library users ---
  /// The goal message defined in the action definition.
  type Goal = SupervisorGpsArUcoSearch_Goal;

  /// The result message defined in the action definition.
  type Result = SupervisorGpsArUcoSearch_Result;

  /// The feedback message defined in the action definition.
  type Feedback = SupervisorGpsArUcoSearch_Feedback;

  // --- Associated types for client library implementation ---
  /// The feedback message with generic fields which wraps the feedback message.
  type FeedbackMessage = super::action::SupervisorGpsArUcoSearch_FeedbackMessage;

  /// The send_goal service using a wrapped version of the goal message as a request.
  type SendGoalService = super::action::SupervisorGpsArUcoSearch_SendGoal;

  /// The generic service to cancel a goal.
  type CancelGoalService = action_msgs::srv::rmw::CancelGoal;

  /// The get_result service using a wrapped version of the result message as a response.
  type GetResultService = super::action::SupervisorGpsArUcoSearch_GetResult;

  // --- Methods for client library implementation ---
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_action_type_support_handle__kalman_interfaces__action__SupervisorGpsArUcoSearch() }
  }

  fn create_goal_request(
    goal_id: &[u8; 16],
    goal: super::action::rmw::SupervisorGpsArUcoSearch_Goal,
  ) -> super::action::rmw::SupervisorGpsArUcoSearch_SendGoal_Request {
   super::action::rmw::SupervisorGpsArUcoSearch_SendGoal_Request {
      goal_id: unique_identifier_msgs::msg::rmw::UUID { uuid: *goal_id },
      goal,
    }
  }

  fn split_goal_request(
    request: super::action::rmw::SupervisorGpsArUcoSearch_SendGoal_Request,
  ) -> (
    [u8; 16],
   super::action::rmw::SupervisorGpsArUcoSearch_Goal,
  ) {
    (request.goal_id.uuid, request.goal)
  }

  fn create_goal_response(
    accepted: bool,
    stamp: (i32, u32),
  ) -> super::action::rmw::SupervisorGpsArUcoSearch_SendGoal_Response {
   super::action::rmw::SupervisorGpsArUcoSearch_SendGoal_Response {
      accepted,
      stamp: builtin_interfaces::msg::rmw::Time {
        sec: stamp.0,
        nanosec: stamp.1,
      },
    }
  }

  fn get_goal_response_accepted(
    response: &super::action::rmw::SupervisorGpsArUcoSearch_SendGoal_Response,
  ) -> bool {
    response.accepted
  }

  fn get_goal_response_stamp(
    response: &super::action::rmw::SupervisorGpsArUcoSearch_SendGoal_Response,
  ) -> (i32, u32) {
    (response.stamp.sec, response.stamp.nanosec)
  }

  fn create_feedback_message(
    goal_id: &[u8; 16],
    feedback: super::action::rmw::SupervisorGpsArUcoSearch_Feedback,
  ) -> super::action::rmw::SupervisorGpsArUcoSearch_FeedbackMessage {
    let mut message = super::action::rmw::SupervisorGpsArUcoSearch_FeedbackMessage::default();
    message.goal_id.uuid = *goal_id;
    message.feedback = feedback;
    message
  }

  fn split_feedback_message(
    feedback: super::action::rmw::SupervisorGpsArUcoSearch_FeedbackMessage,
  ) -> (
    [u8; 16],
   super::action::rmw::SupervisorGpsArUcoSearch_Feedback,
  ) {
    (feedback.goal_id.uuid, feedback.feedback)
  }

  fn create_result_request(
    goal_id: &[u8; 16],
  ) -> super::action::rmw::SupervisorGpsArUcoSearch_GetResult_Request {
   super::action::rmw::SupervisorGpsArUcoSearch_GetResult_Request {
      goal_id: unique_identifier_msgs::msg::rmw::UUID { uuid: *goal_id },
    }
  }

  fn get_result_request_uuid(
    request: &super::action::rmw::SupervisorGpsArUcoSearch_GetResult_Request,
  ) -> &[u8; 16] {
    &request.goal_id.uuid
  }

  fn create_result_response(
    status: i8,
    result: super::action::rmw::SupervisorGpsArUcoSearch_Result,
  ) -> super::action::rmw::SupervisorGpsArUcoSearch_GetResult_Response {
   super::action::rmw::SupervisorGpsArUcoSearch_GetResult_Response {
      status,
      result,
    }
  }

  fn split_result_response(
    response: super::action::rmw::SupervisorGpsArUcoSearch_GetResult_Response
  ) -> (
    i8,
   super::action::rmw::SupervisorGpsArUcoSearch_Result,
  ) {
    (response.status, response.result)
  }
}




#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_action_type_support_handle__kalman_interfaces__action__SupervisorGpsGoal() -> *const std::ffi::c_void;
}

// Corresponds to kalman_interfaces__action__SupervisorGpsGoal
#[allow(missing_docs, non_camel_case_types)]
pub struct SupervisorGpsGoal;

impl rosidl_runtime_rs::Action for SupervisorGpsGoal {
  // --- Associated types for client library users ---
  /// The goal message defined in the action definition.
  type Goal = SupervisorGpsGoal_Goal;

  /// The result message defined in the action definition.
  type Result = SupervisorGpsGoal_Result;

  /// The feedback message defined in the action definition.
  type Feedback = SupervisorGpsGoal_Feedback;

  // --- Associated types for client library implementation ---
  /// The feedback message with generic fields which wraps the feedback message.
  type FeedbackMessage = super::action::SupervisorGpsGoal_FeedbackMessage;

  /// The send_goal service using a wrapped version of the goal message as a request.
  type SendGoalService = super::action::SupervisorGpsGoal_SendGoal;

  /// The generic service to cancel a goal.
  type CancelGoalService = action_msgs::srv::rmw::CancelGoal;

  /// The get_result service using a wrapped version of the result message as a response.
  type GetResultService = super::action::SupervisorGpsGoal_GetResult;

  // --- Methods for client library implementation ---
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_action_type_support_handle__kalman_interfaces__action__SupervisorGpsGoal() }
  }

  fn create_goal_request(
    goal_id: &[u8; 16],
    goal: super::action::rmw::SupervisorGpsGoal_Goal,
  ) -> super::action::rmw::SupervisorGpsGoal_SendGoal_Request {
   super::action::rmw::SupervisorGpsGoal_SendGoal_Request {
      goal_id: unique_identifier_msgs::msg::rmw::UUID { uuid: *goal_id },
      goal,
    }
  }

  fn split_goal_request(
    request: super::action::rmw::SupervisorGpsGoal_SendGoal_Request,
  ) -> (
    [u8; 16],
   super::action::rmw::SupervisorGpsGoal_Goal,
  ) {
    (request.goal_id.uuid, request.goal)
  }

  fn create_goal_response(
    accepted: bool,
    stamp: (i32, u32),
  ) -> super::action::rmw::SupervisorGpsGoal_SendGoal_Response {
   super::action::rmw::SupervisorGpsGoal_SendGoal_Response {
      accepted,
      stamp: builtin_interfaces::msg::rmw::Time {
        sec: stamp.0,
        nanosec: stamp.1,
      },
    }
  }

  fn get_goal_response_accepted(
    response: &super::action::rmw::SupervisorGpsGoal_SendGoal_Response,
  ) -> bool {
    response.accepted
  }

  fn get_goal_response_stamp(
    response: &super::action::rmw::SupervisorGpsGoal_SendGoal_Response,
  ) -> (i32, u32) {
    (response.stamp.sec, response.stamp.nanosec)
  }

  fn create_feedback_message(
    goal_id: &[u8; 16],
    feedback: super::action::rmw::SupervisorGpsGoal_Feedback,
  ) -> super::action::rmw::SupervisorGpsGoal_FeedbackMessage {
    let mut message = super::action::rmw::SupervisorGpsGoal_FeedbackMessage::default();
    message.goal_id.uuid = *goal_id;
    message.feedback = feedback;
    message
  }

  fn split_feedback_message(
    feedback: super::action::rmw::SupervisorGpsGoal_FeedbackMessage,
  ) -> (
    [u8; 16],
   super::action::rmw::SupervisorGpsGoal_Feedback,
  ) {
    (feedback.goal_id.uuid, feedback.feedback)
  }

  fn create_result_request(
    goal_id: &[u8; 16],
  ) -> super::action::rmw::SupervisorGpsGoal_GetResult_Request {
   super::action::rmw::SupervisorGpsGoal_GetResult_Request {
      goal_id: unique_identifier_msgs::msg::rmw::UUID { uuid: *goal_id },
    }
  }

  fn get_result_request_uuid(
    request: &super::action::rmw::SupervisorGpsGoal_GetResult_Request,
  ) -> &[u8; 16] {
    &request.goal_id.uuid
  }

  fn create_result_response(
    status: i8,
    result: super::action::rmw::SupervisorGpsGoal_Result,
  ) -> super::action::rmw::SupervisorGpsGoal_GetResult_Response {
   super::action::rmw::SupervisorGpsGoal_GetResult_Response {
      status,
      result,
    }
  }

  fn split_result_response(
    response: super::action::rmw::SupervisorGpsGoal_GetResult_Response
  ) -> (
    i8,
   super::action::rmw::SupervisorGpsGoal_Result,
  ) {
    (response.status, response.result)
  }
}




#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_action_type_support_handle__kalman_interfaces__action__SupervisorGpsYoloSearch() -> *const std::ffi::c_void;
}

// Corresponds to kalman_interfaces__action__SupervisorGpsYoloSearch
#[allow(missing_docs, non_camel_case_types)]
pub struct SupervisorGpsYoloSearch;

impl rosidl_runtime_rs::Action for SupervisorGpsYoloSearch {
  // --- Associated types for client library users ---
  /// The goal message defined in the action definition.
  type Goal = SupervisorGpsYoloSearch_Goal;

  /// The result message defined in the action definition.
  type Result = SupervisorGpsYoloSearch_Result;

  /// The feedback message defined in the action definition.
  type Feedback = SupervisorGpsYoloSearch_Feedback;

  // --- Associated types for client library implementation ---
  /// The feedback message with generic fields which wraps the feedback message.
  type FeedbackMessage = super::action::SupervisorGpsYoloSearch_FeedbackMessage;

  /// The send_goal service using a wrapped version of the goal message as a request.
  type SendGoalService = super::action::SupervisorGpsYoloSearch_SendGoal;

  /// The generic service to cancel a goal.
  type CancelGoalService = action_msgs::srv::rmw::CancelGoal;

  /// The get_result service using a wrapped version of the result message as a response.
  type GetResultService = super::action::SupervisorGpsYoloSearch_GetResult;

  // --- Methods for client library implementation ---
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_action_type_support_handle__kalman_interfaces__action__SupervisorGpsYoloSearch() }
  }

  fn create_goal_request(
    goal_id: &[u8; 16],
    goal: super::action::rmw::SupervisorGpsYoloSearch_Goal,
  ) -> super::action::rmw::SupervisorGpsYoloSearch_SendGoal_Request {
   super::action::rmw::SupervisorGpsYoloSearch_SendGoal_Request {
      goal_id: unique_identifier_msgs::msg::rmw::UUID { uuid: *goal_id },
      goal,
    }
  }

  fn split_goal_request(
    request: super::action::rmw::SupervisorGpsYoloSearch_SendGoal_Request,
  ) -> (
    [u8; 16],
   super::action::rmw::SupervisorGpsYoloSearch_Goal,
  ) {
    (request.goal_id.uuid, request.goal)
  }

  fn create_goal_response(
    accepted: bool,
    stamp: (i32, u32),
  ) -> super::action::rmw::SupervisorGpsYoloSearch_SendGoal_Response {
   super::action::rmw::SupervisorGpsYoloSearch_SendGoal_Response {
      accepted,
      stamp: builtin_interfaces::msg::rmw::Time {
        sec: stamp.0,
        nanosec: stamp.1,
      },
    }
  }

  fn get_goal_response_accepted(
    response: &super::action::rmw::SupervisorGpsYoloSearch_SendGoal_Response,
  ) -> bool {
    response.accepted
  }

  fn get_goal_response_stamp(
    response: &super::action::rmw::SupervisorGpsYoloSearch_SendGoal_Response,
  ) -> (i32, u32) {
    (response.stamp.sec, response.stamp.nanosec)
  }

  fn create_feedback_message(
    goal_id: &[u8; 16],
    feedback: super::action::rmw::SupervisorGpsYoloSearch_Feedback,
  ) -> super::action::rmw::SupervisorGpsYoloSearch_FeedbackMessage {
    let mut message = super::action::rmw::SupervisorGpsYoloSearch_FeedbackMessage::default();
    message.goal_id.uuid = *goal_id;
    message.feedback = feedback;
    message
  }

  fn split_feedback_message(
    feedback: super::action::rmw::SupervisorGpsYoloSearch_FeedbackMessage,
  ) -> (
    [u8; 16],
   super::action::rmw::SupervisorGpsYoloSearch_Feedback,
  ) {
    (feedback.goal_id.uuid, feedback.feedback)
  }

  fn create_result_request(
    goal_id: &[u8; 16],
  ) -> super::action::rmw::SupervisorGpsYoloSearch_GetResult_Request {
   super::action::rmw::SupervisorGpsYoloSearch_GetResult_Request {
      goal_id: unique_identifier_msgs::msg::rmw::UUID { uuid: *goal_id },
    }
  }

  fn get_result_request_uuid(
    request: &super::action::rmw::SupervisorGpsYoloSearch_GetResult_Request,
  ) -> &[u8; 16] {
    &request.goal_id.uuid
  }

  fn create_result_response(
    status: i8,
    result: super::action::rmw::SupervisorGpsYoloSearch_Result,
  ) -> super::action::rmw::SupervisorGpsYoloSearch_GetResult_Response {
   super::action::rmw::SupervisorGpsYoloSearch_GetResult_Response {
      status,
      result,
    }
  }

  fn split_result_response(
    response: super::action::rmw::SupervisorGpsYoloSearch_GetResult_Response
  ) -> (
    i8,
   super::action::rmw::SupervisorGpsYoloSearch_Result,
  ) {
    (response.status, response.result)
  }
}




#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_action_type_support_handle__kalman_interfaces__action__SupervisorMappingGoals() -> *const std::ffi::c_void;
}

// Corresponds to kalman_interfaces__action__SupervisorMappingGoals
#[allow(missing_docs, non_camel_case_types)]
pub struct SupervisorMappingGoals;

impl rosidl_runtime_rs::Action for SupervisorMappingGoals {
  // --- Associated types for client library users ---
  /// The goal message defined in the action definition.
  type Goal = SupervisorMappingGoals_Goal;

  /// The result message defined in the action definition.
  type Result = SupervisorMappingGoals_Result;

  /// The feedback message defined in the action definition.
  type Feedback = SupervisorMappingGoals_Feedback;

  // --- Associated types for client library implementation ---
  /// The feedback message with generic fields which wraps the feedback message.
  type FeedbackMessage = super::action::SupervisorMappingGoals_FeedbackMessage;

  /// The send_goal service using a wrapped version of the goal message as a request.
  type SendGoalService = super::action::SupervisorMappingGoals_SendGoal;

  /// The generic service to cancel a goal.
  type CancelGoalService = action_msgs::srv::rmw::CancelGoal;

  /// The get_result service using a wrapped version of the result message as a response.
  type GetResultService = super::action::SupervisorMappingGoals_GetResult;

  // --- Methods for client library implementation ---
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_action_type_support_handle__kalman_interfaces__action__SupervisorMappingGoals() }
  }

  fn create_goal_request(
    goal_id: &[u8; 16],
    goal: super::action::rmw::SupervisorMappingGoals_Goal,
  ) -> super::action::rmw::SupervisorMappingGoals_SendGoal_Request {
   super::action::rmw::SupervisorMappingGoals_SendGoal_Request {
      goal_id: unique_identifier_msgs::msg::rmw::UUID { uuid: *goal_id },
      goal,
    }
  }

  fn split_goal_request(
    request: super::action::rmw::SupervisorMappingGoals_SendGoal_Request,
  ) -> (
    [u8; 16],
   super::action::rmw::SupervisorMappingGoals_Goal,
  ) {
    (request.goal_id.uuid, request.goal)
  }

  fn create_goal_response(
    accepted: bool,
    stamp: (i32, u32),
  ) -> super::action::rmw::SupervisorMappingGoals_SendGoal_Response {
   super::action::rmw::SupervisorMappingGoals_SendGoal_Response {
      accepted,
      stamp: builtin_interfaces::msg::rmw::Time {
        sec: stamp.0,
        nanosec: stamp.1,
      },
    }
  }

  fn get_goal_response_accepted(
    response: &super::action::rmw::SupervisorMappingGoals_SendGoal_Response,
  ) -> bool {
    response.accepted
  }

  fn get_goal_response_stamp(
    response: &super::action::rmw::SupervisorMappingGoals_SendGoal_Response,
  ) -> (i32, u32) {
    (response.stamp.sec, response.stamp.nanosec)
  }

  fn create_feedback_message(
    goal_id: &[u8; 16],
    feedback: super::action::rmw::SupervisorMappingGoals_Feedback,
  ) -> super::action::rmw::SupervisorMappingGoals_FeedbackMessage {
    let mut message = super::action::rmw::SupervisorMappingGoals_FeedbackMessage::default();
    message.goal_id.uuid = *goal_id;
    message.feedback = feedback;
    message
  }

  fn split_feedback_message(
    feedback: super::action::rmw::SupervisorMappingGoals_FeedbackMessage,
  ) -> (
    [u8; 16],
   super::action::rmw::SupervisorMappingGoals_Feedback,
  ) {
    (feedback.goal_id.uuid, feedback.feedback)
  }

  fn create_result_request(
    goal_id: &[u8; 16],
  ) -> super::action::rmw::SupervisorMappingGoals_GetResult_Request {
   super::action::rmw::SupervisorMappingGoals_GetResult_Request {
      goal_id: unique_identifier_msgs::msg::rmw::UUID { uuid: *goal_id },
    }
  }

  fn get_result_request_uuid(
    request: &super::action::rmw::SupervisorMappingGoals_GetResult_Request,
  ) -> &[u8; 16] {
    &request.goal_id.uuid
  }

  fn create_result_response(
    status: i8,
    result: super::action::rmw::SupervisorMappingGoals_Result,
  ) -> super::action::rmw::SupervisorMappingGoals_GetResult_Response {
   super::action::rmw::SupervisorMappingGoals_GetResult_Response {
      status,
      result,
    }
  }

  fn split_result_response(
    response: super::action::rmw::SupervisorMappingGoals_GetResult_Response
  ) -> (
    i8,
   super::action::rmw::SupervisorMappingGoals_Result,
  ) {
    (response.status, response.result)
  }
}




#[link(name = "kalman_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_action_type_support_handle__kalman_interfaces__action__SupervisorTfGoal() -> *const std::ffi::c_void;
}

// Corresponds to kalman_interfaces__action__SupervisorTfGoal
#[allow(missing_docs, non_camel_case_types)]
pub struct SupervisorTfGoal;

impl rosidl_runtime_rs::Action for SupervisorTfGoal {
  // --- Associated types for client library users ---
  /// The goal message defined in the action definition.
  type Goal = SupervisorTfGoal_Goal;

  /// The result message defined in the action definition.
  type Result = SupervisorTfGoal_Result;

  /// The feedback message defined in the action definition.
  type Feedback = SupervisorTfGoal_Feedback;

  // --- Associated types for client library implementation ---
  /// The feedback message with generic fields which wraps the feedback message.
  type FeedbackMessage = super::action::SupervisorTfGoal_FeedbackMessage;

  /// The send_goal service using a wrapped version of the goal message as a request.
  type SendGoalService = super::action::SupervisorTfGoal_SendGoal;

  /// The generic service to cancel a goal.
  type CancelGoalService = action_msgs::srv::rmw::CancelGoal;

  /// The get_result service using a wrapped version of the result message as a response.
  type GetResultService = super::action::SupervisorTfGoal_GetResult;

  // --- Methods for client library implementation ---
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_action_type_support_handle__kalman_interfaces__action__SupervisorTfGoal() }
  }

  fn create_goal_request(
    goal_id: &[u8; 16],
    goal: super::action::rmw::SupervisorTfGoal_Goal,
  ) -> super::action::rmw::SupervisorTfGoal_SendGoal_Request {
   super::action::rmw::SupervisorTfGoal_SendGoal_Request {
      goal_id: unique_identifier_msgs::msg::rmw::UUID { uuid: *goal_id },
      goal,
    }
  }

  fn split_goal_request(
    request: super::action::rmw::SupervisorTfGoal_SendGoal_Request,
  ) -> (
    [u8; 16],
   super::action::rmw::SupervisorTfGoal_Goal,
  ) {
    (request.goal_id.uuid, request.goal)
  }

  fn create_goal_response(
    accepted: bool,
    stamp: (i32, u32),
  ) -> super::action::rmw::SupervisorTfGoal_SendGoal_Response {
   super::action::rmw::SupervisorTfGoal_SendGoal_Response {
      accepted,
      stamp: builtin_interfaces::msg::rmw::Time {
        sec: stamp.0,
        nanosec: stamp.1,
      },
    }
  }

  fn get_goal_response_accepted(
    response: &super::action::rmw::SupervisorTfGoal_SendGoal_Response,
  ) -> bool {
    response.accepted
  }

  fn get_goal_response_stamp(
    response: &super::action::rmw::SupervisorTfGoal_SendGoal_Response,
  ) -> (i32, u32) {
    (response.stamp.sec, response.stamp.nanosec)
  }

  fn create_feedback_message(
    goal_id: &[u8; 16],
    feedback: super::action::rmw::SupervisorTfGoal_Feedback,
  ) -> super::action::rmw::SupervisorTfGoal_FeedbackMessage {
    let mut message = super::action::rmw::SupervisorTfGoal_FeedbackMessage::default();
    message.goal_id.uuid = *goal_id;
    message.feedback = feedback;
    message
  }

  fn split_feedback_message(
    feedback: super::action::rmw::SupervisorTfGoal_FeedbackMessage,
  ) -> (
    [u8; 16],
   super::action::rmw::SupervisorTfGoal_Feedback,
  ) {
    (feedback.goal_id.uuid, feedback.feedback)
  }

  fn create_result_request(
    goal_id: &[u8; 16],
  ) -> super::action::rmw::SupervisorTfGoal_GetResult_Request {
   super::action::rmw::SupervisorTfGoal_GetResult_Request {
      goal_id: unique_identifier_msgs::msg::rmw::UUID { uuid: *goal_id },
    }
  }

  fn get_result_request_uuid(
    request: &super::action::rmw::SupervisorTfGoal_GetResult_Request,
  ) -> &[u8; 16] {
    &request.goal_id.uuid
  }

  fn create_result_response(
    status: i8,
    result: super::action::rmw::SupervisorTfGoal_Result,
  ) -> super::action::rmw::SupervisorTfGoal_GetResult_Response {
   super::action::rmw::SupervisorTfGoal_GetResult_Response {
      status,
      result,
    }
  }

  fn split_result_response(
    response: super::action::rmw::SupervisorTfGoal_GetResult_Response
  ) -> (
    i8,
   super::action::rmw::SupervisorTfGoal_Result,
  ) {
    (response.status, response.result)
  }
}


