#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};



// Corresponds to kalman_interfaces__msg__ArcRscpRequest

// This struct is not documented.
#[allow(missing_docs)]

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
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
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::ArcRscpRequest::default())
  }
}

impl rosidl_runtime_rs::Message for ArcRscpRequest {
  type RmwMsg = super::msg::rmw::ArcRscpRequest;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        type_: msg.type_,
        arm: msg.arm,
        stage: msg.stage,
        latitude: msg.latitude,
        longitude: msg.longitude,
        radius: msg.radius,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      type_: msg.type_,
      arm: msg.arm,
      stage: msg.stage,
      latitude: msg.latitude,
      longitude: msg.longitude,
      radius: msg.radius,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      type_: msg.type_,
      arm: msg.arm,
      stage: msg.stage,
      latitude: msg.latitude,
      longitude: msg.longitude,
      radius: msg.radius,
    }
  }
}


// Corresponds to kalman_interfaces__msg__ArcRscpResponse

// This struct is not documented.
#[allow(missing_docs)]

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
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
    pub message: std::string::String,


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
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::ArcRscpResponse::default())
  }
}

impl rosidl_runtime_rs::Message for ArcRscpResponse {
  type RmwMsg = super::msg::rmw::ArcRscpResponse;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        type_: msg.type_,
        latitude: msg.latitude,
        longitude: msg.longitude,
        altitude: msg.altitude,
        distance: msg.distance,
        message: msg.message.as_str().into(),
        rover_state: msg.rover_state,
        heading: msg.heading,
        voltage: msg.voltage,
        current: msg.current,
        state_of_charge: msg.state_of_charge,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      type_: msg.type_,
      latitude: msg.latitude,
      longitude: msg.longitude,
      altitude: msg.altitude,
      distance: msg.distance,
        message: msg.message.as_str().into(),
      rover_state: msg.rover_state,
      heading: msg.heading,
      voltage: msg.voltage,
      current: msg.current,
      state_of_charge: msg.state_of_charge,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      type_: msg.type_,
      latitude: msg.latitude,
      longitude: msg.longitude,
      altitude: msg.altitude,
      distance: msg.distance,
      message: msg.message.to_string(),
      rover_state: msg.rover_state,
      heading: msg.heading,
      voltage: msg.voltage,
      current: msg.current,
      state_of_charge: msg.state_of_charge,
    }
  }
}


// Corresponds to kalman_interfaces__msg__ArmAxesLocks

// This struct is not documented.
#[allow(missing_docs)]

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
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
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::ArmAxesLocks::default())
  }
}

impl rosidl_runtime_rs::Message for ArmAxesLocks {
  type RmwMsg = super::msg::rmw::ArmAxesLocks;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        x: msg.x,
        y: msg.y,
        z: msg.z,
        roll: msg.roll,
        pitch: msg.pitch,
        yaw: msg.yaw,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      x: msg.x,
      y: msg.y,
      z: msg.z,
      roll: msg.roll,
      pitch: msg.pitch,
      yaw: msg.yaw,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      x: msg.x,
      y: msg.y,
      z: msg.z,
      roll: msg.roll,
      pitch: msg.pitch,
      yaw: msg.yaw,
    }
  }
}


// Corresponds to kalman_interfaces__msg__Camera2Dof

// This struct is not documented.
#[allow(missing_docs)]

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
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
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::Camera2Dof::default())
  }
}

impl rosidl_runtime_rs::Message for Camera2Dof {
  type RmwMsg = super::msg::rmw::Camera2Dof;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        camera_id: msg.camera_id,
        yaw: msg.yaw,
        pitch: msg.pitch,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      camera_id: msg.camera_id,
      yaw: msg.yaw,
      pitch: msg.pitch,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      camera_id: msg.camera_id,
      yaw: msg.yaw,
      pitch: msg.pitch,
    }
  }
}


// Corresponds to kalman_interfaces__msg__ArmCompressed
/// bit mask of joints which are sent in this command. LSB bit is joint 1, etc. If 1 then joint is sent, if 0 then joint is not sent

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct ArmCompressed {

    // This member is not documented.
    #[allow(missing_docs)]
    pub joints_mask: u8,

    /// joint speed from 0 to 200 (corresponding to -1 to 1 of gamepad axis)
    pub joints_data: Vec<u8>,

}



impl Default for ArmCompressed {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::ArmCompressed::default())
  }
}

impl rosidl_runtime_rs::Message for ArmCompressed {
  type RmwMsg = super::msg::rmw::ArmCompressed;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        joints_mask: msg.joints_mask,
        joints_data: msg.joints_data.as_slice().into(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      joints_mask: msg.joints_mask,
        joints_data: msg.joints_data.as_slice().into(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      joints_mask: msg.joints_mask,
      joints_data: msg.joints_data.into(),
    }
  }
}


// Corresponds to kalman_interfaces__msg__ArmFkCommand

// This struct is not documented.
#[allow(missing_docs)]

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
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
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::ArmFkCommand::default())
  }
}

impl rosidl_runtime_rs::Message for ArmFkCommand {
  type RmwMsg = super::msg::rmw::ArmFkCommand;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        gripper: msg.gripper,
        joint_1: msg.joint_1,
        joint_2: msg.joint_2,
        joint_3: msg.joint_3,
        joint_4: msg.joint_4,
        joint_5: msg.joint_5,
        joint_6: msg.joint_6,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      gripper: msg.gripper,
      joint_1: msg.joint_1,
      joint_2: msg.joint_2,
      joint_3: msg.joint_3,
      joint_4: msg.joint_4,
      joint_5: msg.joint_5,
      joint_6: msg.joint_6,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      gripper: msg.gripper,
      joint_1: msg.joint_1,
      joint_2: msg.joint_2,
      joint_3: msg.joint_3,
      joint_4: msg.joint_4,
      joint_5: msg.joint_5,
      joint_6: msg.joint_6,
    }
  }
}


// Corresponds to kalman_interfaces__msg__ArmGoalStatus

// This struct is not documented.
#[allow(missing_docs)]

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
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
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::ArmGoalStatus::default())
  }
}

impl rosidl_runtime_rs::Message for ArmGoalStatus {
  type RmwMsg = super::msg::rmw::ArmGoalStatus;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        status: msg.status,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      status: msg.status,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      status: msg.status,
    }
  }
}


// Corresponds to kalman_interfaces__msg__ArmValues
/// any kind of values for the arm
/// like angle or angular velocity

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct ArmValues {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::Header,

    /// rad or rad/s
    pub joints: [f32; 6],

    /// rad or rad/s
    pub jaw: f32,

}



impl Default for ArmValues {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::ArmValues::default())
  }
}

impl rosidl_runtime_rs::Message for ArmValues {
  type RmwMsg = super::msg::rmw::ArmValues;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Owned(msg.header)).into_owned(),
        joints: msg.joints,
        jaw: msg.jaw,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Borrowed(&msg.header)).into_owned(),
        joints: msg.joints,
      jaw: msg.jaw,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      header: std_msgs::msg::Header::from_rmw_message(msg.header),
      joints: msg.joints,
      jaw: msg.jaw,
    }
  }
}


// Corresponds to kalman_interfaces__msg__ArmPoseSelect

// This struct is not documented.
#[allow(missing_docs)]

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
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
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::ArmPoseSelect::default())
  }
}

impl rosidl_runtime_rs::Message for ArmPoseSelect {
  type RmwMsg = super::msg::rmw::ArmPoseSelect;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        pose_id: msg.pose_id,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      pose_id: msg.pose_id,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      pose_id: msg.pose_id,
    }
  }
}


// Corresponds to kalman_interfaces__msg__ArmState

// This struct is not documented.
#[allow(missing_docs)]

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct ArmState {

    // This member is not documented.
    #[allow(missing_docs)]
    pub servo_status: std::string::String,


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
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::ArmState::default())
  }
}

impl rosidl_runtime_rs::Message for ArmState {
  type RmwMsg = super::msg::rmw::ArmState;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        servo_status: msg.servo_status.as_str().into(),
        joint_1: msg.joint_1,
        joint_2: msg.joint_2,
        joint_3: msg.joint_3,
        joint_4: msg.joint_4,
        joint_5: msg.joint_5,
        joint_6: msg.joint_6,
        gripper_moving_joint: msg.gripper_moving_joint,
        collision_velocity_factor: msg.collision_velocity_factor,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        servo_status: msg.servo_status.as_str().into(),
      joint_1: msg.joint_1,
      joint_2: msg.joint_2,
      joint_3: msg.joint_3,
      joint_4: msg.joint_4,
      joint_5: msg.joint_5,
      joint_6: msg.joint_6,
      gripper_moving_joint: msg.gripper_moving_joint,
      collision_velocity_factor: msg.collision_velocity_factor,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      servo_status: msg.servo_status.to_string(),
      joint_1: msg.joint_1,
      joint_2: msg.joint_2,
      joint_3: msg.joint_3,
      joint_4: msg.joint_4,
      joint_5: msg.joint_5,
      joint_6: msg.joint_6,
      gripper_moving_joint: msg.gripper_moving_joint,
      collision_velocity_factor: msg.collision_velocity_factor,
    }
  }
}


// Corresponds to kalman_interfaces__msg__ArmTrajectorySelect

// This struct is not documented.
#[allow(missing_docs)]

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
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
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::ArmTrajectorySelect::default())
  }
}

impl rosidl_runtime_rs::Message for ArmTrajectorySelect {
  type RmwMsg = super::msg::rmw::ArmTrajectorySelect;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        trajectory_id: msg.trajectory_id,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      trajectory_id: msg.trajectory_id,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      trajectory_id: msg.trajectory_id,
    }
  }
}


// Corresponds to kalman_interfaces__msg__Drill
/// float32 arm # [-1, 1]; positive = down
/// ^ From an old ERC 2025 drill prototype.

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct Drill {
    /// [-1, 1]; positive = down
    pub rack: f32,

    /// [-1, 1]; positive = CCW rotation
    pub drill: f32,

}



impl Default for Drill {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::Drill::default())
  }
}

impl rosidl_runtime_rs::Message for Drill {
  type RmwMsg = super::msg::rmw::Drill;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        rack: msg.rack,
        drill: msg.drill,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      rack: msg.rack,
      drill: msg.drill,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      rack: msg.rack,
      drill: msg.drill,
    }
  }
}


// Corresponds to kalman_interfaces__msg__DrillTelemetry

// This struct is not documented.
#[allow(missing_docs)]

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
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
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::DrillTelemetry::default())
  }
}

impl rosidl_runtime_rs::Message for DrillTelemetry {
  type RmwMsg = super::msg::rmw::DrillTelemetry;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        depth_mm: msg.depth_mm,
        rack_current: msg.rack_current,
        drill_current: msg.drill_current,
        flags: msg.flags,
        upper_limit_pressed: msg.upper_limit_pressed,
        lower_limit_pressed: msg.lower_limit_pressed,
        autonomy_active: msg.autonomy_active,
        based: msg.based,
        autonomy_state: msg.autonomy_state,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      depth_mm: msg.depth_mm,
      rack_current: msg.rack_current,
      drill_current: msg.drill_current,
      flags: msg.flags,
      upper_limit_pressed: msg.upper_limit_pressed,
      lower_limit_pressed: msg.lower_limit_pressed,
      autonomy_active: msg.autonomy_active,
      based: msg.based,
      autonomy_state: msg.autonomy_state,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      depth_mm: msg.depth_mm,
      rack_current: msg.rack_current,
      drill_current: msg.drill_current,
      flags: msg.flags,
      upper_limit_pressed: msg.upper_limit_pressed,
      lower_limit_pressed: msg.lower_limit_pressed,
      autonomy_active: msg.autonomy_active,
      based: msg.based,
      autonomy_state: msg.autonomy_state,
    }
  }
}


// Corresponds to kalman_interfaces__msg__Drive

// This struct is not documented.
#[allow(missing_docs)]

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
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
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::Drive::default())
  }
}

impl rosidl_runtime_rs::Message for Drive {
  type RmwMsg = super::msg::rmw::Drive;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        speed: msg.speed,
        inv_radius: msg.inv_radius,
        sin_angle: msg.sin_angle,
        rotation: msg.rotation,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      speed: msg.speed,
      inv_radius: msg.inv_radius,
      sin_angle: msg.sin_angle,
      rotation: msg.rotation,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      speed: msg.speed,
      inv_radius: msg.inv_radius,
      sin_angle: msg.sin_angle,
      rotation: msg.rotation,
    }
  }
}


// Corresponds to kalman_interfaces__msg__GeoPath

// This struct is not documented.
#[allow(missing_docs)]

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct GeoPath {
    /// lat,long vertices along a path
    pub points: Vec<geographic_msgs::msg::GeoPoint>,

}



impl Default for GeoPath {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::GeoPath::default())
  }
}

impl rosidl_runtime_rs::Message for GeoPath {
  type RmwMsg = super::msg::rmw::GeoPath;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        points: msg.points
          .into_iter()
          .map(|elem| geographic_msgs::msg::GeoPoint::into_rmw_message(std::borrow::Cow::Owned(elem)).into_owned())
          .collect(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        points: msg.points
          .iter()
          .map(|elem| geographic_msgs::msg::GeoPoint::into_rmw_message(std::borrow::Cow::Borrowed(elem)).into_owned())
          .collect(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      points: msg.points
          .into_iter()
          .map(geographic_msgs::msg::GeoPoint::from_rmw_message)
          .collect(),
    }
  }
}


// Corresponds to kalman_interfaces__msg__PixelPoint

// This struct is not documented.
#[allow(missing_docs)]

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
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
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::PixelPoint::default())
  }
}

impl rosidl_runtime_rs::Message for PixelPoint {
  type RmwMsg = super::msg::rmw::PixelPoint;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        x: msg.x,
        y: msg.y,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      x: msg.x,
      y: msg.y,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      x: msg.x,
      y: msg.y,
    }
  }
}


// Corresponds to kalman_interfaces__msg__InstanceContour

// This struct is not documented.
#[allow(missing_docs)]

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct InstanceContour {

    // This member is not documented.
    #[allow(missing_docs)]
    pub id: std::string::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub class_id: std::string::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub score: f32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub points: Vec<super::msg::PixelPoint>,

}



impl Default for InstanceContour {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::InstanceContour::default())
  }
}

impl rosidl_runtime_rs::Message for InstanceContour {
  type RmwMsg = super::msg::rmw::InstanceContour;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        id: msg.id.as_str().into(),
        class_id: msg.class_id.as_str().into(),
        score: msg.score,
        points: msg.points
          .into_iter()
          .map(|elem| super::msg::PixelPoint::into_rmw_message(std::borrow::Cow::Owned(elem)).into_owned())
          .collect(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        id: msg.id.as_str().into(),
        class_id: msg.class_id.as_str().into(),
      score: msg.score,
        points: msg.points
          .iter()
          .map(|elem| super::msg::PixelPoint::into_rmw_message(std::borrow::Cow::Borrowed(elem)).into_owned())
          .collect(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      id: msg.id.to_string(),
      class_id: msg.class_id.to_string(),
      score: msg.score,
      points: msg.points
          .into_iter()
          .map(super::msg::PixelPoint::from_rmw_message)
          .collect(),
    }
  }
}


// Corresponds to kalman_interfaces__msg__InstanceContourArray

// This struct is not documented.
#[allow(missing_docs)]

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct InstanceContourArray {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::Header,


    // This member is not documented.
    #[allow(missing_docs)]
    pub image_width: u32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub image_height: u32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub instances: Vec<super::msg::InstanceContour>,

}



impl Default for InstanceContourArray {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::InstanceContourArray::default())
  }
}

impl rosidl_runtime_rs::Message for InstanceContourArray {
  type RmwMsg = super::msg::rmw::InstanceContourArray;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Owned(msg.header)).into_owned(),
        image_width: msg.image_width,
        image_height: msg.image_height,
        instances: msg.instances
          .into_iter()
          .map(|elem| super::msg::InstanceContour::into_rmw_message(std::borrow::Cow::Owned(elem)).into_owned())
          .collect(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Borrowed(&msg.header)).into_owned(),
      image_width: msg.image_width,
      image_height: msg.image_height,
        instances: msg.instances
          .iter()
          .map(|elem| super::msg::InstanceContour::into_rmw_message(std::borrow::Cow::Borrowed(elem)).into_owned())
          .collect(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      header: std_msgs::msg::Header::from_rmw_message(msg.header),
      image_width: msg.image_width,
      image_height: msg.image_height,
      instances: msg.instances
          .into_iter()
          .map(super::msg::InstanceContour::from_rmw_message)
          .collect(),
    }
  }
}


// Corresponds to kalman_interfaces__msg__MasterMessage

// This struct is not documented.
#[allow(missing_docs)]

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct MasterMessage {
    /// command number
    pub cmd: u8,

    /// command data
    pub data: Vec<u8>,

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
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::MasterMessage::default())
  }
}

impl rosidl_runtime_rs::Message for MasterMessage {
  type RmwMsg = super::msg::rmw::MasterMessage;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        cmd: msg.cmd,
        data: msg.data.as_slice().into(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      cmd: msg.cmd,
        data: msg.data.as_slice().into(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      cmd: msg.cmd,
      data: msg.data.into(),
    }
  }
}


// Corresponds to kalman_interfaces__msg__SupervisorMappingGoal

// This struct is not documented.
#[allow(missing_docs)]

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SupervisorMappingGoal {

    // This member is not documented.
    #[allow(missing_docs)]
    pub type_: u8,


    // This member is not documented.
    #[allow(missing_docs)]
    pub location: geometry_msgs::msg::Point,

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
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::SupervisorMappingGoal::default())
  }
}

impl rosidl_runtime_rs::Message for SupervisorMappingGoal {
  type RmwMsg = super::msg::rmw::SupervisorMappingGoal;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        type_: msg.type_,
        location: geometry_msgs::msg::Point::into_rmw_message(std::borrow::Cow::Owned(msg.location)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      type_: msg.type_,
        location: geometry_msgs::msg::Point::into_rmw_message(std::borrow::Cow::Borrowed(&msg.location)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      type_: msg.type_,
      location: geometry_msgs::msg::Point::from_rmw_message(msg.location),
    }
  }
}


// Corresponds to kalman_interfaces__msg__WheelState
/// linear velocity in m/s

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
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
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::WheelState::default())
  }
}

impl rosidl_runtime_rs::Message for WheelState {
  type RmwMsg = super::msg::rmw::WheelState;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        velocity: msg.velocity,
        angle: msg.angle,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      velocity: msg.velocity,
      angle: msg.angle,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      velocity: msg.velocity,
      angle: msg.angle,
    }
  }
}


// Corresponds to kalman_interfaces__msg__WheelStates

// This struct is not documented.
#[allow(missing_docs)]

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct WheelStates {

    // This member is not documented.
    #[allow(missing_docs)]
    pub front_left: super::msg::WheelState,


    // This member is not documented.
    #[allow(missing_docs)]
    pub front_right: super::msg::WheelState,


    // This member is not documented.
    #[allow(missing_docs)]
    pub back_left: super::msg::WheelState,


    // This member is not documented.
    #[allow(missing_docs)]
    pub back_right: super::msg::WheelState,

}



impl Default for WheelStates {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::WheelStates::default())
  }
}

impl rosidl_runtime_rs::Message for WheelStates {
  type RmwMsg = super::msg::rmw::WheelStates;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        front_left: super::msg::WheelState::into_rmw_message(std::borrow::Cow::Owned(msg.front_left)).into_owned(),
        front_right: super::msg::WheelState::into_rmw_message(std::borrow::Cow::Owned(msg.front_right)).into_owned(),
        back_left: super::msg::WheelState::into_rmw_message(std::borrow::Cow::Owned(msg.back_left)).into_owned(),
        back_right: super::msg::WheelState::into_rmw_message(std::borrow::Cow::Owned(msg.back_right)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        front_left: super::msg::WheelState::into_rmw_message(std::borrow::Cow::Borrowed(&msg.front_left)).into_owned(),
        front_right: super::msg::WheelState::into_rmw_message(std::borrow::Cow::Borrowed(&msg.front_right)).into_owned(),
        back_left: super::msg::WheelState::into_rmw_message(std::borrow::Cow::Borrowed(&msg.back_left)).into_owned(),
        back_right: super::msg::WheelState::into_rmw_message(std::borrow::Cow::Borrowed(&msg.back_right)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      front_left: super::msg::WheelState::from_rmw_message(msg.front_left),
      front_right: super::msg::WheelState::from_rmw_message(msg.front_right),
      back_left: super::msg::WheelState::from_rmw_message(msg.back_left),
      back_right: super::msg::WheelState::from_rmw_message(msg.back_right),
    }
  }
}


// Corresponds to kalman_interfaces__msg__WheelTemperature
/// wheel motor temperature in Kelvin

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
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
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::WheelTemperature::default())
  }
}

impl rosidl_runtime_rs::Message for WheelTemperature {
  type RmwMsg = super::msg::rmw::WheelTemperature;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        motor: msg.motor,
        swivel: msg.swivel,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      motor: msg.motor,
      swivel: msg.swivel,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      motor: msg.motor,
      swivel: msg.swivel,
    }
  }
}


// Corresponds to kalman_interfaces__msg__WheelTemperatures

// This struct is not documented.
#[allow(missing_docs)]

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct WheelTemperatures {

    // This member is not documented.
    #[allow(missing_docs)]
    pub front_left: super::msg::WheelTemperature,


    // This member is not documented.
    #[allow(missing_docs)]
    pub front_right: super::msg::WheelTemperature,


    // This member is not documented.
    #[allow(missing_docs)]
    pub back_left: super::msg::WheelTemperature,


    // This member is not documented.
    #[allow(missing_docs)]
    pub back_right: super::msg::WheelTemperature,

}



impl Default for WheelTemperatures {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::WheelTemperatures::default())
  }
}

impl rosidl_runtime_rs::Message for WheelTemperatures {
  type RmwMsg = super::msg::rmw::WheelTemperatures;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        front_left: super::msg::WheelTemperature::into_rmw_message(std::borrow::Cow::Owned(msg.front_left)).into_owned(),
        front_right: super::msg::WheelTemperature::into_rmw_message(std::borrow::Cow::Owned(msg.front_right)).into_owned(),
        back_left: super::msg::WheelTemperature::into_rmw_message(std::borrow::Cow::Owned(msg.back_left)).into_owned(),
        back_right: super::msg::WheelTemperature::into_rmw_message(std::borrow::Cow::Owned(msg.back_right)).into_owned(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        front_left: super::msg::WheelTemperature::into_rmw_message(std::borrow::Cow::Borrowed(&msg.front_left)).into_owned(),
        front_right: super::msg::WheelTemperature::into_rmw_message(std::borrow::Cow::Borrowed(&msg.front_right)).into_owned(),
        back_left: super::msg::WheelTemperature::into_rmw_message(std::borrow::Cow::Borrowed(&msg.back_left)).into_owned(),
        back_right: super::msg::WheelTemperature::into_rmw_message(std::borrow::Cow::Borrowed(&msg.back_right)).into_owned(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      front_left: super::msg::WheelTemperature::from_rmw_message(msg.front_left),
      front_right: super::msg::WheelTemperature::from_rmw_message(msg.front_right),
      back_left: super::msg::WheelTemperature::from_rmw_message(msg.back_left),
      back_right: super::msg::WheelTemperature::from_rmw_message(msg.back_right),
    }
  }
}


