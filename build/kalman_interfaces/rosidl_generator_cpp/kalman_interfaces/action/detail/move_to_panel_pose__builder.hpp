// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from kalman_interfaces:action/MoveToPanelPose.idl
// generated code does not contain a copyright notice

#ifndef KALMAN_INTERFACES__ACTION__DETAIL__MOVE_TO_PANEL_POSE__BUILDER_HPP_
#define KALMAN_INTERFACES__ACTION__DETAIL__MOVE_TO_PANEL_POSE__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "kalman_interfaces/action/detail/move_to_panel_pose__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace kalman_interfaces
{

namespace action
{

namespace builder
{

class Init_MoveToPanelPose_Goal_target_pose
{
public:
  Init_MoveToPanelPose_Goal_target_pose()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  ::kalman_interfaces::action::MoveToPanelPose_Goal target_pose(::kalman_interfaces::action::MoveToPanelPose_Goal::_target_pose_type arg)
  {
    msg_.target_pose = std::move(arg);
    return std::move(msg_);
  }

private:
  ::kalman_interfaces::action::MoveToPanelPose_Goal msg_;
};

}  // namespace builder

}  // namespace action

template<typename MessageType>
auto build();

template<>
inline
auto build<::kalman_interfaces::action::MoveToPanelPose_Goal>()
{
  return kalman_interfaces::action::builder::Init_MoveToPanelPose_Goal_target_pose();
}

}  // namespace kalman_interfaces


namespace kalman_interfaces
{

namespace action
{

namespace builder
{

class Init_MoveToPanelPose_Result_result
{
public:
  Init_MoveToPanelPose_Result_result()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  ::kalman_interfaces::action::MoveToPanelPose_Result result(::kalman_interfaces::action::MoveToPanelPose_Result::_result_type arg)
  {
    msg_.result = std::move(arg);
    return std::move(msg_);
  }

private:
  ::kalman_interfaces::action::MoveToPanelPose_Result msg_;
};

}  // namespace builder

}  // namespace action

template<typename MessageType>
auto build();

template<>
inline
auto build<::kalman_interfaces::action::MoveToPanelPose_Result>()
{
  return kalman_interfaces::action::builder::Init_MoveToPanelPose_Result_result();
}

}  // namespace kalman_interfaces


namespace kalman_interfaces
{

namespace action
{

namespace builder
{

class Init_MoveToPanelPose_Feedback_progress
{
public:
  Init_MoveToPanelPose_Feedback_progress()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  ::kalman_interfaces::action::MoveToPanelPose_Feedback progress(::kalman_interfaces::action::MoveToPanelPose_Feedback::_progress_type arg)
  {
    msg_.progress = std::move(arg);
    return std::move(msg_);
  }

private:
  ::kalman_interfaces::action::MoveToPanelPose_Feedback msg_;
};

}  // namespace builder

}  // namespace action

template<typename MessageType>
auto build();

template<>
inline
auto build<::kalman_interfaces::action::MoveToPanelPose_Feedback>()
{
  return kalman_interfaces::action::builder::Init_MoveToPanelPose_Feedback_progress();
}

}  // namespace kalman_interfaces


namespace kalman_interfaces
{

namespace action
{

namespace builder
{

class Init_MoveToPanelPose_SendGoal_Request_goal
{
public:
  explicit Init_MoveToPanelPose_SendGoal_Request_goal(::kalman_interfaces::action::MoveToPanelPose_SendGoal_Request & msg)
  : msg_(msg)
  {}
  ::kalman_interfaces::action::MoveToPanelPose_SendGoal_Request goal(::kalman_interfaces::action::MoveToPanelPose_SendGoal_Request::_goal_type arg)
  {
    msg_.goal = std::move(arg);
    return std::move(msg_);
  }

private:
  ::kalman_interfaces::action::MoveToPanelPose_SendGoal_Request msg_;
};

class Init_MoveToPanelPose_SendGoal_Request_goal_id
{
public:
  Init_MoveToPanelPose_SendGoal_Request_goal_id()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_MoveToPanelPose_SendGoal_Request_goal goal_id(::kalman_interfaces::action::MoveToPanelPose_SendGoal_Request::_goal_id_type arg)
  {
    msg_.goal_id = std::move(arg);
    return Init_MoveToPanelPose_SendGoal_Request_goal(msg_);
  }

private:
  ::kalman_interfaces::action::MoveToPanelPose_SendGoal_Request msg_;
};

}  // namespace builder

}  // namespace action

template<typename MessageType>
auto build();

template<>
inline
auto build<::kalman_interfaces::action::MoveToPanelPose_SendGoal_Request>()
{
  return kalman_interfaces::action::builder::Init_MoveToPanelPose_SendGoal_Request_goal_id();
}

}  // namespace kalman_interfaces


namespace kalman_interfaces
{

namespace action
{

namespace builder
{

class Init_MoveToPanelPose_SendGoal_Response_stamp
{
public:
  explicit Init_MoveToPanelPose_SendGoal_Response_stamp(::kalman_interfaces::action::MoveToPanelPose_SendGoal_Response & msg)
  : msg_(msg)
  {}
  ::kalman_interfaces::action::MoveToPanelPose_SendGoal_Response stamp(::kalman_interfaces::action::MoveToPanelPose_SendGoal_Response::_stamp_type arg)
  {
    msg_.stamp = std::move(arg);
    return std::move(msg_);
  }

private:
  ::kalman_interfaces::action::MoveToPanelPose_SendGoal_Response msg_;
};

class Init_MoveToPanelPose_SendGoal_Response_accepted
{
public:
  Init_MoveToPanelPose_SendGoal_Response_accepted()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_MoveToPanelPose_SendGoal_Response_stamp accepted(::kalman_interfaces::action::MoveToPanelPose_SendGoal_Response::_accepted_type arg)
  {
    msg_.accepted = std::move(arg);
    return Init_MoveToPanelPose_SendGoal_Response_stamp(msg_);
  }

private:
  ::kalman_interfaces::action::MoveToPanelPose_SendGoal_Response msg_;
};

}  // namespace builder

}  // namespace action

template<typename MessageType>
auto build();

template<>
inline
auto build<::kalman_interfaces::action::MoveToPanelPose_SendGoal_Response>()
{
  return kalman_interfaces::action::builder::Init_MoveToPanelPose_SendGoal_Response_accepted();
}

}  // namespace kalman_interfaces


namespace kalman_interfaces
{

namespace action
{

namespace builder
{

class Init_MoveToPanelPose_GetResult_Request_goal_id
{
public:
  Init_MoveToPanelPose_GetResult_Request_goal_id()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  ::kalman_interfaces::action::MoveToPanelPose_GetResult_Request goal_id(::kalman_interfaces::action::MoveToPanelPose_GetResult_Request::_goal_id_type arg)
  {
    msg_.goal_id = std::move(arg);
    return std::move(msg_);
  }

private:
  ::kalman_interfaces::action::MoveToPanelPose_GetResult_Request msg_;
};

}  // namespace builder

}  // namespace action

template<typename MessageType>
auto build();

template<>
inline
auto build<::kalman_interfaces::action::MoveToPanelPose_GetResult_Request>()
{
  return kalman_interfaces::action::builder::Init_MoveToPanelPose_GetResult_Request_goal_id();
}

}  // namespace kalman_interfaces


namespace kalman_interfaces
{

namespace action
{

namespace builder
{

class Init_MoveToPanelPose_GetResult_Response_result
{
public:
  explicit Init_MoveToPanelPose_GetResult_Response_result(::kalman_interfaces::action::MoveToPanelPose_GetResult_Response & msg)
  : msg_(msg)
  {}
  ::kalman_interfaces::action::MoveToPanelPose_GetResult_Response result(::kalman_interfaces::action::MoveToPanelPose_GetResult_Response::_result_type arg)
  {
    msg_.result = std::move(arg);
    return std::move(msg_);
  }

private:
  ::kalman_interfaces::action::MoveToPanelPose_GetResult_Response msg_;
};

class Init_MoveToPanelPose_GetResult_Response_status
{
public:
  Init_MoveToPanelPose_GetResult_Response_status()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_MoveToPanelPose_GetResult_Response_result status(::kalman_interfaces::action::MoveToPanelPose_GetResult_Response::_status_type arg)
  {
    msg_.status = std::move(arg);
    return Init_MoveToPanelPose_GetResult_Response_result(msg_);
  }

private:
  ::kalman_interfaces::action::MoveToPanelPose_GetResult_Response msg_;
};

}  // namespace builder

}  // namespace action

template<typename MessageType>
auto build();

template<>
inline
auto build<::kalman_interfaces::action::MoveToPanelPose_GetResult_Response>()
{
  return kalman_interfaces::action::builder::Init_MoveToPanelPose_GetResult_Response_status();
}

}  // namespace kalman_interfaces


namespace kalman_interfaces
{

namespace action
{

namespace builder
{

class Init_MoveToPanelPose_FeedbackMessage_feedback
{
public:
  explicit Init_MoveToPanelPose_FeedbackMessage_feedback(::kalman_interfaces::action::MoveToPanelPose_FeedbackMessage & msg)
  : msg_(msg)
  {}
  ::kalman_interfaces::action::MoveToPanelPose_FeedbackMessage feedback(::kalman_interfaces::action::MoveToPanelPose_FeedbackMessage::_feedback_type arg)
  {
    msg_.feedback = std::move(arg);
    return std::move(msg_);
  }

private:
  ::kalman_interfaces::action::MoveToPanelPose_FeedbackMessage msg_;
};

class Init_MoveToPanelPose_FeedbackMessage_goal_id
{
public:
  Init_MoveToPanelPose_FeedbackMessage_goal_id()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_MoveToPanelPose_FeedbackMessage_feedback goal_id(::kalman_interfaces::action::MoveToPanelPose_FeedbackMessage::_goal_id_type arg)
  {
    msg_.goal_id = std::move(arg);
    return Init_MoveToPanelPose_FeedbackMessage_feedback(msg_);
  }

private:
  ::kalman_interfaces::action::MoveToPanelPose_FeedbackMessage msg_;
};

}  // namespace builder

}  // namespace action

template<typename MessageType>
auto build();

template<>
inline
auto build<::kalman_interfaces::action::MoveToPanelPose_FeedbackMessage>()
{
  return kalman_interfaces::action::builder::Init_MoveToPanelPose_FeedbackMessage_goal_id();
}

}  // namespace kalman_interfaces

#endif  // KALMAN_INTERFACES__ACTION__DETAIL__MOVE_TO_PANEL_POSE__BUILDER_HPP_
