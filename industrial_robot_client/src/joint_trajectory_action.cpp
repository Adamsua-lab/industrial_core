#include "trajectory_command.h"
#include <set>
#include <cmath>
#include <stdexcept>
/*
 * Software License Agreement (BSD License)
 *
 * Copyright (c) 2011, Southwest Research Institute
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 *       * Redistributions of source code must retain the above copyright
 *       notice, this list of conditions and the following disclaimer.
 *       * Redistributions in binary form must reproduce the above copyright
 *       notice, this list of conditions and the following disclaimer in the
 *       documentation and/or other materials provided with the distribution.
 *       * Neither the name of the Southwest Research Institute, nor the names
 *       of its contributors may be used to endorse or promote products derived
 *       from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

#include <industrial_robot_client/joint_trajectory_action.h>
#include <industrial_robot_client/utils.h>
#include <industrial_utils/param_utils.h>
#include <industrial_utils/utils.h>
#include <rclcpp/rclcpp.hpp>

namespace industrial_robot_client
{
namespace joint_trajectory_action
{

using namespace std::chrono_literals;
using Result = control_msgs::action::FollowJointTrajectory::Result;
using TriState = industrial_msgs::msg::TriState;

JointTrajectoryAction::JointTrajectoryAction()
{
  node_ = rclcpp::Node::make_shared("joint_trajectory_action");

  goal_threshold_ = node_->declare_parameter("constraints/goal_threshold", 0.01);
  execution_timeout_ = node_->declare_parameter("execution_timeout", 0.0);
  if (!std::isfinite(execution_timeout_) || execution_timeout_ < 0 || !std::isfinite(goal_threshold_))
  {
    throw std::invalid_argument("Invalid execution timeout or goal threshold");
  }
  industrial_utils::param::getJointVelocityLimits(node_, "robot_description", velocity_limits_);

  if (!industrial_utils::param::getJointNames(node_, "controller_joint_names", "robot_description", joint_names_))
    throw std::runtime_error("Failed to initialize controller_joint_names or robot_description");

  // The controller joint names parameter includes empty joint names for those joints not supported
  // by the controller.  These are removed since the trajectory action should ignore these.
  joint_names_.erase(std::remove(joint_names_.begin(), joint_names_.end(), std::string()), joint_names_.end());
  if (joint_names_.empty() || std::set<std::string>(joint_names_.begin(),joint_names_.end()).size()!=joint_names_.size())
    throw std::runtime_error("Invalid controller joint list");
  RCLCPP_INFO(node_->get_logger(), "Filtered joint names to %zu joints", joint_names_.size());

  pub_trajectory_command_ = node_->create_publisher<trajectory_msgs::msg::JointTrajectory>(command::requests, 10);
  events_ = node_->create_subscription<std_msgs::msg::String>(
    command::events, 32, std::bind(&JointTrajectoryAction::transferEvent, this, std::placeholders::_1));
  sub_trajectory_state_ = node_->create_subscription<control_msgs::action::FollowJointTrajectory::Feedback>(
    "feedback_states", 1,
    std::bind(&JointTrajectoryAction::controllerStateCB, this, std::placeholders::_1));
  sub_robot_status_ = node_->create_subscription<industrial_msgs::msg::RobotStatus>(
    "robot_status", 1,
    std::bind(&JointTrajectoryAction::robotStatusCB, this, std::placeholders::_1));

  action_server_ = rclcpp_action::create_server<control_msgs::action::FollowJointTrajectory>(
    node_,
    "joint_trajectory_action",
    std::bind(&JointTrajectoryAction::goalCB, this, std::placeholders::_1, std::placeholders::_2),
    std::bind(&JointTrajectoryAction::cancelCB, this, std::placeholders::_1),
    std::bind(&JointTrajectoryAction::acceptedCB, this, std::placeholders::_1));

  watchdog_timer_ = node_->create_wall_timer(
    25ms,
    std::bind(&JointTrajectoryAction::watchdog, this));
}

JointTrajectoryAction::~JointTrajectoryAction()
{
  // Goal handles hold weak server callbacks. Do not publish into a closed context.
  action_server_.reset();
}

std::string JointTrajectoryAction::fault() const
{
  const auto now = Clock::now();
  if (last_robot_status_)
  {
    if (last_robot_status_->e_stopped.val == TriState::TRUE)
    {
      return "Emergency stop active";
    }
    if (last_robot_status_->in_error.val == TriState::TRUE)
    {
      return "Controller in error";
    }
    if (now - status_received_ > 2s)
    {
      return "Stale robot status";
    }
  }
  if (!last_trajectory_state_ || now - feedback_received_ > 1s)
  {
    return "Missing valid feedback";
  }
  if (inhibited_ || pub_trajectory_command_->get_subscription_count() != 1 || events_->get_publisher_count() != 1)
  {
    return "Motion interface unavailable, ambiguous or inhibited";
  }
  return {};
}

rclcpp_action::GoalResponse JointTrajectoryAction::goalCB(
  const rclcpp_action::GoalUUID &, std::shared_ptr<const Action::Goal> goal)
{
  const auto problem = fault();
  if (stopping() || !problem.empty() || !command::valid(goal->trajectory, joint_names_, velocity_limits_))
  {
    RCLCPP_WARN(node_->get_logger(), "Rejecting goal: %s", stopping() ? "STOP pending" :
                (problem.empty() ? "invalid trajectory" : problem.c_str()));
    return rclcpp_action::GoalResponse::REJECT;
  }
  // Adding some informational log messages to indicate unsupported goal constraints
  if (rclcpp::Duration(goal->goal_time_tolerance).seconds() > 0.0)
  {
    RCLCPP_WARN(node_->get_logger(), "Ignoring goal time tolerance in action goal, may be supported in the future");
  }
  if (!goal->goal_tolerance.empty())
  {
    RCLCPP_WARN(node_->get_logger(),
        "Ignoring goal tolerance in action, using parameter tolerance of %f instead", goal_threshold_);
  }
  if (!goal->path_tolerance.empty())
  {
    RCLCPP_WARN(node_->get_logger(), "Ignoring goal path tolerance, option not supported by ROS-Industrial drivers");
  }

  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse JointTrajectoryAction::cancelCB(Handle gh)
{
  if (gh == pending_)
  {
    // CANCELING becomes visible only after this callback returns.
    return rclcpp_action::CancelResponse::ACCEPT;
  }
  if (gh != active_goal_ || stopping())
  {
    return rclcpp_action::CancelResponse::REJECT;
  }
  stop(Result::SUCCESSFUL, "Client canceled");
  return rclcpp_action::CancelResponse::ACCEPT;
}

void JointTrajectoryAction::acceptedCB(Handle gh)
{
  if (active_goal_)
  {
    pending_ = gh;
    stop(Result::PATH_TOLERANCE_VIOLATED, "Preempted by another goal");
    return;
  }
  start(gh);
}

void JointTrajectoryAction::start(Handle goal)
{
  active_goal_ = goal;
  id_ = rclcpp_action::to_string(goal->get_goal_id());
  auto traj = goal->get_goal()->trajectory;
  traj.header.frame_id = id_;
  initial_state_ = last_trajectory_state_;
  requires_motion_ = std::any_of(traj.points.begin(), traj.points.end(), [&](const auto &point) {
    return !utils::isWithinRange(initial_state_->joint_names, initial_state_->actual.positions,
                                 traj.joint_names, point.positions, goal_threshold_);
  });
  has_moved_once_ = false;
  phase_ = Phase::AwaitingAcceptance;
  started_ = progress_ = Clock::now();
  pub_trajectory_command_->publish(traj);
}

void JointTrajectoryAction::stop(int code, const std::string &reason)
{
  if (!active_goal_ || stopping())
  {
    return;
  }
  phase_ = Phase::Stopping;
  stop_requested_ = Clock::now();
  error_code_ = code;
  reason_ = reason;
  trajectory_msgs::msg::JointTrajectory request;
  request.header.frame_id = command::stop + id_;
  pub_trajectory_command_->publish(request);
}

void JointTrajectoryAction::finish(int code, const std::string &reason, bool confirmed)
{
  inhibited_ = !confirmed;
  if (confirmed)
  {
    trajectory_msgs::msg::JointTrajectory release;
    release.header.frame_id = command::release + id_;
    pub_trajectory_command_->publish(release);
  }

  auto result = std::make_shared<Result>();
  result->error_code = code;
  result->error_string = reason;
  if (active_goal_->is_canceling())
  {
    active_goal_->canceled(result);
  }
  else if (code == Result::SUCCESSFUL)
  {
    active_goal_->succeed(result);
  }
  else
  {
    active_goal_->abort(result);
  }
  active_goal_.reset();
  phase_ = Phase::AwaitingAcceptance;
  if (pending_)
  {
    auto next = std::move(pending_);
    if (next->is_canceling())
    {
      next->canceled(std::make_shared<Result>());
    }
    else if (const auto problem = fault(); !problem.empty())
    {
      auto failure = std::make_shared<Result>();
      failure->error_code = Result::PATH_TOLERANCE_VIOLATED;
      failure->error_string = "Replacement blocked: " + problem;
      next->abort(failure);
    }
    else
    {
      start(next);
    }
  }
}

void JointTrajectoryAction::transferEvent(std_msgs::msg::String::SharedPtr event)
{
  if (!active_goal_)
  {
    return;
  }
  const auto &data = event->data;
  if (stopping())
  {
    if (phase_ == Phase::Stopping && data == command::stopped + id_)
    {
      phase_ = Phase::AwaitingRest;
    }
    else if (data == command::stop_failed + id_)
    {
      finish(Result::PATH_TOLERANCE_VIOLATED, reason_ + ": STOP failed or unconfirmed", false);
    }
    return;
  }
  if (phase_ == Phase::Confirming && data == command::confirmed + id_)
  {
    watchdog();
    if (phase_ == Phase::Confirming)
    {
      if (atTarget())
      {
        finish(Result::SUCCESSFUL, "");
      }
      else
      {
        phase_ = Phase::Executing;
      }
    }
  }
  else if (data == command::failed + id_)
  {
    stop(Result::PATH_TOLERANCE_VIOLATED, "Trajectory transfer failed or interrupted");
  }
  else if (phase_ == Phase::AwaitingAcceptance && data == command::rejected + id_)
  {
    finish(Result::INVALID_GOAL, "Motion interface rejected trajectory");
  }
  else if (phase_ == Phase::AwaitingAcceptance && data == command::accepted + id_)
  {
    phase_ = Phase::Sending;
    progress_ = Clock::now();
  }
  else if (phase_ == Phase::Sending && data == command::progress + id_)
  {
    progress_ = Clock::now();
  }
  else if (phase_ == Phase::Sending && data == command::sent + id_)
  {
    phase_ = Phase::Executing;
    progress_ = Clock::now();
  }
}

void JointTrajectoryAction::watchdog()
{
  if (!active_goal_)
  {
    if (!announced_ready_ && fault().empty())
    {
      RCLCPP_INFO(node_->get_logger(), "Initial feedback and motion channel ready");
      announced_ready_ = true;
    }
    return;
  }
  const auto now = Clock::now();
  if (stopping())
  {
    if (now - stop_requested_ >= 4s)
    {
      finish(Result::PATH_TOLERANCE_VIOLATED, reason_ +
             (phase_ == Phase::Stopping ? ": STOP response timeout" : ": STOP acknowledged, rest unconfirmed"), false);
    }
    return;
  }
  const auto problem = fault();
  if (!problem.empty())
  {
    stop(Result::PATH_TOLERANCE_VIOLATED, problem);
  }
  else if (execution_timeout_ > 0 && now - started_ >= std::chrono::duration<double>(execution_timeout_))
  {
    stop(Result::GOAL_TOLERANCE_VIOLATED, "Execution timeout");
  }
  else if (phase_ != Phase::Executing && now - progress_ > 3s)
  {
    stop(Result::PATH_TOLERANCE_VIOLATED, "Motion transfer timeout");
  }
}

void JointTrajectoryAction::robotStatusCB(industrial_msgs::msg::RobotStatus::SharedPtr msg)
{
  status_received_ = Clock::now();
  last_robot_status_ = msg;
  if (phase_ == Phase::AwaitingRest && msg->in_motion.val == TriState::FALSE)
  {
    finish(error_code_, reason_);
    return;
  }
  if (active_goal_ && !stopping())
  {
    watchdog();
  }
}

void JointTrajectoryAction::controllerStateCB(Action::Feedback::SharedPtr msg)
{
  const auto &positions = msg->actual.positions;
  if (!industrial_utils::isSimilar(joint_names_, msg->joint_names) || positions.size() != joint_names_.size() ||
      !std::all_of(positions.begin(), positions.end(), [](double v) { return std::isfinite(v); }))
  {
    return;
  }
  last_trajectory_state_ = msg;
  feedback_received_ = Clock::now();
  watchdog();
  if (!active_goal_ || stopping())
  {
    return;
  }
  active_goal_->publish_feedback(msg);
  if (phase_ == Phase::AwaitingAcceptance)
  {
    return;
  }
  if (requires_motion_ && !has_moved_once_ &&
      !utils::isWithinRange(initial_state_->joint_names, initial_state_->actual.positions,
                            msg->joint_names, positions, goal_threshold_))
  {
    has_moved_once_ = true;
  }
  const auto &traj = active_goal_->get_goal()->trajectory;
  const auto &target = traj.points.back();
  if (phase_ != Phase::Executing || (requires_motion_ && !has_moved_once_) ||
      feedback_received_ - started_ < std::chrono::nanoseconds(rclcpp::Duration(target.time_from_start).nanoseconds()))
  {
    return;
  }
  if (last_robot_status_ && status_received_ < progress_)
  {
    return;
  }
  if (atTarget())
  {
    phase_ = Phase::Confirming;
    progress_ = Clock::now();
    trajectory_msgs::msg::JointTrajectory check;
    check.header.frame_id = command::check + id_;
    pub_trajectory_command_->publish(check);
  }
}

bool JointTrajectoryAction::atTarget() const
{
  const auto &traj = active_goal_->get_goal()->trajectory;
  return (!last_robot_status_ || last_robot_status_->in_motion.val != TriState::TRUE) &&
         utils::isWithinRange(last_trajectory_state_->joint_names, last_trajectory_state_->actual.positions,
                              traj.joint_names, traj.points.back().positions, goal_threshold_);
}

} //joint_trajectory_action
} //industrial_robot_client
