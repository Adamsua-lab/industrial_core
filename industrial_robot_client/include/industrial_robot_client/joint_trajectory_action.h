/*
 * Software License Agreement (BSD License)
 *
 * Copyright (c) 2012, Southwest Research Institute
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

#ifndef JOINT_TRAJTORY_ACTION_H
#define JOINT_TRAJTORY_ACTION_H

#include <map>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <industrial_msgs/msg/robot_status.hpp>

namespace industrial_robot_client
{
namespace joint_trajectory_action
{

class JointTrajectoryAction
{

public:
  /**
   * \brief Constructor
   *
   */
  JointTrajectoryAction();

  /**
   * \brief Destructor
   *
   */
  ~JointTrajectoryAction();

  /**
     * \brief Begin processing messages and publishing topics.
     */
    void run() { rclcpp::spin(node_); }

private:

  using Action = control_msgs::action::FollowJointTrajectory;
  using Handle = std::shared_ptr<rclcpp_action::ServerGoalHandle<Action>>;
  using Clock = std::chrono::steady_clock;
  enum class Phase { AwaitingAcceptance, Sending, Executing, Confirming, Stopping, AwaitingRest };

  rclcpp::Node::SharedPtr node_;
  rclcpp_action::Server<Action>::SharedPtr action_server_;
  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr pub_trajectory_command_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr events_;
  rclcpp::Subscription<Action::Feedback>::SharedPtr sub_trajectory_state_;
  rclcpp::Subscription<industrial_msgs::msg::RobotStatus>::SharedPtr sub_robot_status_;
  rclcpp::TimerBase::SharedPtr watchdog_timer_;
  std::vector<std::string> joint_names_;
  std::map<std::string, double> velocity_limits_;
  double goal_threshold_;
  double execution_timeout_;
  Action::Feedback::SharedPtr last_trajectory_state_, initial_state_;
  industrial_msgs::msg::RobotStatus::SharedPtr last_robot_status_;
  Clock::time_point feedback_received_, status_received_, started_, progress_, stop_requested_;
  Handle active_goal_, pending_;
  std::string id_, reason_;
  int error_code_ = 0;
  Phase phase_ = Phase::AwaitingAcceptance;
  bool requires_motion_ = false;
  bool has_moved_once_ = false;
  bool inhibited_ = false;
  bool announced_ready_ = false;

  /// Return the current interlock reason, or an empty string if ready.
  std::string fault() const;
  /// Both the request for a final connection check and its response require the latest pose.
  bool atTarget() const;
  /// Start one goal after admission or a confirmed handover.
  void start(Handle goal);
  /// Accept only events for the running UUID and expected transfer phase.
  void transferEvent(std_msgs::msg::String::SharedPtr event);
  /// Request STOP exactly once and keep the original cause.
  void stop(int code, const std::string &reason);
  /// Resolve the active goal and any waiting replacement.
  void finish(int code, const std::string &reason, bool confirmed = true);
  bool stopping() const { return phase_ == Phase::Stopping || phase_ == Phase::AwaitingRest; }

  /**
   * \brief Watch dog callback, used to detect robot driver failures
   *
   */
  void watchdog();

  /**
   * \brief Action server goal callback method
   *
   * \param uuid goal uuid
   * \param goal goal shared pointer
   *
   */
  rclcpp_action::GoalResponse goalCB(const rclcpp_action::GoalUUID & uuid,
    std::shared_ptr<const control_msgs::action::FollowJointTrajectory::Goal> goal);

  /**
   * \brief Action server cancel callback method
   *
   * \param gh goal handle
   *
   */
  rclcpp_action::CancelResponse cancelCB(
    std::shared_ptr<rclcpp_action::ServerGoalHandle<control_msgs::action::FollowJointTrajectory>> gh);

  /**
   * \brief Action server accepted callback method
   *
   * \param gh goal handle
   *
   */
  void acceptedCB(
    std::shared_ptr<rclcpp_action::ServerGoalHandle<control_msgs::action::FollowJointTrajectory>> gh);

  /**
   * \brief Controller state callback (executed when feedback message
   * received)
   *
   * \param msg joint trajectory feedback message
   *
   */
  void controllerStateCB(const control_msgs::action::FollowJointTrajectory::Feedback::SharedPtr msg);

  /**
   * \brief Controller status callback (executed when robot status
   *  message received)
   *
   * \param msg robot status message
   *
   */
  void robotStatusCB(const industrial_msgs::msg::RobotStatus::SharedPtr msg);

};

} //joint_trajectory_action
} //industrial_robot_client

#endif /* JOINT_TRAJTORY_ACTION_H */
