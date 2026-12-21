#include <limits>
#include "trajectory_command.h"
#include <cmath>
/*
 * Software License Agreement (BSD License)
 *
 * Copyright (c) 2011, Southwest Research Institute
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 * 	* Redistributions of source code must retain the above copyright
 * 	notice, this list of conditions and the following disclaimer.
 * 	* Redistributions in binary form must reproduce the above copyright
 * 	notice, this list of conditions and the following disclaimer in the
 * 	documentation and/or other materials provided with the distribution.
 * 	* Neither the name of the Southwest Research Institute, nor the names
 *	of its contributors may be used to endorse or promote products derived
 *	from this software without specific prior written permission.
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

#include <algorithm>
#include <rclcpp/rclcpp.hpp>
#include "industrial_robot_client/joint_trajectory_interface.h"
#include "simple_message/joint_traj_pt.h"
#include "industrial_utils/param_utils.h"
#include "industrial_msgs/srv/cmd_joint_trajectory.hpp"
#include "industrial_msgs/srv/stop_motion.hpp"
#include "industrial_msgs/msg/service_return_code.hpp"

using namespace industrial_utils::param;
using industrial::simple_message::SimpleMessage;
namespace StandardSocketPorts = industrial::simple_socket::StandardSocketPorts;
namespace SpecialSeqValues = industrial::joint_traj_pt::SpecialSeqValues;
typedef industrial::joint_traj_pt::JointTrajPt rbt_JointTrajPt;
typedef trajectory_msgs::msg::JointTrajectoryPoint  ros_JointTrajPt;

namespace industrial_robot_client
{
namespace joint_trajectory_interface
{

#define ROS_ERROR_RETURN(rtn,...) do {RCLCPP_ERROR(rclcpp::get_logger("joint_trajectory_interface"), __VA_ARGS__); return(rtn);} while(0)

bool JointTrajectoryInterface::init(std::string default_ip, int default_port)
{
  node_ = rclcpp::Node::make_shared("joint_trajectory_interface");
  std::string ip;
  int64_t port;

  // override IP/port with ROS params, if available
  node_->declare_parameter("robot_ip_address", default_ip);
  node_->declare_parameter("port", default_port);
  ip = node_->get_parameter("robot_ip_address").as_string();
  port = node_->get_parameter("port").as_int();

  // check for valid parameter values
  if (ip.empty())
  {
    RCLCPP_ERROR(node_->get_logger(), "No valid robot IP address found.  Please set ROS 'robot_ip_address' param");
    return false;
  }
  if (port <= 0 || port > 65535)
  {
    RCLCPP_ERROR(node_->get_logger(), "No valid robot IP port found.  Please set ROS 'port' param");
    return false;
  }

  if (!default_tcp_connection_.init(ip.data(), port))
  {
    return false;
  }

  return init(&default_tcp_connection_);
}

bool JointTrajectoryInterface::init(SmplMsgConnection* connection)
{
  if (!node_)
    node_ = rclcpp::Node::make_shared("joint_trajectory_interface");
  std::vector<std::string> joint_names;
  if (!industrial_utils::param::getJointNames(node_, "controller_joint_names", "robot_description", joint_names))
  {
    RCLCPP_ERROR(node_->get_logger(), "Failed to initialize joint_names.  Aborting");
    return false;
  }

  return init(connection, joint_names);
}

bool JointTrajectoryInterface::init(SmplMsgConnection* connection, const std::vector<std::string> &joint_names,
                                    const std::map<std::string, double> &velocity_limits)
{
  if (!connection)
  {
    return false;
  }
  this->connection_ = connection;
  this->all_joint_names_ = joint_names;
  this->joint_vel_limits_ = velocity_limits;
  connection_->makeConnect();

  if (!node_)
    node_ = rclcpp::Node::make_shared("joint_trajectory_interface");

  // try to read velocity limits from URDF, if none specified
  if (joint_vel_limits_.empty() && !industrial_utils::param::getJointVelocityLimits(node_, "robot_description", joint_vel_limits_))
    RCLCPP_WARN(node_->get_logger(), "Unable to read velocity limits from 'robot_description' param.  Velocity validation disabled.");

  this->srv_stop_motion_ = this->node_->create_service<industrial_msgs::srv::StopMotion>(
    "stop_motion", std::bind(&JointTrajectoryInterface::stopMotionCB, this, std::placeholders::_1, std::placeholders::_2));
  this->srv_joint_trajectory_ = this->node_->create_service<industrial_msgs::srv::CmdJointTrajectory>(
    "joint_path_command", std::bind(static_cast<bool(JointTrajectoryInterface::*)(
      industrial_msgs::srv::CmdJointTrajectory::Request::SharedPtr,
      industrial_msgs::srv::CmdJointTrajectory::Response::SharedPtr)>(
        &JointTrajectoryInterface::jointTrajectoryCB), this, std::placeholders::_1, std::placeholders::_2));
  events_ = node_->create_publisher<std_msgs::msg::String>(command::events, 32);
  monitor_ = node_->create_wall_timer(std::chrono::milliseconds(100), [this] {
    std::unique_lock<std::recursive_mutex> guard(command_mutex_, std::try_to_lock);
    if (guard && transferred_ && connection_ == &default_tcp_connection_ && !default_tcp_connection_.isIdle())
    {
      discardSession();
      report(command::failed);
    }
  });
  tracked_commands_ = node_->create_subscription<trajectory_msgs::msg::JointTrajectory>(
    command::requests, 10, std::bind(&JointTrajectoryInterface::trackedCommand, this, std::placeholders::_1));
  sub_joint_trajectory_ = node_->create_subscription<trajectory_msgs::msg::JointTrajectory>(
    "joint_path_command", 10, [this](trajectory_msgs::msg::JointTrajectory::SharedPtr msg) {
      if (!dispatch(msg))
      {
        RCLCPP_ERROR(node_->get_logger(), "Trajectory command failed or busy");
      }
    });
  this->sub_cur_pos_ = this->node_->create_subscription<sensor_msgs::msg::JointState>(
    "joint_states", 1, std::bind(&JointTrajectoryInterface::jointStateCB, this, std::placeholders::_1));

  return true;
}

JointTrajectoryInterface::~JointTrajectoryInterface()
{
  if (connection_ && connection_->isConnected()) trajectoryStop();
  this->sub_joint_trajectory_.reset();
}

bool JointTrajectoryInterface::jointTrajectoryCB(industrial_msgs::srv::CmdJointTrajectory::Request::SharedPtr req,
                                                 industrial_msgs::srv::CmdJointTrajectory::Response::SharedPtr res)
{
  const bool ok = dispatch(std::make_shared<trajectory_msgs::msg::JointTrajectory>(req->trajectory));
  res->code.val = ok ? industrial_msgs::msg::ServiceReturnCode::SUCCESS : industrial_msgs::msg::ServiceReturnCode::FAILURE;
  return true;
}

bool JointTrajectoryInterface::ensureConnection()
{
  if (connection_ == &default_tcp_connection_ && connection_->isConnected() && !default_tcp_connection_.isIdle())
  {
    discardSession();
  }
  return connection_ && !session_invalid_ && (connection_->isConnected() || connection_->makeConnect());
}

void JointTrajectoryInterface::discardSession()
{
  connection_->invalidate();
  session_invalid_ = connection_->isConnected();
}

void JointTrajectoryInterface::report(const std::string &event)
{
  if (!owner_.empty() && rclcpp::ok())
  {
    if (event == command::sent)
    {
      transferred_ = true;
    }
    else if (event == command::failed || event == command::stopped || event == command::stop_failed)
    {
      transferred_ = false;
    }
    std_msgs::msg::String result;
    result.data = event + owner_;
    events_->publish(result);
  }
}

bool JointTrajectoryInterface::executeCommand(trajectory_msgs::msg::JointTrajectory::SharedPtr msg)
{
  last_command_success_ = false;
  jointTrajectoryCB(msg);
  return last_command_success_;
}

bool JointTrajectoryInterface::dispatch(trajectory_msgs::msg::JointTrajectory::SharedPtr msg)
{
  const bool stop = msg->points.empty();
  stopping_ = stop;
  std::lock_guard<std::recursive_mutex> guard(command_mutex_);
  if (!owner_.empty())
  {
    if (!stop)
    {
      return false;
    }
    report(command::failed);
  }
  const bool ok = executeCommand(msg);
  stopping_ = false;
  return ok;
}

void JointTrajectoryInterface::trackedCommand(trajectory_msgs::msg::JointTrajectory::SharedPtr msg)
{
  // All ROS entry points share the mutually exclusive default callback group.
  const auto id = msg->header.frame_id;
  if (id.empty())
  {
    return;
  }
  if (msg->points.empty())
  {
    if (id == command::release + owner_)
    {
      std::lock_guard<std::recursive_mutex> guard(command_mutex_);
      transferred_ = false;
      owner_.clear();
    }
    else if (!owner_.empty() && id == command::check + owner_)
    {
      std::lock_guard<std::recursive_mutex> guard(command_mutex_);
      if (transferred_ && connection_->isConnected() &&
          (connection_ != &default_tcp_connection_ || default_tcp_connection_.isIdle()))
      {
        report(command::confirmed);
      }
      else
      {
        discardSession();
        report(command::failed);
      }
    }
    else if (!owner_.empty() && id == command::stop + owner_)
    {
      stopping_ = true;
      std::lock_guard<std::recursive_mutex> guard(command_mutex_);
      last_command_success_ = false;
      trajectoryStop();
      report(last_command_success_ ? command::stopped : command::stop_failed);
      stopping_ = false;
    }
    return;
  }

  std::lock_guard<std::recursive_mutex> guard(command_mutex_);
  if (!owner_.empty())
  {
    std_msgs::msg::String result;
    result.data = command::rejected + id;
    events_->publish(result);
    return;
  }
  owner_ = id;
  msg->header.frame_id.clear();
  asynchronous_ = false;
  if (!executeCommand(msg))
  {
    report(command::rejected);
    owner_.clear();
    return;
  }
  report(command::accepted);
  if (!asynchronous_)
  {
    report(command::sent);
  }
}

void JointTrajectoryInterface::jointTrajectoryCB(const trajectory_msgs::msg::JointTrajectory::SharedPtr msg)
{
  RCLCPP_INFO(node_->get_logger(), "Receiving joint trajectory message");

  // check for STOP command
  if (msg->points.empty())
  {
    RCLCPP_INFO(node_->get_logger(), "Empty trajectory received, canceling current trajectory");
    trajectoryStop();
    return;
  }

  // convert trajectory into robot-format
  std::vector<JointTrajPtMessage> robot_msgs;
  if (!trajectory_to_msgs(msg, &robot_msgs))
    return;

  // send command messages to robot
  last_command_success_ = send_to_robot(robot_msgs);
}

bool JointTrajectoryInterface::trajectory_to_msgs(const trajectory_msgs::msg::JointTrajectory::SharedPtr& traj, std::vector<JointTrajPtMessage>* msgs)
{
  msgs->clear();

  // check for valid trajectory
  if (!is_valid(*traj))
    return false;

  if (all_joint_names_.size() > static_cast<size_t>(industrial::joint_data::JointData().getMaxNumJoints())) return false;
  msgs->reserve(traj->points.size());
  last_time_ = 0.0;
  for (size_t i=0; i<traj->points.size(); ++i)
  {
    ros_JointTrajPt rbt_pt, xform_pt;
    double vel, duration;

    // select / reorder joints for sending to robot
    if (!select(traj->joint_names, traj->points[i], this->all_joint_names_, &rbt_pt))
      return false;

    // transform point data (e.g. for joint-coupling)
    if (!transform(rbt_pt, &xform_pt) || xform_pt.positions.size() != all_joint_names_.size() ||
        (!xform_pt.velocities.empty() && xform_pt.velocities.size() != all_joint_names_.size()) ||
        !std::all_of(xform_pt.positions.begin(), xform_pt.positions.end(), [](double value) {
          return std::isfinite(value) && std::abs(value) <= std::numeric_limits<industrial::shared_types::shared_real>::max();
        }))
    {
      return false;
    }

    // reduce velocity to a single scalar, for robot command
    if (!calc_speed(xform_pt, &vel, &duration) || !std::isfinite(vel) || !std::isfinite(duration))
    {
      return false;
    }

    JointTrajPtMessage msg = create_message(i, xform_pt.positions, vel, duration);
    msgs->push_back(msg);
  }

  return true;
}

bool JointTrajectoryInterface::select(const std::vector<std::string>& ros_joint_names, const ros_JointTrajPt& ros_pt,
                      const std::vector<std::string>& rbt_joint_names, ros_JointTrajPt* rbt_pt)
{
  if (ros_joint_names.size() != ros_pt.positions.size() ||
      (!ros_pt.velocities.empty() && ros_pt.velocities.size() != ros_joint_names.size()) ||
      (!ros_pt.accelerations.empty() && ros_pt.accelerations.size() != ros_joint_names.size()) ||
      (!ros_pt.effort.empty() && ros_pt.effort.size() != ros_joint_names.size())) return false;

  // initialize rbt_pt
  *rbt_pt = ros_pt;
  rbt_pt->positions.clear(); rbt_pt->velocities.clear(); rbt_pt->accelerations.clear(); rbt_pt->effort.clear();

  for (size_t rbt_idx=0; rbt_idx < rbt_joint_names.size(); ++rbt_idx)
  {
    bool is_empty = rbt_joint_names[rbt_idx].empty();

    // find matching ROS element
    size_t ros_idx = std::find(ros_joint_names.begin(), ros_joint_names.end(), rbt_joint_names[rbt_idx]) - ros_joint_names.begin();
    bool is_found = ros_idx < ros_joint_names.size();

    // error-chk: required robot joint not found in ROS joint-list
    if (!is_empty && !is_found)
    {
      RCLCPP_ERROR(node_->get_logger(), "Expected joint (%s) not found in JointTrajectory.  Aborting command.", rbt_joint_names[rbt_idx].c_str());
      return false;
    }

    if (is_empty)
    {
      if (!ros_pt.positions.empty()) rbt_pt->positions.push_back(default_joint_pos_);
      if (!ros_pt.velocities.empty()) rbt_pt->velocities.push_back(-1);
      if (!ros_pt.accelerations.empty()) rbt_pt->accelerations.push_back(-1);
      if (!ros_pt.effort.empty()) rbt_pt->effort.push_back(0);
    }
    else
    {
      if (!ros_pt.positions.empty()) rbt_pt->positions.push_back(ros_pt.positions[ros_idx]);
      if (!ros_pt.velocities.empty()) rbt_pt->velocities.push_back(ros_pt.velocities[ros_idx]);
      if (!ros_pt.accelerations.empty()) rbt_pt->accelerations.push_back(ros_pt.accelerations[ros_idx]);
      if (!ros_pt.effort.empty()) rbt_pt->effort.push_back(ros_pt.effort[ros_idx]);
    }
  }
  return true;
}

bool JointTrajectoryInterface::calc_speed(const trajectory_msgs::msg::JointTrajectoryPoint& pt, double* rbt_velocity, double* rbt_duration)
{
	return calc_velocity(pt, rbt_velocity) && calc_duration(pt, rbt_duration);
}

// default velocity calculation computes the %-of-max-velocity for the "critical joint" (closest to velocity-limit)
// such that 0.2 = 20% of maximum joint speed.
//
// NOTE: this calculation uses the maximum joint speeds from the URDF file, which may differ from those defined on
// the physical robot.  These differences could lead to different actual movement velocities than intended.
// Behavior should be verified on a physical robot if movement velocity is critical.
bool JointTrajectoryInterface::calc_velocity(const trajectory_msgs::msg::JointTrajectoryPoint& pt, double* rbt_velocity)
{
  std::vector<double> vel_ratios;

  assert(all_joint_names_.size() == pt.positions.size());

  // check for empty velocities in ROS topic
  if (pt.velocities.empty())
  {
    RCLCPP_WARN(node_->get_logger(), "Joint velocities unspecified.  Using default/safe speed.");
    *rbt_velocity = default_vel_ratio_;
    return true;
  }

  for (size_t i=0; i<all_joint_names_.size(); ++i)
  {
    const std::string &jnt_name = all_joint_names_[i];

    // update vel_ratios
    if (jnt_name.empty())                             // ignore "dummy joints" in velocity calcs
      vel_ratios.push_back(-1);
    else if (joint_vel_limits_.count(jnt_name) == 0)  // no velocity limit specified for this joint
      vel_ratios.push_back(-1);
    else
      vel_ratios.push_back( fabs(pt.velocities[i] / joint_vel_limits_[jnt_name]) );  // calculate expected duration for this joint
  }

  // find largest velocity-ratio (closest to max joint-speed)
  if (vel_ratios.empty()) { *rbt_velocity = default_vel_ratio_; return true; }
  int max_idx = std::max_element(vel_ratios.begin(), vel_ratios.end()) - vel_ratios.begin();
  
  if (vel_ratios[max_idx] > 0)
    *rbt_velocity = vel_ratios[max_idx];
  else
  {
    RCLCPP_WARN(node_->get_logger(), "Joint velocity-limits unspecified.  Using default velocity-ratio.");
    *rbt_velocity = default_vel_ratio_;
  }

  if ( (*rbt_velocity < 0) || (*rbt_velocity > 1) )
  {
    RCLCPP_WARN(node_->get_logger(), "computed velocity (%.1f %%) is out-of-range.  Clipping to [0-100%%]", *rbt_velocity * 100);
    *rbt_velocity = std::min(1.0, std::max(0.0, *rbt_velocity));  // clip to [0,1]
  }
  
  return true;
}

bool JointTrajectoryInterface::calc_duration(const trajectory_msgs::msg::JointTrajectoryPoint& pt, double* rbt_duration)
{
  std::vector<double> durations;
  double this_time = rclcpp::Duration(pt.time_from_start).seconds();
  double &last_time = last_time_;

  if (this_time <= last_time)  // earlier time => new trajectory.  Move slowly to first point.
    *rbt_duration = default_duration_;
  else
    *rbt_duration = this_time - last_time;

  last_time = this_time;

  return true;
}

JointTrajPtMessage JointTrajectoryInterface::create_message(int seq, const std::vector<double> &joint_pos, double velocity, double duration)
{
  industrial::joint_data::JointData pos;
  if (joint_pos.size() > static_cast<size_t>(pos.getMaxNumJoints()))
    throw std::invalid_argument("Too many axes for JointData");

  for (size_t i=0; i<joint_pos.size(); ++i)
    pos.setJoint(i, joint_pos[i]);

  rbt_JointTrajPt pt;
  pt.init(seq, pos, velocity, duration);

  JointTrajPtMessage msg;
  msg.init(pt);

  return msg;
}

void JointTrajectoryInterface::trajectoryStop()
{
  std::lock_guard<std::recursive_mutex> guard(command_mutex_);
  JointTrajPtMessage jMsg;
  SimpleMessage msg, reply;

  RCLCPP_INFO(node_->get_logger(), "Joint trajectory handler: entering stopping state");
  jMsg.setSequence(SpecialSeqValues::STOP_TRAJECTORY);
  jMsg.toRequest(msg);
  RCLCPP_DEBUG(node_->get_logger(), "Sending stop command");
  last_command_success_ = ensureConnection() &&
    connection_->sendAndReceiveMsg(msg, reply, 1000, false) &&
    reply.getMessageType() == msg.getMessageType() &&
    reply.getCommType() == industrial::simple_message::CommTypes::SERVICE_REPLY &&
    reply.getReplyCode() == industrial::simple_message::ReplyTypes::SUCCESS;
  if (!last_command_success_ && connection_)
  {
    discardSession();
    RCLCPP_ERROR(node_->get_logger(), "Stop command exchange failed");
  }
}

bool JointTrajectoryInterface::stopMotionCB(industrial_msgs::srv::StopMotion::Request::SharedPtr req,
                                            industrial_msgs::srv::StopMotion::Response::SharedPtr res)
{
  stopping_ = true;
  std::lock_guard<std::recursive_mutex> guard(command_mutex_);
  report(command::failed);
  last_command_success_ = false;
  trajectoryStop();
  stopping_ = false;
  res->code.val = last_command_success_ ? industrial_msgs::msg::ServiceReturnCode::SUCCESS : industrial_msgs::msg::ServiceReturnCode::FAILURE;

  return true;  // always return true.  To distinguish between call-failed and service-unavailable.
}

bool JointTrajectoryInterface::is_valid(const trajectory_msgs::msg::JointTrajectory &traj)
{
  return command::valid(traj, all_joint_names_, joint_vel_limits_);
}

void JointTrajectoryInterface::jointStateCB(const sensor_msgs::msg::JointState::SharedPtr msg)
{
  this->cur_joint_pos_ = *msg;
}

} //joint_trajectory_interface
} //industrial_robot_client

