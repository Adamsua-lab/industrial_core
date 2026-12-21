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

#include "industrial_robot_client/joint_trajectory_streamer.h"
#include <rclcpp/rclcpp.hpp>
#include "trajectory_command.h"

using industrial::simple_message::SimpleMessage;

namespace industrial_robot_client
{
namespace joint_trajectory_streamer
{

bool JointTrajectoryStreamer::init(SmplMsgConnection* connection, const std::vector<std::string> &joint_names,
                                   const std::map<std::string, double> &velocity_limits)
{
  if (streaming_thread_ || !JointTrajectoryInterface::init(connection, joint_names, velocity_limits))
  {
    return false;
  }
  stop_requested_ = false;
  current_point_ = 0;
  state_ = TransferStates::IDLE;
  streaming_thread_ = new std::thread(&JointTrajectoryStreamer::streamingThread, this);
  return true;
}

JointTrajectoryStreamer::~JointTrajectoryStreamer()
{
  {
    std::lock_guard<std::recursive_mutex> guard(command_mutex_);
    stop_requested_ = true;
  }
  wake_.notify_one();
  if (streaming_thread_ && streaming_thread_->joinable()) streaming_thread_->join();
  delete this->streaming_thread_;
}

void JointTrajectoryStreamer::jointTrajectoryCB(const trajectory_msgs::msg::JointTrajectory::SharedPtr msg)
{
  std::lock_guard<std::recursive_mutex> guard(command_mutex_);
  if (!msg->points.empty() && state_ != TransferStates::IDLE)
  {
    trajectoryStop();
    last_command_success_ = false;
    return;
  }
  JointTrajectoryInterface::jointTrajectoryCB(msg);
}

bool JointTrajectoryStreamer::send_to_robot(const std::vector<JointTrajPtMessage>& messages)
{
  std::lock_guard<std::recursive_mutex> guard(command_mutex_);
  if (messages.empty() || state_ != TransferStates::IDLE || stopping_ || !ensureConnection())
  {
    return false;
  }
  asynchronous_ = true;
  current_traj_ = messages;
  current_point_ = 0;
  state_ = TransferStates::STREAMING;
  streaming_start_ = node_->now();
  wake_.notify_one();
  return true;
}

bool JointTrajectoryStreamer::trajectory_to_msgs(const trajectory_msgs::msg::JointTrajectory::SharedPtr &traj, std::vector<JointTrajPtMessage>* msgs)
{
  // use base function to transform points
  if (!JointTrajectoryInterface::trajectory_to_msgs(traj, msgs))
    return false;

  // pad trajectory as required for minimum streaming buffer size
  if (!msgs->empty() && (msgs->size() < (size_t)min_buffer_size_))
  {
    RCLCPP_DEBUG(rclcpp::get_logger("joint_trajectory_streamer"), "Padding trajectory: current(%d) => minimum(%d)", (int)msgs->size(), min_buffer_size_);
    while (msgs->size() < (size_t)min_buffer_size_)
      msgs->push_back(msgs->back());
  }

  return true;
}


void JointTrajectoryStreamer::streamingThread()
{
  while (rclcpp::ok() && !stop_requested_)
  {
    std::unique_lock<std::recursive_mutex> guard(command_mutex_);
    wake_.wait(guard, [this] {
      return stop_requested_ || (state_ == TransferStates::STREAMING && !stopping_);
    });
    if (stop_requested_ || !rclcpp::ok())
    {
      break;
    }

    SimpleMessage msg, reply;
    if (!connection_->isConnected() || !current_traj_[current_point_].toRequest(msg) ||
        !connection_->sendAndReceiveMsg(msg, reply, 1000, false) ||
        reply.getMessageType() != msg.getMessageType() ||
        reply.getCommType() != industrial::simple_message::CommTypes::SERVICE_REPLY ||
        reply.getReplyCode() != industrial::simple_message::ReplyTypes::SUCCESS)
    {
      discardSession();
      report(command::failed);
      RCLCPP_ERROR(node_->get_logger(), "Point %d rejected or unconfirmed", current_point_);
    }
    else if (++current_point_ < static_cast<int>(current_traj_.size()))
    {
      report(command::progress);
      guard.unlock();
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
      continue;
    }
    else
    {
      report(command::sent);
    }
    current_traj_.clear();
    state_ = TransferStates::IDLE;
  }
}

void JointTrajectoryStreamer::trajectoryStop()
{
  std::lock_guard<std::recursive_mutex> guard(command_mutex_);
  state_ = TransferStates::IDLE;
  current_traj_.clear();
  JointTrajectoryInterface::trajectoryStop();
}

} //joint_trajectory_streamer
} //industrial_robot_client
