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

#include "industrial_robot_client/joint_trajectory_downloader.h"
#include <rclcpp/rclcpp.hpp>
#include "trajectory_command.h"

namespace industrial_robot_client
{
namespace joint_trajectory_downloader
{

using industrial::simple_message::SimpleMessage;
namespace SpecialSeqValues = industrial::joint_traj_pt::SpecialSeqValues;

bool JointTrajectoryDownloader::send_to_robot(const std::vector<JointTrajPtMessage>& messages)
{
  std::lock_guard<std::recursive_mutex> guard(command_mutex_);
  if (messages.empty() || !queue_.empty() || !ensureConnection())
  {
    return false;
  }
  queue_ = messages;
  if (queue_.size() == 1)
  {
    queue_.push_back(queue_.front());
  }
  queue_.front().setSequence(SpecialSeqValues::START_TRAJECTORY_DOWNLOAD);
  queue_.back().setSequence(SpecialSeqValues::END_TRAJECTORY);
  next_ = 0;
  auto send_point = [this]() {
    SimpleMessage msg;
    if (!queue_[next_].toTopic(msg) || !connection_->sendMsg(msg))
    {
      discardSession();
      queue_.clear();
      return false;
    }
    if (++next_ == queue_.size())
    {
      queue_.clear();
    }
    return true;
  };
  if (owner_.empty())
  {
    while (!queue_.empty())
    {
      if (!send_point())
      {
        return false;
      }
    }
    return true;
  }

  asynchronous_ = true;
  download_ = node_->create_wall_timer(std::chrono::milliseconds(1), [this, send_point]() {
    std::lock_guard<std::recursive_mutex> lock(command_mutex_);
    if (queue_.empty() || stopping_)
    {
      return;
    }
    const bool ok = send_point();
    if (queue_.empty())
    {
      download_->cancel();
      report(ok ? command::sent : command::failed);
    }
    else if (next_ % 100 == 0)
    {
      report(command::progress);
    }
  });
  return true;
}

void JointTrajectoryDownloader::trajectoryStop()
{
  std::lock_guard<std::recursive_mutex> guard(command_mutex_);
  if (download_)
  {
    download_->cancel();
  }
  queue_.clear();
  JointTrajectoryInterface::trajectoryStop();
}

} //joint_trajectory_downloader
} //industrial_robot_client
