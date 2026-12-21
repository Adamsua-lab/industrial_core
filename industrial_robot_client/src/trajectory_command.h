#pragma once

#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <trajectory_msgs/msg/joint_trajectory.hpp>

namespace industrial_robot_client::command
{
// One reliable writer orders START, STOP and RELEASE. Only the internal copy
// carries the goal UUID in frame_id. No metadata reaches the robot.
constexpr char requests[] = "_industrial/trajectory";
constexpr char events[] = "_industrial/transfer";
constexpr char stop[] = "stop/";
constexpr char check[] = "check/";
constexpr char confirmed[] = "confirmed/";
constexpr char release[] = "release/";
constexpr char accepted[] = "accepted/";
constexpr char sent[] = "sent/";
constexpr char failed[] = "failed/";
constexpr char rejected[] = "rejected/";
constexpr char stopped[] = "stopped/";
constexpr char stop_failed[] = "stop_failed/";
constexpr char progress[] = "progress/";

/// Validate ROS joint arrays before axis selection or speed conversion.
inline bool valid(const trajectory_msgs::msg::JointTrajectory &traj,
                  const std::vector<std::string> &joints,
                  const std::map<std::string, double> &limits)
{
  const auto n = traj.joint_names.size();
  std::set<std::string> names(traj.joint_names.begin(), traj.joint_names.end());
  if (!n || names.size() != n || names.count("") || traj.points.empty())
  {
    return false;
  }
  for (const auto &name : joints)
  {
    if (!name.empty() && !names.erase(name))
    {
      return false;
    }
  }
  if (!names.empty())
  {
    return false;
  }
  int64_t previous = -1;
  for (const auto &pt : traj.points)
  {
    if (pt.positions.size() != n || pt.time_from_start.sec < 0 || pt.time_from_start.nanosec >= 1000000000u)
    {
      return false;
    }
    const auto time = pt.time_from_start.sec * 1000000000LL + pt.time_from_start.nanosec;
    if (time <= previous)
    {
      return false;
    }
    previous = time;
    for (const auto *values : {&pt.positions, &pt.velocities, &pt.accelerations, &pt.effort})
    {
      if ((!values->empty() && values->size() != n) ||
          !std::all_of(values->begin(), values->end(), [](double v) { return std::isfinite(v); }))
      {
        return false;
      }
    }
    for (size_t j = 0; j < pt.velocities.size(); ++j)
    {
      const auto limit = limits.find(traj.joint_names[j]);
      if (limit != limits.end() && std::abs(pt.velocities[j]) > limit->second)
      {
        return false;
      }
    }
  }
  return true;
}
}
