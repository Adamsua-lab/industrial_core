#include <moveit_simple_controller_manager/follow_joint_trajectory_controller_handle.hpp>
#include <thread>

struct Probe : moveit_simple_controller_manager::FollowJointTrajectoryControllerHandle
{
  using FollowJointTrajectoryControllerHandle::FollowJointTrajectoryControllerHandle;
  bool ready() { return controller_action_client_->wait_for_action_server(std::chrono::seconds(4)); }
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("moveit_probe");
  Probe handle(node, "joint_trajectory_action", "");
  handle.addJoint("a");
  moveit_msgs::msg::RobotTrajectory goal;
  goal.joint_trajectory.joint_names = {"a"};
  auto &point = goal.joint_trajectory.points.emplace_back();
  point.positions = {0.0};
  point.time_from_start.nanosec = 200000000;
  std::thread spin([node] { rclcpp::spin(node); });
  bool ok = handle.ready() && handle.sendTrajectory(goal) && handle.waitForExecution(rclcpp::Duration::from_seconds(4)) &&
      handle.getLastExecutionStatus() == moveit_controller_manager::ExecutionStatus::SUCCEEDED;
  rclcpp::shutdown();
  spin.join();
  return ok ? 0 : 1;
}
