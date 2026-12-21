#include "industrial_robot_client/joint_relay_handler.h"
#include "industrial_robot_client/joint_trajectory_downloader.h"
#include "industrial_robot_client/joint_trajectory_streamer.h"
#include "../src/trajectory_command.h"
#include <gtest/gtest.h>

namespace
{
using namespace industrial_robot_client;
using industrial::simple_message::SimpleMessage;
using industrial::joint_traj_pt_message::JointTrajPtMessage;
using trajectory_msgs::msg::JointTrajectory;

/// Simulate a legacy connection without invalidate(), failing on the second point.
struct Connection : industrial::smpl_msg_connection::SmplMsgConnection
{
  std::vector<int> sequences;
  bool connected = true;
  bool isConnected() override { return connected; }
  bool makeConnect() override { return connected; }
  bool sendBytes(industrial::byte_array::ByteArray &) override { return false; }
  bool receiveBytes(industrial::byte_array::ByteArray &, int, int) override { return false; }
  bool sendMsg(SimpleMessage &msg) override
  {
    JointTrajPtMessage point;
    if (!point.init(msg))
    {
      return false;
    }
    sequences.push_back(point.point_.getSequence());
    return sequences.size() != 2;
  }
};

struct Legacy : joint_trajectory_downloader::JointTrajectoryDownloader
{
  using JointTrajectoryInterface::dispatch;
  void jointTrajectoryCB(JointTrajectory::SharedPtr) override { called = true; }
  bool called = false;
};

TEST(Transfer, NoImplicitSuccess)
{
  Legacy driver;
  auto trajectory = std::make_shared<JointTrajectory>();
  trajectory->points.resize(1);
  EXPECT_FALSE(driver.dispatch(trajectory));
  EXPECT_TRUE(driver.called);
}

TEST(Transfer, NoEndOrReuseAfterFailure)
{
  Connection connection;
  struct Driver : joint_trajectory_downloader::JointTrajectoryDownloader
  {
    using JointTrajectoryInterface::connection_;
  } driver;
  driver.connection_ = &connection;
  std::vector<JointTrajPtMessage> points(4);
  EXPECT_FALSE(driver.send_to_robot(points));
  EXPECT_FALSE(driver.send_to_robot(points));
  EXPECT_EQ(connection.sequences, (std::vector<int>{-1, 0}));
  connection.connected = false;
}

TEST(Transfer, SharedValidation)
{
  JointTrajectory trajectory;
  trajectory.joint_names = {"a"};
  auto &pt = trajectory.points.emplace_back();
  pt.positions = {0.0};
  auto valid = [&] { return command::valid(trajectory, {"", "a"}, {{"a", 1.0}}); };
  EXPECT_TRUE(valid());
  pt.velocities = {-2.0};
  EXPECT_FALSE(valid());
  pt.velocities = {1.0};
  pt.accelerations = {NAN};
  EXPECT_FALSE(valid());
  pt.accelerations.clear();
  pt.effort = {0., 0.};
  EXPECT_FALSE(valid());
  pt.effort.clear();
  pt.time_from_start.nanosec = 1000000000;
  EXPECT_FALSE(valid());
  pt.time_from_start.nanosec = 1;
  trajectory.joint_names = {"b"};
  EXPECT_FALSE(valid());
  trajectory.joint_names = {"a"};
  trajectory.points.push_back(pt);
  EXPECT_FALSE(valid());
  trajectory.points.back().time_from_start.nanosec = 2;
  EXPECT_TRUE(valid());
}

TEST(Transfer, StreamerSession)
{
  rclcpp::init(0, nullptr);
  {
    Connection connection;
    joint_trajectory_streamer::JointTrajectoryStreamer driver;
    EXPECT_TRUE(driver.init(&connection, {"a"}, {{"a", 1.0}}));
    EXPECT_TRUE(driver.send_to_robot(std::vector<JointTrajPtMessage>(3)));
    std::this_thread::sleep_for(std::chrono::milliseconds(80));
    EXPECT_FALSE(driver.send_to_robot(std::vector<JointTrajPtMessage>(1)));
  }
  rclcpp::shutdown();
}

struct Relay : joint_relay_handler::JointRelayHandler
{
  using JointRelayHandler::all_joint_names_;
  using JointRelayHandler::create_messages;
  using JointRelayHandler::node_;
  bool shorten = false;
  bool transform(const std::vector<double> &in, std::vector<double> *out) override
  {
    *out = in;
    if (shorten)
    {
      out->pop_back();
    }
    return true;
  }
};

TEST(Relay, SlotsAndTransform)
{
  rclcpp::init(0, nullptr);
  {
    Relay relay;
    relay.node_ = rclcpp::Node::make_shared("relay_test");
    relay.all_joint_names_ = {"b", "", "a"};
    industrial::joint_message::JointMessage in;
    in.getJoints().setJoint(0, 3.);
    in.getJoints().setJoint(1, NAN);
    in.getJoints().setJoint(2, 2.);
    control_msgs::action::FollowJointTrajectory::Feedback feedback;
    sensor_msgs::msg::JointState state;
    EXPECT_TRUE(relay.create_messages(in, &feedback, &state));
    EXPECT_EQ(state.name, (std::vector<std::string>{"b", "a"}));
    EXPECT_EQ(feedback.actual.positions, (std::vector<double>{3., 2.}));
    relay.shorten = true;
    EXPECT_FALSE(relay.create_messages(in, &feedback, &state));
    relay.shorten = false;
    relay.all_joint_names_.resize(11, "other");
    EXPECT_FALSE(relay.create_messages(in, &feedback, &state));
  }
  rclcpp::shutdown();
}
}
