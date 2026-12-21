#include <industrial_robot_client/joint_trajectory_action.h>
#include <simple_message/byte_array.h>

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  {
    industrial_robot_client::joint_trajectory_action::JointTrajectoryAction action;
  }
  rclcpp::shutdown();
  industrial::byte_array::ByteArray data;
  data.load(0x01020304);
  std::vector<char> bytes;
  data.copyTo(bytes);
#ifdef EXPECT_SWAP
  return bytes.at(0) != 1;
#else
  return bytes.at(0) != 4;
#endif
}
