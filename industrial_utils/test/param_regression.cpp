#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include "industrial_utils/param_utils.h"

TEST(Parameters, JointNamesFromUndeclaredOverrides)
{
  rclcpp::init(0, nullptr);
  {
    rclcpp::NodeOptions options;
    options.parameter_overrides({rclcpp::Parameter("controller_joint_names", std::vector<std::string>{"j2", "", "j1"})});
    auto node = std::make_shared<rclcpp::Node>("param_regression", options);
    std::vector<std::string> names;
    EXPECT_TRUE(industrial_utils::param::getJointNames(node, "controller_joint_names", "robot_description", names));
    EXPECT_EQ(names, (std::vector<std::string>{"j2", "", "j1"}));
  }
  rclcpp::shutdown();
}

#include "industrial_utils/utils.h"
#include <urdf/model.h>

TEST(Parameters, FixedDescendants)
{
  for (const std::string parent : {"root", "arm"})
  {
    const std::string xml = R"(<robot name="r"><link name="root"/><link name="arm"/>
      <link name="mount"/><link name="tool"/><link name="side"/>
      <joint name="b" type="continuous"><parent link="root"/><child link="arm"/>
      <limit effort="1" velocity="2"/></joint>
      <joint name="fixed" type="fixed"><parent link=")" + parent + R"("/><child link="mount"/></joint>
      <joint name="side_joint" type="fixed"><parent link="root"/><child link="side"/></joint>
      <joint name="c" type="continuous"><parent link="mount"/><child link="tool"/></joint></robot>)";
    urdf::Model model;
    ASSERT_TRUE(model.initString(xml));
    std::vector<std::string> names;
    EXPECT_EQ(industrial_utils::findChainJointNames(model.getRoot(), true, names), parent == "arm");
    if (parent == "arm")
    {
      EXPECT_EQ(names, (std::vector<std::string>{"b", "c"}));
    }
    else
    {
      EXPECT_TRUE(names.empty());
    }
  }
}

TEST(Parameters, LimitsAndNoAxes)
{
  rclcpp::init(0, nullptr);
  {
    auto node = rclcpp::Node::make_shared("limits");
    const std::string xml = R"(<robot name="r"><link name="root"/><link name="arm"/>
      <joint name="a" type="continuous"><parent link="root"/><child link="arm"/>
      <limit effort="1" velocity="2"/></joint></robot>)";
    node->declare_parameter("model", xml);
    node->declare_parameter("names", std::vector<std::string>{"a", "", "a"});
    std::vector<std::string> names;
    EXPECT_FALSE(industrial_utils::param::getJointNames(node, "names", "model", names));
    EXPECT_TRUE(industrial_utils::param::getJointNames(node, "other", "model", names));
    EXPECT_EQ(names, (std::vector<std::string>{"a"}));
    std::map<std::string, double> limits;
    EXPECT_TRUE(industrial_utils::param::getJointVelocityLimits(node, "model", limits));
    EXPECT_EQ(limits.at("a"), 2.0);
    node->set_parameter(rclcpp::Parameter("model", "<robot name='fixed'><link name='root'/></robot>"));
    EXPECT_FALSE(industrial_utils::param::getJointNames(node, "other", "model", names));
    EXPECT_TRUE(names.empty());
  }
  rclcpp::shutdown();
}
