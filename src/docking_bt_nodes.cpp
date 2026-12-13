// Copyright 2026 TU Dortmund University
// SPDX-License-Identifier: Apache-2.0

// Behaviour tree nodes for backing into an AprilTag dock (robochief_nav2_bringup docking.xml).
//   StagingPose  action: goal (the dock: at the tag, yaw = the way the dock faces = the docked
//                robot's heading) -> staging pose `distance` in front of it, same heading.
//   TagWithin    condition: SUCCESS if the tag was seen within the last max_age s and is at most
//                `distance` behind the robot's rear edge. With a large distance: "is the tag in view?"
//   NewGoals     decorator (navigate_through_poses.xml): ticks its child once, and again when `goals` is a
//                new list. Nav2's GoalUpdatedController also fires when RemovePassedGoals drops a
//                waypoint: the path would be planned anew from mid-corner, cutting it.
// The tag's pose at its image's time is carried to now over the odometry, so neither the detection's
// delay nor (with a larger max_age) a tag lost in the last centimetres spoils the distance.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "behaviortree_cpp_v3/bt_factory.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"

namespace robochief_nav2_plugins
{
class StagingPose : public BT::SyncActionNode
{
public:
  using BT::SyncActionNode::SyncActionNode;
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<geometry_msgs::msg::PoseStamped>("goal"),
      BT::InputPort<double>("distance", 1.0, "base_link to the dock (m)"),
      BT::OutputPort<geometry_msgs::msg::PoseStamped>("staging")};
  }
  BT::NodeStatus tick() override
  {
    geometry_msgs::msg::PoseStamped p;
    double d = 1.0;
    if (!getInput("goal", p) || !getInput("distance", d)) {return BT::NodeStatus::FAILURE;}
    const double yaw = tf2::getYaw(p.pose.orientation);
    p.pose.position.x += d * std::cos(yaw);
    p.pose.position.y += d * std::sin(yaw);
    setOutput("staging", p);
    return BT::NodeStatus::SUCCESS;
  }
};

class TagWithin : public BT::ConditionNode
{
public:
  TagWithin(const std::string & name, const BT::NodeConfiguration & conf)
  : BT::ConditionNode(name, conf)
  {
    node_ = conf.blackboard->get<rclcpp::Node::SharedPtr>("node");
    tf_ = conf.blackboard->get<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer");
  }
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<double>("distance", "m from the robot's rear edge to the tag"),
      BT::InputPort<double>("rear_edge", 0.22, "m from base_link to the rear edge (body radius)"),
      BT::InputPort<double>("max_age", 0.5, "s since the tag was last seen"),
      BT::InputPort<std::string>("tag_frame", "dock_tag", ""),
      BT::InputPort<std::string>("camera_frame", "camera_color_optical_frame", ""),
      BT::InputPort<std::string>("odom_frame", "odom", ""),
      BT::InputPort<std::string>("base_frame", "base_link", "")};
  }
  BT::NodeStatus tick() override
  {
    double distance = 0, rear = 0.22, max_age = 0.5;
    std::string tag, cam, odom, base;
    if (!getInput("distance", distance)) {throw BT::RuntimeError("TagWithin: no distance");}
    getInput("rear_edge", rear); getInput("max_age", max_age);
    getInput("tag_frame", tag); getInput("camera_frame", cam);
    getInput("odom_frame", odom); getInput("base_frame", base);
    try {
      const rclcpp::Time seen(tf_->lookupTransform(cam, tag, tf2::TimePointZero).header.stamp, RCL_ROS_TIME);
      const double age = (node_->now() - seen).seconds();
      if (age > max_age) {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000, "%s: tag not seen for %.1f s", name().c_str(), age);
        return BT::NodeStatus::FAILURE;
      }
      const auto t = tf_->lookupTransform(
        base, tf2::TimePointZero, tag, tf2_ros::fromMsg(seen), odom,
        std::chrono::milliseconds(200));     // the image can be a few ms newer than the odometry
      const double gap = -t.transform.translation.x - rear;
      if (gap > distance) {return BT::NodeStatus::FAILURE;}
      if (distance < 1.0) {
        RCLCPP_INFO(node_->get_logger(), "%s: tag %.3f m behind the rear edge, %.3f m to the side, seen %.2f s ago",
          name().c_str(), gap, t.transform.translation.y, age);
      }
      return BT::NodeStatus::SUCCESS;
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000, "%s: %s", name().c_str(), e.what());
      return BT::NodeStatus::FAILURE;
    }
  }

private:
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
};

class NewGoals : public BT::DecoratorNode
{
  using Goals = std::vector<geometry_msgs::msg::PoseStamped>;

public:
  using BT::DecoratorNode::DecoratorNode;
  static BT::PortsList providedPorts() {return {BT::InputPort<Goals>("goals")};}
  BT::NodeStatus tick() override
  {
    Goals g;
    getInput("goals", g);
    // only shortened from the front: the same goals
    const bool same = g.size() <= goals_.size() && std::equal(g.rbegin(), g.rend(), goals_.rbegin());
    const bool run = status() == BT::NodeStatus::IDLE || !same || child_node_->status() == BT::NodeStatus::RUNNING;
    goals_ = g;
    setStatus(BT::NodeStatus::RUNNING);
    return run ? child_node_->executeTick() : BT::NodeStatus::RUNNING;
  }

private:
  Goals goals_;
};
}  // namespace robochief_nav2_plugins

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<robochief_nav2_plugins::StagingPose>("StagingPose");
  factory.registerNodeType<robochief_nav2_plugins::TagWithin>("TagWithin");
  factory.registerNodeType<robochief_nav2_plugins::NewGoals>("NewGoals");
}
