#include "tiago_bin_picking/behaviours/approach_pose_behaviour.hpp"
#include <behaviortree_ros2/plugins.hpp>

#include <cmath>

#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

ApproachPoseBehaviour::ApproachPoseBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params)
: SyncActionNode(name, conf), node(params.nh)
{
    this->tf_buffer = std::make_unique<tf2_ros::Buffer>(this->node->get_clock());
    this->tf_listener = std::make_shared<tf2_ros::TransformListener>(*this->tf_buffer);
}

PortsList ApproachPoseBehaviour::providedPorts()
{
    return { InputPort<std::string>("object_frame"),
             InputPort<double>("standoff_m", 0.85, "Distance from the object frame to the base"),
             OutputPort<geometry_msgs::msg::PoseStamped>("goal") };
}

NodeStatus ApproachPoseBehaviour::tick()
{
    std::string object_frame;
    double standoff_m;
    this->getInput("object_frame", object_frame);
    this->getInput("standoff_m", standoff_m);

    geometry_msgs::msg::TransformStamped object, robot;
    try
    {
        object = this->tf_buffer->lookupTransform("map", object_frame, tf2::TimePointZero, tf2::durationFromSec(2.0));
        robot = this->tf_buffer->lookupTransform("map", "base_footprint", tf2::TimePointZero, tf2::durationFromSec(2.0));
    }
    catch (const tf2::TransformException &ex)
    {
        RCLCPP_ERROR(this->node->get_logger(), "[approach_pose] %s", ex.what());
        return NodeStatus::FAILURE;
    }

    // Horizontal direction of the object y axis
    const auto &q = object.transform.rotation;
    const tf2::Matrix3x3 rotation(tf2::Quaternion(q.x, q.y, q.z, q.w));
    double ax = rotation[0][1], ay = rotation[1][1];
    const double norm = std::hypot(ax, ay);
    if (norm < 1e-6)
    {
        ax = 1.0;
        ay = 0.0;
    }
    else
    {
        ax /= norm;
        ay /= norm;
    }

    // Of the two sides, the one closer to the robot
    const double ox = object.transform.translation.x, oy = object.transform.translation.y;
    const double rx = robot.transform.translation.x, ry = robot.transform.translation.y;
    const double side = ((rx - ox) * ax + (ry - oy) * ay) >= 0.0 ? 1.0 : -1.0;

    geometry_msgs::msg::PoseStamped goal;
    goal.header.frame_id = "map";
    goal.pose.position.x = ox + side * standoff_m * ax;
    goal.pose.position.y = oy + side * standoff_m * ay;
    const double yaw = std::atan2(oy - goal.pose.position.y, ox - goal.pose.position.x);
    goal.pose.orientation.z = std::sin(yaw / 2.0);
    goal.pose.orientation.w = std::cos(yaw / 2.0);

    RCLCPP_INFO(this->node->get_logger(), "[approach_pose] %s: base goal (%.2f, %.2f, %.2f rad)", object_frame.c_str(),
                goal.pose.position.x, goal.pose.position.y, yaw);
    this->setOutput("goal", goal);
    return NodeStatus::SUCCESS;
}

CreateRosNodePlugin(ApproachPoseBehaviour, "ApproachPoseBehaviour");
