#include "tiago_the_explorer/behaviours/drive_to_object.hpp"
#include <behaviortree_ros2/plugins.hpp>
#include <cmath>
#include <algorithm>
#include <thread>
#include <chrono>

DriveToObject::DriveToObject(const std::string& name, const NodeConfig& conf, const RosNodeParams& params)
: StatefulActionNode(name, conf), node(params.nh)
{
    // This Reads the topics
    //Connects to the wheels
    //tracks position
    std::string cmd_vel_topic = "/mobile_base_controller/cmd_vel_unstamped";
    this->getInput("cmd_vel_topic", cmd_vel_topic);
    this->getInput("goal_tolerance_m", this->goal_tolerance_m);

    this->cmd_vel_publisher = this->node->create_publisher<geometry_msgs::msg::Twist>(cmd_vel_topic, 10);

    this->tf_buffer = std::make_unique<tf2_ros::Buffer>(this->node->get_clock());
    this->tf_listener = std::make_shared<tf2_ros::TransformListener>(*this->tf_buffer);
}

PortsList DriveToObject::providedPorts()
{
    // List of what robot accepts
    return { InputPort<std::string>("target_object"),
             InputPort<std::string>("cmd_vel_topic"),
             InputPort<double>("goal_tolerance_m") };
}

NodeStatus DriveToObject::onStart()
{
    // Read target object
    // Where it is
    // recall the memory of position
    std::string target_object;
    this->getInput("target_object", target_object);

    geometry_msgs::msg::TransformStamped object_tf;
    try
    {
        object_tf = this->tf_buffer->lookupTransform("map", target_object, tf2::TimePointZero);
    }
    catch (const tf2::TransformException& ex)
    {
        RCLCPP_ERROR(this->node->get_logger(), "No saved pose for %s", target_object.c_str());
        return NodeStatus::FAILURE;
    }

    this->goal_x = object_tf.transform.translation.x;
    this->goal_y = object_tf.transform.translation.y;
    this->emitWakeUpSignal();
    return NodeStatus::RUNNING;
}

NodeStatus DriveToObject::onRunning()
{
    geometry_msgs::msg::TransformStamped robot_tf;
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    this->emitWakeUpSignal(); 
    // where robot is
    try
    {
        robot_tf = this->tf_buffer->lookupTransform("map", "base_link", tf2::TimePointZero);
    }
    catch (const tf2::TransformException& ex)
    {
        return NodeStatus::RUNNING;
    }

    // Robot position and heading 
    const double x = robot_tf.transform.translation.x;
    const double y = robot_tf.transform.translation.y;
    const auto& q = robot_tf.transform.rotation;
    const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));

    // Distance to goal
    const double dx = this->goal_x - x;
    const double dy = this->goal_y - y;
    const double distance = std::hypot(dx, dy);

    if (distance < this->goal_tolerance_m)
    {
        this->stop();
        return NodeStatus::SUCCESS;
    }

    // How much the robot must turn, wrapped to [-pi, pi]
    const double heading_error = std::remainder(std::atan2(dy, dx) - yaw, 2.0 * M_PI);

    geometry_msgs::msg::Twist cmd;
    cmd.angular.z = std::clamp(1.0 * heading_error, -0.8, 0.8);    // turn toward goal
    if (std::abs(heading_error) < 0.3)                              // only drive when roughly facing it
        cmd.linear.x = std::clamp(0.5 * distance, 0.0, 0.3);       // slow down near goal
    // send velocity
    this->cmd_vel_publisher->publish(cmd);
    return NodeStatus::RUNNING;
}

void DriveToObject::onHalted()
{
    this->stop();
}

void DriveToObject::stop()
{
    this->cmd_vel_publisher->publish(geometry_msgs::msg::Twist());   // all zeros
}

CreateRosNodePlugin(DriveToObject, "DriveToObject");