#include "tiago_the_explorer/behaviours/move_to_object.hpp"
#include <behaviortree_ros2/plugins.hpp>
#include <cmath>
#include <thread>
#include <chrono>

/*
This file was done with help of agentic AI, just to fix some minor details i.e. if i missed something, did something wrong and check whether the task had been completed correctly
It was also done to refurbish the code, all comments are made by me
*/

// Create the constructor
MoveToObject::MoveToObject(const std::string& name, const NodeConfig& conf, const RosNodeParams& params)
: StatefulActionNode(name, conf), node(params.nh)
{
    // read topics and the tolerance from xml
    std::string goal_topic = "/goal_pose";
    this->getInput("goal_topic", goal_topic);
    this->getInput("goal_tolerance_m", this->goal_tolerance_m);

    // Create the publisher
    this->goal_publisher = this->node->create_publisher<geometry_msgs::msg::PoseStamped>(goal_topic, 10);
    this->tf_buffer = std::make_unique<tf2_ros::Buffer>(this->node->get_clock());
    this->tf_listener = std::make_shared<tf2_ros::TransformListener>(*this->tf_buffer);
}


// This tells the tree which xml attributes the behaviour accepts and their tpes
PortsList MoveToObject::providedPorts()
{
    return { InputPort<std::string>("target_object"),
             InputPort<std::string>("goal_topic"),
             InputPort<double>("goal_tolerance_m") };
}


NodeStatus MoveToObject::onStart()
{
    const rclcpp::Logger logger = this->node->get_logger();

    // Read what object got picked
    std::string target_object;
    this->getInput("target_object", target_object);

    // declare a variable
    geometry_msgs::msg::TransformStamped object_tf;

    try
    {
        object_tf = this->tf_buffer->lookupTransform("map", target_object, tf2::TimePointZero);
    }
    catch (const tf2::TransformException& ex)
    {
        RCLCPP_ERROR(logger, "No saved pose for %s", target_object.c_str());
        return NodeStatus::FAILURE;
    }

    this->goal_pose.header.frame_id = "map";
    this->goal_pose.header.stamp = this->node->get_clock()->now();
    this->goal_pose.pose.position.x = object_tf.transform.translation.x;
    this->goal_pose.pose.position.y = object_tf.transform.translation.y;
    this->goal_pose.pose.orientation = object_tf.transform.rotation;

    this->goal_publisher->publish(this->goal_pose);
    this->last_goal_time = std::chrono::steady_clock::now();
    this->emitWakeUpSignal();
    RCLCPP_INFO(logger, "Going to %s", target_object.c_str());
    

    return NodeStatus::RUNNING;
}

NodeStatus MoveToObject::onRunning()
{
    geometry_msgs::msg::TransformStamped robot_tf;
    try
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        this->emitWakeUpSignal();
        robot_tf = this->tf_buffer->lookupTransform("map", "base_link", tf2::TimePointZero);
    }
    catch (const tf2::TransformException& ex)
    {
        RCLCPP_WARN(this->node->get_logger(), "TF failed: %s", ex.what());
        return NodeStatus::RUNNING;
    }

    const double dx = this->goal_pose.pose.position.x - robot_tf.transform.translation.x;
    const double dy = this->goal_pose.pose.position.y - robot_tf.transform.translation.y;
    const double distance = std::hypot(dx, dy);
    RCLCPP_INFO(this->node->get_logger(), "Distance to goal: %.2f", distance);
    if (distance < this->goal_tolerance_m)
        return NodeStatus::SUCCESS;


    if (std::chrono::steady_clock::now() - this->last_goal_time > std::chrono::seconds(5))
    {
        this->goal_pose.header.stamp = this->node->get_clock()->now();
        this->goal_publisher->publish(this->goal_pose);
        this->last_goal_time = std::chrono::steady_clock::now();
    }   


    return NodeStatus::RUNNING;
}

void MoveToObject::onHalted()
{
}

CreateRosNodePlugin(MoveToObject, "MoveToObject");