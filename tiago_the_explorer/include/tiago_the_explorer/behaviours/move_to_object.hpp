#ifndef MOVE_TO_OBJECT_HPP
#define MOVE_TO_OBJECT_HPP

#include <behaviortree_cpp/action_node.h>
#include <behaviortree_ros2/ros_node_params.hpp>
#include <chrono>

#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2/exceptions.h>

#include <geometry_msgs/msg/pose_stamped.hpp>

using namespace BT;

/*
note forself: the file list the parts which MoveToObject has, 
wayt to send a goal
way to send where things are, the goal itself 
*/


class MoveToObject : public StatefulActionNode
{
public:
    MoveToObject(const std::string& name, const NodeConfig& conf, const RosNodeParams& params);
    static PortsList providedPorts();

    NodeStatus onStart() override;
    NodeStatus onRunning() override;
    void onHalted() override;

private:
    rclcpp::Node::SharedPtr node;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_publisher;
    std::unique_ptr<tf2_ros::Buffer> tf_buffer;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener;

    geometry_msgs::msg::PoseStamped goal_pose;
    double goal_tolerance_m = 0.3;
    std::chrono::steady_clock::time_point last_goal_time;
};

#endif