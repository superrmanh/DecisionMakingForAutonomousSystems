#ifndef DRIVE_TO_OBJECT_HPP
#define DRIVE_TO_OBJECT_HPP

#include <behaviortree_cpp/action_node.h>
#include <behaviortree_ros2/ros_node_params.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2/exceptions.h>
#include <geometry_msgs/msg/twist.hpp>

using namespace BT;

class DriveToObject : public StatefulActionNode
{
public:
    DriveToObject(const std::string& name, const NodeConfig& conf, const RosNodeParams& params);
    static PortsList providedPorts();

    NodeStatus onStart() override;
    NodeStatus onRunning() override;
    void onHalted() override;

private:
    void stop();

    rclcpp::Node::SharedPtr node;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_publisher;
    std::unique_ptr<tf2_ros::Buffer> tf_buffer;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener;

    double goal_x = 0.0;
    double goal_y = 0.0;
    double goal_tolerance_m = 0.3;
};

#endif