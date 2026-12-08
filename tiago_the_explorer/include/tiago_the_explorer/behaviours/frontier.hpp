#ifndef FRONTIER_GOAL_HPP
#define FRONTIER_GOAL_HPP

#include <behaviortree_ros2/bt_topic_sub_node.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <chrono>
#include <vector>
#include <utility>

using namespace BT;

// Picks the nearest frontier (known free cell next to unknown) and sends it to nav2
class FrontierGoal : public RosTopicSubNode<nav_msgs::msg::OccupancyGrid>
{
public:
    FrontierGoal(const std::string& name, const NodeConfig& conf, const RosNodeParams& params);
    static PortsList providedPorts();
    NodeStatus onTick(const std::shared_ptr<nav_msgs::msg::OccupancyGrid>& msg) override;

private:
    rclcpp::Node::SharedPtr node;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_publisher;
    std::unique_ptr<tf2_ros::Buffer> tf_buffer;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener;

    std::shared_ptr<nav_msgs::msg::OccupancyGrid> map;   // newest map
    bool has_goal = false;
    double goal_x = 0.0, goal_y = 0.0;
    std::chrono::steady_clock::time_point goal_time;
    std::vector<std::pair<double, double>> tried;        // goals already sent
};

#endif