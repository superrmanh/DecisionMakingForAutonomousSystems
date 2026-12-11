#include "tiago_bin_picking/behaviours/next_waypoint_behaviour.hpp"
#include <behaviortree_ros2/plugins.hpp>

#include <cmath>
#include <sstream>

NextWaypointBehaviour::NextWaypointBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params)
: SyncActionNode(name, conf), node(params.nh), next_index(0)
{
    std::string waypoints_str;
    this->getInput("waypoints", waypoints_str);

    std::stringstream waypoint_stream(waypoints_str);
    for (std::string waypoint; std::getline(waypoint_stream, waypoint, ';');)
    {
        std::array<double, 3> values{0.0, 0.0, 0.0};
        std::stringstream value_stream(waypoint);
        std::size_t count = 0;
        for (std::string value; count < 3 && std::getline(value_stream, value, ',');)
        {
            values[count++] = std::stod(value);
        }
        if (count >= 2)
        {
            this->waypoints.push_back(values);
        }
    }
    RCLCPP_INFO(this->node->get_logger(), "[next_waypoint] Patrol with %zu waypoints", this->waypoints.size());
}

PortsList NextWaypointBehaviour::providedPorts()
{
    return { InputPort<std::string>("waypoints"),
             InputPort<std::string>("frame_id", "map", "Frame of the waypoints"),
             OutputPort<geometry_msgs::msg::PoseStamped>("goal") };
}

NodeStatus NextWaypointBehaviour::tick()
{
    if (this->waypoints.empty())
    {
        return NodeStatus::FAILURE;
    }

    const auto &waypoint = this->waypoints[this->next_index];
    this->next_index = (this->next_index + 1) % this->waypoints.size();

    geometry_msgs::msg::PoseStamped goal;
    this->getInput("frame_id", goal.header.frame_id);
    goal.pose.position.x = waypoint[0];
    goal.pose.position.y = waypoint[1];
    goal.pose.orientation.z = std::sin(waypoint[2] / 2.0);
    goal.pose.orientation.w = std::cos(waypoint[2] / 2.0);

    this->setOutput("goal", goal);
    return NodeStatus::SUCCESS;
}

CreateRosNodePlugin(NextWaypointBehaviour, "NextWaypointBehaviour");
