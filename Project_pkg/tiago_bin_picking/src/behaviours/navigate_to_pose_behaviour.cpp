#include "tiago_bin_picking/behaviours/navigate_to_pose_behaviour.hpp"
#include <behaviortree_ros2/plugins.hpp>

NavigateToPoseBehaviour::NavigateToPoseBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params)
: Nav2ActionBehaviour<nav2_msgs::action::NavigateToPose>(name, conf, params) {}

PortsList NavigateToPoseBehaviour::providedPorts()
{
    return providedBasicPorts({ InputPort<geometry_msgs::msg::PoseStamped>("goal") });
}

bool NavigateToPoseBehaviour::make_goal(Goal& goal)
{
    if (!this->getInput("goal", goal.pose))
    {
        RCLCPP_ERROR(this->node->get_logger(), "[%s] No goal pose", this->name().c_str());
        return false;
    }
    RCLCPP_INFO(this->node->get_logger(), "[%s] Navigating to (%.2f, %.2f)", this->name().c_str(),
                goal.pose.pose.position.x, goal.pose.pose.position.y);
    return true;
}

CreateRosNodePlugin(NavigateToPoseBehaviour, "NavigateToPoseBehaviour");
