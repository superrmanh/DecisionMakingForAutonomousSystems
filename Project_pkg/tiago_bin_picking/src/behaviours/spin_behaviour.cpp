#include "tiago_bin_picking/behaviours/spin_behaviour.hpp"
#include <behaviortree_ros2/plugins.hpp>

SpinBehaviour::SpinBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params)
: Nav2ActionBehaviour<nav2_msgs::action::Spin>(name, conf, params) {}

PortsList SpinBehaviour::providedPorts()
{
    return providedBasicPorts({ InputPort<double>("angle_rad", 6.28, "Rotation, positive counterclockwise"),
                                InputPort<double>("time_allowance_s", 60.0, "Maximum duration of the rotation") });
}

bool SpinBehaviour::make_goal(Goal& goal)
{
    double angle_rad, time_allowance_s;
    this->getInput("angle_rad", angle_rad);
    this->getInput("time_allowance_s", time_allowance_s);
    goal.target_yaw = static_cast<float>(angle_rad);
    goal.time_allowance = rclcpp::Duration::from_seconds(time_allowance_s);
    return true;
}

CreateRosNodePlugin(SpinBehaviour, "SpinBehaviour");
