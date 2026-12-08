#include "tiago_bin_picking/behaviours/back_up_behaviour.hpp"
#include <behaviortree_ros2/plugins.hpp>

BackUpBehaviour::BackUpBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params)
: Nav2ActionBehaviour<nav2_msgs::action::BackUp>(name, conf, params) {}

PortsList BackUpBehaviour::providedPorts()
{
    return providedBasicPorts({ InputPort<double>("distance_m", 0.5, "Distance to drive backwards"),
                                InputPort<double>("speed", 0.1, "Speed (m/s)"),
                                InputPort<double>("time_allowance_s", 30.0, "Maximum duration of the motion") });
}

bool BackUpBehaviour::make_goal(Goal& goal)
{
    double distance_m, speed, time_allowance_s;
    this->getInput("distance_m", distance_m);
    this->getInput("speed", speed);
    this->getInput("time_allowance_s", time_allowance_s);
    goal.target.x = distance_m;
    goal.speed = static_cast<float>(speed);
    goal.time_allowance = rclcpp::Duration::from_seconds(time_allowance_s);
    return true;
}

CreateRosNodePlugin(BackUpBehaviour, "BackUpBehaviour");
