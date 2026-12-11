#include "tiago_bin_picking/behaviours/place_part_behaviour.hpp"
#include <behaviortree_ros2/plugins.hpp>

PlacePartBehaviour::PlacePartBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params)
: RosActionNode<bin_picking_interfaces::action::PlacePart>(name, conf, params) {}

PortsList PlacePartBehaviour::providedPorts()
{
    return providedBasicPorts({ InputPort<std::string>("bin_name") });
}

bool PlacePartBehaviour::setGoal(Goal& goal)
{
    return static_cast<bool>(this->getInput("bin_name", goal.bin_name));
}

NodeStatus PlacePartBehaviour::onResultReceived(const WrappedResult& result)
{
    const bool succeeded = result.code == rclcpp_action::ResultCode::SUCCEEDED && result.result->success;
    RCLCPP_INFO(this->logger(), "[%s] %s", this->name().c_str(), result.result->message.c_str());
    return succeeded ? NodeStatus::SUCCESS : NodeStatus::FAILURE;
}

NodeStatus PlacePartBehaviour::onFailure(ActionNodeErrorCode error)
{
    RCLCPP_ERROR(this->logger(), "[%s] %s", this->name().c_str(), toStr(error));
    return NodeStatus::FAILURE;
}

CreateRosNodePlugin(PlacePartBehaviour, "PlacePartBehaviour");
