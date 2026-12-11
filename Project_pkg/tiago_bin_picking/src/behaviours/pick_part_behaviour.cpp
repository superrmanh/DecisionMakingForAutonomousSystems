#include "tiago_bin_picking/behaviours/pick_part_behaviour.hpp"
#include <behaviortree_ros2/plugins.hpp>

PickPartBehaviour::PickPartBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params)
: RosActionNode<bin_picking_interfaces::action::PickPart>(name, conf, params) {}

PortsList PickPartBehaviour::providedPorts()
{
    return providedBasicPorts({ InputPort<std::string>("part_name"), InputPort<std::string>("bin_name") });
}

bool PickPartBehaviour::setGoal(Goal& goal)
{
    return this->getInput("part_name", goal.part_name) && this->getInput("bin_name", goal.bin_name);
}

NodeStatus PickPartBehaviour::onResultReceived(const WrappedResult& result)
{
    const bool succeeded = result.code == rclcpp_action::ResultCode::SUCCEEDED && result.result->success;
    RCLCPP_INFO(this->logger(), "[%s] %s", this->name().c_str(), result.result->message.c_str());
    return succeeded ? NodeStatus::SUCCESS : NodeStatus::FAILURE;
}

NodeStatus PickPartBehaviour::onFailure(ActionNodeErrorCode error)
{
    RCLCPP_ERROR(this->logger(), "[%s] %s", this->name().c_str(), toStr(error));
    return NodeStatus::FAILURE;
}

CreateRosNodePlugin(PickPartBehaviour, "PickPartBehaviour");
