#include "tiago_bin_picking/behaviours/move_arm_behaviour.hpp"
#include <behaviortree_ros2/plugins.hpp>

MoveArmBehaviour::MoveArmBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params)
: RosActionNode<bin_picking_interfaces::action::MoveArm>(name, conf, params) {}

PortsList MoveArmBehaviour::providedPorts()
{
    return providedBasicPorts({ InputPort<std::string>("pose_name"), InputPort<std::string>("look_at", "", "TF frame the head turns to") });
}

bool MoveArmBehaviour::setGoal(Goal& goal)
{
    this->getInput("look_at", goal.look_at);
    return static_cast<bool>(this->getInput("pose_name", goal.pose_name));
}

NodeStatus MoveArmBehaviour::onResultReceived(const WrappedResult& result)
{
    const bool succeeded = result.code == rclcpp_action::ResultCode::SUCCEEDED && result.result->success;
    RCLCPP_INFO(this->logger(), "[%s] %s", this->name().c_str(), result.result->message.c_str());
    return succeeded ? NodeStatus::SUCCESS : NodeStatus::FAILURE;
}

NodeStatus MoveArmBehaviour::onFailure(ActionNodeErrorCode error)
{
    RCLCPP_ERROR(this->logger(), "[%s] %s", this->name().c_str(), toStr(error));
    return NodeStatus::FAILURE;
}

CreateRosNodePlugin(MoveArmBehaviour, "MoveArmBehaviour");
