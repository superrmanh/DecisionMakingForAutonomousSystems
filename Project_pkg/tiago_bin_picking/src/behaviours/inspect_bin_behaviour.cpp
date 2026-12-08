#include "tiago_bin_picking/behaviours/inspect_bin_behaviour.hpp"
#include <behaviortree_ros2/plugins.hpp>

namespace
{
    // The service may take longer to answer than the default timeout of the tree executor
    RosNodeParams with_timeout(RosNodeParams params)
    {
        params.server_timeout = std::chrono::seconds(60);
        return params;
    }
}

InspectBinBehaviour::InspectBinBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params)
: RosServiceNode<bin_picking_interfaces::srv::InspectBin>(name, conf, with_timeout(params)) {}

PortsList InspectBinBehaviour::providedPorts()
{
    return providedBasicPorts({ InputPort<std::string>("bin_name"), OutputPort<int>("part_count") });
}

bool InspectBinBehaviour::setRequest(Request::SharedPtr& request)
{
    return static_cast<bool>(this->getInput("bin_name", request->bin_name));
}

NodeStatus InspectBinBehaviour::onResponseReceived(const Response::SharedPtr& response)
{
    RCLCPP_INFO(this->logger(), "[%s] %s", this->name().c_str(), response->message.c_str());
    if (!response->success)
    {
        return NodeStatus::FAILURE;
    }
    this->setOutput("part_count", response->part_count);
    return NodeStatus::SUCCESS;
}

NodeStatus InspectBinBehaviour::onFailure(ServiceNodeErrorCode error)
{
    RCLCPP_ERROR(this->logger(), "[%s] %s", this->name().c_str(), toStr(error));
    return NodeStatus::FAILURE;
}

CreateRosNodePlugin(InspectBinBehaviour, "InspectBinBehaviour");
