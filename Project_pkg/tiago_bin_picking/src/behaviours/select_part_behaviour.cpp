#include "tiago_bin_picking/behaviours/select_part_behaviour.hpp"
#include <behaviortree_ros2/plugins.hpp>

namespace
{
    // The service may take longer to answer than the default timeout of the tree executor
    RosNodeParams with_timeout(RosNodeParams params)
    {
        params.server_timeout = std::chrono::seconds(30);
        return params;
    }
}

SelectPartBehaviour::SelectPartBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params)
: RosServiceNode<bin_picking_interfaces::srv::SelectPart>(name, conf, with_timeout(params)) {}

PortsList SelectPartBehaviour::providedPorts()
{
    return providedBasicPorts({ InputPort<std::string>("bin_name"), OutputPort<std::string>("part_name") });
}

bool SelectPartBehaviour::setRequest(Request::SharedPtr& request)
{
    return static_cast<bool>(this->getInput("bin_name", request->bin_name));
}

NodeStatus SelectPartBehaviour::onResponseReceived(const Response::SharedPtr& response)
{
    RCLCPP_INFO(this->logger(), "[%s] %s", this->name().c_str(), response->message.c_str());
    if (!response->success)
    {
        return NodeStatus::FAILURE;
    }
    this->setOutput("part_name", response->part_name);
    return NodeStatus::SUCCESS;
}

NodeStatus SelectPartBehaviour::onFailure(ServiceNodeErrorCode error)
{
    RCLCPP_ERROR(this->logger(), "[%s] %s", this->name().c_str(), toStr(error));
    return NodeStatus::FAILURE;
}

CreateRosNodePlugin(SelectPartBehaviour, "SelectPartBehaviour");
