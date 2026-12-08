#include "tiago_bin_picking/behaviours/reason_behaviour.hpp"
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

ReasonBehaviour::ReasonBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params)
: RosServiceNode<std_srvs::srv::Trigger>(name, conf, with_timeout(params)) {}

PortsList ReasonBehaviour::providedPorts()
{
    return providedBasicPorts({  });
}

bool ReasonBehaviour::setRequest(Request::SharedPtr& request)
{
    (void)request;
    return true;
}

NodeStatus ReasonBehaviour::onResponseReceived(const Response::SharedPtr& response)
{
    RCLCPP_INFO(this->logger(), "[%s] %s", this->name().c_str(), response->message.c_str());
    return response->success ? NodeStatus::SUCCESS : NodeStatus::FAILURE;
}

NodeStatus ReasonBehaviour::onFailure(ServiceNodeErrorCode error)
{
    RCLCPP_ERROR(this->logger(), "[%s] %s", this->name().c_str(), toStr(error));
    return NodeStatus::FAILURE;
}

CreateRosNodePlugin(ReasonBehaviour, "ReasonBehaviour");
