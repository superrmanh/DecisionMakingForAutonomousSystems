#include "tiago_bin_picking/behaviours/query_fluent_behaviour.hpp"
#include <behaviortree_ros2/plugins.hpp>

QueryFluentBehaviour::QueryFluentBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params)
: RosServiceNode<robot_swiss_knife_msgs::srv::GetFluentAssertions>(name, conf, params) {}

PortsList QueryFluentBehaviour::providedPorts()
{
    return providedBasicPorts({ InputPort<std::string>("fluent_name"), InputPort<std::string>("value", "true", "Value the fluent must have"), OutputPort<std::string>("object") });
}

bool QueryFluentBehaviour::setRequest(Request::SharedPtr& request)
{
    return static_cast<bool>(this->getInput("fluent_name", request->name));
}

NodeStatus QueryFluentBehaviour::onResponseReceived(const Response::SharedPtr& response)
{
    std::string value;
    this->getInput("value", value);
    for (const auto &fluent : response->fluents)
    {
        if (fluent.value == value && !fluent.params.empty())
        {
            this->setOutput("object", fluent.params.front().value);
            return NodeStatus::SUCCESS;
        }
    }
    return NodeStatus::FAILURE;
}

NodeStatus QueryFluentBehaviour::onFailure(ServiceNodeErrorCode error)
{
    RCLCPP_ERROR(this->logger(), "[%s] %s", this->name().c_str(), toStr(error));
    return NodeStatus::FAILURE;
}

CreateRosNodePlugin(QueryFluentBehaviour, "QueryFluentBehaviour");
