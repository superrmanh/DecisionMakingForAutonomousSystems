#ifndef REASON_BEHAVIOUR_HPP
#define REASON_BEHAVIOUR_HPP

#include <behaviortree_ros2/bt_service_node.hpp>

#include "std_srvs/srv/trigger.hpp"

using namespace BT;

/**
 * Runs the Prolog reasoner, which writes the derived facts (isFull, isTargetBin, free, ...) to the knowledge base.
 */
class ReasonBehaviour : public RosServiceNode<std_srvs::srv::Trigger>
{
public:
    ReasonBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params);

    /**
     * Sets the ports of the behaviour:
     * - Input ports:
     *     * service_name (std::string)
     */
    static PortsList providedPorts();

    bool setRequest(Request::SharedPtr& request) override;
    NodeStatus onResponseReceived(const Response::SharedPtr& response) override;
    NodeStatus onFailure(ServiceNodeErrorCode error) override;
};

#endif
