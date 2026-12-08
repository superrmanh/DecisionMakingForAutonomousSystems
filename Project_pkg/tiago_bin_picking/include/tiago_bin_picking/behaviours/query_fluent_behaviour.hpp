#ifndef QUERY_FLUENT_BEHAVIOUR_HPP
#define QUERY_FLUENT_BEHAVIOUR_HPP

#include <behaviortree_ros2/bt_service_node.hpp>

#include "robot_swiss_knife_msgs/srv/get_fluent_assertions.hpp"

using namespace BT;

/**
 * Looks up in the knowledge base the object for which a unary fluent has a given value (e.g. the target bin).
 */
class QueryFluentBehaviour : public RosServiceNode<robot_swiss_knife_msgs::srv::GetFluentAssertions>
{
public:
    QueryFluentBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params);

    /**
     * Sets the ports of the behaviour:
     * - Input ports:
     *     * service_name (std::string)
     *     * fluent_name (std::string): e.g. isTargetBin
     *     * value (std::string): value the fluent must have (default true)
     * - Output ports:
     *     * object (std::string): object of the first fluent with that value
     */
    static PortsList providedPorts();

    bool setRequest(Request::SharedPtr& request) override;
    NodeStatus onResponseReceived(const Response::SharedPtr& response) override;
    NodeStatus onFailure(ServiceNodeErrorCode error) override;
};

#endif
