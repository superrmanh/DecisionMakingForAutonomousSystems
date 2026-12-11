#ifndef SELECT_PART_BEHAVIOUR_HPP
#define SELECT_PART_BEHAVIOUR_HPP

#include <behaviortree_ros2/bt_service_node.hpp>

#include "bin_picking_interfaces/srv/select_part.hpp"

using namespace BT;

/**
 * Asks the part selector which part of a bin to pick next; fails when no part can be picked.
 */
class SelectPartBehaviour : public RosServiceNode<bin_picking_interfaces::srv::SelectPart>
{
public:
    SelectPartBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params);

    /**
     * Sets the ports of the behaviour:
     * - Input ports:
     *     * service_name (std::string)
     *     * bin_name (std::string)
     * - Output ports:
     *     * part_name (std::string): part to pick next
     */
    static PortsList providedPorts();

    bool setRequest(Request::SharedPtr& request) override;
    NodeStatus onResponseReceived(const Response::SharedPtr& response) override;
    NodeStatus onFailure(ServiceNodeErrorCode error) override;
};

#endif
