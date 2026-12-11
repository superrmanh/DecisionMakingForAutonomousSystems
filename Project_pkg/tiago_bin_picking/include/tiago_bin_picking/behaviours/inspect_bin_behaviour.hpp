#ifndef INSPECT_BIN_BEHAVIOUR_HPP
#define INSPECT_BIN_BEHAVIOUR_HPP

#include <behaviortree_ros2/bt_service_node.hpp>

#include "bin_picking_interfaces/srv/inspect_bin.hpp"

using namespace BT;

/**
 * Observes a bin with the head camera, tracks its parts and updates the knowledge base (bin_picking_perception).
 */
class InspectBinBehaviour : public RosServiceNode<bin_picking_interfaces::srv::InspectBin>
{
public:
    InspectBinBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params);

    /**
     * Sets the ports of the behaviour:
     * - Input ports:
     *     * service_name (std::string)
     *     * bin_name (std::string)
     * - Output ports:
     *     * part_count (int): parts seen in the bin
     */
    static PortsList providedPorts();

    bool setRequest(Request::SharedPtr& request) override;
    NodeStatus onResponseReceived(const Response::SharedPtr& response) override;
    NodeStatus onFailure(ServiceNodeErrorCode error) override;
};

#endif
