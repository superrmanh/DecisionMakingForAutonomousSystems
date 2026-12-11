#ifndef PLACE_PART_BEHAVIOUR_HPP
#define PLACE_PART_BEHAVIOUR_HPP

#include <behaviortree_ros2/bt_action_node.hpp>

#include "bin_picking_interfaces/action/place_part.hpp"

using namespace BT;

/**
 * Releases the held part over the emptiest region of a bin (bin_picking_manipulation, PlacePart action).
 */
class PlacePartBehaviour : public RosActionNode<bin_picking_interfaces::action::PlacePart>
{
public:
    PlacePartBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params);

    /**
     * Sets the ports of the behaviour:
     * - Input ports:
     *     * action_name (std::string)
     *     * bin_name (std::string)
     */
    static PortsList providedPorts();

    bool setGoal(Goal& goal) override;
    NodeStatus onResultReceived(const WrappedResult& result) override;
    NodeStatus onFailure(ActionNodeErrorCode error) override;
};

#endif
