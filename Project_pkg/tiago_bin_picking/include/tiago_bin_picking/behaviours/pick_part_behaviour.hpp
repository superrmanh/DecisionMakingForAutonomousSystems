#ifndef PICK_PART_BEHAVIOUR_HPP
#define PICK_PART_BEHAVIOUR_HPP

#include <behaviortree_ros2/bt_action_node.hpp>

#include "bin_picking_interfaces/action/pick_part.hpp"

using namespace BT;

/**
 * Grasps a part from a bin and lifts it out (bin_picking_manipulation, PickPart action).
 */
class PickPartBehaviour : public RosActionNode<bin_picking_interfaces::action::PickPart>
{
public:
    PickPartBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params);

    /**
     * Sets the ports of the behaviour:
     * - Input ports:
     *     * action_name (std::string)
     *     * part_name (std::string)
     *     * bin_name (std::string)
     */
    static PortsList providedPorts();

    bool setGoal(Goal& goal) override;
    NodeStatus onResultReceived(const WrappedResult& result) override;
    NodeStatus onFailure(ActionNodeErrorCode error) override;
};

#endif
