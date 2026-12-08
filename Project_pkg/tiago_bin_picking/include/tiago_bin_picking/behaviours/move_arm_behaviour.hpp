#ifndef MOVE_ARM_BEHAVIOUR_HPP
#define MOVE_ARM_BEHAVIOUR_HPP

#include <behaviortree_ros2/bt_action_node.hpp>

#include "bin_picking_interfaces/action/move_arm.hpp"

using namespace BT;

/**
 * Moves the arm and torso to a named configuration (bin_picking_manipulation, MoveArm action).
 */
class MoveArmBehaviour : public RosActionNode<bin_picking_interfaces::action::MoveArm>
{
public:
    MoveArmBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params);

    /**
     * Sets the ports of the behaviour:
     * - Input ports:
     *     * action_name (std::string)
     *     * pose_name (std::string): named configuration (e.g. home, observe)
     *     * look_at (std::string): optional TF frame the head turns to
     */
    static PortsList providedPorts();

    bool setGoal(Goal& goal) override;
    NodeStatus onResultReceived(const WrappedResult& result) override;
    NodeStatus onFailure(ActionNodeErrorCode error) override;
};

#endif
