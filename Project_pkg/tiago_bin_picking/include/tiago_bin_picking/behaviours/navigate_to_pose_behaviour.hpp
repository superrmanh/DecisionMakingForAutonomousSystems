#ifndef NAVIGATE_TO_POSE_BEHAVIOUR_HPP
#define NAVIGATE_TO_POSE_BEHAVIOUR_HPP

#include <geometry_msgs/msg/pose_stamped.hpp>
#include "nav2_msgs/action/navigate_to_pose.hpp"

#include "tiago_bin_picking/nav2_action_behaviour.hpp"

using namespace BT;

/**
 * Sends the base to a pose with the Nav2 NavigateToPose action.
 */
class NavigateToPoseBehaviour : public Nav2ActionBehaviour<nav2_msgs::action::NavigateToPose>
{
public:
    NavigateToPoseBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params);

    /**
     * Sets the ports of the behaviour:
     * - Input ports:
     *     * action_name (std::string)
     *     * goal (geometry_msgs::msg::PoseStamped)
     */
    static PortsList providedPorts();

protected:
    bool make_goal(Goal& goal) override;
};

#endif
