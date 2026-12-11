#ifndef SPIN_BEHAVIOUR_HPP
#define SPIN_BEHAVIOUR_HPP

#include "nav2_msgs/action/spin.hpp"

#include "tiago_bin_picking/nav2_action_behaviour.hpp"

using namespace BT;

/**
 * Turns the base on the spot with the Nav2 Spin action, e.g. to map the surroundings at start-up
 * (the laser only covers the front of the robot).
 */
class SpinBehaviour : public Nav2ActionBehaviour<nav2_msgs::action::Spin>
{
public:
    SpinBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params);

    /**
     * Sets the ports of the behaviour:
     * - Input ports:
     *     * action_name (std::string)
     *     * angle_rad (double): rotation, positive counterclockwise
     *     * time_allowance_s (double)
     */
    static PortsList providedPorts();

protected:
    bool make_goal(Goal& goal) override;
};

#endif
