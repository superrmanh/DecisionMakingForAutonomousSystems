#ifndef BACK_UP_BEHAVIOUR_HPP
#define BACK_UP_BEHAVIOUR_HPP

#include "nav2_msgs/action/back_up.hpp"

#include "tiago_bin_picking/nav2_action_behaviour.hpp"

using namespace BT;

/**
 * Drives the base straight backwards with the Nav2 BackUp action.
 */
class BackUpBehaviour : public Nav2ActionBehaviour<nav2_msgs::action::BackUp>
{
public:
    BackUpBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params);

    /**
     * Sets the ports of the behaviour:
     * - Input ports:
     *     * action_name (std::string)
     *     * distance_m (double)
     *     * speed (double): m/s
     *     * time_allowance_s (double)
     */
    static PortsList providedPorts();

protected:
    bool make_goal(Goal& goal) override;
};

#endif
