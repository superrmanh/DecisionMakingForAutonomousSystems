#ifndef NEXT_WAYPOINT_BEHAVIOUR_HPP
#define NEXT_WAYPOINT_BEHAVIOUR_HPP

#include <array>

#include <behaviortree_cpp/action_node.h>
#include <behaviortree_ros2/ros_node_params.hpp>

#include <geometry_msgs/msg/pose_stamped.hpp>

using namespace BT;

/**
 * Patrol: returns the waypoints of a list one after the other, starting again after the last one.
 */
class NextWaypointBehaviour : public SyncActionNode
{
public:
    NextWaypointBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params);

    /**
     * Sets the ports of the behaviour:
     * - Input ports:
     *     * waypoints (std::string): "x,y,yaw;x,y,yaw;..." in the map frame (metres, radians)
     *     * frame_id (std::string)
     * - Output ports:
     *     * goal (geometry_msgs::msg::PoseStamped)
     */
    static PortsList providedPorts();

    NodeStatus tick() override;
private:
    rclcpp::Node::SharedPtr node;
    std::vector<std::array<double, 3>> waypoints;
    std::size_t next_index;
};

#endif
