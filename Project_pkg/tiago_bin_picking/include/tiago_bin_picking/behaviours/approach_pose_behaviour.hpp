#ifndef APPROACH_POSE_BEHAVIOUR_HPP
#define APPROACH_POSE_BEHAVIOUR_HPP

#include <behaviortree_cpp/action_node.h>
#include <behaviortree_ros2/ros_node_params.hpp>

#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2/exceptions.h>

#include <geometry_msgs/msg/pose_stamped.hpp>

using namespace BT;

/**
 * Computes a base pose in front of an object, facing it: at standoff_m from the object frame,
 * on the side of the object (along its y axis, i.e. facing the long side of a bin) that is
 * nearest to the robot.
 */
class ApproachPoseBehaviour : public SyncActionNode
{
public:
    ApproachPoseBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params);

    /**
     * Sets the ports of the behaviour:
     * - Input ports:
     *     * object_frame (std::string)
     *     * standoff_m (double): distance from the object frame to the base
     * - Output ports:
     *     * goal (geometry_msgs::msg::PoseStamped): base pose in the map frame
     */
    static PortsList providedPorts();

    NodeStatus tick() override;
private:
    rclcpp::Node::SharedPtr node;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener;
    std::unique_ptr<tf2_ros::Buffer> tf_buffer;
};

#endif
