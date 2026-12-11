#ifndef STORE_OBJECT_POSES_BEHAVIOUR_HPP
#define STORE_OBJECT_POSES_BEHAVIOUR_HPP

#include <map>

#include <behaviortree_cpp/action_node.h>
#include <behaviortree_ros2/ros_node_params.hpp>

#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2/exceptions.h>
#include <tf2/LinearMath/Transform.h>

#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>

#include "tiago_bin_picking/msg/object.hpp"

using namespace std::placeholders;
using namespace BT;

/**
 * A behaviour that publishes transforms for all visible objects.
 * All transforms are published in the "map" frame (or in the fixed frame given in frame_id).
 *
 * The objects do not move, so their frames are published as static transforms: they stay
 * available to the rest of the system (e.g. the bin inspector) after the robot has left.
 * Object poses come from the simulator (world frame); the pose of the robot in both the world
 * and the map relates the two frames.
 */
class StoreObjectPosesBehaviour : public SyncActionNode
{
public:
    StoreObjectPosesBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params);

    /**
     * Sets the ports of the behaviour:
     * - Input ports:
     *     * visible_objects (std::vector<tiago_bin_picking::msg::Object>)
     *     * objects (std::vector<tiago_bin_picking::msg::Object>): all models, including the robot
     *     * robot_name (std::string): name of the robot model in the simulator
     */
    static PortsList providedPorts();

    NodeStatus tick() override;
private:
    bool get_current_robot_pose();

    rclcpp::Node::SharedPtr node;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener;
    std::unique_ptr<tf2_ros::Buffer> tf_buffer;

    geometry_msgs::msg::TransformStamped transform_stamped;
    geometry_msgs::msg::Pose current_robot_pose;
    std::string frame_id = "map";

    // Shared by every instance of the behaviour in the tree: a single static broadcaster keeps all the
    // object frames published so far (by object name), so the latest pose of each object is the one sent
    inline static std::shared_ptr<tf2_ros::StaticTransformBroadcaster> tf_broadcaster;
    inline static std::map<std::string, geometry_msgs::msg::TransformStamped> object_frames;
};

#endif
