#include "tiago_bin_picking/behaviours/store_object_poses_behaviour.hpp"
#include <behaviortree_ros2/plugins.hpp>

#include <set>
#include <sstream>

namespace
{
    tf2::Transform to_tf(const geometry_msgs::msg::Pose &pose)
    {
        return tf2::Transform(tf2::Quaternion(pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w),
                              tf2::Vector3(pose.position.x, pose.position.y, pose.position.z));
    }
}

StoreObjectPosesBehaviour::StoreObjectPosesBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params)
: SyncActionNode(name, conf), node(params.nh)
{
    this->tf_buffer = std::make_unique<tf2_ros::Buffer>(this->node->get_clock());
    this->tf_listener = std::make_shared<tf2_ros::TransformListener>(*this->tf_buffer);
    if (!tf_broadcaster)
    {
        tf_broadcaster = std::make_shared<tf2_ros::StaticTransformBroadcaster>(*this->node);
    }
}

PortsList StoreObjectPosesBehaviour::providedPorts()
{
    return { InputPort<std::vector<tiago_bin_picking::msg::Object>>("visible_objects"),
             InputPort<std::vector<tiago_bin_picking::msg::Object>>("objects"),
             InputPort<std::string>("robot_name", "tiago", "Name of the robot model in the simulator"),
             InputPort<std::string>("frame_id", "map", "Fixed frame in which the object frames are published"),
             InputPort<std::string>("object_names", "", "Only these objects are stored (separated by ;); all of them when empty") };
}

NodeStatus StoreObjectPosesBehaviour::tick()
{
    std::vector<tiago_bin_picking::msg::Object> visible_objects;
    this->getInput("visible_objects", visible_objects);

    ///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
    // TODO: Publish the object locations as transforms in the TF tree (with respect to the map frame).
    ///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

    // Notes:
    // map_T_object = map_T_robot * inverse(world_T_robot) * world_T_object, where map_T_robot comes from TF
    // (localisation) and world_T_robot from the simulator. Without the robot model the map and world frames
    // are taken as equal (the robot starts at the world origin). The same holds for any other fixed frame
    // given in frame_id (e.g. odom, which does not jump when the map is corrected).

    std::vector<tiago_bin_picking::msg::Object> objects;
    std::string robot_name;
    std::string names_str;
    this->getInput("objects", objects);
    this->getInput("robot_name", robot_name);
    this->getInput("frame_id", this->frame_id);
    this->getInput("object_names", names_str);

    std::set<std::string> object_names;
    std::stringstream names_stream(names_str);
    for (std::string name; std::getline(names_stream, name, ';');)
    {
        if (!name.empty()) object_names.insert(name);
    }

    tf2::Transform map_T_world = tf2::Transform::getIdentity();
    const auto robot = std::find_if(objects.begin(), objects.end(),
                                    [&robot_name](const tiago_bin_picking::msg::Object &obj) { return obj.name == robot_name; });
    if (robot != objects.end())
    {
        if (!this->get_current_robot_pose())
        {
            return NodeStatus::FAILURE;
        }
        map_T_world = to_tf(this->current_robot_pose) * to_tf(robot->pose).inverse();
    }

    for (const auto &obj : visible_objects)
    {
        if (!object_names.empty() && object_names.count(obj.name) == 0) continue;

        const tf2::Transform map_T_object = map_T_world * to_tf(obj.pose);

        geometry_msgs::msg::TransformStamped frame;
        frame.header.stamp = this->node->now();
        frame.header.frame_id = this->frame_id;
        frame.child_frame_id = obj.name;
        frame.transform.translation.x = map_T_object.getOrigin().x();
        frame.transform.translation.y = map_T_object.getOrigin().y();
        frame.transform.translation.z = map_T_object.getOrigin().z();
        frame.transform.rotation.x = map_T_object.getRotation().x();
        frame.transform.rotation.y = map_T_object.getRotation().y();
        frame.transform.rotation.z = map_T_object.getRotation().z();
        frame.transform.rotation.w = map_T_object.getRotation().w();

        if (object_frames.count(obj.name) == 0)
        {
            RCLCPP_INFO(this->node->get_logger(), "[store_object_poses] New object frame: %s", obj.name.c_str());
        }
        object_frames[obj.name] = frame;
    }

    // The static broadcaster keeps every frame it was given, so all known objects are sent again
    std::vector<geometry_msgs::msg::TransformStamped> frames;
    for (const auto &[name, frame] : object_frames)
    {
        frames.push_back(frame);
    }
    if (!frames.empty())
    {
        tf_broadcaster->sendTransform(frames);
    }

    ///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

    return NodeStatus::SUCCESS;
}

bool StoreObjectPosesBehaviour::get_current_robot_pose()
{
    try
    {
        this->transform_stamped = this->tf_buffer->lookupTransform(this->frame_id, "base_footprint", tf2::TimePointZero);
        this->current_robot_pose.position.x = this->transform_stamped.transform.translation.x;
        this->current_robot_pose.position.y = this->transform_stamped.transform.translation.y;
        this->current_robot_pose.position.z = this->transform_stamped.transform.translation.z;
        this->current_robot_pose.orientation = this->transform_stamped.transform.rotation;
    }
    catch (const tf2::TransformException & ex)
    {
        RCLCPP_INFO( this->node->get_logger(), "Could not transform base_footprint to %s: %s", this->frame_id.c_str(), ex.what());
        return false;
    }
    return true;
}

CreateRosNodePlugin(StoreObjectPosesBehaviour, "StoreObjectPosesBehaviour");
