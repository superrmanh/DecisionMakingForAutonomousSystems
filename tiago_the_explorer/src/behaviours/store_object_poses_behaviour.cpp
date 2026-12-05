#include "tiago_the_explorer/behaviours/store_object_poses_behaviour.hpp"
#include <behaviortree_ros2/plugins.hpp>

StoreObjectPosesBehaviour::StoreObjectPosesBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params)
: SyncActionNode(name, conf), node(params.nh)
{
    this->tf_buffer = std::make_unique<tf2_ros::Buffer>(this->node->get_clock());
    this->tf_listener = std::make_shared<tf2_ros::TransformListener>(*this->tf_buffer);
    this->tf_broadcaster = std::make_unique<tf2_ros::TransformBroadcaster>(*this->node);
}

PortsList StoreObjectPosesBehaviour::providedPorts()
{
    return { InputPort<std::vector<tiago_the_explorer::msg::Object>>("visible_objects") };
}

NodeStatus StoreObjectPosesBehaviour::tick()
{
    std::vector<tiago_the_explorer::msg::Object> visible_objects;
    this->getInput("visible_objects", visible_objects);

    ///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
    // TODO: Publish the object locations as transforms in the TF tree (with respect to the map frame).
    ///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

    // Add your code here

    // Note for myself: 

    // Start by calling in function to get current pose. 
    // then loop it over all the objects.
    // Then i copy from a02, direct perception node in loop: it reads every objects tru position and publishes the tf fraeme
    // Then publish all the transform that we just built

    this->get_current_robot_pose();

    std::vector<geometry_msgs::msg::TransformStamped> object_transforms;

    rclcpp::Time current_time = this->node->get_clock()->now(); // create time

    for (const auto& object : visible_objects)
    {
        geometry_msgs::msg::TransformStamped object_transform;
        object_transform.header.stamp = current_time;
        object_transform.header.frame_id = "map"; // in  description  the files use map isntead of world
        object_transform.child_frame_id = object.name; 
        object_transform.transform.translation.x = this->current_robot_pose.position.x;
        object_transform.transform.translation.y = this->current_robot_pose.position.y;
        //object_transform.transform.translation.z = model_state_msg.pose[model_index].position.z; I just skip this part, since robot is driving on a flat surface
        object_transform.transform.rotation = this->current_robot_pose.orientation;
        object_transforms.push_back(object_transform);
    }

    this->tf_broadcaster->sendTransform(object_transforms);
    ///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

    return NodeStatus::SUCCESS;
}

void StoreObjectPosesBehaviour::get_current_robot_pose()
{
    try
    {
        this->transform_stamped = this->tf_buffer->lookupTransform("map", "base_link", tf2::TimePointZero);
        this->current_robot_pose.position.x = this->transform_stamped.transform.translation.x;
        this->current_robot_pose.position.y = this->transform_stamped.transform.translation.y;
        this->current_robot_pose.orientation = this->transform_stamped.transform.rotation;
    }
    catch (const tf2::TransformException & ex)
    {
        RCLCPP_INFO( this->node->get_logger(), "Could not transform base_link to map: %s", ex.what());
        return;
    }
}

CreateRosNodePlugin(StoreObjectPosesBehaviour, "StoreObjectPosesBehaviour");