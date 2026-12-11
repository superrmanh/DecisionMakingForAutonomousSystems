#include "tiago_bin_picking/behaviours/check_object_nearby_behaviour.hpp"
#include <behaviortree_ros2/plugins.hpp>

#include <algorithm>
#include <sstream>

CheckObjectNearbyBehaviour::CheckObjectNearbyBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params)
: SyncActionNode(name, conf), node(params.nh)
{
    this->tf_buffer = std::make_unique<tf2_ros::Buffer>(this->node->get_clock());
    this->tf_listener = std::make_shared<tf2_ros::TransformListener>(*this->tf_buffer);
    this->objects_to_ignore = {"tiago"};
}

PortsList CheckObjectNearbyBehaviour::providedPorts()
{
    return { InputPort<std::vector<tiago_bin_picking::msg::Object>>("objects"),
             InputPort<float>("distance_threshold_m"),
             InputPort<std::string>("ignore_prefixes", "", "Objects whose names start with one of these prefixes (separated by ;) are skipped"),
             InputPort<std::string>("robot_name", "tiago", "Name of the robot model in the simulator"),
             OutputPort<std::vector<tiago_bin_picking::msg::Object>>("visible_objects") };
}

NodeStatus CheckObjectNearbyBehaviour::tick()
{
    std::vector<tiago_bin_picking::msg::Object> objects;
    float distance_threshold_m;

    this->getInput("objects", objects);
    this->getInput("distance_threshold_m", distance_threshold_m);

    // Objects that are perceived by other means (e.g. the parts inside a bin) are skipped as well
    std::string ignore_prefixes;
    this->getInput("ignore_prefixes", ignore_prefixes);
    std::vector<std::string> prefixes;
    std::stringstream prefix_stream(ignore_prefixes);
    for (std::string prefix; std::getline(prefix_stream, prefix, ';');)
    {
        if (!prefix.empty()) prefixes.push_back(prefix);
    }

    std::vector<tiago_bin_picking::msg::Object> visible_objects;
    this->get_current_robot_position();

    // The object poses come from the simulator, so the robot pose is taken from it as well when it is
    // available: the map frame drifts away from the simulator frame as the localisation accumulates errors
    std::string robot_name;
    this->getInput("robot_name", robot_name);
    const auto robot = std::find_if(objects.begin(), objects.end(),
                                    [&robot_name](const tiago_bin_picking::msg::Object &obj) { return obj.name == robot_name; });
    if (robot != objects.end())
    {
        this->current_robot_pose.position = robot->pose.position;
    }
    for (const tiago_bin_picking::msg::Object &obj : objects)
    {
        if (std::find(this->objects_to_ignore.begin(), this->objects_to_ignore.end(), obj.name) != this->objects_to_ignore.end())
        {
            // we skip objects we are not interested in or that we have seen before
            continue;
        }
        const bool ignored_prefix = std::any_of(prefixes.begin(), prefixes.end(),
                                                [&obj](const std::string &prefix) { return obj.name.rfind(prefix, 0) == 0; });
        if (ignored_prefix)
        {
            continue;
        }

        float dx = this->current_robot_pose.position.x - obj.pose.position.x;
        float dy = this->current_robot_pose.position.y - obj.pose.position.y;
        float dist_robot_obj = sqrt((dx * dx) + (dy * dy));
        if (dist_robot_obj < distance_threshold_m)
        {
            visible_objects.push_back(obj);
        }
    }

    if (visible_objects.size() > 0)
    {
        this->setOutput("visible_objects", visible_objects);
        return NodeStatus::SUCCESS;
    }
    return NodeStatus::FAILURE;
}

void CheckObjectNearbyBehaviour::get_current_robot_position()
{
    try
    {
        this->transform_stamped = this->tf_buffer->lookupTransform("map", "base_link", tf2::TimePointZero);
        this->current_robot_pose.position.x = this->transform_stamped.transform.translation.x;
        this->current_robot_pose.position.y = this->transform_stamped.transform.translation.y;
        RCLCPP_INFO(this->node->get_logger(), "Robot position: (%.2f, %2f)",
                    this->current_robot_pose.position.x,
                    this->current_robot_pose.position.y);
    }
    catch (const tf2::TransformException & ex)
    {
        RCLCPP_INFO( this->node->get_logger(), "Could not transform base_link to map: %s", ex.what());
        return;
    }
}

CreateRosNodePlugin(CheckObjectNearbyBehaviour, "CheckObjectNearbyBehaviour");