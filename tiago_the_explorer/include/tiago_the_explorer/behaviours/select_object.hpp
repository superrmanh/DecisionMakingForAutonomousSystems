#ifndef SELECT_OBJECT_BEHAVIOUR_HPP
#define SELECT_OBJECT_BEHAVIOUR_HPP

#include <behaviortree_cpp/action_node.h>
#include <behaviortree_ros2/ros_node_params.hpp>

using namespace BT;
/*
What this files is: List of parts
*/
class SelectObject : public SyncActionNode
{
public:
    SelectObject(const std::string& name, const NodeConfig& conf, const RosNodeParams& params);
    static PortsList providedPorts();
    NodeStatus tick() override;

private:
    void extract_objects_from_str(const std::string &objects_str);

    rclcpp::Node::SharedPtr node;
    std::vector<std::string> objects;
    unsigned int current_index = 0;
};

#endif