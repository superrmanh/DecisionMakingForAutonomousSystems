#include "tiago_the_explorer/behaviours/select_object.hpp"
#include <behaviortree_ros2/plugins.hpp>
/*
Note for myself:
What this file does split the splits part1;part2 into part1, part 2
after every tick hand out current object and moveonto the next one.
*/
SelectObject::SelectObject(const std::string& name, const NodeConfig& conf, const RosNodeParams& params)
: SyncActionNode(name, conf), node(params.nh)
{
    std::string objects_str;
    this->getInput("objects", objects_str);
    this->extract_objects_from_str(objects_str);
}

PortsList SelectObject::providedPorts()
{
    return { InputPort<std::string>("objects"),
             OutputPort<std::string>("target_object") };
}

void SelectObject::extract_objects_from_str(const std::string &objects_str)
{
    // Here iam copying from our previous files
    if (this->objects.size() != 0) return;

    unsigned int current_index = 0;
    for(unsigned int i=0; i<objects_str.size(); i++)
    {
        if (objects_str[i] == ';')
        {
            std::string object = objects_str.substr(current_index, i-current_index);
            this->objects.push_back(object);
            current_index = i + 1;
        }
        else if (i == objects_str.size()-1)
        {
            std::string object = objects_str.substr(current_index);
            this->objects.push_back(object);
        }
    }      
}

NodeStatus SelectObject::tick()
{
    if (this->objects.empty())
        return NodeStatus::FAILURE;

    const std::string target = this->objects[this->current_index];
    this->setOutput("target_object", target);

    this->current_index = (this->current_index + 1) % this->objects.size();

    return NodeStatus::SUCCESS;
}

CreateRosNodePlugin(SelectObject, "SelectObject");