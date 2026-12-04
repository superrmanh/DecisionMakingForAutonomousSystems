#include "tiago_the_explorer/behaviours/check_exploration_done_behaviour.hpp"
#include <behaviortree_ros2/plugins.hpp>

#include <set> 

CheckExplorationDoneBehaviour::CheckExplorationDoneBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params)
: SyncActionNode(name, conf), node(params.nh)
{
    this->getInput("kb_fluent_assertion_srv_name", this->kb_fluent_assertion_srv_name);

    RCLCPP_INFO(this->node->get_logger(), "Creating a KB fluent assertion retrieval client for server %s", this->kb_fluent_assertion_srv_name.c_str());
    this->kb_fluent_assertion_client = node->create_client<robot_swiss_knife_msgs::srv::GetFluentAssertions>(this->kb_fluent_assertion_srv_name);
    while (!this->kb_fluent_assertion_client->wait_for_service(1s))
    {
        RCLCPP_INFO(this->node->get_logger(), "Service %s not available, waiting...", this->kb_fluent_assertion_srv_name.c_str());
    }
    RCLCPP_INFO(this->node->get_logger(), "Client for service %s created", this->kb_fluent_assertion_srv_name.c_str());

    std::string objects_str;
    this->getInput("objects_to_find", objects_str);
    this->extract_objects_from_str(objects_str);
}

PortsList CheckExplorationDoneBehaviour::providedPorts()
{
    return { InputPort<std::string>("kb_fluent_assertion_srv_name"),
             InputPort<std::string>("objects_to_find") };
}

void CheckExplorationDoneBehaviour::extract_objects_from_str(const std::string &objects_str)
{
    if (this->objects_to_find.size() != 0) return;

    unsigned int current_index = 0;
    for(unsigned int i=0; i<objects_str.size(); i++)
    {
        if (objects_str[i] == ';')
        {
            std::string object = objects_str.substr(current_index, i-current_index);
            this->objects_to_find.push_back(object);
            current_index = i + 1;
        }
        else if (i == objects_str.size()-1)
        {
            std::string object = objects_str.substr(current_index);
            this->objects_to_find.push_back(object);
        }
    }
}

NodeStatus CheckExplorationDoneBehaviour::tick()
{
    ///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
    // TODO: Implement the behaviour that checks whether an object has been found.
    //       Feel free to use the above object_found method in your implementation.
    ///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

    // Add your code here

    // Task 1
    // Complete implementation of a Behaviour that checks whether explorations are conplete.
    // Retrieve all facts from knowledeg base and thene return success or failure, depending if all obj are found.

    //Personal Note:
    // Task will be split like this:
    // 1.Check if service is avaialable
    // 2.Check All the Facts
    // 3.Collect name of every object that appears
    // 4.check if all targets have been found
    ///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
    
    // Step0--- adding a logger so that we can print messages 
    const rclcpp::Logger logger = this->node->get_logger();
    ////
    
    
    //step1--- checking if service is available, this returns a message + failure
    if (!this->kb_fluent_assertion_client->service_is_ready())
    {
        RCLCPP_ERROR(logger,"knowledge base isn't reachable, service not available");
        return NodeStatus:: FAILURE;
    }
    ////

    //step2 -- checking all tha facts
    
    //Requesting everyfacts
    auto request = std::make_shared<robot_swiss_knife_msgs::srv::GetFluentAssertions::Request>();
    request->name = "";

    // Sending everyfacts
    auto future = this->kb_fluent_assertion_client->async_send_request(request);

    // if no answer within 5 seconds  then straight up give up. if knowdlege base doesnt answer print an error cancel reuqeuest and return fail
    if (future.wait_for(5s) != std::future_status::ready)
    {
        RCLCPP_ERROR(logger, "KB did not answer");
        this->kb_fluent_assertion_client->remove_pending_request(future);
        return NodeStatus::FAILURE;
    }

    //Take the answer    
    const auto response = future.get(); 
    ////

    
    //step3
   
    // Here I create an empty list of names, basically a set that keeps each name only once
    std::set<std::string> found_objects;

    //Notes for myself
    // The first for loops checks every fact the knowledge base sends back one at a time.
        // Inside that fact we go through the parameter list
            // add params object name to the list
        // Add the facts value too
    // Afetr the loop found_objects holds every object name that appears in any fact.
    for (const auto& fluent : response->fluents)
    {
        for (const auto& param : fluent.params)
            found_objects.insert(param.value);  
        found_objects.insert(fluent.value);      
    }
    ////


    //Step4

    //Go through the objects
        // if object isn't on the list, returns 0
            // if object is missing, returns failure that is keep exploring
        // Return success when no longer returns failure

    for (const auto& object : this->objects_to_find)
    {
        if (found_objects.count(object) == 0)
            return NodeStatus::FAILURE;
    }

    return NodeStatus::SUCCESS;
}

CreateRosNodePlugin(CheckExplorationDoneBehaviour, "CheckExplorationDoneBehaviour");