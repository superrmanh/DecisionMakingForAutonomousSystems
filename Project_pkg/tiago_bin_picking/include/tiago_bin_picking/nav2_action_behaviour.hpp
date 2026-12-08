#ifndef NAV2_ACTION_BEHAVIOUR_HPP
#define NAV2_ACTION_BEHAVIOUR_HPP

#include <atomic>
#include <chrono>
#include <mutex>

#include <behaviortree_cpp/action_node.h>
#include <behaviortree_ros2/ros_node_params.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

using namespace BT;

/**
 * Base of the behaviours that call a Nav2 action (NavigateToPose, Spin, ...).
 *
 * The action client belongs to the tree executor node, so its callbacks are processed by the
 * executor of that node. Nav2 publishes feedback at a high rate; processing it outside the tree
 * ticks keeps the goal response and the result from waiting behind the feedback messages.
 * A goal whose response does not arrive in time (e.g. sent before the client and the server have
 * discovered each other) is sent again. Halting the behaviour cancels the goal.
 */
template <class ActionT>
class Nav2ActionBehaviour : public StatefulActionNode
{
public:
    using Goal = typename ActionT::Goal;
    using GoalHandle = rclcpp_action::ClientGoalHandle<ActionT>;

    Nav2ActionBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params)
    : StatefulActionNode(name, conf), node(params.nh), goal_id(0), outcome(Outcome::IDLE), attempts(0)
    {
        // The client is created with the tree, so that it is known to the server before the first goal
        std::string action_name;
        this->getInput("action_name", action_name);
        this->client = rclcpp_action::create_client<ActionT>(this->node, action_name);
    }

    static PortsList providedBasicPorts(PortsList addition)
    {
        PortsList ports = { InputPort<std::string>("action_name", "", "Action server name"),
                            InputPort<double>("server_timeout_s", 5.0, "Time to wait for the action server") };
        ports.insert(addition.begin(), addition.end());
        return ports;
    }

    NodeStatus onStart() override
    {
        double server_timeout_s;
        this->getInput("server_timeout_s", server_timeout_s);
        if (!this->client->wait_for_action_server(std::chrono::duration<double>(server_timeout_s)))
        {
            RCLCPP_ERROR(this->node->get_logger(), "[%s] Action server not available", this->name().c_str());
            return NodeStatus::FAILURE;
        }
        if (!this->make_goal(this->goal))
        {
            return NodeStatus::FAILURE;
        }

        std::lock_guard<std::mutex> lock(this->mutex);
        this->attempts = 0;
        this->send_goal();
        return NodeStatus::RUNNING;
    }

    NodeStatus onRunning() override
    {
        switch (this->outcome.load())
        {
            case Outcome::SUCCEEDED:
                RCLCPP_INFO(this->node->get_logger(), "[%s] Succeeded", this->name().c_str());
                return NodeStatus::SUCCESS;
            case Outcome::FAILED:
                RCLCPP_WARN(this->node->get_logger(), "[%s] Failed", this->name().c_str());
                return NodeStatus::FAILURE;
            default:
                break;
        }

        std::lock_guard<std::mutex> lock(this->mutex);
        const bool unanswered = !this->goal_handle && std::chrono::steady_clock::now() - this->sent_at > RESPONSE_TIMEOUT;
        if (unanswered)
        {
            if (this->attempts >= MAX_ATTEMPTS)
            {
                RCLCPP_WARN(this->node->get_logger(), "[%s] The goal was never answered", this->name().c_str());
                return NodeStatus::FAILURE;
            }
            RCLCPP_WARN(this->node->get_logger(), "[%s] No goal response, sending the goal again", this->name().c_str());
            this->send_goal();
        }
        return NodeStatus::RUNNING;
    }

    void onHalted() override
    {
        std::lock_guard<std::mutex> lock(this->mutex);
        ++this->goal_id;
        if (this->goal_handle)
        {
            this->client->async_cancel_goal(this->goal_handle);
            this->goal_handle.reset();
        }
        this->outcome = Outcome::IDLE;
    }

protected:
    /// Fills the goal from the input ports; returns false if it cannot be built
    virtual bool make_goal(Goal& goal) = 0;

    rclcpp::Node::SharedPtr node;

private:
    enum class Outcome { IDLE, RUNNING, SUCCEEDED, FAILED };

    static constexpr std::chrono::seconds RESPONSE_TIMEOUT{3};
    static constexpr int MAX_ATTEMPTS = 4;

    /// Sends the stored goal (the mutex must be held); callbacks of earlier goals are ignored
    void send_goal()
    {
        const int id = ++this->goal_id;
        ++this->attempts;
        this->goal_handle.reset();
        this->outcome = Outcome::RUNNING;
        this->sent_at = std::chrono::steady_clock::now();

        typename rclcpp_action::Client<ActionT>::SendGoalOptions options;
        options.goal_response_callback = [this, id](typename GoalHandle::SharedPtr handle)
        {
            std::lock_guard<std::mutex> lock(this->mutex);
            if (id != this->goal_id) return;
            this->goal_handle = handle;
            if (!handle) this->outcome = Outcome::FAILED;
        };
        options.result_callback = [this, id](const typename GoalHandle::WrappedResult& result)
        {
            if (id != this->goal_id) return;
            this->outcome = result.code == rclcpp_action::ResultCode::SUCCEEDED ? Outcome::SUCCEEDED : Outcome::FAILED;
        };
        this->client->async_send_goal(this->goal, options);
    }

    typename rclcpp_action::Client<ActionT>::SharedPtr client;
    typename GoalHandle::SharedPtr goal_handle;
    Goal goal;
    std::mutex mutex;
    std::atomic<int> goal_id;
    std::atomic<Outcome> outcome;
    int attempts;
    std::chrono::steady_clock::time_point sent_at;
};

#endif
