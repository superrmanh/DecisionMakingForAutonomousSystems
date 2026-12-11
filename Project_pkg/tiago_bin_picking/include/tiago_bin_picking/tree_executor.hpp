#ifndef TREE_EXECUTOR_CPP
#define TREE_EXECUTOR_CPP

#include <behaviortree_ros2/tree_execution_server.hpp>
#include <behaviortree_cpp/loggers/bt_cout_logger.h>
#include <behaviortree_cpp/loggers/abstract_logger.h>
#include <std_msgs/msg/string.hpp>

/**
 * Publishes the status changes of the nodes of a tree, as JSON on a std_msgs/String topic:
 *     {"uid": 12, "previous": "IDLE", "status": "RUNNING", "time": 3.21}
 */
class StatusPublisher : public BT::StatusChangeLogger
{
public:
    StatusPublisher(const BT::Tree& tree, rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher);

    void callback(BT::Duration timestamp, const BT::TreeNode& node, BT::NodeStatus prev_status,
                  BT::NodeStatus status) override;
    void flush() override {}

private:
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher;
};

/**
 * Tree execution server
 *
 * Besides executing the trees, it publishes for the tree viewer:
 *     /bin_picking/bt_structure (std_msgs/String, latched)  nodes of the running tree as JSON
 *     /bin_picking/bt_status    (std_msgs/String)           every status change of a node as JSON
 */
class TreeExecutor : public BT::TreeExecutionServer
{
public:
    TreeExecutor(const rclcpp::NodeOptions& options);

    virtual void onTreeCreated(BT::Tree& tree) override;
    virtual std::optional<std::string> onTreeExecutionCompleted(BT::NodeStatus status, bool was_cancelled) override;
private:
    std::shared_ptr<BT::StdCoutLogger> logger_cout;
    std::shared_ptr<StatusPublisher> status_publisher;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr structure_pub;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub;
};

#endif
