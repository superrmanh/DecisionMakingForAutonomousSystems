#include "tiago_bin_picking/tree_executor.hpp"

#include <behaviortree_cpp/contrib/json.hpp>
#include <behaviortree_cpp/decorators/subtree_node.h>

namespace
{

std_msgs::msg::String to_message(const nlohmann::json& json)
{
    std_msgs::msg::String msg;
    msg.data = json.dump();
    return msg;
}

// Adds a node and, depth first, all its children to a JSON array: uid, parent uid (-1 for the root),
// name, type (registration name), category and the subtree ID of SubTree nodes.
void add_node(const BT::TreeNode* node, int parent, nlohmann::json& nodes)
{
    nlohmann::json entry = {{"uid", node->UID()}, {"parent", parent}, {"name", node->name()},
                            {"type", node->registrationName()}, {"category", BT::toStr(node->type())}};
    if (const auto* subtree = dynamic_cast<const BT::SubTreeNode*>(node))
        entry["subtree"] = subtree->subtreeID();
    nodes.push_back(entry);

    if (const auto* control = dynamic_cast<const BT::ControlNode*>(node))
    {
        for (const auto* child : control->children())
            add_node(child, node->UID(), nodes);
    }
    else if (const auto* decorator = dynamic_cast<const BT::DecoratorNode*>(node))
    {
        if (decorator->child() != nullptr)
            add_node(decorator->child(), node->UID(), nodes);
    }
}

}  // namespace

StatusPublisher::StatusPublisher(const BT::Tree& tree, rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher)
: StatusChangeLogger(tree.rootNode()), publisher(publisher) {}

void StatusPublisher::callback(BT::Duration timestamp, const BT::TreeNode& node, BT::NodeStatus prev_status,
                               BT::NodeStatus status)
{
    const double time = std::chrono::duration<double>(timestamp).count();
    this->publisher->publish(to_message({{"uid", node.UID()}, {"previous", BT::toStr(prev_status)},
                                         {"status", BT::toStr(status)}, {"time", time}}));
}

TreeExecutor::TreeExecutor(const rclcpp::NodeOptions& options)
: TreeExecutionServer(options)
{
    if (!this->node()->has_parameter("base_type"))
        this->node()->declare_parameter<std::string>("base_type", "pmb2");
    this->structure_pub = this->node()->create_publisher<std_msgs::msg::String>(
        "/bin_picking/bt_structure", rclcpp::QoS(1).transient_local());
    this->status_pub = this->node()->create_publisher<std_msgs::msg::String>("/bin_picking/bt_status", 100);
}

void TreeExecutor::onTreeCreated(BT::Tree& tree)
{
    this->logger_cout = std::make_shared<BT::StdCoutLogger>(tree);

    nlohmann::json nodes = nlohmann::json::array();
    add_node(tree.rootNode(), -1, nodes);
    const std::string tree_id = tree.subtrees.empty() ? "" : tree.subtrees.front()->tree_ID;
    this->structure_pub->publish(to_message({{"tree", tree_id}, {"nodes", nodes}}));
    this->status_publisher = std::make_shared<StatusPublisher>(tree, this->status_pub);
}

std::optional<std::string> TreeExecutor::onTreeExecutionCompleted(BT::NodeStatus, bool)
{
    this->logger_cout.reset();
    this->status_publisher.reset();
    return std::nullopt;
}

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);

    rclcpp::NodeOptions options;
    auto tree_execution_server = std::make_shared<TreeExecutor>(options);

    rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 0, false, std::chrono::milliseconds(250));
    exec.add_node(tree_execution_server->node());
    exec.spin();
    exec.remove_node(tree_execution_server->node());

    rclcpp::shutdown();
}
