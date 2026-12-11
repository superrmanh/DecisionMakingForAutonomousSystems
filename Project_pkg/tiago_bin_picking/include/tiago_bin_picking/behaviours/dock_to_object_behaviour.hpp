#ifndef DOCK_TO_OBJECT_BEHAVIOUR_HPP
#define DOCK_TO_OBJECT_BEHAVIOUR_HPP

#include <atomic>
#include <mutex>
#include <optional>

#include <behaviortree_cpp/action_node.h>
#include <behaviortree_ros2/ros_node_params.hpp>

#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2/exceptions.h>

#include <geometry_msgs/msg/twist.hpp>
#include <gazebo_msgs/msg/model_states.hpp>

using namespace BT;

/**
 * Final approach to an object after navigation: turns the base towards the object frame and drives
 * straight until the object is at distance_m in front of it. Navigation keeps the base away from
 * the tables, so the last centimetres are covered with this short straight motion, sent to the
 * docking input of the velocity multiplexer.
 *
 * The position of the object with respect to the base is measured with the simulator (model states of
 * the robot and the object, as for the object frames) while it is available, and with TF otherwise.
 * The wheels of the base slip when it turns on the spot, so the odometry, and the object frames that
 * are fixed in it, drift by tens of degrees during a dock; the simulator measurement does not.
 */
class DockToObjectBehaviour : public StatefulActionNode
{
public:
    DockToObjectBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params);

    /**
     * Sets the ports of the behaviour:
     * - Input ports:
     *     * object_frame (std::string)
     *     * distance_m (double): final distance from the base to the object frame
     *     * max_start_error_m (double): fails at once if the base is further than this from that distance
     *     * cmd_vel_topic (std::string)
     *     * timeout_s (double)
     *     * model_states_topic (std::string): simulator model states, empty to use TF only
     *     * robot_name (std::string): name of the robot model in the simulator
     */
    static PortsList providedPorts();

    NodeStatus onStart() override;
    NodeStatus onRunning() override;
    void onHalted() override;
private:
    bool get_errors(double &distance_error, double &heading_error);
    void store_model_states(const gazebo_msgs::msg::ModelStates::SharedPtr msg);
    void control();
    void stop();

    rclcpp::Node::SharedPtr node;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_publisher;
    rclcpp::TimerBase::SharedPtr control_timer;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener;
    std::unique_ptr<tf2_ros::Buffer> tf_buffer;
    rclcpp::Subscription<gazebo_msgs::msg::ModelStates>::SharedPtr model_states_sub;

    std::mutex measurement_mutex;
    std::optional<std::pair<double, double>> measured;   // object position in the base frame (simulator)
    rclcpp::Time measured_time;
    std::string robot_name;

    std::string object_frame;
    double distance_m;
    double timeout_s;
    rclcpp::Time start_time;
    std::atomic<int> state;      // 0 running, 1 docked, -1 failed
};

#endif
