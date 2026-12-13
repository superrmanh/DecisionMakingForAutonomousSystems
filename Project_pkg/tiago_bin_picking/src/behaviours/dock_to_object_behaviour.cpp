// Publishes base velocity commands to reach the requested distance and heading relative to the object.
#include "tiago_bin_picking/behaviours/dock_to_object_behaviour.hpp"
#include <behaviortree_ros2/plugins.hpp>

#include <algorithm>
#include <cmath>

namespace
{
    constexpr double LINEAR_GAIN = 0.8;
    constexpr double ANGULAR_GAIN = 1.5;
    constexpr double MAX_LINEAR_SPEED = 0.12;    // m/s
    constexpr double MAX_ANGULAR_SPEED = 0.4;    // rad/s
    constexpr double MIN_LINEAR_SPEED = 0.05;    // m/s, slower commands do not overcome the friction of the base
    constexpr double MIN_ANGULAR_SPEED = 0.15;   // rad/s
    constexpr double DISTANCE_TOLERANCE = 0.02;  // m
    constexpr double HEADING_TOLERANCE = 0.03;   // rad
    constexpr double MAX_HEADING_WHILE_DRIVING = 0.15;  // rad, the base only turns on the spot above this
    constexpr double MAX_MEASUREMENT_AGE = 0.5;  // s, older simulator measurements are not used

    // Proportional command limited to [min_speed, max_speed] in magnitude (zero inside the tolerance)
    double limited_command(double gain, double error, double tolerance, double min_speed, double max_speed)
    {
        if (std::abs(error) < tolerance) return 0.0;
        return std::copysign(std::clamp(std::abs(gain * error), min_speed, max_speed), error);
    }
}

DockToObjectBehaviour::DockToObjectBehaviour(const std::string& name, const NodeConfig& conf, const RosNodeParams& params)
: StatefulActionNode(name, conf), node(params.nh), distance_m(0.55), timeout_s(30.0), state(0)
{
    this->tf_buffer = std::make_unique<tf2_ros::Buffer>(this->node->get_clock());
    this->tf_listener = std::make_shared<tf2_ros::TransformListener>(*this->tf_buffer);

    std::string cmd_vel_topic;
    this->getInput("cmd_vel_topic", cmd_vel_topic);
    this->cmd_vel_publisher = this->node->create_publisher<geometry_msgs::msg::Twist>(cmd_vel_topic, 10);
    std::string model_states_topic;
    this->getInput("model_states_topic", model_states_topic);
    this->getInput("robot_name", this->robot_name);
    if (!model_states_topic.empty())
    {
        this->model_states_sub = this->node->create_subscription<gazebo_msgs::msg::ModelStates>(
            model_states_topic, rclcpp::SensorDataQoS(),
            [this](const gazebo_msgs::msg::ModelStates::SharedPtr msg) { this->store_model_states(msg); });
    }
}

void DockToObjectBehaviour::store_model_states(const gazebo_msgs::msg::ModelStates::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(this->measurement_mutex);
    if (this->object_frame.empty())
    {
        return;
    }
    const auto find = [&msg](const std::string &name) {
        const auto it = std::find(msg->name.begin(), msg->name.end(), name);
        return it == msg->name.end() ? -1 : static_cast<int>(it - msg->name.begin());
    };
    const int robot = find(this->robot_name), object = find(this->object_frame);
    if (robot < 0 || object < 0)
    {
        return;
    }
    // Object position in the frame of the robot model (base_footprint)
    const auto &r = msg->pose[robot];
    const auto &o = msg->pose[object];
    const double yaw = std::atan2(2.0 * (r.orientation.w * r.orientation.z + r.orientation.x * r.orientation.y),
                                  1.0 - 2.0 * (r.orientation.y * r.orientation.y + r.orientation.z * r.orientation.z));
    const double dx = o.position.x - r.position.x, dy = o.position.y - r.position.y;
    this->measured = std::make_pair(std::cos(yaw) * dx + std::sin(yaw) * dy, -std::sin(yaw) * dx + std::cos(yaw) * dy);
    this->measured_time = this->node->now();
}

PortsList DockToObjectBehaviour::providedPorts()
{
    return { InputPort<std::string>("object_frame"),
             InputPort<double>("distance_m", 0.55, "Final distance from the base to the object frame"),
             InputPort<double>("max_start_error_m", 1.0e9, "Fails at once if the base is further than this from the final distance"),
             InputPort<std::string>("cmd_vel_topic", "/docking_vel", "Velocity command topic"),
             InputPort<double>("timeout_s", 30.0, "Maximum duration of the approach"),
             InputPort<std::string>("model_states_topic", "/gazebo/model_states",
                                    "Simulator model states used to measure the object (empty: TF only)"),
             InputPort<std::string>("robot_name", "tiago", "Name of the robot model in the simulator") };
}

bool DockToObjectBehaviour::get_errors(double &distance_error, double &heading_error)
{
    {
        std::lock_guard<std::mutex> lock(this->measurement_mutex);
        if (this->measured && (this->node->now() - this->measured_time).seconds() < MAX_MEASUREMENT_AGE)
        {
            const auto [x, y] = *this->measured;
            distance_error = std::hypot(x, y) - this->distance_m;
            heading_error = std::atan2(y, x);
            return true;
        }
    }
    try
    {
        const auto object = this->tf_buffer->lookupTransform("base_footprint", this->object_frame, tf2::TimePointZero);
        const double x = object.transform.translation.x;
        const double y = object.transform.translation.y;
        distance_error = std::hypot(x, y) - this->distance_m;
        heading_error = std::atan2(y, x);
        return true;
    }
    catch (const tf2::TransformException &ex)
    {
        RCLCPP_WARN(this->node->get_logger(), "[dock_to_object] %s", ex.what());
        return false;
    }
}

NodeStatus DockToObjectBehaviour::onStart()
{
    double max_start_error_m;
    {
        std::string object_frame;
        this->getInput("object_frame", object_frame);
        std::lock_guard<std::mutex> lock(this->measurement_mutex);
        if (object_frame != this->object_frame)
        {
            this->measured.reset();
        }
        this->object_frame = object_frame;
    }
    this->getInput("distance_m", this->distance_m);
    this->getInput("max_start_error_m", max_start_error_m);
    this->getInput("timeout_s", this->timeout_s);

    double distance_error, heading_error;
    if (!this->tf_buffer->canTransform("base_footprint", this->object_frame, tf2::TimePointZero, tf2::durationFromSec(2.0)) ||
        !this->get_errors(distance_error, heading_error) || std::abs(distance_error) > max_start_error_m)
    {
        return NodeStatus::FAILURE;
    }

    this->state = 0;
    this->start_time = this->node->now();
    this->control_timer = this->node->create_wall_timer(std::chrono::milliseconds(50), [this]() { this->control(); });
    return NodeStatus::RUNNING;
}

void DockToObjectBehaviour::control()
{
    if (this->state != 0)
    {
        return;
    }
    double distance_error, heading_error;
    const bool timed_out = (this->node->now() - this->start_time).seconds() > this->timeout_s;
    if (timed_out || !this->get_errors(distance_error, heading_error))
    {
        this->stop();
        this->state = -1;
        return;
    }
    if (std::abs(distance_error) < DISTANCE_TOLERANCE && std::abs(heading_error) < HEADING_TOLERANCE)
    {
        this->stop();
        this->state = 1;
        return;
    }

    geometry_msgs::msg::Twist command;
    // Correct small offsets by strafing without changing the approach orientation.
    if (std::abs(heading_error) < MAX_HEADING_WHILE_DRIVING &&
        this->node->get_parameter("base_type").as_string() == "omni_base")
    {
        const double range = this->distance_m + distance_error;
        command.linear.y = limited_command(LINEAR_GAIN, range * std::sin(heading_error),
                                           range * std::sin(HEADING_TOLERANCE), MIN_LINEAR_SPEED, MAX_LINEAR_SPEED);
    }
    else
    {
        command.angular.z = limited_command(ANGULAR_GAIN, heading_error, HEADING_TOLERANCE, MIN_ANGULAR_SPEED, MAX_ANGULAR_SPEED);
    }
    if (std::abs(heading_error) < MAX_HEADING_WHILE_DRIVING)
    {
        command.linear.x = limited_command(LINEAR_GAIN, distance_error, DISTANCE_TOLERANCE, MIN_LINEAR_SPEED, MAX_LINEAR_SPEED);
    }
    this->cmd_vel_publisher->publish(command);
}

NodeStatus DockToObjectBehaviour::onRunning()
{
    if (this->state == 0)
    {
        return NodeStatus::RUNNING;
    }
    this->control_timer->cancel();
    const bool docked = this->state == 1;
    RCLCPP_INFO(this->node->get_logger(), "[dock_to_object] %s %s", docked ? "Docked at" : "Could not dock at",
                this->object_frame.c_str());
    return docked ? NodeStatus::SUCCESS : NodeStatus::FAILURE;
}

void DockToObjectBehaviour::onHalted()
{
    if (this->control_timer)
    {
        this->control_timer->cancel();
    }
    this->stop();
}

void DockToObjectBehaviour::stop()
{
    this->cmd_vel_publisher->publish(geometry_msgs::msg::Twist());
}

CreateRosNodePlugin(DockToObjectBehaviour, "DockToObjectBehaviour");
