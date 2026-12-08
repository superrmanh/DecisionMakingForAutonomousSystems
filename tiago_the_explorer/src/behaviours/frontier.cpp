#include "tiago_the_explorer/behaviours/frontier.hpp"
#include <behaviortree_ros2/plugins.hpp>
#include <cmath>

FrontierGoal::FrontierGoal(const std::string& name, const NodeConfig& conf, const RosNodeParams& params)
: RosTopicSubNode<nav_msgs::msg::OccupancyGrid>(name, conf, params), node(params.nh.lock())
{
    this->goal_publisher = this->node->create_publisher<geometry_msgs::msg::PoseStamped>("/goal_pose", 10);
    this->tf_buffer = std::make_unique<tf2_ros::Buffer>(this->node->get_clock());
    this->tf_listener = std::make_shared<tf2_ros::TransformListener>(*this->tf_buffer);
}

PortsList FrontierGoal::providedPorts()
{
    return providedBasicPorts({});   // only topic_name
}

NodeStatus FrontierGoal::onTick(const std::shared_ptr<nav_msgs::msg::OccupancyGrid>& msg)
{
    // Save the new map that jsut came in., if nothing comes in do nothing for next
    if (msg) this->map = msg;
    if (!this->map) return NodeStatus::SUCCESS;

    // based on newest point check where tiago is based on newest point.
    geometry_msgs::msg::TransformStamped robot_tf;
    try { robot_tf = this->tf_buffer->lookupTransform("map", "base_link", tf2::TimePointZero); }
    catch (const tf2::TransformException&) { return NodeStatus::SUCCESS; }
    const double rx = robot_tf.transform.translation.x;
    const double ry = robot_tf.transform.translation.y;

    // check whether tiago is done with its current task, tiago needs to be within 0.5m
    if (this->has_goal)
    {
        const bool reached = std::hypot(this->goal_x - rx, this->goal_y - ry) < 0.5;
        const bool timed_out = std::chrono::steady_clock::now() - this->goal_time > std::chrono::seconds(30);
        if (!reached && !timed_out) return NodeStatus::SUCCESS;
        this->has_goal = false;
    }



    // Aassigning everything into a ashorter variable name
    const auto& m = *this->map;
    const int W = m.info.width, H = m.info.height;
    const double res = m.info.resolution;

    // Start off with best guess, at a huge number, it goes down after iterations.
    double best = 1e67;



    // go through every grid row by row
    for (int y = 1; y < H - 1; ++y)
    {
        for (int x = 1; x < W - 1; ++x)
        {
            //turn map into a long list
            const int i = y * W + x;

            // if squere not free skip it, or if the nieghbhour are unkown too
            if (m.data[i] != 0) continue;
            if (m.data[i + 1] != -1 && m.data[i - 1] != -1 && m.data[i + W] != -1 && m.data[i - W] != -1) continue;

            // turn squares into meters
            const double wx = m.info.origin.position.x + (x + 0.5) * res;
            const double wy = m.info.origin.position.y + (y + 0.5) * res;
            const double d = std::hypot(wx - rx, wy - ry);

            // check if tiago is too close, or if its not close enough based on our best quess
            if (d < 1.0 || d >= best) continue;       

            // Added obstacle avoidance.  Claude helped me develop this one, as my autonomous navigation a lot of times collided with the table.
            const int r = static_cast<int>(0.5 / res);
            bool near_obstacle = false;
            for (int dy = -r; dy <= r && !near_obstacle; ++dy)
                for (int dx = -r; dx <= r; ++dx)
                {
                    const int nx = x + dx, ny = y + dy;
                    if (nx < 0 || ny < 0 || nx >= W || ny >= H) continue;
                    if (m.data[ny * W + nx] > 50) { near_obstacle = true; break; }
                }
            if (near_obstacle) continue;

            // here we skip the squares close to things we already tried
            bool already_tried = false;
            for (const auto& t : this->tried)
                if (std::hypot(t.first - wx, t.second - wy) < 0.5) already_tried = true;
            if (already_tried) continue;
            // save best frontier so far, save it as a goal 
            best = d; this->goal_x = wx; this->goal_y = wy;
        }
    }
    if (best == 1e67) return NodeStatus::SUCCESS;         // nothing left to explore

    // 5. Send the frontier to nav2
    geometry_msgs::msg::PoseStamped goal;
    goal.header.frame_id = "map";
    goal.header.stamp = this->node->now();
    goal.pose.position.x = this->goal_x;
    goal.pose.position.y = this->goal_y;
    goal.pose.orientation.w = 1.0;
    this->goal_publisher->publish(goal);

    this->has_goal = true;
    this->goal_time = std::chrono::steady_clock::now();
    this->tried.push_back({this->goal_x, this->goal_y});
    RCLCPP_INFO(this->node->get_logger(), "Exploring frontier at (%.2f, %.2f)", this->goal_x, this->goal_y);
    return NodeStatus::SUCCESS;
}

CreateRosNodePlugin(FrontierGoal, "FrontierGoal");

// file was built with help of claude.