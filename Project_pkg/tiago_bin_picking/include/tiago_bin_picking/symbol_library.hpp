#ifndef SYMBOL_LIBRARY_HPP
#define SYMBOL_LIBRARY_HPP

#include <rclcpp/rclcpp.hpp>

#include "tiago_bin_picking/msg/object.hpp"

class SymbolLibrary
{
public:
    static std::vector<std::string> symbol_names;
    static bool on(tiago_bin_picking::msg::Object obj1, tiago_bin_picking::msg::Object obj2, rclcpp::Node::SharedPtr);
    static bool leftOf(tiago_bin_picking::msg::Object obj1, tiago_bin_picking::msg::Object obj2, rclcpp::Node::SharedPtr);
    static bool rightOf(tiago_bin_picking::msg::Object obj1, tiago_bin_picking::msg::Object obj2, rclcpp::Node::SharedPtr);
};

#endif
