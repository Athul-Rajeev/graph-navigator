#include "GraphNavigatorNode.hpp"
#include <rclcpp/rclcpp.hpp>

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    
    auto navigatorNode = std::make_shared<GraphNavigatorNode>();
    
    rclcpp::spin(navigatorNode);
    rclcpp::shutdown();
    
    return 0;
}