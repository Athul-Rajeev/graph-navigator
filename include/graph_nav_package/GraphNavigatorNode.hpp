#pragma once

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/qos.hpp>
#include <queue>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/bool.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <nav_msgs/msg/path.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <interactive_markers/interactive_marker_server.hpp>
#include <interactive_markers/menu_handler.hpp>
#include "PurePursuitController.hpp"
#include "GraphmlParser.hpp"
#include "PathPlanner.hpp"

class GraphNavigatorNode : public rclcpp::Node
{
public:
    GraphNavigatorNode();

private:
    //Member Functions

    void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
    void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg);
    void goalCallback(const std_msgs::msg::String::SharedPtr msg);
    void pauseCallback(const std_msgs::msg::Bool::SharedPtr msg);
    bool checkGoalOvershoot();
    void publishPPTMarkers();
    void controlLoop();
    void publishGraphMarkers(const std::vector<GraphNode>& nodes, const std::vector<GraphEdge>& edges);
    void processMenuFeedback(const visualization_msgs::msg::InteractiveMarkerFeedback::ConstSharedPtr& feedback);
    rcl_interfaces::msg::SetParametersResult parametersCallback(const std::vector<rclcpp::Parameter>& parameters);

    //tf

    std::shared_ptr<tf2_ros::Buffer> m_tfBuffer;
    std::shared_ptr<tf2_ros::TransformListener> m_tfListener;

    //Subscriptions

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr m_odomSub;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr m_scanSub;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr m_goalSub;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr m_pauseSub;
    
    //Publishers

    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr m_cmdVelPub;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr m_pathPub;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr m_graphMarkerPub;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr m_pptMarkerPub;
    
    rclcpp::TimerBase::SharedPtr m_controlTimer;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr m_paramCallbackHandle;

    //Member Variables

    PurePursuitController m_controller;
    GraphmlParser m_parser;
    PathPlanner m_planner;
    double m_currentX;
    double m_currentY;
    double m_currentYaw;
    double m_currentLinearVel;
    double m_currentAngularVel;
    bool m_odomReceived;
    bool m_obstacleDetected;
    bool m_isPaused;
    bool m_goalOvershot;
    std::string m_globalFrame;
    std::string m_robotBaseFrame;
    std::queue<std::vector<Waypoint>> m_pathQueue;
    std::vector<Waypoint> m_currentPath;
    std::shared_ptr<interactive_markers::InteractiveMarkerServer> m_interactiveServer;
    interactive_markers::MenuHandler m_menuHandler;
};