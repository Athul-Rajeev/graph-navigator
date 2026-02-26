#include "GraphNavigatorNode.hpp"

GraphNavigatorNode::GraphNavigatorNode() : Node("graph_navigator_node"), m_controller()
{
    m_currentX          = 0.0;
    m_currentY          = 0.0;
    m_currentYaw        = 0.0;
    m_currentLinearVel  = 0.0;
    m_currentAngularVel = 0.0;
    m_odomReceived      = false;
    m_obstacleDetected  = false;
    m_isPaused          = false;
    m_goalOvershot      = false;

    // Frame IDs
    m_globalFrame    = this->declare_parameter("global_frame", "odom");
    m_robotBaseFrame = this->declare_parameter("robot_base_frame", "base_link");

    // Controller Parameters
    double maxLinearVelocity  = this->declare_parameter("max_linear_velocity", 0.5);
    double minLinearVelocity  = this->declare_parameter("min_linear_velocity", 0.05);
    double maxAngularVelocity = this->declare_parameter("max_angular_velocity", 2.0);
    double minLookahead       = this->declare_parameter("min_lookahead", 0.5);
    double maxLookahead       = this->declare_parameter("max_lookahead", 1.5);
    double decelerationRadius = this->declare_parameter("deceleration_radius", 1.0);
    std::string graphmlPath   = this->declare_parameter("graphml_path", "data/path.graphml");

    m_controller.setVelocityLimits(maxLinearVelocity, minLinearVelocity, maxAngularVelocity);
    m_controller.setLookaheadParams(minLookahead, maxLookahead, 0.5, 0.8);
    m_controller.setDecelerationParams(decelerationRadius, 0.15, 0.05);

    // TF2 Setup 
    m_tfBuffer   = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    m_tfListener = std::make_shared<tf2_ros::TransformListener>(*m_tfBuffer);

    //Parse the raw nodes and edges from the GraphML file
    std::vector<GraphNode> nodes = m_parser.parseNodes(graphmlPath);
    std::vector<GraphEdge> edges = m_parser.parseEdges(graphmlPath);
    
    //Build the global planner map
    m_planner.buildGraph(nodes, edges);

    rclcpp::QoS transientLocalQos = rclcpp::QoS(1).transient_local();

    m_pauseSub = this->create_subscription<std_msgs::msg::Bool>("pause_navigation", 10, std::bind(&GraphNavigatorNode::pauseCallback, this, std::placeholders::_1));
    m_odomSub  = this->create_subscription<nav_msgs::msg::Odometry>("/odom", 10, std::bind(&GraphNavigatorNode::odomCallback, this, std::placeholders::_1));
    m_scanSub  = this->create_subscription<sensor_msgs::msg::LaserScan>("/scan", 10, std::bind(&GraphNavigatorNode::scanCallback, this, std::placeholders::_1));
    m_goalSub  = this->create_subscription<std_msgs::msg::String>("/goal_node", 10, std::bind(&GraphNavigatorNode::goalCallback, this, std::placeholders::_1));

    m_cmdVelPub      = this->create_publisher<geometry_msgs::msg::TwistStamped>("/cmd_vel", 10);
    m_graphMarkerPub = this->create_publisher<visualization_msgs::msg::MarkerArray>("graph_markers", transientLocalQos);
    m_pptMarkerPub   = this->create_publisher<visualization_msgs::msg::MarkerArray>("ppt_markers", 10);
    m_pathPub        = this->create_publisher<nav_msgs::msg::Path>("planned_path", 10);

    m_controlTimer = this->create_wall_timer(std::chrono::milliseconds(100), std::bind(&GraphNavigatorNode::controlLoop, this));

    publishGraphMarkers(nodes, edges);
}

void GraphNavigatorNode::pauseCallback(const std_msgs::msg::Bool::SharedPtr msg)
{
    m_isPaused = msg->data;
    if (m_isPaused)
    {
        RCLCPP_INFO(this->get_logger(), "[DEBUG] Navigation PAUSED.");
    }
    else
    {
        RCLCPP_INFO(this->get_logger(), "[DEBUG] Navigation RESUMED.");
    }
}

void GraphNavigatorNode::goalCallback(const std_msgs::msg::String::SharedPtr msg)
{
    if (!m_odomReceived)
    {
        RCLCPP_WARN(this->get_logger(), "[DEBUG] Cannot plan path: Odometry not yet received.");
        return;
    }

    std::string targetNodeId = msg->data;
    std::string startNodeId = m_planner.getNearestNodeId(m_currentX, m_currentY);
    std::vector<Waypoint> coarsePath = m_planner.findShortestPath(startNodeId, targetNodeId);
    
    RCLCPP_INFO(this->get_logger(), "[DEBUG] Planning path from %s to %s", startNodeId.c_str(), targetNodeId.c_str());

    if (coarsePath.empty())
    {
        RCLCPP_ERROR(this->get_logger(), "[DEBUG] Failed to find a valid path to target node!");
        return;
    }

    m_currentPath = coarsePath;
    m_goalOvershot = false; // Reset latching on new goal
    m_controller.setPath(coarsePath);

    // Publish the path for RViz
    nav_msgs::msg::Path pathMsg;
    pathMsg.header.stamp = this->get_clock()->now();
    pathMsg.header.frame_id = m_globalFrame;

    for (const auto& wp : coarsePath)
    {
        geometry_msgs::msg::PoseStamped pose;
        pose.header = pathMsg.header;
        pose.pose.position.x = wp.x;
        pose.pose.position.y = wp.y;
        pathMsg.poses.push_back(pose);
    }
    m_pathPub->publish(pathMsg);
}

bool GraphNavigatorNode::checkGoalOvershoot()
{
    if (m_currentPath.empty() || m_goalOvershot)
    {
        return m_goalOvershot;
    }

    Waypoint finalGoal = m_currentPath.back();
    double distToGoal = std::hypot(finalGoal.x - m_currentX, finalGoal.y - m_currentY);

    // Only check for overshoot if we are very close to the goal (e.g., within 20cm)
    if (distToGoal < 0.20)
    {
        try
        {
            geometry_msgs::msg::PoseStamped goalPoseGlobal;
            goalPoseGlobal.header.frame_id = m_globalFrame;
            goalPoseGlobal.header.stamp = rclcpp::Time(0);
            goalPoseGlobal.pose.position.x = finalGoal.x;
            goalPoseGlobal.pose.position.y = finalGoal.y;
            goalPoseGlobal.pose.orientation.w = 1.0;

            geometry_msgs::msg::PoseStamped goalPoseLocal;
            m_tfBuffer->transform(goalPoseGlobal, goalPoseLocal, m_robotBaseFrame, tf2::durationFromSec(0.1));

            // If the goal's X coordinate is negative in the base_link frame, it is behind the robot.
            if (goalPoseLocal.pose.position.x < 0.0)
            {
                RCLCPP_INFO(this->get_logger(), "[DEBUG] Goal overshot detected. Latching stop.");
                m_goalOvershot = true;
            }
        }
        catch (const tf2::TransformException& ex)
        {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "[DEBUG] TF2 Error in overshoot check: %s", ex.what());
        }
    }

    return m_goalOvershot;
}

rcl_interfaces::msg::SetParametersResult GraphNavigatorNode::parametersCallback(const std::vector<rclcpp::Parameter>& parameters)
{
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;
    result.reason = "success";

    for (const auto& param : parameters)
    {
        if (param.get_name() == "lookahead_distance" && param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE)
        {
            m_controller.setLookaheadDistance(param.as_double());
        }
        else if (param.get_name() == "max_linear_velocity" && param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE)
        {
            m_controller.setMaxLinearVelocity(param.as_double());
        }
        else if (param.get_name() == "deceleration_radius" && param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE)
        {
            m_controller.setDecelerationRadius(param.as_double());
        }
        else if (param.get_name() == "min_linear_velocity" && param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE)
        {
            m_controller.setMinLinearVelocity(param.as_double());
        }
        else if (param.get_name() == "min_turn_reduction" && param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE)
        {
            m_controller.setMinTurnReduction(param.as_double());
        }
        else if (param.get_name() == "max_angular_velocity" && param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE)
        {
            m_controller.setMaxAngularVelocity(param.as_double());
        }
    }
    
    return result;
}

void GraphNavigatorNode::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
    m_currentX = msg->pose.pose.position.x;
    m_currentY = msg->pose.pose.position.y;
    m_currentLinearVel = msg->twist.twist.linear.x;
    m_currentAngularVel = msg->twist.twist.angular.z;

    tf2::Quaternion quaternion(msg->pose.pose.orientation.x, msg->pose.pose.orientation.y, msg->pose.pose.orientation.z, msg->pose.pose.orientation.w);
    tf2::Matrix3x3 matrix(quaternion);
    
    double roll, pitch, yaw;
    matrix.getRPY(roll, pitch, yaw);
    m_currentYaw = yaw;

    m_odomReceived = true;
}

void GraphNavigatorNode::scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
{
    // Space reserved for extra credit obstacle avoidance
    // Iterate through msg->ranges[], if distance < threshold, set m_obstacleDetected = true
    (void)msg;
    m_obstacleDetected = false; 
}

void GraphNavigatorNode::publishGraphMarkers(const std::vector<GraphNode>& nodes, const std::vector<GraphEdge>& edges)
{
    visualization_msgs::msg::MarkerArray markerArray;
    std::unordered_map<std::string, GraphNode> nodeMap;

    visualization_msgs::msg::Marker nodeMarker;
    nodeMarker.header.frame_id = "odom";
    nodeMarker.header.stamp = this->get_clock()->now();
    nodeMarker.ns = "graph_nodes";
    nodeMarker.id = 0;
    nodeMarker.type = visualization_msgs::msg::Marker::SPHERE_LIST;
    nodeMarker.action = visualization_msgs::msg::Marker::ADD;
    nodeMarker.scale.x = 0.1;
    nodeMarker.scale.y = 0.1;
    nodeMarker.scale.z = 0.1;
    nodeMarker.color.r = 0.0;
    nodeMarker.color.g = 0.5;
    nodeMarker.color.b = 1.0;
    nodeMarker.color.a = 1.0;

    for (const auto& node : nodes)
    {
        geometry_msgs::msg::Point p;
        p.x = node.x;
        p.y = node.y;
        p.z = 0.0;
        nodeMarker.points.push_back(p);
        nodeMap[node.id] = node;
    }
    markerArray.markers.push_back(nodeMarker);

    visualization_msgs::msg::Marker edgeMarker;
    edgeMarker.header.frame_id = "odom";
    edgeMarker.header.stamp = this->get_clock()->now();
    edgeMarker.ns = "graph_edges";
    edgeMarker.id = 1;
    edgeMarker.type = visualization_msgs::msg::Marker::LINE_LIST;
    edgeMarker.action = visualization_msgs::msg::Marker::ADD;
    edgeMarker.scale.x = 0.02;
    edgeMarker.color.r = 1.0;
    edgeMarker.color.g = 0.8;
    edgeMarker.color.b = 0.0;
    edgeMarker.color.a = 0.8;

    for (const auto& edge : edges)
    {
        if (nodeMap.find(edge.source) != nodeMap.end() && nodeMap.find(edge.target) != nodeMap.end())
        {
            geometry_msgs::msg::Point p1;
            p1.x = nodeMap[edge.source].x;
            p1.y = nodeMap[edge.source].y;
            p1.z = 0.0;

            geometry_msgs::msg::Point p2;
            p2.x = nodeMap[edge.target].x;
            p2.y = nodeMap[edge.target].y;
            p2.z = 0.0;

            edgeMarker.points.push_back(p1);
            edgeMarker.points.push_back(p2);
        }
    }
    markerArray.markers.push_back(edgeMarker);

    m_graphMarkerPub->publish(markerArray);
}

void GraphNavigatorNode::controlLoop()
{
    if (!m_odomReceived)
    {
        return;
    }

    geometry_msgs::msg::TwistStamped cmdVelMsg;
    cmdVelMsg.header.stamp = this->get_clock()->now();
    cmdVelMsg.header.frame_id = m_robotBaseFrame;

    bool eStopActive = (m_obstacleDetected || m_isPaused || checkGoalOvershoot());

    double linearVelocity = 0.0;
    double angularVelocity = 0.0;
    
    m_controller.computeCommand(m_currentX, m_currentY, m_currentYaw, m_currentLinearVel, m_currentAngularVel, eStopActive, linearVelocity, angularVelocity);
    
    cmdVelMsg.twist.linear.x = linearVelocity;
    cmdVelMsg.twist.angular.z = angularVelocity;

    m_cmdVelPub->publish(cmdVelMsg);
    
    if (!m_currentPath.empty())
    {
        publishPPTMarkers();
    }
}

void GraphNavigatorNode::publishPPTMarkers()
{
    visualization_msgs::msg::MarkerArray markerArray;

    // Marker 1: Line from robot to goal (Tracking visualizer) 
    visualization_msgs::msg::Marker trackingMarker;
    trackingMarker.header.frame_id = m_globalFrame;
    trackingMarker.header.stamp = this->get_clock()->now();
    trackingMarker.ns = "ppt_tracking";
    trackingMarker.id = 0;
    trackingMarker.type = visualization_msgs::msg::Marker::LINE_STRIP;
    trackingMarker.action = visualization_msgs::msg::Marker::ADD;
    trackingMarker.scale.x = 0.05;
    trackingMarker.color.r = 1.0;
    trackingMarker.color.g = 0.0;
    trackingMarker.color.b = 1.0;
    trackingMarker.color.a = 1.0;

    geometry_msgs::msg::Point robotPoint;
    robotPoint.x = m_currentX;
    robotPoint.y = m_currentY;
    
    geometry_msgs::msg::Point goalPoint;
    goalPoint.x = m_currentPath.back().x;
    goalPoint.y = m_currentPath.back().y;

    trackingMarker.points.push_back(robotPoint);
    trackingMarker.points.push_back(goalPoint);
    markerArray.markers.push_back(trackingMarker);

    // Marker 2: Dynamic velocity sphere (Grows based on current speed)
    visualization_msgs::msg::Marker velocityMarker;
    velocityMarker.header.frame_id = m_globalFrame;
    velocityMarker.header.stamp = this->get_clock()->now();
    velocityMarker.ns = "ppt_velocity_indicator";
    velocityMarker.id = 1;
    velocityMarker.type = visualization_msgs::msg::Marker::SPHERE;
    velocityMarker.action = visualization_msgs::msg::Marker::ADD;
    velocityMarker.pose.position = robotPoint;
    
    // Scale sphere based on speed, with a minimum size so it doesn't disappear
    double scale = std::max(0.1, std::abs(m_currentLinearVel) * 1.5);
    velocityMarker.scale.x = scale;
    velocityMarker.scale.y = scale;
    velocityMarker.scale.z = scale;
    
    velocityMarker.color.r = 0.0;
    velocityMarker.color.g = 1.0;
    velocityMarker.color.b = 0.5;
    velocityMarker.color.a = 0.5;
    
    markerArray.markers.push_back(velocityMarker);

    m_pptMarkerPub->publish(markerArray);
}