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
    m_globalFrame    = this->declare_parameter("global_frame", "map");
    m_robotBaseFrame = this->declare_parameter("robot_base_frame", "base_link");

    // Controller Parameters
    double maxLinearVelocity      = this->declare_parameter("max_linear_velocity", 0.5);
    double minLinearVelocity      = this->declare_parameter("min_linear_velocity", 0.05);
    double maxAngularVelocity     = this->declare_parameter("max_angular_velocity", 2.0);
    double minLookahead           = this->declare_parameter("min_lookahead", 0.5);
    double maxLookahead           = this->declare_parameter("max_lookahead", 1.5);
    double decelerationRadius     = this->declare_parameter("deceleration_radius", 1.0);
    double maxLinearAcc           = this->declare_parameter("max_linear_acceleration", 0.5);
    double maxLinearDec           = this->declare_parameter("max_linear_deceleration", 0.5);
    double maxLateralAcc          = this->declare_parameter("max_lateral_acceleration", 0.8);
    double lookaheadCurvatureGain = this->declare_parameter("lookahead_curvature_gain", 1.5);
    std::string graphmlPath       = this->declare_parameter("graphml_path", "data/path.graphml");

    m_controller.setVelocityLimits(maxLinearVelocity, minLinearVelocity, maxAngularVelocity);
    m_controller.setLookaheadParams(minLookahead, maxLookahead, 0.5, 0.8);
    m_controller.setDecelerationParams(decelerationRadius, 0.15, 0.05);
    m_controller.setKinematicLimits(maxLinearAcc, maxLinearDec, maxLateralAcc);
    m_controller.setLookaheadCurvatureGain(lookaheadCurvatureGain);

    // TF2 Setup 
    m_tfBuffer   = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    m_tfListener = std::make_shared<tf2_ros::TransformListener>(*m_tfBuffer);

    // Initialize Interactive Marker Server (Updated for modern ROS 2)
    m_interactiveServer = std::make_shared<interactive_markers::InteractiveMarkerServer>(
        "graph_nodes",
        this->get_node_base_interface(),
        this->get_node_clock_interface(),
        this->get_node_logging_interface(),
        this->get_node_topics_interface(),
        this->get_node_services_interface()
    );

    // Setup Context Menu
    m_menuHandler.insert("Send Goal to this node", std::bind(&GraphNavigatorNode::processMenuFeedback, this, std::placeholders::_1));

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
    
    // 0.785 is roughly 45 degrees. You can tweak this!
    std::vector<std::vector<Waypoint>> segmentedPaths = m_planner.findShortestPath(startNodeId, targetNodeId, 0.785); 
    
    RCLCPP_INFO(this->get_logger(), "[DEBUG] Planning path from %s to %s. Total Segments: %zu", startNodeId.c_str(), targetNodeId.c_str(), segmentedPaths.size());

    if (segmentedPaths.empty() || segmentedPaths[0].empty())
    {
        RCLCPP_ERROR(this->get_logger(), "[DEBUG] Failed to find a valid path to target node!");
        return;
    }

    // Clear existing queue and load the new segments, swapping forces the queue to be deallocated and take the emptyQueues newly allocated memory
    std::queue<std::vector<Waypoint>> emptyQueue;
    std::swap(m_pathQueue, emptyQueue);

    for (const auto& segment : segmentedPaths)
    {
        m_pathQueue.push(segment);
    }

    // Pop the first segment to start navigating
    m_currentPath = m_pathQueue.front();
    m_pathQueue.pop();
    m_goalOvershot = false; 
    m_controller.setPath(m_currentPath);

    // Publish the FULL path for RViz
    nav_msgs::msg::Path pathMsg;
    pathMsg.header.stamp = this->get_clock()->now();
    pathMsg.header.frame_id = m_globalFrame;

    for (const auto& segment : segmentedPaths)
    {
        for (const auto& wp : segment)
        {
            geometry_msgs::msg::PoseStamped pose;
            pose.header = pathMsg.header;
            pose.pose.position.x = wp.x;
            pose.pose.position.y = wp.y;
            pathMsg.poses.push_back(pose);
        }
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
        else if (param.get_name() == "lookahead_curvature_gain" && param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE)
        {
            m_controller.setLookaheadCurvatureGain(param.as_double());
        }
        else if (param.get_name() == "max_linear_acceleration" || param.get_name() == "max_linear_deceleration" || param.get_name() == "max_lateral_acceleration")
        {
            double acc = param.get_name() == "max_linear_acceleration" ? param.as_double() : this->get_parameter("max_linear_acceleration").as_double();
            double dec = param.get_name() == "max_linear_deceleration" ? param.as_double() : this->get_parameter("max_linear_deceleration").as_double();
            double lat = param.get_name() == "max_lateral_acceleration" ? param.as_double() : this->get_parameter("max_lateral_acceleration").as_double();
            
            m_controller.setKinematicLimits(acc, dec, lat);
        }
    }
    
    return result;
}

void GraphNavigatorNode::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
    // ONLY extract velocity from odometry. 
    // Pose will be handled by TF lookups in the control loop.
    m_currentLinearVel = msg->twist.twist.linear.x;
    m_currentAngularVel = msg->twist.twist.angular.z;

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

    auto currentTime = this->get_clock()->now();

    // 1. Clear existing interactive markers
    m_interactiveServer->clear();

    // 2. Draw Interactive Nodes (Spheres + Text)
    for (const auto& node : nodes)
    {
        nodeMap[node.id] = node;

        visualization_msgs::msg::InteractiveMarker intMarker;
        intMarker.header.frame_id = m_globalFrame;
        intMarker.header.stamp = currentTime;
        intMarker.name = node.id;
        intMarker.description = ""; 
        intMarker.pose.position.x = node.x;
        intMarker.pose.position.y = node.y;
        intMarker.pose.position.z = 0.0;
        intMarker.pose.orientation.x = 0.0;
        intMarker.pose.orientation.y = 0.0;
        intMarker.pose.orientation.z = 0.0;
        intMarker.pose.orientation.w = 1.0;

        visualization_msgs::msg::Marker sphereMarker;
        sphereMarker.type = visualization_msgs::msg::Marker::SPHERE;
        sphereMarker.pose.orientation.w = 1.0;
        sphereMarker.scale.x = 0.15;
        sphereMarker.scale.y = 0.15;
        sphereMarker.scale.z = 0.15;
        sphereMarker.color.r = 0.0;
        sphereMarker.color.g = 0.6;
        sphereMarker.color.b = 1.0;
        sphereMarker.color.a = 1.0;

        visualization_msgs::msg::Marker textMarker;
        textMarker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
        textMarker.pose.orientation.w = 1.0;
        textMarker.text = node.id;
        textMarker.pose.position.z = 0.2; 
        textMarker.scale.z = 0.10; 
        textMarker.color.r = 1.0;
        textMarker.color.g = 1.0;
        textMarker.color.b = 1.0;
        textMarker.color.a = 1.0;

        visualization_msgs::msg::InteractiveMarkerControl control;
        // CHANGED: Use MENU instead of BUTTON
        control.interaction_mode = visualization_msgs::msg::InteractiveMarkerControl::MENU;
        control.name = "menu_control";
        control.always_visible = true;
        control.markers.push_back(sphereMarker);
        control.markers.push_back(textMarker);

        intMarker.controls.push_back(control);

        m_interactiveServer->insert(intMarker);
        
        // CHANGED: Apply the menu handler to this specific marker
        m_menuHandler.apply(*m_interactiveServer, intMarker.name);
    }

    m_interactiveServer->applyChanges();

    // 3. Draw the Static Edges (Lines & Curves)
    visualization_msgs::msg::Marker edgeMarker;
    edgeMarker.header.frame_id = m_globalFrame;
    edgeMarker.header.stamp = currentTime;
    edgeMarker.ns = "graph_edges";
    edgeMarker.id = 1;
    edgeMarker.type = visualization_msgs::msg::Marker::LINE_LIST;
    edgeMarker.action = visualization_msgs::msg::Marker::ADD;
    edgeMarker.pose.orientation.x = 0.0;
    edgeMarker.pose.orientation.y = 0.0;
    edgeMarker.pose.orientation.z = 0.0;
    edgeMarker.pose.orientation.w = 1.0;
    edgeMarker.scale.x = 0.03; 
    edgeMarker.color.r = 1.0;
    edgeMarker.color.g = 0.8;
    edgeMarker.color.b = 0.0;
    edgeMarker.color.a = 0.8;
    edgeMarker.lifetime = rclcpp::Duration::from_seconds(0);

    for (const auto& edge : edges)
    {
        if (nodeMap.find(edge.source) == nodeMap.end() || nodeMap.find(edge.target) == nodeMap.end())
        {
            continue;
        }

        GraphNode startNode = nodeMap[edge.source];
        GraphNode endNode = nodeMap[edge.target];

        if (edge.isBezier)
        {
            int numSamples = 20;
            double prevX = startNode.x;
            double prevY = startNode.y;

            for (int i = 1; i <= numSamples; ++i)
            {
                double t = static_cast<double>(i) / static_cast<double>(numSamples);
                double u = 1.0 - t;
                
                double currX = (u * u * u) * startNode.x + 3.0 * (u * u) * t * edge.cx1 + 3.0 * u * (t * t) * edge.cx2 + (t * t * t) * endNode.x;
                double currY = (u * u * u) * startNode.y + 3.0 * (u * u) * t * edge.cy1 + 3.0 * u * (t * t) * edge.cy2 + (t * t * t) * endNode.y;

                geometry_msgs::msg::Point p1, p2;
                p1.x = prevX;
                p1.y = prevY;
                p1.z = 0.0;

                p2.x = currX;
                p2.y = currY;
                p2.z = 0.0;

                edgeMarker.points.push_back(p1);
                edgeMarker.points.push_back(p2);

                prevX = currX;
                prevY = currY;
            }
        }
        else
        {
            geometry_msgs::msg::Point p1, p2;
            p1.x = startNode.x;
            p1.y = startNode.y;
            p1.z = 0.0;

            p2.x = endNode.x;
            p2.y = endNode.y;
            p2.z = 0.0;

            edgeMarker.points.push_back(p1);
            edgeMarker.points.push_back(p2);
        }
    }
    
    markerArray.markers.push_back(edgeMarker);
    m_graphMarkerPub->publish(markerArray);
}

void GraphNavigatorNode::processMenuFeedback(const visualization_msgs::msg::InteractiveMarkerFeedback::ConstSharedPtr& feedback)
{
    // The MenuHandler already verifies this was a menu click before calling this function.
    RCLCPP_INFO(this->get_logger(), "[DEBUG] Goal commanded to node via menu: %s", feedback->marker_name.c_str());
    
    auto goalMsg = std::make_shared<std_msgs::msg::String>();
    goalMsg->data = feedback->marker_name;
    
    goalCallback(goalMsg);
}

void GraphNavigatorNode::controlLoop()
{
    if (!m_odomReceived)
    {
        return; // Still wait for at least one odom message for velocity
    }

    // 1. Get the absolute map-based position via TF2
    try
    {
        geometry_msgs::msg::TransformStamped transformStamped = m_tfBuffer->lookupTransform(
            m_globalFrame, m_robotBaseFrame, tf2::TimePointZero);

        m_currentX = transformStamped.transform.translation.x;
        m_currentY = transformStamped.transform.translation.y;

        tf2::Quaternion q(
            transformStamped.transform.rotation.x,
            transformStamped.transform.rotation.y,
            transformStamped.transform.rotation.z,
            transformStamped.transform.rotation.w);
        tf2::Matrix3x3 m(q);
        
        double roll, pitch, yaw;
        m.getRPY(roll, pitch, yaw);
        m_currentYaw = yaw;
    }
    catch (const tf2::TransformException& ex)
    {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000, 
            "[DEBUG] Waiting for transform from %s to %s: %s", 
            m_globalFrame.c_str(), m_robotBaseFrame.c_str(), ex.what());
        return; 
    }

    // 2. Proceed with control logic
    geometry_msgs::msg::TwistStamped cmdVelMsg;
    cmdVelMsg.header.stamp = this->get_clock()->now();
    cmdVelMsg.header.frame_id = m_robotBaseFrame;

    bool eStopActive = (m_obstacleDetected || m_isPaused || checkGoalOvershoot());

    double linearVelocity = 0.0;
    double angularVelocity = 0.0;
    
    m_controller.computeCommand(m_currentX, m_currentY, m_currentYaw, m_currentLinearVel, m_currentAngularVel, eStopActive, linearVelocity, angularVelocity);
    
    if (m_controller.isPathComplete() && !m_pathQueue.empty())
    {
        RCLCPP_INFO(this->get_logger(), "[DEBUG] Sharp turn node reached. Loading next path segment.");
        m_currentPath = m_pathQueue.front();
        m_pathQueue.pop();
        m_goalOvershot = false;
        m_controller.setPath(m_currentPath);
    }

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
    auto currentTime = this->get_clock()->now();

    // Marker 1: The planned path (Tracking visualizer)
    visualization_msgs::msg::Marker trackingMarker;
    trackingMarker.header.frame_id = m_globalFrame;
    trackingMarker.header.stamp = currentTime;
    trackingMarker.ns = "ppt_tracking";
    trackingMarker.id = 0;
    trackingMarker.type = visualization_msgs::msg::Marker::LINE_STRIP;
    trackingMarker.action = visualization_msgs::msg::Marker::ADD;
    trackingMarker.scale.x = 0.05;
    trackingMarker.color.r = 1.0;
    trackingMarker.color.g = 0.0;
    trackingMarker.color.b = 1.0;
    trackingMarker.color.a = 1.0;
    trackingMarker.lifetime = rclcpp::Duration::from_seconds(0.2);

    for (const auto& wp : m_currentPath)
    {
        geometry_msgs::msg::Point p;
        p.x = wp.x;
        p.y = wp.y;
        p.z = 0.0;
        trackingMarker.points.push_back(p);
    }
    
    markerArray.markers.push_back(trackingMarker);

    // Marker 2: Dynamic velocity sphere (Grows based on current speed)
    visualization_msgs::msg::Marker velocityMarker;
    velocityMarker.header.frame_id = m_globalFrame;
    velocityMarker.header.stamp = currentTime;
    velocityMarker.ns = "ppt_velocity_indicator";
    velocityMarker.id = 1;
    velocityMarker.type = visualization_msgs::msg::Marker::SPHERE;
    velocityMarker.action = visualization_msgs::msg::Marker::ADD;
    
    geometry_msgs::msg::Point robotPoint;
    robotPoint.x = m_currentX;
    robotPoint.y = m_currentY;
    robotPoint.z = 0.0;
    
    velocityMarker.pose.position = robotPoint;
    
    double scale = std::max(0.1, std::abs(m_currentLinearVel) * 1.5);
    velocityMarker.scale.x = scale;
    velocityMarker.scale.y = scale;
    velocityMarker.scale.z = scale;
    
    velocityMarker.color.r = 0.0;
    velocityMarker.color.g = 1.0;
    velocityMarker.color.b = 0.5;
    velocityMarker.color.a = 0.5;
    velocityMarker.lifetime = rclcpp::Duration::from_seconds(0.2);
    
    markerArray.markers.push_back(velocityMarker);

    // Marker 3: Lookahead target point (Visualizes what the robot is steering towards)
    visualization_msgs::msg::Marker lookaheadMarker;
    lookaheadMarker.header.frame_id = m_globalFrame;
    lookaheadMarker.header.stamp = currentTime;
    lookaheadMarker.ns = "ppt_lookahead";
    lookaheadMarker.id = 2;
    lookaheadMarker.type = visualization_msgs::msg::Marker::CUBE;
    lookaheadMarker.action = visualization_msgs::msg::Marker::ADD;

    Waypoint targetWp = m_controller.getTargetWaypoint();
    lookaheadMarker.pose.position.x = targetWp.x;
    lookaheadMarker.pose.position.y = targetWp.y;
    lookaheadMarker.pose.position.z = 0.0;

    lookaheadMarker.scale.x = 0.15;
    lookaheadMarker.scale.y = 0.15;
    lookaheadMarker.scale.z = 0.15;
    lookaheadMarker.color.r = 1.0; 
    lookaheadMarker.color.g = 0.2;
    lookaheadMarker.color.b = 0.2;
    lookaheadMarker.color.a = 1.0;
    lookaheadMarker.lifetime = rclcpp::Duration::from_seconds(0.2);

    markerArray.markers.push_back(lookaheadMarker);

    m_pptMarkerPub->publish(markerArray);
}