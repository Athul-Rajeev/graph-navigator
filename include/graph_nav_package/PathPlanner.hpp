#pragma once

#include <string>
#include <vector>
#include <unordered_map>
#include "PurePursuitController.hpp"

struct GraphNode
{
    std::string id;
    double x;
    double y;
};

struct GraphEdge
{
    std::string source;
    std::string target;
    bool isBidirectional;
    bool isBezier;
    double cx1;
    double cy1;
    double cx2;
    double cy2;
};

class PathPlanner
{
public:
    PathPlanner();
    
    void buildGraph(const std::vector<GraphNode>& nodes, const std::vector<GraphEdge>& edges);
    std::vector<std::vector<Waypoint>> findShortestPath(const std::string& startId, const std::string& targetId, double sharpTurnThreshold = 0.785); // 0.785 rad is ~45 degrees
    std::string getNearestNodeId(double currentX, double currentY);

private:
    struct AdjacencyEdge
    {
        std::string targetId;
        double weight;
        bool isBezier;
        double cx1;
        double cy1;
        double cx2;
        double cy2;
    };

    std::unordered_map<std::string, GraphNode> m_nodes;
    std::unordered_map<std::string, std::vector<AdjacencyEdge>> m_adjacencyList;

    double calculateDistance(double x1, double y1, double x2, double y2);
    double calculateBezierLength(double startX, double startY, double cx1, double cy1, double cx2, double cy2, double endX, double endY);
    double shortestAngularDistance(double fromAngle, double toAngle);
    std::vector<Waypoint> sampleBezier(double startX, double startY, double cx1, double cy1, double cx2, double cy2, double endX, double endY, int numSamples);
};