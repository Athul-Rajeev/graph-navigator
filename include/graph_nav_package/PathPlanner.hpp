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
};

class PathPlanner
{
public:
    PathPlanner();
    
    void buildGraph(const std::vector<GraphNode>& nodes, const std::vector<GraphEdge>& edges);
    std::vector<Waypoint> findShortestPath(const std::string& startId, const std::string& targetId);
    std::string getNearestNodeId(double currentX, double currentY);

private:
    struct AdjacencyEdge
    {
        std::string targetId;
        double weight;
    };

    std::unordered_map<std::string, GraphNode> m_nodes;
    std::unordered_map<std::string, std::vector<AdjacencyEdge>> m_adjacencyList;

    double calculateDistance(double x1, double y1, double x2, double y2);
};