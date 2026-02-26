#include "PathPlanner.hpp"
#include <cmath>
#include <queue>
#include <limits>
#include <algorithm>

PathPlanner::PathPlanner()
{
}

double PathPlanner::calculateDistance(double x1, double y1, double x2, double y2)
{
    return std::sqrt((x2 - x1) * (x2 - x1) + (y2 - y1) * (y2 - y1));
}

void PathPlanner::buildGraph(const std::vector<GraphNode>& nodes, const std::vector<GraphEdge>& edges)
{
    m_nodes.clear();
    m_adjacencyList.clear();

    for (const auto& node : nodes)
    {
        m_nodes[node.id] = node;
    }

    for (const auto& edge : edges)
    {
        if (m_nodes.find(edge.source) == m_nodes.end() || m_nodes.find(edge.target) == m_nodes.end())
        {
            continue;
        }

        double dist = calculateDistance(m_nodes[edge.source].x, m_nodes[edge.source].y, m_nodes[edge.target].x, m_nodes[edge.target].y);

        m_adjacencyList[edge.source].push_back({edge.target, dist});

        if (edge.isBidirectional)
        {
            m_adjacencyList[edge.target].push_back({edge.source, dist});
        }
    }
}

std::vector<Waypoint> PathPlanner::findShortestPath(const std::string& startId, const std::string& targetId)
{
    std::vector<Waypoint> path;
    
    if (m_nodes.find(startId) == m_nodes.end() || m_nodes.find(targetId) == m_nodes.end())
    {
        return path;
    }

    std::unordered_map<std::string, double> distances;
    std::unordered_map<std::string, std::string> previous;
    
    for (const auto& pair : m_nodes)
    {
        distances[pair.first] = std::numeric_limits<double>::infinity();
    }
    
    distances[startId] = 0.0;

    auto cmp = [&distances](const std::string& left, const std::string& right) { return distances[left] > distances[right]; };
    std::priority_queue<std::string, std::vector<std::string>, decltype(cmp)> queue(cmp);
    
    queue.push(startId);

    while (!queue.empty())
    {
        std::string current = queue.top();
        queue.pop();

        if (current == targetId)
        {
            break;
        }

        for (const auto& neighbor : m_adjacencyList[current])
        {
            double newDist = distances[current] + neighbor.weight;
            
            if (newDist < distances[neighbor.targetId])
            {
                distances[neighbor.targetId] = newDist;
                previous[neighbor.targetId] = current;
                queue.push(neighbor.targetId);
            }
        }
    }

    if (distances[targetId] == std::numeric_limits<double>::infinity())
    {
        return path;
    }

    std::string current = targetId;
    std::vector<std::string> idPath;
    
    while (current != startId)
    {
        idPath.push_back(current);
        current = previous[current];
    }
    
    idPath.push_back(startId);
    std::reverse(idPath.begin(), idPath.end());

    for (const auto& id : idPath)
    {
        Waypoint wp;
        wp.x = m_nodes[id].x;
        wp.y = m_nodes[id].y;
        path.push_back(wp);
    }

    return path;
}

std::string PathPlanner::getNearestNodeId(double currentX, double currentY)
{
    std::string nearestId = "";
    double minDistance = std::numeric_limits<double>::max();

    for (const auto& pair : m_nodes)
    {
        double dist = calculateDistance(currentX, currentY, pair.second.x, pair.second.y);
        
        if (dist < minDistance)
        {
            minDistance = dist;
            nearestId = pair.first;
        }
    }

    return nearestId;
}