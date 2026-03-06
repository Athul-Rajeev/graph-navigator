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

std::vector<Waypoint> PathPlanner::sampleBezier(double startX, double startY, double cx1, double cy1, double cx2, double cy2, double endX, double endY, int numSamples)
{
    std::vector<Waypoint> points;
    
    // We intentionally start i=1 so we don't duplicate the start node of the segment
    for (int i = 1; i <= numSamples; ++i)
    {
        double t = static_cast<double>(i) / static_cast<double>(numSamples);
        double u = 1.0 - t;
        double tt = t * t;
        double uu = u * u;
        double uuu = uu * u;
        double ttt = tt * t;

        Waypoint wp;
        wp.x = uuu * startX + 3.0 * uu * t * cx1 + 3.0 * u * tt * cx2 + ttt * endX;
        wp.y = uuu * startY + 3.0 * uu * t * cy1 + 3.0 * u * tt * cy2 + ttt * endY;
        wp.yaw = 0.0; 
        
        wp.curvature = 0.0;
        wp.distanceFromStart = 0.0;
        wp.targetVelocity = 0.0;
        
        points.push_back(wp);
    }
    
    return points;
}

double PathPlanner::calculateBezierLength(double startX, double startY, double cx1, double cy1, double cx2, double cy2, double endX, double endY)
{
    // Use a fixed 20 samples just to approximate the weight for Dijkstra
    std::vector<Waypoint> samples = sampleBezier(startX, startY, cx1, cy1, cx2, cy2, endX, endY, 20);
    double length = 0.0;
    
    double prevX = startX;
    double prevY = startY;
    
    for (const auto& wp : samples)
    {
        length += calculateDistance(prevX, prevY, wp.x, wp.y);
        prevX = wp.x;
        prevY = wp.y;
    }
    
    return length;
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

        double edgeWeight = 0.0;
        
        if (edge.isBezier)
        {
            edgeWeight = calculateBezierLength(m_nodes[edge.source].x, m_nodes[edge.source].y, edge.cx1, edge.cy1, edge.cx2, edge.cy2, m_nodes[edge.target].x, m_nodes[edge.target].y);
        }
        else
        {
            edgeWeight = calculateDistance(m_nodes[edge.source].x, m_nodes[edge.source].y, m_nodes[edge.target].x, m_nodes[edge.target].y);
        }

        AdjacencyEdge forwardEdge;
        forwardEdge.targetId = edge.target;
        forwardEdge.weight = edgeWeight;
        forwardEdge.isBezier = edge.isBezier;
        forwardEdge.cx1 = edge.cx1;
        forwardEdge.cy1 = edge.cy1;
        forwardEdge.cx2 = edge.cx2;
        forwardEdge.cy2 = edge.cy2;
        
        m_adjacencyList[edge.source].push_back(forwardEdge);

        if (edge.isBidirectional)
        {
            AdjacencyEdge reverseEdge;
            reverseEdge.targetId = edge.source;
            reverseEdge.weight = edgeWeight;
            reverseEdge.isBezier = edge.isBezier;
            
            // Reversing travel direction on a cubic bezier requires reversing the control points
            reverseEdge.cx1 = edge.cx2;
            reverseEdge.cy1 = edge.cy2;
            reverseEdge.cx2 = edge.cx1;
            reverseEdge.cy2 = edge.cy1;
            
            m_adjacencyList[edge.target].push_back(reverseEdge);
        }
    }
}

std::vector<Waypoint> PathPlanner::findShortestPath(const std::string& startId, const std::string& targetId)
{
    std::vector<Waypoint> finalPath;
    
    if (m_nodes.find(startId) == m_nodes.end() || m_nodes.find(targetId) == m_nodes.end())
    {
        return finalPath;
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
        return finalPath;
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

    Waypoint startWp;
    startWp.x = m_nodes[idPath[0]].x;
    startWp.y = m_nodes[idPath[0]].y;
    startWp.yaw = 0.0;
    
    startWp.curvature = 0.0;
    startWp.distanceFromStart = 0.0;
    startWp.targetVelocity = 0.0;
    
    finalPath.push_back(startWp);

    for (size_t i = 0; i < idPath.size() - 1; ++i)
    {
        std::string fromId = idPath[i];
        std::string toId = idPath[i + 1];
        
        AdjacencyEdge takenEdge;
        takenEdge.isBezier = false;
        
        for (const auto& adj : m_adjacencyList[fromId])
        {
            if (adj.targetId == toId)
            {
                takenEdge = adj;
                break;
            }
        }

        if (takenEdge.isBezier)
        {
            int samples = std::max(10, static_cast<int>(takenEdge.weight / 0.05)); 
            std::vector<Waypoint> segment = sampleBezier(m_nodes[fromId].x, m_nodes[fromId].y, takenEdge.cx1, takenEdge.cy1, takenEdge.cx2, takenEdge.cy2, m_nodes[toId].x, m_nodes[toId].y, samples);
            finalPath.insert(finalPath.end(), segment.begin(), segment.end());
        }
        else
        {
            // NEW LOGIC: Interpolate straight lines every ~5cm
            double startX = m_nodes[fromId].x;
            double startY = m_nodes[fromId].y;
            double endX = m_nodes[toId].x;
            double endY = m_nodes[toId].y;
            
            double dist = calculateDistance(startX, startY, endX, endY);
            int samples = std::max(2, static_cast<int>(dist / 0.05));
            
            for (int j = 1; j <= samples; ++j)
            {
                double t = static_cast<double>(j) / static_cast<double>(samples);
                Waypoint wp;
                wp.x = startX + t * (endX - startX);
                wp.y = startY + t * (endY - startY);
                wp.yaw = 0.0;

                wp.curvature = 0.0;
                wp.distanceFromStart = 0.0;
                wp.targetVelocity = 0.0;
                
                finalPath.push_back(wp);
            }
        }
    }

    for (size_t i = 0; i < finalPath.size() - 1; ++i)
    {
        finalPath[i].yaw = std::atan2(finalPath[i + 1].y - finalPath[i].y, finalPath[i + 1].x - finalPath[i].x);
    }
    
    if (finalPath.size() > 1)
    {
        finalPath.back().yaw = finalPath[finalPath.size() - 2].yaw;
    }

    return finalPath;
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