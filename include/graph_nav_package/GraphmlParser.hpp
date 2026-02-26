#pragma once

#include <string>
#include <vector>
#include "PathPlanner.hpp"
#include <fstream>
#include <sstream>
#include <iostream>

class GraphmlParser
{
public:
    GraphmlParser();

    std::vector<GraphNode> parseNodes(const std::string& filePath);
    std::vector<GraphEdge> parseEdges(const std::string& filePath);

private:
    std::string extractStringBetween(const std::string& sourceString, const std::string& startDelim, const std::string& endDelim);
};