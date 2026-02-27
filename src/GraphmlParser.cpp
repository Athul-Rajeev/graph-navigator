#include "GraphmlParser.hpp"
#include <iostream>
#include <sstream>

GraphmlParser::GraphmlParser()
{
}

std::string GraphmlParser::extractStringBetween(const std::string& sourceString, const std::string& startDelim, const std::string& endDelim)
{
    size_t startPos = sourceString.find(startDelim);
    
    if (startPos == std::string::npos)
    {
        return "";
    }
    
    startPos += startDelim.length();

    size_t endPos = sourceString.find(endDelim, startPos);
    
    if (endPos == std::string::npos)
    {
        return "";
    }

    return sourceString.substr(startPos, endPos - startPos);
}

std::vector<GraphNode> GraphmlParser::parseNodes(const std::string& filePath)
{
    std::vector<GraphNode> parsedNodes;
    std::ifstream fileStream(filePath);
    
    if (!fileStream.is_open())
    {
        std::cerr << "Failed to open GraphML file: " << filePath << std::endl;
        return parsedNodes;
    }

    std::string currentLine;
    std::string currentNodeId = "";

    while (std::getline(fileStream, currentLine))
    {
        if (currentLine.find("<node id=") != std::string::npos)
        {
            currentNodeId = extractStringBetween(currentLine, "<node id=\"", "\">");
        }
        else if (currentLine.find("<data key=\"pose\">") != std::string::npos && !currentNodeId.empty())
        {
            std::string poseString = extractStringBetween(currentLine, "<data key=\"pose\">", "</data>");
            std::istringstream stringStream(poseString);
            
            GraphNode newNode;
            newNode.id = currentNodeId;
            
            double poseValues[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
            
            for (int i = 0; i < 6; ++i)
            {
                stringStream >> poseValues[i];
            }
            
            newNode.x = poseValues[0];
            newNode.y = poseValues[1];
            
            parsedNodes.push_back(newNode);
            currentNodeId = "";
        }
    }

    return parsedNodes;
}

std::vector<GraphEdge> GraphmlParser::parseEdges(const std::string& filePath)
{
    std::vector<GraphEdge> parsedEdges;
    std::ifstream fileStream(filePath);
    
    if (!fileStream.is_open())
    {
        return parsedEdges;
    }

    std::string currentLine;
    GraphEdge currentEdge;
    bool insideEdge = false;

    while (std::getline(fileStream, currentLine))
    {
        if (currentLine.find("<edge ") != std::string::npos)
        {
            insideEdge = true;
            
            currentEdge.source = extractStringBetween(currentLine, "source=\"", "\"");
            
            size_t targetStart = currentLine.find("target=\"");
            if (targetStart != std::string::npos)
            {
                currentEdge.target = extractStringBetween(currentLine.substr(targetStart), "target=\"", "\">");
                if (currentEdge.target.empty()) 
                {
                    currentEdge.target = extractStringBetween(currentLine.substr(targetStart), "target=\"", "\"");
                }
            }

            currentEdge.isBidirectional = false;
            currentEdge.isBezier = false;
            currentEdge.cx1 = 0.0;
            currentEdge.cy1 = 0.0;
            currentEdge.cx2 = 0.0;
            currentEdge.cy2 = 0.0;
        }
        else if (insideEdge && currentLine.find("</edge>") != std::string::npos)
        {
            if (!currentEdge.source.empty() && !currentEdge.target.empty())
            {
                parsedEdges.push_back(currentEdge);
            }
            insideEdge = false;
        }
        else if (insideEdge)
        {
            if (currentLine.find("<data key=\"bidirectional\">") != std::string::npos)
            {
                std::string val = extractStringBetween(currentLine, "<data key=\"bidirectional\">", "</data>");
                currentEdge.isBidirectional = (val == "true");
            }
            else if (currentLine.find("<data key=\"type\">") != std::string::npos)
            {
                std::string val = extractStringBetween(currentLine, "<data key=\"type\">", "</data>");
                if (val == "1")
                {
                    currentEdge.isBezier = true;
                }
            }
            else if (currentLine.find("<data key=\"control.points.pose\">") != std::string::npos)
            {
                // Ensure it is not a self-closing empty tag like <data key="control.points.pose"/>
                if (currentLine.find("</data>") != std::string::npos)
                {
                    std::string poseString = extractStringBetween(currentLine, "<data key=\"control.points.pose\">", "</data>");
                    
                    if (!poseString.empty())
                    {
                        std::istringstream stringStream(poseString);
                        double poseValues[12] = {0.0};
                        
                        for (int i = 0; i < 12; ++i)
                        {
                            stringStream >> poseValues[i];
                        }
                        
                        // X1 and Y1
                        currentEdge.cx1 = poseValues[0];
                        currentEdge.cy1 = poseValues[1];
                        
                        // X2 and Y2 (Index 6 and 7 skip the Z, Roll, Pitch, Yaw of the first point)
                        currentEdge.cx2 = poseValues[6];
                        currentEdge.cy2 = poseValues[7];
                    }
                }
            }
        }
    }

    return parsedEdges;
}