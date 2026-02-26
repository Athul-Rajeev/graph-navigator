#include "GraphmlParser.hpp"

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
    std::string currentSource = "";
    std::string currentTarget = "";

    while (std::getline(fileStream, currentLine))
    {
        if (currentLine.find("<edge id=") != std::string::npos)
        {
            currentSource = extractStringBetween(currentLine, "source=\"", "\"");
            
            size_t targetStart = currentLine.find("target=\"");
            if (targetStart != std::string::npos)
            {
                currentTarget = extractStringBetween(currentLine.substr(targetStart), "target=\"", "\">");
            }
        }
        else if (currentLine.find("<data key=\"bidirectional\">") != std::string::npos && !currentSource.empty())
        {
            std::string bidirString = extractStringBetween(currentLine, "<data key=\"bidirectional\">", "</data>");
            
            GraphEdge newEdge;
            newEdge.source = currentSource;
            newEdge.target = currentTarget;
            newEdge.isBidirectional = (bidirString == "true");
            
            parsedEdges.push_back(newEdge);
            
            currentSource = "";
            currentTarget = "";
        }
    }

    return parsedEdges;
}