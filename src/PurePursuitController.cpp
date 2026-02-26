#include "PurePursuitController.hpp"

PurePursuitController::PurePursuitController()
{
    m_maxLinearVelocity = 1.0;
    m_minLinearVelocity = 0.1;
    m_maxAngularVelocity = 1.5;
    
    m_minLookahead = 0.5;
    m_maxLookahead = 2.0;
    m_kla = 0.5;
    m_velocityFactor = 0.8;
    
    m_decelerationRadius = 1.0;
    m_creepDistance = 0.15;
    m_creepVelocity = 0.05;
    
    m_rotationTolerance = 0.1;
    m_rotationGain = 1.0;
    
    m_pathComplete = false;
    m_enableReverse = false;
    m_isReversing = false;
    m_crossTrackError = 0.0;
    m_lastFoundIndex = 0;
    m_goalIndex = 0;
}

PurePursuitController::~PurePursuitController()
{
}

void PurePursuitController::setVelocityLimits(double maxLinear, double minLinear, double maxAngular)
{
    m_maxLinearVelocity = maxLinear;
    m_minLinearVelocity = minLinear;
    m_maxAngularVelocity = maxAngular;
}

void PurePursuitController::setLookaheadParams(double minLookahead, double maxLookahead, double kla, double velocityFactor)
{
    m_minLookahead = minLookahead;
    m_maxLookahead = maxLookahead;
    m_kla = kla;
    m_velocityFactor = velocityFactor;
}

void PurePursuitController::setDecelerationParams(double decelerationRadius, double creepDistance, double creepVelocity)
{
    m_decelerationRadius = decelerationRadius;
    m_creepDistance = creepDistance;
    m_creepVelocity = creepVelocity;
}

void PurePursuitController::setInPlaceRotationParams(double rotationTolerance, double rotationGain)
{
    m_rotationTolerance = rotationTolerance;
    m_rotationGain = rotationGain;
}

void PurePursuitController::setReverseModeEnabled(bool enabled)
{
    m_enableReverse = enabled;
}

void PurePursuitController::setPath(const std::vector<Waypoint>& path)
{
    m_path = path;
    m_lastFoundIndex = 0;
    m_pathComplete = false;
    m_isReversing = false;
    buildRTree();
}

void PurePursuitController::buildRTree()
{
    m_pathRtree.clear();
    for (size_t i = 0; i < m_path.size(); ++i)
    {
        BgPoint point(m_path[i].x, m_path[i].y);
        m_pathRtree.insert(std::make_pair(point, i));
    }
}

bool PurePursuitController::isPathComplete() const
{
    return m_pathComplete;
}

double PurePursuitController::getCrossTrackError() const
{
    return m_crossTrackError;
}

double PurePursuitController::calculateDistance(double x1, double y1, double x2, double y2)
{
    return std::sqrt((x2 - x1) * (x2 - x1) + (y2 - y1) * (y2 - y1));
}

double PurePursuitController::shortestAngularDistance(double fromAngle, double toAngle)
{
    double result = std::fmod(toAngle - fromAngle + M_PI, 2.0 * M_PI);
    if (result < 0)
    {
        result += 2.0 * M_PI;
    }
    return result - M_PI;
}

double PurePursuitController::computeCurvature(const Waypoint& p1, const Waypoint& p2)
{
    double deltaTheta = shortestAngularDistance(p1.yaw, p2.yaw);
    double deltaS = calculateDistance(p1.x, p1.y, p2.x, p2.y);
    if (deltaS < 1e-4)
    {
        return 0.0;
    }
    return -1.0 * deltaTheta / deltaS;
}

void PurePursuitController::computeCommand(double currentX, double currentY, double currentYaw, double currentLinearVel, double currentAngularVel, bool eStopActive, double& outLinearVelocity, double& outAngularVelocity)
{
    if (eStopActive || m_path.empty() || m_pathComplete)
    {
        outLinearVelocity = 0.0;
        outAngularVelocity = 0.0;
        return;
    }

    // 1. Find nearest point using RTree
    BgPoint queryPoint(currentX, currentY);
    std::vector<RTreeValue> nearestResult;
    m_pathRtree.query(bgi::nearest(queryPoint, 1), std::back_inserter(nearestResult));
    
    if (!nearestResult.empty())
    {
        m_lastFoundIndex = nearestResult[0].second;
        m_crossTrackError = calculateDistance(currentX, currentY, m_path[m_lastFoundIndex].x, m_path[m_lastFoundIndex].y);
    }

    double distanceToLast = calculateDistance(currentX, currentY, m_path.back().x, m_path.back().y);
    
    // Goal overshoot and completion check
    if (m_lastFoundIndex >= m_path.size() - 1 || distanceToLast < 0.05)
    {
        m_pathComplete = true;
        outLinearVelocity = 0.0;
        outAngularVelocity = 0.0;
        return;
    }

    // 2. Check for starting in-place rotation
    double desiredStartingTheta = shortestAngularDistance(currentYaw, m_path[m_lastFoundIndex].yaw);
    
    if (std::abs(desiredStartingTheta) > m_rotationTolerance && distanceToLast > m_decelerationRadius)
    {
        outLinearVelocity = 0.0;
        int sign = (desiredStartingTheta > 0.0) ? 1 : -1;
        outAngularVelocity = sign * std::clamp(m_rotationGain * std::abs(desiredStartingTheta), 0.1, m_maxAngularVelocity);
        return;
    }

    // 3. Dynamic Lookahead Calculation
    double absVel = std::abs(currentLinearVel);
    double maxVelScaled = m_maxLinearVelocity * m_velocityFactor;
    double dynamicLookahead = m_minLookahead;
    
    if (absVel > maxVelScaled)
    {
        dynamicLookahead = m_minLookahead + (m_kla * (absVel - maxVelScaled));
    }
    dynamicLookahead = std::clamp(dynamicLookahead, m_minLookahead, m_maxLookahead);

    // 4. Find Goal Point
    double locus = 0.0;
    m_goalIndex = m_lastFoundIndex;
    
    while (dynamicLookahead > locus && (m_goalIndex + 1) < m_path.size())
    {
        double segmentDistance = calculateDistance(m_path[m_goalIndex].x, m_path[m_goalIndex].y, m_path[m_goalIndex + 1].x, m_path[m_goalIndex + 1].y);
        locus += segmentDistance;
        m_goalIndex++;
    }

    // 5. Compute Curvature and target linear velocity
    double curvature = computeCurvature(m_path[m_lastFoundIndex], m_path[m_goalIndex]);
    double targetLinearVel = m_maxLinearVelocity;
    
    if (distanceToLast <= m_creepDistance)
    {
        targetLinearVel = m_creepVelocity;
    }
    else if (distanceToLast < m_decelerationRadius)
    {
        double speedRange = m_maxLinearVelocity - m_creepVelocity;
        double distanceRatio = (distanceToLast - m_creepDistance) / (m_decelerationRadius - m_creepDistance);
        targetLinearVel = m_creepVelocity + (speedRange * distanceRatio);
    }
    
    // Slow down for sharp curves
    double curveSlowdown = std::exp(-1.0 * std::abs(curvature));
    targetLinearVel *= curveSlowdown;
    targetLinearVel = std::clamp(targetLinearVel, m_minLinearVelocity, m_maxLinearVelocity);

    // 6. Compute Steering (Angular Velocity)
    double targetX = m_path[m_goalIndex].x;
    double targetY = m_path[m_goalIndex].y;
    
    // Reverse mode check
    m_isReversing = false;
    if (m_enableReverse)
    {
        double angleToTarget = std::atan2(targetY - currentY, targetX - currentX);
        double angleDiff = std::abs(shortestAngularDistance(currentYaw, angleToTarget));
        if (angleDiff > M_PI / 2.0)
        {
            m_isReversing = true;
        }
    }

    double alpha = std::atan2(targetY - currentY, targetX - currentX) - currentYaw;
    
    if (m_isReversing)
    {
        alpha = shortestAngularDistance(currentYaw + M_PI, std::atan2(targetY - currentY, targetX - currentX));
    }
    
    alpha = shortestAngularDistance(0.0, alpha);

    double lateralShift = dynamicLookahead * std::sin(alpha);
    double steeringCurvature = (2.0 * lateralShift) / (dynamicLookahead * dynamicLookahead);
    
    outAngularVelocity = targetLinearVel * steeringCurvature;
    outAngularVelocity = std::clamp(outAngularVelocity, -m_maxAngularVelocity, m_maxAngularVelocity);

    outLinearVelocity = m_isReversing ? -targetLinearVel : targetLinearVel;
}

void PurePursuitController::setLookaheadDistance(double lookahead)
{
    m_maxLookahead = lookahead;
    m_minLookahead = std::max(0.1, lookahead * 0.5); // Safely scale minimum
}

void PurePursuitController::setMaxLinearVelocity(double maxLinear)
{
    m_maxLinearVelocity = maxLinear;
}

void PurePursuitController::setMinLinearVelocity(double minLinear)
{
    m_minLinearVelocity = minLinear;
}

void PurePursuitController::setMaxAngularVelocity(double maxAngular)
{
    m_maxAngularVelocity = maxAngular;
}

void PurePursuitController::setDecelerationRadius(double radius)
{
    m_decelerationRadius = radius;
}

void PurePursuitController::setMinTurnReduction(double reduction)
{
    // The upgraded version uses an exponential curve for slowdowns, 
    // but we can leave this here to satisfy the compiler and parameter server.
}