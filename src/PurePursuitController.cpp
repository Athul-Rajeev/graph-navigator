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
    
    m_linearAccLimit = 0.5;
    m_linearDecLimit = 0.5;
    m_lateralAccLimit = 0.8;
    
    m_decelerationRadius = 1.0;
    m_creepDistance = 0.025;
    m_creepVelocity = 0.05;
    
    m_rotationTolerance = 0.1;
    m_rotationGain = 1.0;
    
    m_pathComplete = false;
    m_enableReverse = false;
    m_isReversing = false;
    m_crossTrackError = 0.0;
    
    m_activeIndex = 0;
    m_goalIndex = 0;
    m_lookaheadCurvatureGain = 1.5;
    m_isFirstCompute = true;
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

void PurePursuitController::setKinematicLimits(double linearAccLimit, double linearDecLimit, double lateralAccLimit)
{
    m_linearAccLimit = linearAccLimit;
    m_linearDecLimit = linearDecLimit;
    m_lateralAccLimit = lateralAccLimit;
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
    m_activeIndex = 0;
    m_goalIndex = 0;
    m_pathComplete = false;
    m_isReversing = false;
    m_isFirstCompute = true;

    if (m_path.size() > 1)
    {
        processPath();
        velocityProfile();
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

Waypoint PurePursuitController::getTargetWaypoint() const
{
    if (m_path.empty() || m_goalIndex >= m_path.size())
    {
        Waypoint defaultWp = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
        return defaultWp;
    }
    return m_path[m_goalIndex];
}

size_t PurePursuitController::getGoalIndex() const
{
    return m_goalIndex;
}

double PurePursuitController::calculateDistance(double x1, double y1, double x2, double y2)
{
    return std::sqrt((x2 - x1) * (x2 - x1) + (y2 - y1) * (y2 - y1));
}

double PurePursuitController::shortestAngularDistance(double fromAngle, double toAngle)
{
    double result = std::fmod(toAngle - fromAngle + M_PI, 2.0 * M_PI);
    if (result < 0.0)
    {
        result += 2.0 * M_PI;
    }
    return result - M_PI;
}

void PurePursuitController::processPath()
{
    m_path[0].distanceFromStart = 0.0;
    m_path[0].curvature = 0.0;

    for (size_t i = 1; i < m_path.size(); ++i)
    {
        double dist = calculateDistance(m_path[i - 1].x, m_path[i - 1].y, m_path[i].x, m_path[i].y);
        m_path[i].distanceFromStart = m_path[i - 1].distanceFromStart + dist;

        if (i < m_path.size() - 1)
        {
            double deltaTheta = shortestAngularDistance(m_path[i - 1].yaw, m_path[i].yaw);
            m_path[i].curvature = deltaTheta / (dist + 1e-6);
        }
        else
        {
            m_path[i].curvature = m_path[i - 1].curvature;
        }
    }
}

void PurePursuitController::velocityProfile()
{
    for (size_t i = 0; i < m_path.size(); ++i)
    {
        double maxCorneringSpeed = m_maxLinearVelocity;
        if (std::abs(m_path[i].curvature) > 1e-4)
        {
            maxCorneringSpeed = std::sqrt(m_lateralAccLimit / std::abs(m_path[i].curvature));
        }
        m_path[i].targetVelocity = std::clamp(maxCorneringSpeed, m_minLinearVelocity, m_maxLinearVelocity);
    }

    // Forward Acceleration Pass
    for (size_t i = 1; i < m_path.size(); ++i)
    {
        double dist = m_path[i].distanceFromStart - m_path[i - 1].distanceFromStart;
        double vMaxAccel = std::sqrt(m_path[i - 1].targetVelocity * m_path[i - 1].targetVelocity + 2.0 * m_linearAccLimit * dist);
        m_path[i].targetVelocity = std::min(m_path[i].targetVelocity, vMaxAccel);
    }

    // Backward Deceleration Pass
    m_path.back().targetVelocity = 0.0; // Must stop at end
    for (int i = static_cast<int>(m_path.size()) - 2; i >= 0; --i)
    {
        double dist = m_path[i + 1].distanceFromStart - m_path[i].distanceFromStart;
        double vMaxDecel = std::sqrt(m_path[i + 1].targetVelocity * m_path[i + 1].targetVelocity + 2.0 * m_linearDecLimit * dist);
        m_path[i].targetVelocity = std::min(m_path[i].targetVelocity, vMaxDecel);
        m_path[i].targetVelocity = std::max(m_path[i].targetVelocity, m_minLinearVelocity); 
    }
}

void PurePursuitController::predictRobotPosition(double& x, double& y, double& yaw, double linearVel, double angularVel, double dt)
{
    // Dead reckoning integration to fill gaps between sensor updates
    x += linearVel * std::cos(yaw) * dt;
    y += linearVel * std::sin(yaw) * dt;
    yaw += angularVel * dt;
}

void PurePursuitController::computeCommand(double currentX, double currentY, double currentYaw, double currentLinearVel, double currentAngularVel, bool eStopActive, double& outLinearVelocity, double& outAngularVelocity)
{
    if (eStopActive || m_path.empty() || m_pathComplete)
    {
        outLinearVelocity = 0.0;
        outAngularVelocity = 0.0;
        return;
    }

    auto now = std::chrono::steady_clock::now();
    double dt = 0.0;
    
    if (m_isFirstCompute)
    {
        m_isFirstCompute = false;
    }
    else
    {
        dt = std::chrono::duration<double>(now - m_lastComputeTime).count();
    }
    m_lastComputeTime = now;

    // 1. State Prediction (Dead Reckoning) 
    double predX = currentX;
    double predY = currentY;
    double predYaw = currentYaw;
    
    // If the control loop runs much faster than the odom callback, predict ahead
    if (dt > 0.0 && dt < 0.2) 
    {
        predictRobotPosition(predX, predY, predYaw, currentLinearVel, currentAngularVel, dt);
    }

    // 2. Continuous Vector Projection Localization
    double minProjectionLength = std::numeric_limits<double>::max();
    size_t closestIndex = m_activeIndex;
    double bestProjectionFactor = 0.0;
    size_t searchWindow = std::min(m_activeIndex + 20, m_path.size() - 1);

    for (size_t i = m_activeIndex; i < searchWindow; ++i)
    {
        double pathDx = m_path[i + 1].x - m_path[i].x;
        double pathDy = m_path[i + 1].y - m_path[i].y;
        double robotDx = predX - m_path[i].x;
        double robotDy = predY - m_path[i].y;

        double segmentLengthSq = pathDx * pathDx + pathDy * pathDy;
        double projectionFactor = 0.0;

        if (segmentLengthSq > 1e-6)
        {
            projectionFactor = (robotDx * pathDx + robotDy * pathDy) / segmentLengthSq;
        }

        projectionFactor = std::clamp(projectionFactor, 0.0, 1.0);

        double projX = m_path[i].x + projectionFactor * pathDx;
        double projY = m_path[i].y + projectionFactor * pathDy;
        
        double currentCTE = calculateDistance(predX, predY, projX, projY);

        if (currentCTE < minProjectionLength)
        {
            minProjectionLength = currentCTE;
            bestProjectionFactor = projectionFactor;
            closestIndex = i;
        }
    }

    m_activeIndex = closestIndex;
    m_crossTrackError = minProjectionLength;

    double interpolatedX = m_path[m_activeIndex].x + bestProjectionFactor * (m_path[m_activeIndex + 1].x - m_path[m_activeIndex].x);
    double interpolatedY = m_path[m_activeIndex].y + bestProjectionFactor * (m_path[m_activeIndex + 1].y - m_path[m_activeIndex].y);

    double distanceToLast = calculateDistance(predX, predY, m_path.back().x, m_path.back().y);
    if (m_activeIndex >= m_path.size() - 2 || distanceToLast < 0.05)
    {
        m_pathComplete = true;
        outLinearVelocity = 0.0;
        outAngularVelocity = 0.0;
        return;
    }

    // 3. Dynamic Lookahead Calculation (Velocity & Curvature Adaptive)
    double absVel = std::abs(currentLinearVel);
    double maxVelScaled = m_maxLinearVelocity * m_velocityFactor;
    double dynamicLookahead = m_minLookahead;
    
    // Base Lookahead based on speed
    if (absVel > maxVelScaled)
    {
        dynamicLookahead = m_minLookahead + (m_kla * (absVel - maxVelScaled));
    }
    dynamicLookahead = std::clamp(dynamicLookahead, m_minLookahead, m_maxLookahead);

    // Curvature Adaptation: Scan ahead to find the sharpest curve in the lookahead window
    double maxCurvature = 0.0;
    double searchDist = 0.0;
    size_t searchIndex = m_activeIndex;

    while (searchIndex < m_path.size() - 1 && searchDist < dynamicLookahead)
    {
        if (std::abs(m_path[searchIndex].curvature) > maxCurvature)
        {
            maxCurvature = std::abs(m_path[searchIndex].curvature);
        }
        
        searchDist += calculateDistance(m_path[searchIndex].x, m_path[searchIndex].y, m_path[searchIndex + 1].x, m_path[searchIndex + 1].y);
        searchIndex++;
    }

    // Shrink the lookahead distance based on the upcoming curvature
    if (maxCurvature > 1e-4)
    {
        // Formula: Ld = Ld_base / (1 + (Gain * Curvature))
        dynamicLookahead = dynamicLookahead / (1.0 + (m_lookaheadCurvatureGain * maxCurvature));
        dynamicLookahead = std::clamp(dynamicLookahead, m_minLookahead, m_maxLookahead);
    }

    // 4. Exact Lookahead Point Extraction
    // double locus = 0.0;
    m_goalIndex = m_activeIndex;
    
    while (m_goalIndex < m_path.size() - 1)
    {
        double distFromInterpolated = calculateDistance(interpolatedX, interpolatedY, m_path[m_goalIndex].x, m_path[m_goalIndex].y);
        
        if (distFromInterpolated >= dynamicLookahead)
        {
            break;
        }
        m_goalIndex++;
    }

    double targetX = m_path[m_goalIndex].x;
    double targetY = m_path[m_goalIndex].y;

    // 5. In-Place Rotation 
    size_t tangentIndex = std::min(m_activeIndex + 5, m_path.size() - 1);
    double pathYaw = m_path[tangentIndex].yaw;
    double desiredStartingTheta = shortestAngularDistance(predYaw, pathYaw);
    
    m_isReversing = false;
    if (m_enableReverse && std::abs(desiredStartingTheta) > (M_PI / 2.0))
    {
        desiredStartingTheta = shortestAngularDistance(predYaw + M_PI, pathYaw);
        m_isReversing = true;
    }
    
    bool massiveError = std::abs(desiredStartingTheta) > (M_PI / 4.0);
    bool slowAndInaccurate = (std::abs(currentLinearVel) < 0.05) && (std::abs(desiredStartingTheta) > m_rotationTolerance);

    if (massiveError || slowAndInaccurate)
    {
        outLinearVelocity = 0.0;
        int sign = (desiredStartingTheta > 0.0) ? 1 : -1;
        outAngularVelocity = sign * std::clamp(m_rotationGain * std::abs(desiredStartingTheta), 0.1, m_maxAngularVelocity);
        return;
    }

    // 6. Kinematic Velocity Application
    double targetLinearVel = m_path[m_activeIndex].targetVelocity;
    
    if (distanceToLast <= m_creepDistance)
    {
        targetLinearVel = m_creepVelocity;
    }

    // 7. Algebraic Steering Math (Transform target to local frame)
    double dx = targetX - predX;
    double dy = targetY - predY;
    
    double localX = std::cos(-predYaw) * dx - std::sin(-predYaw) * dy;
    double localY = std::sin(-predYaw) * dx + std::cos(-predYaw) * dy;
    
    if (m_isReversing)
    {
        localX = -localX;
        localY = -localY;
    }

    double actualLookaheadDistSq = localX * localX + localY * localY;
    double safeLdSq = std::max(actualLookaheadDistSq, 0.04); 
    
    double steeringCurvature = (2.0 * localY) / safeLdSq;
    
    outAngularVelocity = targetLinearVel * steeringCurvature;
    outAngularVelocity = std::clamp(outAngularVelocity, -m_maxAngularVelocity, m_maxAngularVelocity);
    outLinearVelocity = m_isReversing ? -targetLinearVel : targetLinearVel;
}

void PurePursuitController::setLookaheadDistance(double lookahead)
{
    m_maxLookahead = lookahead;
    m_minLookahead = std::max(0.1, lookahead * 0.5);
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
    (void)reduction;
}

void PurePursuitController::setLookaheadCurvatureGain(double gain)
{
    m_lookaheadCurvatureGain = gain;
}