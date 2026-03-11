#ifndef PURE_PURSUIT_CONTROLLER_HPP
#define PURE_PURSUIT_CONTROLLER_HPP

#include <iostream>
#include <vector>
#include <cmath>
#include <algorithm>
#include <limits>
#include <chrono>

struct Waypoint
{
    double x;
    double y;
    double yaw;
    double curvature;
    double distanceFromStart;
    double targetVelocity;
};

class PurePursuitController
{
public:
    PurePursuitController();
    ~PurePursuitController();

    void setPath(const std::vector<Waypoint>& path);
    void computeCommand(double currentX, double currentY, double currentYaw, double currentLinearVel, double currentAngularVel, bool eStopActive, double& outLinearVelocity, double& outAngularVelocity);
    
    void setVelocityLimits(double maxLinear, double minLinear, double maxAngular);
    void setLookaheadParams(double minLookahead, double maxLookahead, double kla, double velocityFactor);
    void setDecelerationParams(double decelerationRadius, double creepDistance, double creepVelocity);
    void setKinematicLimits(double linearAccLimit, double linearDecLimit, double lateralAccLimit);
    void setInPlaceRotationParams(double rotationTolerance, double rotationGain);
    void setReverseModeEnabled(bool enabled);
    void setLookaheadCurvatureGain(double gain);

    bool isPathComplete() const;
    double getCrossTrackError() const;
    Waypoint getTargetWaypoint() const;
    size_t getGoalIndex() const;

    void setLookaheadDistance(double lookahead);
    void setMaxLinearVelocity(double maxLinear);
    void setMinLinearVelocity(double minLinear);
    void setMaxAngularVelocity(double maxAngular);
    void setDecelerationRadius(double radius);
    void setMinTurnReduction(double reduction);

private:
    double calculateDistance(double x1, double y1, double x2, double y2);
    double shortestAngularDistance(double fromAngle, double toAngle);
    
    void processPath();
    void velocityProfile();
    void predictRobotPosition(double& x, double& y, double& yaw, double linearVel, double angularVel, double dt);
    
    std::vector<Waypoint> m_path;
    
    double m_maxLinearVelocity;
    double m_minLinearVelocity;
    double m_maxAngularVelocity;
    
    double m_minLookahead;
    double m_maxLookahead;
    double m_kla;
    double m_velocityFactor;
    
    double m_linearAccLimit;
    double m_linearDecLimit;
    double m_lateralAccLimit;
    
    double m_decelerationRadius;
    double m_creepDistance;
    double m_creepVelocity;
    
    double m_rotationTolerance;
    double m_rotationGain;
    
    bool m_pathComplete;
    bool m_enableReverse;
    bool m_isReversing;
    double m_crossTrackError;
    double m_lookaheadCurvatureGain;
    
    size_t m_activeIndex;
    size_t m_goalIndex;
    
    std::chrono::steady_clock::time_point m_lastComputeTime;
    bool m_isFirstCompute;
};

#endif