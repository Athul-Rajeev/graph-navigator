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
    void computeCommand(double currentX, double currentY, double currentYaw,
                        double currentLinearVel, double currentAngularVel,
                        bool eStopActive,
                        double& outLinearVelocity, double& outAngularVelocity);

    // Velocity limits
    void setVelocityLimits(double maxLinear, double minLinear, double maxAngular);

    // Lookahead
    void setLookaheadParams(double minLookahead, double maxLookahead, double kla, double velocityFactor);
    void setLookaheadCurvatureGain(double gain);
    void setLookaheadDistance(double lookahead);

    // Deceleration / creep
    void setDecelerationParams(double decelerationRadius, double creepDistance, double creepVelocity);
    void setDecelerationRadius(double radius);

    // Kinematic limits
    void setKinematicLimits(double linearAccLimit, double linearDecLimit, double lateralAccLimit);

    // In-place rotation
    void setInPlaceRotationParams(double rotationTolerance, double rotationGain);

    // Reverse mode
    void setReverseModeEnabled(bool enabled);

    // -----------------------------------------------------------------------
    // NEW: Tracking accuracy tuning
    // -----------------------------------------------------------------------

    /// Cross-track error feedback gain.  Adds a direct lateral correction to
    /// steering proportional to the signed CTE.  Start around 0.3–0.8.
    void setCTEGain(double gain);

    /// Heading error correction gain (Stanley-style term).  Blends a heading
    /// alignment correction into the pure-pursuit steering command.
    /// Start around 0.5–1.5.
    void setHeadingCorrectionGain(double gain);

    /// Maximum angular acceleration (rad/s²).  Rate-limits the output angular
    /// velocity to prevent steering chatter / oscillation.
    void setAngularAccelerationLimit(double angularAccLimit);

    // -----------------------------------------------------------------------

    bool   isPathComplete()    const;
    double getCrossTrackError() const;
    Waypoint getTargetWaypoint() const;
    size_t   getGoalIndex()    const;

    // Legacy single-value setters
    void setMaxLinearVelocity(double maxLinear);
    void setMinLinearVelocity(double minLinear);
    void setMaxAngularVelocity(double maxAngular);
    void setMinTurnReduction(double reduction);   // no-op, kept for API compat

private:
    // -----------------------------------------------------------------------
    // Helpers
    // -----------------------------------------------------------------------
    double calculateDistance(double x1, double y1, double x2, double y2);
    double shortestAngularDistance(double fromAngle, double toAngle);

    void   processPath();
    void   velocityProfile();
    void   predictRobotPosition(double& x, double& y, double& yaw,
                                double linearVel, double angularVel, double dt);

    /// Find the exact point on the path at distance `lookahead` from
    /// `originX/Y` using circle–segment intersection, starting the search from
    /// `startIndex`.  Returns the intersection coordinates and updates
    /// `goalIndex` to the segment end-index.  Falls back to the path end when
    /// no intersection is found.
    bool findLookaheadPoint(double originX, double originY,
                            double lookahead, size_t startIndex,
                            double& outX, double& outY, size_t& outGoalIndex);

    // -----------------------------------------------------------------------
    // Path data
    // -----------------------------------------------------------------------
    std::vector<Waypoint> m_path;

    // -----------------------------------------------------------------------
    // Velocity limits
    // -----------------------------------------------------------------------
    double m_maxLinearVelocity;
    double m_minLinearVelocity;
    double m_maxAngularVelocity;

    // -----------------------------------------------------------------------
    // Lookahead parameters
    // -----------------------------------------------------------------------
    double m_minLookahead;
    double m_maxLookahead;
    double m_kla;
    double m_velocityFactor;
    double m_lookaheadCurvatureGain;

    // -----------------------------------------------------------------------
    // Kinematic limits
    // -----------------------------------------------------------------------
    double m_linearAccLimit;
    double m_linearDecLimit;
    double m_lateralAccLimit;

    // -----------------------------------------------------------------------
    // Deceleration / creep
    // -----------------------------------------------------------------------
    double m_decelerationRadius;
    double m_creepDistance;
    double m_creepVelocity;

    // -----------------------------------------------------------------------
    // In-place rotation
    // -----------------------------------------------------------------------
    double m_rotationTolerance;
    double m_rotationGain;

    // -----------------------------------------------------------------------
    // Tracking accuracy parameters (NEW)
    // -----------------------------------------------------------------------
    double m_cteGain;               ///< Cross-track error feedback gain
    double m_headingCorrectionGain; ///< Heading error correction gain
    double m_angularAccLimit;       ///< Angular velocity rate limit (rad/s²)

    // -----------------------------------------------------------------------
    // State
    // -----------------------------------------------------------------------
    bool   m_pathComplete;
    bool   m_enableReverse;
    bool   m_isReversing;
    double m_crossTrackError;
    double m_signedCrossTrackError; ///< Signed CTE (+ve = left of path)

    size_t m_activeIndex;
    size_t m_goalIndex;

    double m_prevAngularVelocity;   ///< For angular rate limiting (NEW)

    std::chrono::steady_clock::time_point m_lastComputeTime;
    bool m_isFirstCompute;
};

#endif // PURE_PURSUIT_CONTROLLER_HPP