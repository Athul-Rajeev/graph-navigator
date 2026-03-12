#include "PurePursuitController.hpp"

// =============================================================================
// Construction / Destruction
// =============================================================================

PurePursuitController::PurePursuitController()
{
    m_maxLinearVelocity  = 1.0;
    m_minLinearVelocity  = 0.1;
    m_maxAngularVelocity = 1.5;

    m_minLookahead          = 0.5;
    m_maxLookahead          = 2.0;
    m_kla                   = 0.5;
    m_velocityFactor        = 0.8;
    m_lookaheadCurvatureGain = 1.5;

    m_linearAccLimit  = 0.5;
    m_linearDecLimit  = 0.5;
    m_lateralAccLimit = 0.8;

    m_decelerationRadius = 1.0;
    m_creepDistance      = 0.025;
    m_creepVelocity      = 0.05;

    m_rotationTolerance = 0.1;
    m_rotationGain      = 1.0;

    // defaults — conservative starting values; tune per-robot
    m_cteGain               = 0.5;   // cross-track error feedback
    m_headingCorrectionGain = 0.8;   // heading error (Stanley) blending
    m_angularAccLimit       = 3.0;   // rad/s²  — set to 0 to disable

    m_pathComplete          = false;
    m_enableReverse         = false;
    m_isReversing           = false;
    m_crossTrackError       = 0.0;
    m_signedCrossTrackError = 0.0;

    m_activeIndex        = 0;
    m_goalIndex          = 0;
    m_prevAngularVelocity = 0.0;
    m_isFirstCompute     = true;
}

PurePursuitController::~PurePursuitController() {}

// =============================================================================
// Parameter Setters
// =============================================================================

void PurePursuitController::setVelocityLimits(double maxLinear, double minLinear, double maxAngular)
{
    m_maxLinearVelocity  = maxLinear;
    m_minLinearVelocity  = minLinear;
    m_maxAngularVelocity = maxAngular;
}

void PurePursuitController::setLookaheadParams(double minLookahead, double maxLookahead, double kla, double velocityFactor)
{
    m_minLookahead   = minLookahead;
    m_maxLookahead   = maxLookahead;
    m_kla            = kla;
    m_velocityFactor = velocityFactor;
}

void PurePursuitController::setLookaheadCurvatureGain(double gain)  { m_lookaheadCurvatureGain = gain; }
void PurePursuitController::setDecelerationParams(double decelerationRadius, double creepDistance, double creepVelocity)
{
    m_decelerationRadius = decelerationRadius;
    m_creepDistance      = creepDistance;
    m_creepVelocity      = creepVelocity;
}
void PurePursuitController::setKinematicLimits(double linearAccLimit, double linearDecLimit, double lateralAccLimit)
{
    m_linearAccLimit  = linearAccLimit;
    m_linearDecLimit  = linearDecLimit;
    m_lateralAccLimit = lateralAccLimit;
}
void PurePursuitController::setInPlaceRotationParams(double rotationTolerance, double rotationGain)
{
    m_rotationTolerance = rotationTolerance;
    m_rotationGain      = rotationGain;
}
void PurePursuitController::setReverseModeEnabled(bool enabled)       { m_enableReverse = enabled; }
void PurePursuitController::setCTEGain(double gain)                   { m_cteGain = gain; }
void PurePursuitController::setHeadingCorrectionGain(double gain)     { m_headingCorrectionGain = gain; }
void PurePursuitController::setAngularAccelerationLimit(double limit)  { m_angularAccLimit = limit; }
void PurePursuitController::setLookaheadDistance(double lookahead)
{
    m_maxLookahead = lookahead;
    m_minLookahead = std::max(0.1, lookahead * 0.5);
}
void PurePursuitController::setMaxLinearVelocity(double v)  { m_maxLinearVelocity  = v; }
void PurePursuitController::setMinLinearVelocity(double v)  { m_minLinearVelocity  = v; }
void PurePursuitController::setMaxAngularVelocity(double v) { m_maxAngularVelocity = v; }
void PurePursuitController::setDecelerationRadius(double r) { m_decelerationRadius = r; }
void PurePursuitController::setMinTurnReduction(double)     { /* no-op */ }

// =============================================================================
// Path Setup
// =============================================================================

void PurePursuitController::setPath(const std::vector<Waypoint>& path)
{
    m_path         = path;
    m_activeIndex  = 0;
    m_goalIndex    = 0;
    m_pathComplete = false;
    m_isReversing  = false;
    m_isFirstCompute = true;
    m_prevAngularVelocity = 0.0;

    if (m_path.size() > 1)
    {
        processPath();
        velocityProfile();
    }
}

// =============================================================================
// Status Queries
// =============================================================================

bool     PurePursuitController::isPathComplete()    const { return m_pathComplete; }
double   PurePursuitController::getCrossTrackError() const { return m_crossTrackError; }
size_t   PurePursuitController::getGoalIndex()       const { return m_goalIndex; }

Waypoint PurePursuitController::getTargetWaypoint() const
{
    if (m_path.empty() || m_goalIndex >= m_path.size())
    {
        Waypoint defaultWp = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
        return defaultWp;
    }
    return m_path[m_goalIndex];
}

// =============================================================================
// Private Helpers
// =============================================================================

double PurePursuitController::calculateDistance(double x1, double y1, double x2, double y2)
{
    return std::sqrt((x2 - x1) * (x2 - x1) + (y2 - y1) * (y2 - y1));
}

double PurePursuitController::shortestAngularDistance(double fromAngle, double toAngle)
{
    double result = std::fmod(toAngle - fromAngle + M_PI, 2.0 * M_PI);
    if (result < 0.0) result += 2.0 * M_PI;
    return result - M_PI;
}

// -----------------------------------------------------------------------------
// processPath — cumulative arc-length and curvature for each waypoint
// -----------------------------------------------------------------------------
void PurePursuitController::processPath()
{
    m_path[0].distanceFromStart = 0.0;
    m_path[0].curvature         = 0.0;

    for (size_t i = 1; i < m_path.size(); ++i)
    {
        double dist = calculateDistance(m_path[i - 1].x, m_path[i - 1].y,
                                        m_path[i].x,     m_path[i].y);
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

// -----------------------------------------------------------------------------
// velocityProfile — trapezoidal velocity profile
//
// FIX: The original backward pass applied m_minLinearVelocity everywhere,
// which created an impossible velocity jump at the last waypoint (forced to 0
// by the end condition but all predecessors kept at minLinear).  We now only
// apply the minimum on non-terminal waypoints, AND we apply the minimum
// *after* the smoothing passes so it never fights the deceleration math.
// -----------------------------------------------------------------------------
void PurePursuitController::velocityProfile()
{
    const size_t N = m_path.size();

    // 1. Cornering-speed constraint
    for (size_t i = 0; i < N; ++i)
    {
        double maxCorneringSpeed = m_maxLinearVelocity;
        if (std::abs(m_path[i].curvature) > 1e-4)
        {
            maxCorneringSpeed = std::sqrt(m_lateralAccLimit / std::abs(m_path[i].curvature));
        }
        m_path[i].targetVelocity = std::clamp(maxCorneringSpeed,
                                               m_minLinearVelocity, m_maxLinearVelocity);
    }

    // 2. Forward acceleration pass
    for (size_t i = 1; i < N; ++i)
    {
        double dist = m_path[i].distanceFromStart - m_path[i - 1].distanceFromStart;
        double vMax = std::sqrt(m_path[i - 1].targetVelocity * m_path[i - 1].targetVelocity
                                + 2.0 * m_linearAccLimit * dist);
        m_path[i].targetVelocity = std::min(m_path[i].targetVelocity, vMax);
    }

    // 3. Backward deceleration pass
    //    The final waypoint must reach zero.  Predecessors are constrained by
    //    deceleration physics but are NOT clamped to minLinear here — doing so
    //    would prevent the robot from slowing down in time.
    m_path.back().targetVelocity = 0.0;
    for (int i = static_cast<int>(N) - 2; i >= 0; --i)
    {
        double dist = m_path[i + 1].distanceFromStart - m_path[i].distanceFromStart;
        double vMax = std::sqrt(m_path[i + 1].targetVelocity * m_path[i + 1].targetVelocity
                                + 2.0 * m_linearDecLimit * dist);
        m_path[i].targetVelocity = std::min(m_path[i].targetVelocity, vMax);
    }

    // 4. Apply minimum velocity floor only to non-terminal waypoints AFTER
    //    the deceleration pass, so we don't fight the physics near the goal.
    for (size_t i = 0; i < N - 1; ++i)
    {
        m_path[i].targetVelocity = std::max(m_path[i].targetVelocity, m_minLinearVelocity);
    }
}

// -----------------------------------------------------------------------------
// predictRobotPosition — dead-reckoning integration
// -----------------------------------------------------------------------------
void PurePursuitController::predictRobotPosition(double& x, double& y, double& yaw,
                                                  double linearVel, double angularVel,
                                                  double dt)
{
    x   += linearVel * std::cos(yaw) * dt;
    y   += linearVel * std::sin(yaw) * dt;
    yaw += angularVel * dt;
}

// -----------------------------------------------------------------------------
// findLookaheadPoint — circle–segment intersection (exact geometry)
//
// WHY THIS MATTERS:  The original code found the first *waypoint* beyond
// `lookahead` distance.  For sparse waypoints that gives a point that could be
// much farther than intended, causing understeer.  This method solves for the
// exact intersection of a circle of radius `lookahead` with the path polyline,
// always taking the furthest intersection on each segment so the robot does not
// double back.
// -----------------------------------------------------------------------------
bool PurePursuitController::findLookaheadPoint(double originX, double originY,
                                                double lookahead,  size_t startIndex,
                                                double& outX, double& outY,
                                                size_t& outGoalIndex)
{
    bool found = false;

    for (size_t i = startIndex; i < m_path.size() - 1; ++i)
    {
        // Segment vector
        double segDx = m_path[i + 1].x - m_path[i].x;
        double segDy = m_path[i + 1].y - m_path[i].y;
        // Vector from circle centre to segment start
        double ax = m_path[i].x - originX;
        double ay = m_path[i].y - originY;

        double a = segDx * segDx + segDy * segDy;
        double b = 2.0 * (ax * segDx + ay * segDy);
        double c = ax * ax + ay * ay - lookahead * lookahead;

        double discriminant = b * b - 4.0 * a * c;
        if (discriminant < 0.0 || a < 1e-10) continue;

        double sqrtD = std::sqrt(discriminant);

        // Prefer the exit intersection (t2 = larger root) so we always advance
        // along the path.
        for (int sign : {1, -1})
        {
            double t = (-b + sign * sqrtD) / (2.0 * a);
            if (t < 0.0 || t > 1.0) continue;

            outX         = m_path[i].x + t * segDx;
            outY         = m_path[i].y + t * segDy;
            outGoalIndex = i + 1;
            found        = true;
            break;  // take the forward (sign = +1) intersection first
        }

        if (found) break;
    }

    return found;
}

// =============================================================================
// computeCommand — main control loop
// =============================================================================
void PurePursuitController::computeCommand(
    double currentX, double currentY, double currentYaw,
    double currentLinearVel, double currentAngularVel,
    bool eStopActive,
    double& outLinearVelocity, double& outAngularVelocity)
{
    if (eStopActive || m_path.empty() || m_pathComplete)
    {
        outLinearVelocity  = 0.0;
        outAngularVelocity = 0.0;
        return;
    }

    // -------------------------------------------------------------------------
    // Timing
    // -------------------------------------------------------------------------
    auto   now = std::chrono::steady_clock::now();
    double dt  = 0.0;

    if (m_isFirstCompute)
    {
        m_isFirstCompute = false;
    }
    else
    {
        dt = std::chrono::duration<double>(now - m_lastComputeTime).count();
    }
    m_lastComputeTime = now;

    // -------------------------------------------------------------------------
    // 1. State Prediction (Dead Reckoning)
    // -------------------------------------------------------------------------
    double predX   = currentX;
    double predY   = currentY;
    double predYaw = currentYaw;

    if (dt > 0.0 && dt < 0.2)
    {
        predictRobotPosition(predX, predY, predYaw, currentLinearVel, currentAngularVel, dt);
    }

    // -------------------------------------------------------------------------
    // 2. Continuous Vector Projection Localization
    //
    // FIX: Expanded the search window and added a backward scan (one segment
    // behind activeIndex) so we don't lose the robot if it slightly overshoots
    // the leading edge of the window.
    // -------------------------------------------------------------------------
    double minCTE      = std::numeric_limits<double>::max();
    size_t closestIndex = m_activeIndex;
    double bestFactor  = 0.0;

    // Search a generous window ahead, but also allow one step back
    size_t searchStart = (m_activeIndex > 0) ? m_activeIndex - 1 : 0;
    size_t searchEnd   = std::min(m_activeIndex + 30, m_path.size() - 1);

    for (size_t i = searchStart; i < searchEnd; ++i)
    {
        double pathDx = m_path[i + 1].x - m_path[i].x;
        double pathDy = m_path[i + 1].y - m_path[i].y;
        double roboDx = predX - m_path[i].x;
        double roboDy = predY - m_path[i].y;

        double segLenSq = pathDx * pathDx + pathDy * pathDy;
        double t        = 0.0;

        if (segLenSq > 1e-6)
        {
            t = std::clamp((roboDx * pathDx + roboDy * pathDy) / segLenSq, 0.0, 1.0);
        }

        double projX = m_path[i].x + t * pathDx;
        double projY = m_path[i].y + t * pathDy;
        double cte   = calculateDistance(predX, predY, projX, projY);

        if (cte < minCTE)
        {
            minCTE       = cte;
            bestFactor   = t;
            closestIndex = i;
        }
    }

    // Only advance activeIndex, never retreat (prevents re-traversal)
    if (closestIndex > m_activeIndex) m_activeIndex = closestIndex;
    m_crossTrackError = minCTE;

    // -------------------------------------------------------------------------
    // Signed CTE — positive when robot is to the LEFT of the path direction
    // -------------------------------------------------------------------------
    {
        size_t ni = std::min(m_activeIndex + 1, m_path.size() - 1);
        double pathDx = m_path[ni].x - m_path[m_activeIndex].x;
        double pathDy = m_path[ni].y - m_path[m_activeIndex].y;
        // Cross product (path × robot_offset) gives sign
        double roboDx = predX - m_path[m_activeIndex].x;
        double roboDy = predY - m_path[m_activeIndex].y;
        m_signedCrossTrackError = pathDx * roboDy - pathDy * roboDx;
        // Normalise to actual distance (keep the sign)
        double pathLen = std::sqrt(pathDx * pathDx + pathDy * pathDy);
        if (pathLen > 1e-6) m_signedCrossTrackError /= pathLen;
    }

    // Interpolated position on the nearest segment
    double interpolatedX = m_path[m_activeIndex].x
                         + bestFactor * (m_path[m_activeIndex + 1].x - m_path[m_activeIndex].x);
    double interpolatedY = m_path[m_activeIndex].y
                         + bestFactor * (m_path[m_activeIndex + 1].y - m_path[m_activeIndex].y);

    // -------------------------------------------------------------------------
    // Goal-completion check
    // -------------------------------------------------------------------------
    double distToEnd = calculateDistance(predX, predY, m_path.back().x, m_path.back().y);
    if (m_activeIndex >= m_path.size() - 2 || distToEnd < 0.05)
    {
        m_pathComplete     = true;
        outLinearVelocity  = 0.0;
        outAngularVelocity = 0.0;
        return;
    }

    // -------------------------------------------------------------------------
    // 3. Dynamic Lookahead (speed-adaptive + curvature-shrink)
    // -------------------------------------------------------------------------
    double absVel        = std::abs(currentLinearVel);
    double maxVelScaled  = m_maxLinearVelocity * m_velocityFactor;
    double dynamicLookahead = m_minLookahead;

    if (absVel > maxVelScaled)
    {
        dynamicLookahead = m_minLookahead + m_kla * (absVel - maxVelScaled);
    }
    dynamicLookahead = std::clamp(dynamicLookahead, m_minLookahead, m_maxLookahead);

    // Scan ahead for sharp curvature and shrink lookahead accordingly
    double maxCurvature = 0.0;
    double searchDist   = 0.0;
    size_t si           = m_activeIndex;
    while (si < m_path.size() - 1 && searchDist < dynamicLookahead)
    {
        maxCurvature = std::max(maxCurvature, std::abs(m_path[si].curvature));
        searchDist  += calculateDistance(m_path[si].x, m_path[si].y,
                                         m_path[si + 1].x, m_path[si + 1].y);
        ++si;
    }
    if (maxCurvature > 1e-4)
    {
        dynamicLookahead /= (1.0 + m_lookaheadCurvatureGain * maxCurvature);
        dynamicLookahead  = std::clamp(dynamicLookahead, m_minLookahead, m_maxLookahead);
    }

    // -------------------------------------------------------------------------
    // 4. Exact Lookahead Point via Circle–Segment Intersection  (FIXED)
    // -------------------------------------------------------------------------
    double targetX = m_path.back().x;
    double targetY = m_path.back().y;
    m_goalIndex    = m_path.size() - 1;

    bool gotLookahead = findLookaheadPoint(interpolatedX, interpolatedY,
                                            dynamicLookahead, m_activeIndex,
                                            targetX, targetY, m_goalIndex);

    // If the circle extends past the end of the path, clamp to the last point
    if (!gotLookahead)
    {
        targetX     = m_path.back().x;
        targetY     = m_path.back().y;
        m_goalIndex = m_path.size() - 1;
    }

    // -------------------------------------------------------------------------
    // 5. In-Place Rotation Guard
    // -------------------------------------------------------------------------
    size_t tangentIndex       = std::min(m_activeIndex + 5, m_path.size() - 1);
    double pathYaw            = m_path[tangentIndex].yaw;
    double desiredStartTheta  = shortestAngularDistance(predYaw, pathYaw);

    m_isReversing = false;
    if (m_enableReverse && std::abs(desiredStartTheta) > (M_PI / 2.0))
    {
        desiredStartTheta = shortestAngularDistance(predYaw + M_PI, pathYaw);
        m_isReversing     = true;
    }

    bool massiveError       = std::abs(desiredStartTheta) > (M_PI / 4.0);
    bool slowAndInaccurate  = (std::abs(currentLinearVel) < 0.05)
                            && (std::abs(desiredStartTheta) > m_rotationTolerance);

    if (massiveError || slowAndInaccurate)
    {
        outLinearVelocity  = 0.0;
        int sign = (desiredStartTheta > 0.0) ? 1 : -1;
        outAngularVelocity = sign * std::clamp(
            m_rotationGain * std::abs(desiredStartTheta), 0.1, m_maxAngularVelocity);
        m_prevAngularVelocity = outAngularVelocity;
        return;
    }

    // -------------------------------------------------------------------------
    // 6. Target Velocity Selection
    // -------------------------------------------------------------------------
    double targetLinearVel = m_path[m_activeIndex].targetVelocity;
    if (distToEnd <= m_creepDistance)
    {
        targetLinearVel = m_creepVelocity;
    }

    // -------------------------------------------------------------------------
    // 7. Steering Calculation
    //
    // Three contributions are combined:
    //
    //  (a) Pure-Pursuit geometric term  — drives the robot toward the lookahead
    //      point in local frame.  This is the classical formula:
    //          ω_pp = v * (2 * localY) / Ld²
    //
    //  (b) Heading error correction — Stanley-style term that aligns the
    //      robot's nose with the path tangent at the nearest point.  Without
    //      this, the robot can track the lookahead point accurately but still
    //      be "crabbing" sideways relative to the path.
    //          ω_heading = k_h * heading_error
    //
    //  (c) Cross-track error feedback — proportional correction on the
    //      signed lateral distance from the path.  This provides direct
    //      restoring force that the pure-pursuit term only provides indirectly.
    //          ω_cte = k_cte * signed_CTE   (with sign: left-of-path → steer right)
    //
    // -------------------------------------------------------------------------
    double dx     = targetX - predX;
    double dy     = targetY - predY;
    double localX =  std::cos(-predYaw) * dx - std::sin(-predYaw) * dy;
    double localY =  std::sin(-predYaw) * dx + std::cos(-predYaw) * dy;

    if (m_isReversing)
    {
        localX = -localX;
        localY = -localY;
    }

    double ldSq     = std::max(localX * localX + localY * localY, 0.04);
    double omegaPP  = targetLinearVel * (2.0 * localY) / ldSq;          // (a)

    // (b) Heading correction — use the path tangent at the closest segment
    double nearestPathYaw = m_path[m_activeIndex].yaw;
    if (m_isReversing) nearestPathYaw += M_PI;
    double headingError   = shortestAngularDistance(predYaw, nearestPathYaw);
    double omegaHeading   = m_headingCorrectionGain * headingError;      // (b)

    // (c) CTE feedback — negate because positive CTE (robot left of path)
    //     needs a right-steering (negative ω) correction
    double omegaCTE = -m_cteGain * m_signedCrossTrackError;              // (c)

    double combinedOmega = omegaPP + omegaHeading + omegaCTE;
    combinedOmega = std::clamp(combinedOmega, -m_maxAngularVelocity, m_maxAngularVelocity);

    // -------------------------------------------------------------------------
    // 8. Angular Velocity Rate Limiting 
    //
    // Prevents sudden steering spikes that cause the robot body to swing out,
    // increasing rather than reducing CTE.  Limits the change per timestep to
    // m_angularAccLimit * dt.
    // -------------------------------------------------------------------------
    if (m_angularAccLimit > 0.0 && dt > 0.0)
    {
        double maxDelta = m_angularAccLimit * dt;
        double delta    = combinedOmega - m_prevAngularVelocity;
        if (std::abs(delta) > maxDelta)
        {
            combinedOmega = m_prevAngularVelocity + std::copysign(maxDelta, delta);
        }
    }
    m_prevAngularVelocity = combinedOmega;

    outAngularVelocity = combinedOmega;
    outLinearVelocity  = m_isReversing ? -targetLinearVel : targetLinearVel;
}