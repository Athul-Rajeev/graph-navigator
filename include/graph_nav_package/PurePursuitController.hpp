#ifndef PURE_PURSUIT_CONTROLLER_HPP
#define PURE_PURSUIT_CONTROLLER_HPP

#include <vector>
#include <cmath>
#include <algorithm>
#include <boost/geometry.hpp>
#include <boost/geometry/geometries/point.hpp>
#include <boost/geometry/index/rtree.hpp>

namespace bg = boost::geometry;
namespace bgi = boost::geometry::index;

typedef bg::model::point<double, 2, bg::cs::cartesian> BgPoint;
typedef std::pair<BgPoint, size_t> RTreeValue;

struct Waypoint
{
    double x;
    double y;
    double yaw;
};

class PurePursuitController
{
    public:
        PurePursuitController();
        ~PurePursuitController();

        void setPath(const std::vector<Waypoint>& path);
        void computeCommand(double currentX, double currentY, double currentYaw, double currentLinearVel, double currentAngularVel, bool eStopActive, double& outLinearVelocity, double& outAngularVelocity);
        
        // Configuration Setters
        void setVelocityLimits(double maxLinear, double minLinear, double maxAngular);
        void setLookaheadParams(double minLookahead, double maxLookahead, double kla, double velocityFactor);
        void setDecelerationParams(double decelerationRadius, double creepDistance, double creepVelocity);
        void setInPlaceRotationParams(double rotationTolerance, double rotationGain);
        void setReverseModeEnabled(bool enabled);

        bool isPathComplete() const;
        double getCrossTrackError() const;

        void setLookaheadDistance(double lookahead);
        void setMaxLinearVelocity(double maxLinear);
        void setMinLinearVelocity(double minLinear);
        void setMaxAngularVelocity(double maxAngular);
        void setDecelerationRadius(double radius);
        void setMinTurnReduction(double reduction);

    private:
        double calculateDistance(double x1, double y1, double x2, double y2);
        double shortestAngularDistance(double fromAngle, double toAngle);
        double computeCurvature(const Waypoint& p1, const Waypoint& p2);
        void buildRTree();
        
        // Core parameters
        std::vector<Waypoint> m_path;
        bgi::rtree<RTreeValue, bgi::quadratic<16>> m_pathRtree;
        
        double m_maxLinearVelocity;
        double m_minLinearVelocity;
        double m_maxAngularVelocity;
        
        // Lookahead parameters
        double m_minLookahead;
        double m_maxLookahead;
        double m_kla;
        double m_velocityFactor;
        
        // Stopping and precision
        double m_decelerationRadius;
        double m_creepDistance;
        double m_creepVelocity;
        
        // Rotation parameters
        double m_rotationTolerance;
        double m_rotationGain;
        
        // State variables
        bool m_pathComplete;
        bool m_enableReverse;
        bool m_isReversing;
        double m_crossTrackError;
        size_t m_lastFoundIndex;
        size_t m_goalIndex;
};

#endif