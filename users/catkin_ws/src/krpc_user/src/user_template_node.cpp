// Kibo-RPC mission node (C++).
//
// Changes from the original:
// - Time-based route planning (translation vs rotation) instead of pure distance.
// - No-navigation fallback now actually visits checkpoints (by ID).
// - Quaternions are normalized and zero quaternions rejected.
// - Shortest-arc quaternion so the robot never rotates the long way around.
// - Waits for navigation and connects to action servers BEFORE the mission clock starts.
// - A failed checkpoint is skipped instead of aborting; mission_finished is always sent.
// - Stop request now actually halts the checkpoint loop.
// - AsyncSpinner uses 4 threads so callbacks are not starved by the mission thread.
// - Per-leg timing logs so the speed constants can be calibrated.

#include <ros/ros.h>
#include <actionlib/client/simple_action_client.h>
#include <platform_msgs/UserLogic.h>
#include <platform_msgs/StopProcessingUserNode.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/WrenchStamped.h>
#include <ib2_msgs/Navigation.h>
#include <ib2_msgs/NavigationStatus.h>
#include <ib2_msgs/CtlCommandAction.h>
#include <ib2_msgs/CtlCommandGoal.h>
#include <ib2_msgs/CtlCommandResult.h>
#include <ib2_msgs/CtlStatus.h>
#include <ib2_msgs/CtlStatusType.h>
#include <krpc_ib2_msgs/CheckPoints.h>
#include <krpc_ib2_msgs/MissionFinished.h>
#include <krpc_ib2_msgs/MissionStart.h>
#include <krpc_ib2_msgs/CheckpointPassedAction.h>
#include <krpc_ib2_msgs/CheckpointPassedGoal.h>
#include <boost/property_tree/json_parser.hpp>
#include <boost/property_tree/ptree.hpp>
#include <boost/optional.hpp>
#include <algorithm>
#include <array>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <mutex>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace {
const bool kUseWrenchControl = true;
const double kBodyMass = 3.216;
const double kBodyInertia = 0.0136;
const double kWrenchFanTotalLimit = 0.0598;  // Keep allocator within the simulator's 8-fan limit
const double kWrenchFanFarTorqueLimit = 0.018;
const double kWrenchFanTorqueLimit = 0.022;
const double kWrenchFanCloseTorqueLimit = 0.045;
const double kWrenchFanRotBoostTorqueLimit = 0.050;
const double kWrenchFanBrakeTorqueLimit = 0.026;
const double kWrenchControlDt = 0.02;
const double kLinearMaxSpeed = 1.05;
const double kWrenchLinearNearMaxSpeed = 0.85;
const double kLinearVelocityGain = 9.60;
const double kLinearAccelGain = 13.80;
const double kLinearBrakeAccelGain = 15.50;
const double kWrenchFarBoostNearDist = 0.78;
const double kWrenchFarBoostFarDist = 1.65;
const double kWrenchFarAccelGainBoost = 7.50;
const double kWrenchFarBrakeSafetyBoost = 0.0;
const double kWrenchFarDelayRelax = 0.0;
const double kWrenchFarLpfBoost = 0.26;
const double kWrenchFarSlewBoost = 1.50;
const double kWrenchBrakeSafety = 0.985;  // Conservative stopping-distance margin
const double kWrenchRotBrakeSafety = 0.950;
const double kWrenchNavDelayComp = 0.000;
const double kWrenchRotNavDelayComp = 0.188;
const double kAngularMaxSpeed = 1.40;
const double kAngularRateGain = 3.30;
const double kAngularTorqueGain = 5.80;
const double kWrenchRotLagComp = 0.122;
const double kWrenchRotAlphaFactor = 1.05;
const double kWrenchPosTol = 0.068;
const double kWrenchAttTolDeg = 6.0;
const double kWrenchVelTol = 0.080;
const double kWrenchOmegaTol = 0.220;
const double kWrenchFastVelTol = 0.080;
const double kWrenchHoldTime = 0.15;
const double kWrenchFastHoldTime = 0.15;
const double kWrenchRotFarDist = 0.85;
const double kWrenchRotNearDist = 0.35;
const double kWrenchRotFarScale = 0.06;
const double kWrenchVelEmaAlpha = 0.34;
const double kWrenchForceLpfAccel = 0.65;
const double kWrenchForceLpfBrake = 0.76;
const double kWrenchForceSlewAccel = 3.50;
const double kWrenchForceSlewBrake = 2.65;
const double kWrenchTorqueSlew = 0.050;
const double kWrenchCloseTorqueSlew = 0.060;
const double kWrenchStartRampTime = 0.0;
const double kWrenchTermGainDist = 0.045;
const double kWrenchTermAccelGain = 2.90;
const double kWrenchAvailUpAlpha = 0.18;
const double kWrenchHoverKi = 0.80;
const double kWrenchHoverIntDist = 0.22;
const double kWrenchHoverIntVel = 0.085;
const double kWrenchHoverIntLimit = 0.020;
const double kWrenchSoftPosTol = 0.055;
const double kWrenchSoftProjTol = 0.080;
const double kWrenchSoftAngTolDeg = 7.1;
const double kWrenchSoftCritTolDeg = 6.9;
const double kWrenchSoftVelTol = 0.015;
const double kWrenchSoftOmegaTol = 0.092;
const double kWrenchSoftHoldTime = 1.03;
// Loose band arms the hold timer early; completion still requires strict gates.
const double kWrenchBandPosFactor = 0.90;
const double kWrenchBandAttFactor = 0.90;
const double kWrenchBandAttDegCap = 9.0;
const double kWrenchBandVelTol = 0.20;
const double kWrenchBandOmegaTol = 0.30;
const double kWrenchBandStrictMinHold = 0.15;

// 8-fan thrust allocation matrices matching fsm (/fan/Wp, /fan/Wm).
const double kFanWp[8][6] = {
    {0.0, 0.0, 0.0, 0.0, 0.0, 7.3257},
    {0.0, 0.6027, 0.0, 19.8198, 0.0, 0.0},
    {0.0, 0.6027, 0.4911, 0.0, 13.1935, 0.0},
    {0.0, 0.0, 0.4911, 19.8198, 13.1935, 7.3257},
    {0.3315, 0.0, 0.4911, 19.8198, 0.0, 0.0},
    {0.3315, 0.0, 0.0, 0.0, 13.1935, 0.0},
    {0.3315, 0.6027, 0.0, 19.8198, 13.1935, 7.3257},
    {0.3315, 0.6027, 0.4911, 0.0, 0.0, 7.3257},
};
const double kFanWm[8][6] = {
    {0.3315, 0.6027, 0.4911, 19.8198, 13.1935, 0.0},
    {0.3315, 0.0, 0.4911, 0.0, 13.1935, 7.3257},
    {0.3315, 0.0, 0.0, 19.8198, 0.0, 7.3257},
    {0.3315, 0.6027, 0.0, 0.0, 0.0, 0.0},
    {0.0, 0.6027, 0.0, 0.0, 13.1935, 7.3257},
    {0.0, 0.6027, 0.4911, 19.8198, 0.0, 7.3257},
    {0.0, 0.0, 0.4911, 0.0, 0.0, 0.0},
    {0.0, 0.0, 0.0, 19.8198, 13.1935, 0.0},
};

const double kMissionLimit = 300.0;
const double kMoveTimeout = 65.0;
const double kCheckpointTimeout = 6.0;
const double kCancelTimeout = 10.0;
const double kCheckpointCancelTimeout = 4.0;
const double kFinishReserve = 8.0;
const double kNavigationStartupTimeout = 30.0;
const double kCheckpointEventReserve = 2.0;
const double kMoveTimeoutScale = 1.45;
const double kMinMoveTimeout = 13.0;
const double kScoreRetrySlack = 3.0;
const double kScoreRetryMarginFactor = 1.25;
const double kPositionLockMarginRatio = 0.55;
const double kTopBandSafeMarginRatio = 0.85;
const int kMaxMoveRetries = 1;
const int kMaxScoreCorrections = 1;

// Simultaneous wrench route model (or fallback ctl_only model when !kUseWrenchControl).
const double kTransSkipThreshold = 0.03;    // m
const double kTransAccelEff = 0.021;        // m/s^2 effective net accel
const double kTransCruiseDist = 1.4;        // m
const double kTransCruiseSpeed = 1.05;      // m/s; keep the route-time model aligned with the far-leg cap
const double kRotSkipThreshold = 0.02;      // rad
const double kRotAccelEff = 0.18;           // rad/s^2 effective net alpha
const double kRotCruiseAngle = 0.9;         // rad
const double kRotCruiseSpeed = 0.45;        // rad/s
const double kSettleTime = 0.25;            // s
const double kStableLinearSpeed = 0.068;
const double kStableAngularSpeed = 0.088;
const double kStableHoldTime = 0.10;
const double kStableWaitTimeout = 0.40;
const std::size_t kExactRouteLimit = 14;  // Held-Karp cycle is used up to this many checkpoints
const std::size_t kRouteRolloutCandidates = 12;
const double kRouteRolloutDt = 0.045;
const int kRouteRolloutAvailStride = 2;
const double kRouteRolloutSwitchMargin = 0.10;
const int kRoutePolishPasses = 2;
const std::size_t kRoutePolishTopK = 10;
const double kRouteSmoothTurnWeight = 0.35;
const std::size_t kRouteInitialPolishCandidates = 8;

struct CheckpointTarget {
    int id;
    geometry_msgs::PoseStamped pose;
    geometry_msgs::Point marker_position;
    bool has_marker;
    std::vector<std::pair<double, int> > distance_bands;
    std::vector<std::pair<double, int> > centering_bands;
    std::vector<std::pair<double, int> > roll_bands;
};

std::vector<CheckpointTarget> orderFixedCheckpointRoute(
        const std::vector<CheckpointTarget>& route, int goalpoint_id) {
    const int checkpoint_order[] = {9, 10, 11, 8, 4, 5, 6, 3, 2, 7, 1};
    const std::size_t order_size = sizeof(checkpoint_order) / sizeof(checkpoint_order[0]);
    std::vector<bool> used(route.size(), false);
    std::vector<CheckpointTarget> ordered;
    std::vector<CheckpointTarget> other;
    std::vector<CheckpointTarget> goal;
    for (std::size_t rank = 0; rank < order_size; ++rank) {
        const int wanted_id = checkpoint_order[rank];
        if (goalpoint_id >= 0 && wanted_id == goalpoint_id) continue;
        for (std::size_t index = 0; index < route.size(); ++index) {
            if (!used[index] && route[index].id == wanted_id) {
                ordered.push_back(route[index]);
                used[index] = true;
                break;
            }
        }
    }
    for (std::size_t index = 0; index < route.size(); ++index) {
        if (used[index]) continue;
        if (goalpoint_id >= 0 && route[index].id == goalpoint_id) {
            goal.push_back(route[index]);
        } else {
            other.push_back(route[index]);
        }
    }
    ordered.reserve(route.size());
    ordered.insert(ordered.end(), other.begin(), other.end());
    ordered.insert(ordered.end(), goal.begin(), goal.end());
    return ordered;
}

struct ScoreCriterion {
    std::string name;
    double error;
    int level;
    std::vector<std::pair<double, int> > bands;
};

struct CheckpointScoreEstimate {
    bool valid;
    int level;
    int best_level;
    bool near_margins;
    bool position_locked;
    bool safely_inside_top;
    std::string details;
};

std::vector<std::pair<double, int> > readBands(
        const boost::optional<const boost::property_tree::ptree&>& source, bool attitude) {
    std::vector<std::pair<double, int> > bands;
    if (!source) return bands;
    for (boost::property_tree::ptree::const_iterator it = source->begin();
         it != source->end(); ++it) {
        const std::string threshold_key = attitude ? "angle" : "radius";
        double threshold = it->second.get<double>(threshold_key,
                            it->second.get<double>("margin",
                            it->second.get<double>("threshold",
                            it->second.get<double>("distance", -1.0))));
        int level = it->second.get<int>("level",
                    it->second.get<int>("score",
                    it->second.get<int>("point", it->second.get<int>("points", 0))));
        if (std::isfinite(threshold) && threshold >= 0.0 && level > 0) {
            bands.push_back(std::make_pair(threshold, level));
        }
    }
    std::sort(bands.begin(), bands.end());
    return bands;
}

int bandLevel(double value, const std::vector<std::pair<double, int> >& bands) {
    for (std::vector<std::pair<double, int> >::const_iterator band = bands.begin();
         band != bands.end(); ++band) {
        if (value <= band->first) return band->second;
    }
    return 0;
}

double smoothstep(double edge0, double edge1, double value) {
    if (edge1 <= edge0) {
        return (value >= edge1) ? 1.0 : 0.0;
    }
    const double t = std::max(0.0, std::min(1.0, (value - edge0) / (edge1 - edge0)));
    return t * t * (3.0 - 2.0 * t);
}

std::array<double, 3> slewLimitVec3(const std::array<double, 3>& target,
                                    const std::array<double, 3>& previous,
                                    double max_delta) {
    if (max_delta <= 0.0) {
        return target;
    }
    const double dx = target[0] - previous[0];
    const double dy = target[1] - previous[1];
    const double dz = target[2] - previous[2];
    const double norm = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (norm <= max_delta || norm <= 1e-12) {
        return target;
    }
    const double scale = max_delta / norm;
    return {{
        previous[0] + dx * scale,
        previous[1] + dy * scale,
        previous[2] + dz * scale
    }};
}

std::vector<double> unitVector(const std::vector<double>& v) {
    const double norm = std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
    if (norm <= 1e-9) return std::vector<double>(3, 0.0);
    return std::vector<double>{v[0] / norm, v[1] / norm, v[2] / norm};
}

geometry_msgs::Quaternion normalizedQuaternion(const geometry_msgs::Quaternion& input) {
    geometry_msgs::Quaternion q = input;
    const double norm = std::sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w);
    if (norm <= 1e-9) {
        q.x = q.y = q.z = 0.0;
        q.w = 1.0;
    } else {
        q.x /= norm; q.y /= norm; q.z /= norm; q.w /= norm;
    }
    return q;
}

std::vector<double> rotateForward(const geometry_msgs::Quaternion& input) {
    const geometry_msgs::Quaternion q = normalizedQuaternion(input);
    return unitVector(std::vector<double>{
        q.w*q.w + q.x*q.x - q.y*q.y - q.z*q.z,
        2.0*(q.x*q.y + q.w*q.z),
        2.0*(q.x*q.z - q.w*q.y)});
}

double vectorAngleDeg(const std::vector<double>& a, const std::vector<double>& b) {
    const double dot = std::max(-1.0, std::min(1.0, a[0]*b[0] + a[1]*b[1] + a[2]*b[2]));
    return std::acos(dot) * 180.0 / std::acos(-1.0);
}

double twistAngleDeg(const geometry_msgs::Quaternion& input, const std::vector<double>& axis) {
    geometry_msgs::Quaternion q = normalizedQuaternion(input);
    if (q.w < 0.0) { q.x=-q.x; q.y=-q.y; q.z=-q.z; q.w=-q.w; }
    const double projection = q.x*axis[0] + q.y*axis[1] + q.z*axis[2];
    return 2.0 * std::atan2(projection, q.w) * 180.0 / std::acos(-1.0);
}

double wrappedAngleDifference(double angle) {
    double wrapped = std::fmod(angle + 180.0, 360.0);
    if (wrapped < 0.0) wrapped += 360.0;
    return std::fabs(wrapped - 180.0);
}

double wrappedSignedAngleDeg(double angle) {
    double wrapped = std::fmod(angle + 180.0, 360.0);
    if (wrapped < 0.0) wrapped += 360.0;
    return wrapped - 180.0;
}

geometry_msgs::Quaternion multiplyQuaternions(const geometry_msgs::Quaternion& a,
                                              const geometry_msgs::Quaternion& b) {
    geometry_msgs::Quaternion out;
    out.x = a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y;
    out.y = a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x;
    out.z = a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w;
    out.w = a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z;
    return out;
}

geometry_msgs::Quaternion quaternionFromVectors(const std::vector<double>& source,
                                                const std::vector<double>& target) {
    const std::vector<double> src = unitVector(source);
    const std::vector<double> dst = unitVector(target);
    const double dot = std::max(-1.0, std::min(1.0, src[0]*dst[0] + src[1]*dst[1] + src[2]*dst[2]));
    geometry_msgs::Quaternion q;
    if (dot > 0.999999) {
        q.x = q.y = q.z = 0.0;
        q.w = 1.0;
        return q;
    }
    if (dot < -0.999999) {
        const std::vector<double> ortho =
            std::fabs(src[0]) > 0.9 ? std::vector<double>{0.0, 1.0, 0.0}
                                    : std::vector<double>{1.0, 0.0, 0.0};
        const std::vector<double> axis = unitVector(std::vector<double>{
            src[1]*ortho[2] - src[2]*ortho[1],
            src[2]*ortho[0] - src[0]*ortho[2],
            src[0]*ortho[1] - src[1]*ortho[0]});
        q.x = axis[0]; q.y = axis[1]; q.z = axis[2]; q.w = 0.0;
        return q;
    }
    q.x = src[1]*dst[2] - src[2]*dst[1];
    q.y = src[2]*dst[0] - src[0]*dst[2];
    q.z = src[0]*dst[1] - src[1]*dst[0];
    q.w = 1.0 + dot;
    return normalizedQuaternion(q);
}

geometry_msgs::Quaternion markerAimedQuaternion(const geometry_msgs::Point& position,
                                                const geometry_msgs::Point& marker_position,
                                                bool has_marker,
                                                const geometry_msgs::Quaternion& reference_q) {
    const geometry_msgs::Quaternion ref = normalizedQuaternion(reference_q);
    if (!has_marker) return ref;
    const std::vector<double> diff{
        marker_position.x - position.x,
        marker_position.y - position.y,
        marker_position.z - position.z};
    const std::vector<double> view = unitVector(diff);
    if (view[0]*view[0] + view[1]*view[1] + view[2]*view[2] < 1e-12) return ref;
    const std::vector<double> ref_forward = rotateForward(ref);
    geometry_msgs::Quaternion aligned = normalizedQuaternion(
        multiplyQuaternions(quaternionFromVectors(ref_forward, view), ref));
    const double target_twist = twistAngleDeg(ref, view);
    const double pi = std::acos(-1.0);
    for (int iter = 0; iter < 4; ++iter) {
        const double roll_delta = wrappedSignedAngleDeg(target_twist - twistAngleDeg(aligned, view));
        if (std::fabs(roll_delta) < 1e-5) break;
        const double half = (roll_delta * pi / 180.0) * 0.5;
        const double sin_half = std::sin(half);
        geometry_msgs::Quaternion q_roll;
        q_roll.x = view[0] * sin_half;
        q_roll.y = view[1] * sin_half;
        q_roll.z = view[2] * sin_half;
        q_roll.w = std::cos(half);
        aligned = normalizedQuaternion(multiplyQuaternions(q_roll, aligned));
    }
    return aligned;
}

std::string toLowerCopy(const char* raw) {
    std::string value = raw ? raw : "regular";
    std::transform(value.begin(), value.end(), value.begin(),
                   [](unsigned char character) { return static_cast<char>(std::tolower(character)); });
    return value;
}

std::vector<double> readArray(const boost::property_tree::ptree& parent,
                              const std::string& key, std::size_t length) {
    const boost::property_tree::ptree& values = parent.get_child(key);
    std::vector<double> result;
    for (boost::property_tree::ptree::const_iterator it = values.begin();
         it != values.end() && result.size() < length; ++it) {
        const double value = it->second.get_value<double>();
        if (!std::isfinite(value)) {
            throw std::runtime_error(key + " contains a non-finite number");
        }
        result.push_back(value);
    }
    if (result.size() != length) {
        throw std::runtime_error(key + " has too few values");
    }
    return result;
}

double quaternionDot(const geometry_msgs::Quaternion& a, const geometry_msgs::Quaternion& b) {
    return a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
}

std::array<double, 3> rotateVector(const std::array<double, 3>& v,
                                   const geometry_msgs::Quaternion& q) {
    const double x = q.x, y = q.y, z = q.z, w = q.w;
    return {{
        (w*w + x*x - y*y - z*z) * v[0] + 2.0 * (x*y - w*z) * v[1] + 2.0 * (x*z + w*y) * v[2],
        2.0 * (x*y + w*z) * v[0] + (w*w - x*x + y*y - z*z) * v[1] + 2.0 * (y*z - w*x) * v[2],
        2.0 * (x*z - w*y) * v[0] + 2.0 * (y*z + w*x) * v[1] + (w*w - x*x - y*y + z*z) * v[2]
    }};
}

std::array<double, 8> fanForces(const std::array<double, 3>& force_body,
                                const std::array<double, 3>& torque_body) {
    const double wrench[6] = {
        force_body[0], force_body[1], force_body[2],
        torque_body[0], torque_body[1], torque_body[2]
    };
    std::array<double, 8> forces{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
    for (int k = 0; k < 6; ++k) {
        const double mag = std::fabs(wrench[k]);
        if (mag <= 0.0) continue;
        const double (&weights)[8][6] = wrench[k] >= 0.0 ? kFanWp : kFanWm;
        for (int fan = 0; fan < 8; ++fan) {
            forces[fan] += weights[fan][k] * mag;
        }
    }
    // Match fsm thrust_allocator common-mode subtraction.
    const double min_f = *std::min_element(forces.begin(), forces.end());
    if (min_f > 0.0) {
        for (int fan = 0; fan < 8; ++fan) {
            forces[fan] -= min_f;
        }
    }
    return forces;
}

double availableAxisForce(const std::array<double, 3>& dir_body,
                          const std::array<double, 3>& torque_body,
                          double headroom_scale = 1.0) {
    const std::array<double, 3> t_scaled{{
        torque_body[0] * headroom_scale,
        torque_body[1] * headroom_scale,
        torque_body[2] * headroom_scale
    }};
    double lo = 0.0;
    double hi = 0.19;
    for (int iter = 0; iter < 18; ++iter) {
        const double mid = 0.5 * (lo + hi);
        const std::array<double, 3> f_try{{
            dir_body[0] * mid, dir_body[1] * mid, dir_body[2] * mid
        }};
        const std::array<double, 8> fj = fanForces(f_try, t_scaled);
        if (*std::max_element(fj.begin(), fj.end()) <= kWrenchFanTotalLimit) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    return std::max(0.01, lo);
}

std::array<double, 3> scaleForceForFanLimit(const std::array<double, 3>& force_body,
                                            const std::array<double, 3>& torque_body) {
    const std::array<double, 8> fj_full = fanForces(force_body, torque_body);
    if (*std::max_element(fj_full.begin(), fj_full.end()) <= kWrenchFanTotalLimit) {
        return force_body;
    }
    const std::array<double, 8> fj_t = fanForces({{0.0, 0.0, 0.0}}, torque_body);
    if (*std::max_element(fj_t.begin(), fj_t.end()) >= kWrenchFanTotalLimit) {
        return {{0.0, 0.0, 0.0}};
    }
    double lo = 0.0;
    double hi = 1.0;
    for (int iter = 0; iter < 18; ++iter) {
        const double mid = 0.5 * (lo + hi);
        const std::array<double, 3> f_try{{
            force_body[0] * mid, force_body[1] * mid, force_body[2] * mid
        }};
        const std::array<double, 8> fj = fanForces(f_try, torque_body);
        if (*std::max_element(fj.begin(), fj.end()) <= kWrenchFanTotalLimit) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    return {{force_body[0] * lo, force_body[1] * lo, force_body[2] * lo}};
}

double maxAxisTorque(const std::array<double, 3>& axis_body) {
    const std::array<double, 8> forces = fanForces({{0.0, 0.0, 0.0}}, axis_body);
    const double max_t = *std::max_element(forces.begin(), forces.end());
    return max_t > 1e-9 ? 0.026 / max_t : 0.005;
}

double pointDistance(const geometry_msgs::Point& p1, const geometry_msgs::Point& p2) {
    const double dx = p1.x - p2.x;
    const double dy = p1.y - p2.y;
    const double dz = p1.z - p2.z;
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

// Estimated time for a combined translation/attitude move plus settling.
double legTime(const geometry_msgs::Point& p1, const geometry_msgs::Quaternion& q1,
               const geometry_msgs::Point& p2, const geometry_msgs::Quaternion& q2,
               bool use_wrench = kUseWrenchControl) {
    const double dist = pointDistance(p1, p2);
    const double dot = std::min(1.0, std::fabs(quaternionDot(q1, q2)));
    const double angle = 2.0 * std::acos(dot);

    if (use_wrench) {
        double trans_time = 0.0;
        if (dist > kTransSkipThreshold) {
            if (dist <= kTransCruiseDist) {
                trans_time = 2.0 * std::sqrt(dist / kTransAccelEff);
            } else {
                trans_time = 2.0 * std::sqrt(kTransCruiseDist / kTransAccelEff) +
                             (dist - kTransCruiseDist) / kTransCruiseSpeed;
            }
        }
        double rot_time = 0.0;
        if (angle > kRotSkipThreshold) {
            if (angle <= kRotCruiseAngle) {
                rot_time = 2.0 * std::sqrt(angle / kRotAccelEff);
            } else {
                rot_time = 2.0 * std::sqrt(kRotCruiseAngle / kRotAccelEff) +
                           (angle - kRotCruiseAngle) / kRotCruiseSpeed;
            }
        }
        return std::max(trans_time, rot_time) + kSettleTime;
    }

    const double trans_time = (dist <= kTransSkipThreshold) ? 0.0 : (4.0 + dist * 13.0);
    const double rot_time = (angle <= kRotSkipThreshold) ? 0.0 : (4.2 * angle);
    return std::max(trans_time, rot_time) + 3.5;
}

// Anisotropic thrust and torque leg estimate for route candidate generation.
double physLegTime(const geometry_msgs::Point& p1, const geometry_msgs::Quaternion& q1,
                   const geometry_msgs::Point& p2, const geometry_msgs::Quaternion& q2) {
    const double dist = pointDistance(p1, p2);
    const double dot_q = quaternionDot(q1, q2);
    const double angle = 2.0 * std::acos(std::min(1.0, std::fabs(dot_q)));
    const double eff_dist = std::max(0.0, dist - 0.10);
    double trans_time = 0.0;
    if (eff_dist > 0.02 && dist > 1e-6) {
        geometry_msgs::Quaternion q1c = q1;
        q1c.x = -q1c.x; q1c.y = -q1c.y; q1c.z = -q1c.z;
        geometry_msgs::Quaternion q2c = q2;
        q2c.x = -q2c.x; q2c.y = -q2c.y; q2c.z = -q2c.z;
        const std::array<double, 3> dw = {{
            (p2.x - p1.x) / dist, (p2.y - p1.y) / dist, (p2.z - p1.z) / dist
        }};
        const std::array<double, 3> zero_t = {{0.0, 0.0, 0.0}};
        const std::array<double, 3> dir_start = rotateVector(dw, q1c);
        const std::array<double, 3> dir_end = rotateVector(dw, q2c);
        const std::array<double, 3> dir_brake = {{-dir_end[0], -dir_end[1], -dir_end[2]}};
        const double f_start = availableAxisForce(dir_start, zero_t, 1.0);
        const double f_end = availableAxisForce(dir_end, zero_t, 1.0);
        const double f_brake = availableAxisForce(dir_brake, zero_t, 1.0);
        const double a_accel = (0.9313 * f_start + 0.0687 * f_end) * 1.44 / kBodyMass;
        const double a_brake = f_brake * 0.97 / kBodyMass;
        const double a_eff = (2.0 * a_accel * a_brake) / std::max(1e-5, a_accel + a_brake);
        const double v_max = 0.3345;
        const double d_ramp = (v_max * v_max) / a_eff;
        trans_time = (eff_dist <= d_ramp)
            ? 2.0 * std::sqrt(eff_dist / a_eff)
            : 2.0 * std::sqrt(d_ramp / a_eff) + (eff_dist - d_ramp) / v_max;
    }
    double rot_time = 0.0;
    if (angle > kRotSkipThreshold) {
        geometry_msgs::Quaternion q_target = q2;
        if (dot_q < 0.0) {
            q_target.x = -q_target.x; q_target.y = -q_target.y;
            q_target.z = -q_target.z; q_target.w = -q_target.w;
        }
        geometry_msgs::Quaternion qt_conj = q_target;
        qt_conj.x = -qt_conj.x; qt_conj.y = -qt_conj.y; qt_conj.z = -qt_conj.z;
        geometry_msgs::Quaternion qe = multiplyQuaternions(qt_conj, q1);
        if (qe.w < 0.0) {
            qe.x = -qe.x; qe.y = -qe.y; qe.z = -qe.z; qe.w = -qe.w;
        }
        const double sin_half = std::sqrt(qe.x * qe.x + qe.y * qe.y + qe.z * qe.z);
        double tau = 0.0020;
        if (sin_half > 1e-7) {
            const std::array<double, 3> ax = {{-qe.x / sin_half, -qe.y / sin_half, -qe.z / sin_half}};
            tau = maxAxisTorque(ax);
        }
        const double alpha = (tau / kBodyInertia) * 1.4569;
        const double w_max = 1.10;
        const double ang_ramp = (w_max * w_max) / std::max(1e-5, alpha);
        rot_time = (angle <= ang_ramp)
            ? 2.0 * std::sqrt(angle / alpha)
            : 2.0 * std::sqrt(ang_ramp / alpha) + (angle - ang_ramp) / w_max;
    }
    return std::max(trans_time, rot_time) + 0.0875 * std::min(trans_time, rot_time) + 0.3312;
}

// Return visit order indices (0..count-1) via Held-Karp or greedy + 2-opt.
std::vector<std::size_t> solveTspOrder(
        std::size_t count,
        const std::vector<double>& start_costs,
        const std::vector<std::vector<double> >& leg_costs,
        const std::vector<double>& end_costs,
        double* out_best_cost = nullptr,
        const std::vector<std::vector<double> >* fallback_dists = nullptr) {
    if (count == 0) {
        if (out_best_cost) *out_best_cost = 0.0;
        return std::vector<std::size_t>();
    }
    if (count <= kExactRouteLimit) {
        const std::size_t state_count = static_cast<std::size_t>(1) << count;
        const double infinity = std::numeric_limits<double>::infinity();
        std::vector<std::vector<double> > costs(state_count, std::vector<double>(count, infinity));
        std::vector<std::vector<int> > parents(state_count, std::vector<int>(count, -1));
        for (std::size_t index = 0; index < count; ++index) {
            costs[static_cast<std::size_t>(1) << index][index] = start_costs[index];
        }
        for (std::size_t mask = 1; mask < state_count; ++mask) {
            for (std::size_t last = 0; last < count; ++last) {
                if (!(mask & (static_cast<std::size_t>(1) << last)) ||
                    !std::isfinite(costs[mask][last])) {
                    continue;
                }
                for (std::size_t next = 0; next < count; ++next) {
                    const std::size_t bit = static_cast<std::size_t>(1) << next;
                    if (mask & bit) continue;
                    const std::size_t next_mask = mask | bit;
                    const double candidate = costs[mask][last] + leg_costs[last][next];
                    if (candidate < costs[next_mask][next]) {
                        costs[next_mask][next] = candidate;
                        parents[next_mask][next] = static_cast<int>(last);
                    }
                }
            }
        }
        const std::size_t full_mask = state_count - 1;
        std::size_t last = 0;
        double best_cost = infinity;
        for (std::size_t index = 0; index < count; ++index) {
            const double candidate = costs[full_mask][index] + end_costs[index];
            if (candidate < best_cost) {
                best_cost = candidate;
                last = index;
            }
        }
        if (out_best_cost) *out_best_cost = best_cost;
        std::vector<std::size_t> order;
        order.reserve(count);
        std::size_t mask = full_mask;
        int previous = static_cast<int>(last);
        while (previous >= 0) {
            const std::size_t index = static_cast<std::size_t>(previous);
            order.push_back(index);
            previous = parents[mask][index];
            mask ^= static_cast<std::size_t>(1) << index;
        }
        std::reverse(order.begin(), order.end());
        return order;
    }

    std::vector<std::size_t> pool(count);
    for (std::size_t i = 0; i < count; ++i) pool[i] = i;
    std::vector<std::size_t> order;
    order.reserve(count);
    int last = -1;
    while (!pool.empty()) {
        std::size_t best_pos = 0;
        double best_leg = std::numeric_limits<double>::max();
        double best_fb = std::numeric_limits<double>::max();
        for (std::size_t pos = 0; pos < pool.size(); ++pos) {
            const std::size_t idx = pool[pos];
            const double leg_val = (last < 0)
                ? start_costs[idx]
                : leg_costs[static_cast<std::size_t>(last)][idx];
            const double fb_val = (last >= 0 && fallback_dists)
                ? (*fallback_dists)[static_cast<std::size_t>(last)][idx]
                : 0.0;
            if (leg_val < best_leg ||
                (leg_val == best_leg && (fb_val < best_fb ||
                 (fb_val == best_fb && idx < pool[best_pos])))) {
                best_leg = leg_val;
                best_fb = fb_val;
                best_pos = pos;
            }
        }
        order.push_back(pool[best_pos]);
        last = static_cast<int>(pool[best_pos]);
        pool.erase(pool.begin() + best_pos);
    }

    const auto orderCost = [&](const std::vector<std::size_t>& seq) -> double {
        double total = start_costs[seq.front()] + end_costs[seq.back()];
        for (std::size_t k = 0; k + 1 < seq.size(); ++k) {
            total += leg_costs[seq[k]][seq[k + 1]];
        }
        return total;
    };
    double best_cost = orderCost(order);
    bool improved = true;
    while (improved && order.size() > 2) {
        improved = false;
        for (std::size_t i = 0; i + 1 < order.size(); ++i) {
            for (std::size_t j = i + 1; j < order.size(); ++j) {
                std::vector<std::size_t> cand = order;
                std::reverse(cand.begin() + i, cand.begin() + j + 1);
                const double cand_cost = orderCost(cand);
                if (cand_cost + 1e-6 < best_cost) {
                    order = cand;
                    best_cost = cand_cost;
                    improved = true;
                }
            }
        }
    }
    if (out_best_cost) *out_best_cost = best_cost;
    return order;
}

template <typename CostFn>
std::vector<std::size_t> buildOrderWithFn(
        const geometry_msgs::Point& start_pos,
        const geometry_msgs::Quaternion& start_ori,
        const std::vector<geometry_msgs::Point>& rem_pos,
        const std::vector<geometry_msgs::Quaternion>& rem_ori,
        const geometry_msgs::Point* goal_pos,
        const geometry_msgs::Quaternion* goal_ori,
        CostFn cost_fn) {
    const std::size_t count = rem_pos.size();
    std::vector<double> sc(count);
    std::vector<double> ec(count, 0.0);
    std::vector<std::vector<double> > lc(count, std::vector<double>(count, 0.0));
    for (std::size_t i = 0; i < count; ++i) {
        sc[i] = cost_fn(start_pos, start_ori, rem_pos[i], rem_ori[i]);
        if (goal_pos && goal_ori) {
            ec[i] = cost_fn(rem_pos[i], rem_ori[i], *goal_pos, *goal_ori);
        }
        for (std::size_t j = 0; j < count; ++j) {
            if (i != j) {
                lc[i][j] = cost_fn(rem_pos[i], rem_ori[i], rem_pos[j], rem_ori[j]);
            }
        }
    }
    return solveTspOrder(count, sc, lc, ec);
}

void svd3x3SymJacobi(const double mat[3][3], double sig_out[3], double axes_out[3][3]) {
    double a[3][3];
    double v[3][3];
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
            a[r][c] = mat[r][c];
            v[r][c] = (r == c) ? 1.0 : 0.0;
        }
    }
    for (int iter = 0; iter < 32; ++iter) {
        int p = 0, q = 1;
        double mx = std::fabs(a[0][1]);
        const int pairs[2][2] = {{0, 2}, {1, 2}};
        for (int idx = 0; idx < 2; ++idx) {
            const int r = pairs[idx][0];
            const int c = pairs[idx][1];
            const double val = std::fabs(a[r][c]);
            if (val > mx) {
                p = r;
                q = c;
                mx = val;
            }
        }
        if (mx < 1e-12) break;
        const double diff = a[q][q] - a[p][p];
        double t = 1.0;
        if (std::fabs(diff) >= 1e-15) {
            const double tau = diff / (2.0 * a[p][q]);
            t = (1.0 / (std::fabs(tau) + std::sqrt(1.0 + tau * tau))) * (tau >= 0.0 ? 1.0 : -1.0);
        }
        const double c = 1.0 / std::sqrt(1.0 + t * t);
        const double s = t * c;
        const double tau_r = s / (1.0 + c);
        const double apq = a[p][q];
        a[p][q] = 0.0;
        a[q][p] = 0.0;
        a[p][p] -= t * apq;
        a[q][q] += t * apq;
        for (int r = 0; r < 3; ++r) {
            if (r != p && r != q) {
                const double arp = a[r][p];
                const double arq = a[r][q];
                const double nrp = arp - s * (arq + tau_r * arp);
                const double nrq = arq + s * (arp - tau_r * arq);
                a[r][p] = nrp; a[p][r] = nrp;
                a[r][q] = nrq; a[q][r] = nrq;
            }
        }
        for (int r = 0; r < 3; ++r) {
            const double vrp = v[r][p];
            const double vrq = v[r][q];
            v[r][p] = vrp - s * (vrq + tau_r * vrp);
            v[r][q] = vrq + s * (vrp - tau_r * vrq);
        }
    }
    int order[3] = {0, 1, 2};
    for (int i = 0; i < 2; ++i) {
        for (int j = i + 1; j < 3; ++j) {
            if (a[order[j]][order[j]] > a[order[i]][order[i]]) {
                std::swap(order[i], order[j]);
            }
        }
    }
    for (int k = 0; k < 3; ++k) {
        const int col = order[k];
        sig_out[k] = std::sqrt(std::max(0.0, a[col][col]));
        for (int r = 0; r < 3; ++r) axes_out[k][r] = v[r][col];
    }
}

void computeRouteSvdBasis(const geometry_msgs::Point& start_pos,
                          const std::vector<geometry_msgs::Point>& pts,
                          const geometry_msgs::Point* goal_pos,
                          double sig_out[3],
                          double basis_out[3][3]) {
    const std::size_t n = pts.size();
    if (n == 0) {
        for (int k = 0; k < 3; ++k) {
            sig_out[k] = 0.0;
            for (int r = 0; r < 3; ++r) basis_out[k][r] = (k == r) ? 1.0 : 0.0;
        }
        return;
    }
    double mean_p[3] = {0.0, 0.0, 0.0};
    for (std::size_t i = 0; i < n; ++i) {
        mean_p[0] += pts[i].x;
        mean_p[1] += pts[i].y;
        mean_p[2] += pts[i].z;
    }
    mean_p[0] /= static_cast<double>(n);
    mean_p[1] /= static_cast<double>(n);
    mean_p[2] /= static_cast<double>(n);

    double cov[3][3] = {{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}};
    for (std::size_t i = 0; i < n; ++i) {
        const double d[3] = {pts[i].x - mean_p[0], pts[i].y - mean_p[1], pts[i].z - mean_p[2]};
        for (int r = 0; r < 3; ++r) {
            for (int c = 0; c < 3; ++c) cov[r][c] += d[r] * d[c];
        }
    }
    double axes[3][3];
    svd3x3SymJacobi(cov, sig_out, axes);
    double ref[3] = {
        goal_pos ? (goal_pos->x - start_pos.x) : (mean_p[0] - start_pos.x),
        goal_pos ? (goal_pos->y - start_pos.y) : (mean_p[1] - start_pos.y),
        goal_pos ? (goal_pos->z - start_pos.z) : (mean_p[2] - start_pos.z),
    };
    const double dot_ref1 = ref[0] * axes[0][0] + ref[1] * axes[0][1] + ref[2] * axes[0][2];
    if (dot_ref1 < -1e-12) {
        for (int r = 0; r < 3; ++r) axes[0][r] = -axes[0][r];
    } else if (std::fabs(dot_ref1) <= 1e-12) {
        int dom1 = 0;
        for (int r = 1; r < 3; ++r) if (std::fabs(axes[0][r]) > std::fabs(axes[0][dom1])) dom1 = r;
        if (axes[0][dom1] < 0.0) for (int r = 0; r < 3; ++r) axes[0][r] = -axes[0][r];
    }
    int dom2 = 0;
    for (int r = 1; r < 3; ++r) if (std::fabs(axes[1][r]) > std::fabs(axes[1][dom2])) dom2 = r;
    if (axes[1][dom2] < 0.0) for (int r = 0; r < 3; ++r) axes[1][r] = -axes[1][r];

    for (int r = 0; r < 3; ++r) {
        basis_out[0][r] = axes[0][r];
        basis_out[1][r] = axes[1][r];
    }
    basis_out[2][0] = basis_out[0][1] * basis_out[1][2] - basis_out[0][2] * basis_out[1][1];
    basis_out[2][1] = basis_out[0][2] * basis_out[1][0] - basis_out[0][0] * basis_out[1][2];
    basis_out[2][2] = basis_out[0][0] * basis_out[1][1] - basis_out[0][1] * basis_out[1][0];
}

struct PhysLegTables {
    std::vector<double> start;
    std::vector<std::vector<double> > leg;
    std::vector<double> end;
};

PhysLegTables computePhysLegTables(
        const geometry_msgs::Point& start_pos,
        const geometry_msgs::Quaternion& start_ori,
        const std::vector<geometry_msgs::Point>& rem_pos,
        const std::vector<geometry_msgs::Quaternion>& rem_oris,
        const geometry_msgs::Point* goal_pos,
        const geometry_msgs::Quaternion* goal_ori_ptr) {
    const std::size_t count = rem_pos.size();
    PhysLegTables tables;
    tables.start.resize(count);
    tables.end.assign(count, 0.0);
    tables.leg.assign(count, std::vector<double>(count, 0.0));
    for (std::size_t i = 0; i < count; ++i) {
        tables.start[i] = physLegTime(start_pos, start_ori, rem_pos[i], rem_oris[i]);
        if (goal_pos && goal_ori_ptr) {
            tables.end[i] = physLegTime(rem_pos[i], rem_oris[i], *goal_pos, *goal_ori_ptr);
        }
        for (std::size_t j = 0; j < count; ++j) {
            if (i != j) {
                tables.leg[i][j] = physLegTime(rem_pos[i], rem_oris[i], rem_pos[j], rem_oris[j]);
            }
        }
    }
    return tables;
}

double scoreRouteSequence(
        const std::vector<std::size_t>& seq,
        const geometry_msgs::Point& start_pos,
        const std::vector<geometry_msgs::Point>& rem_pos,
        const geometry_msgs::Point* goal_pos,
        const PhysLegTables& tables) {
    double tot = tables.start[seq.front()] + tables.end[seq.back()];
    for (std::size_t k = 0; k + 1 < seq.size(); ++k) {
        tot += tables.leg[seq[k]][seq[k + 1]];
    }
    std::vector<geometry_msgs::Point> pts;
    pts.reserve(seq.size() + 2);
    pts.push_back(start_pos);
    for (std::size_t k = 0; k < seq.size(); ++k) pts.push_back(rem_pos[seq[k]]);
    if (goal_pos) pts.push_back(*goal_pos);
    for (std::size_t k = 1; k + 1 < pts.size(); ++k) {
        const double dx1 = pts[k].x - pts[k - 1].x;
        const double dy1 = pts[k].y - pts[k - 1].y;
        const double dz1 = pts[k].z - pts[k - 1].z;
        const double d1 = std::sqrt(dx1 * dx1 + dy1 * dy1 + dz1 * dz1);
        const double dx2 = pts[k + 1].x - pts[k].x;
        const double dy2 = pts[k + 1].y - pts[k].y;
        const double dz2 = pts[k + 1].z - pts[k].z;
        const double d2 = std::sqrt(dx2 * dx2 + dy2 * dy2 + dz2 * dz2);
        if (d1 > 0.05 && d2 > 0.05) {
            const double cos_t = std::max(-1.0, std::min(1.0,
                (dx1 * dx2 + dy1 * dy2 + dz1 * dz2) / (d1 * d2)));
            const double weight = std::min(1.0, d1 / 0.45) * std::min(1.0, d2 / 0.45);
            tot += 1.8 * weight * std::max(0.0, 0.5 - 0.5 * cos_t);
        }
    }
    return tot;
}

enum RouteMode {
    kRouteLinear = 0,
    kRouteSvd = 1
};

struct Stage1PlanResult {
    std::vector<std::size_t> base_order;
    double sig[3];
    double basis[3][3];
    RouteMode route_mode;
};

struct AsyncRouteRefiner {
    std::atomic<bool> cancel;
    std::atomic<bool> done;
    std::mutex mutex;
    std::vector<CheckpointTarget> best_route;
    bool has_best;
    std::chrono::steady_clock::time_point wall_start;
    double sim_start;
    std::thread worker;
    std::mutex* state_mutex;
    std::atomic<bool>** active_cancel_slot;

    AsyncRouteRefiner(std::mutex* owner_mutex, std::atomic<bool>** cancel_slot)
        : cancel(false), done(false), has_best(false),
          wall_start(std::chrono::steady_clock::now()),
          sim_start(0.0), state_mutex(owner_mutex), active_cancel_slot(cancel_slot) {}

    ~AsyncRouteRefiner() { stop(); }

    void stop() {
        cancel.store(true);
        if (worker.joinable()) worker.join();
        if (state_mutex && active_cancel_slot) {
            std::lock_guard<std::mutex> lock(*state_mutex);
            if (*active_cancel_slot == &cancel) {
                *active_cancel_slot = nullptr;
            }
        }
    }
};

inline RouteMode classifyRouteMode(const double sig[3], std::size_t count) {
    if (count <= 2) return kRouteLinear;
    const double r_perp = std::sqrt(
        (sig[1] * sig[1] + sig[2] * sig[2]) /
        static_cast<double>(std::max<std::size_t>(1, count)));
    const double ratio_12 = sig[0] / std::max(1e-6, sig[1]);
    return (r_perp <= 0.30 || ratio_12 >= 6.5) ? kRouteLinear : kRouteSvd;
}

inline const char* routeModeName(RouteMode mode) {
    return (mode == kRouteLinear) ? "linear" : "svd";
}

std::vector<std::vector<std::size_t> > generateRouteCandidates(
        const geometry_msgs::Point& start_pos,
        const geometry_msgs::Quaternion& start_ori,
        const std::vector<CheckpointTarget>& remaining,
        const std::vector<geometry_msgs::Quaternion>& rem_oris,
        const CheckpointTarget* goal,
        const geometry_msgs::Quaternion& goal_ori,
        const std::vector<std::size_t>& base_order,
        std::size_t max_cands,
        const PhysLegTables* phys_tables_ptr = nullptr,
        const double* sig_in = nullptr,
        const double (*basis_in)[3] = nullptr,
        const RouteMode* mode_in = nullptr) {
    const std::size_t count = remaining.size();
    std::vector<geometry_msgs::Point> rem_pos(count);
    for (std::size_t i = 0; i < count; ++i) {
        rem_pos[i] = remaining[i].pose.pose.position;
    }
    const geometry_msgs::Point* goal_pos = goal ? &goal->pose.pose.position : nullptr;
    const geometry_msgs::Quaternion* goal_ori_ptr = goal ? &goal_ori : nullptr;

    double sig[3];
    double basis[3][3];
    if (sig_in != nullptr && basis_in != nullptr) {
        for (int r = 0; r < 3; ++r) {
            sig[r] = sig_in[r];
            for (int c = 0; c < 3; ++c) basis[r][c] = basis_in[r][c];
        }
    } else {
        computeRouteSvdBasis(start_pos, rem_pos, goal_pos, sig, basis);
    }
    const RouteMode route_mode = mode_in ? *mode_in : classifyRouteMode(sig, count);
    std::vector<std::array<double, 3> > z_pts(count);
    for (std::size_t i = 0; i < count; ++i) {
        const double d[3] = {
            rem_pos[i].x - start_pos.x, rem_pos[i].y - start_pos.y, rem_pos[i].z - start_pos.z
        };
        for (int k = 0; k < 3; ++k) {
            z_pts[i][k] = d[0] * basis[k][0] + d[1] * basis[k][1] + d[2] * basis[k][2];
        }
    }
    std::array<double, 3> z_goal = {{0.0, 0.0, 0.0}};
    if (goal_pos) {
        const double dg[3] = {
            goal_pos->x - start_pos.x, goal_pos->y - start_pos.y, goal_pos->z - start_pos.z
        };
        for (int k = 0; k < 3; ++k) {
            z_goal[k] = dg[0] * basis[k][0] + dg[1] * basis[k][1] + dg[2] * basis[k][2];
        }
    }

    PhysLegTables owned_tables;
    if (!phys_tables_ptr) {
        owned_tables = computePhysLegTables(
            start_pos, start_ori, rem_pos, rem_oris, goal_pos, goal_ori_ptr);
        phys_tables_ptr = &owned_tables;
    }
    const PhysLegTables& phys_tables = *phys_tables_ptr;
    const std::vector<double>& p_start = phys_tables.start;
    const std::vector<double>& p_end = phys_tables.end;
    const std::vector<std::vector<double> >& p_leg = phys_tables.leg;
    const std::vector<std::size_t> order_phys = solveTspOrder(count, p_start, p_leg, p_end);
    const std::vector<std::size_t> order_dist = buildOrderWithFn(
        start_pos, start_ori, rem_pos, rem_oris, goal_pos, goal_ori_ptr,
        [](const geometry_msgs::Point& p1, const geometry_msgs::Quaternion& q1,
           const geometry_msgs::Point& p2, const geometry_msgs::Quaternion& q2) {
            (void)q1;
            (void)q2;
            return pointDistance(p1, p2);
        });
    const std::vector<std::size_t> order_iso = buildOrderWithFn(
        start_pos, start_ori, rem_pos, rem_oris, goal_pos, goal_ori_ptr,
        [](const geometry_msgs::Point& p1, const geometry_msgs::Quaternion& q1,
           const geometry_msgs::Point& p2, const geometry_msgs::Quaternion& q2) {
            const double dot = std::min(1.0, std::fabs(quaternionDot(q1, q2)));
            const double ang = std::sqrt(std::max(0.0, 2.0 * std::acos(dot)));
            return pointDistance(p1, p2) / 0.38 + 0.55 * ang;
        });

    std::vector<std::size_t> rev_base(base_order.rbegin(), base_order.rend());
    std::vector<std::size_t> rev_phys(order_phys.rbegin(), order_phys.rend());
    std::vector<std::vector<std::size_t> > seeds;
    std::set<std::vector<std::size_t> > seen;
    std::vector<std::vector<std::size_t> > expand_bases;

    if (route_mode == kRouteLinear) {
        std::vector<std::size_t> order_lin_fwd(count);
        for (std::size_t k = 0; k < count; ++k) order_lin_fwd[k] = k;
        std::sort(order_lin_fwd.begin(), order_lin_fwd.end(),
                  [&](std::size_t a, std::size_t b) {
                      if (z_pts[a][0] != z_pts[b][0]) return z_pts[a][0] < z_pts[b][0];
                      return a < b;
                  });
        std::vector<std::size_t> order_lin_rev(order_lin_fwd.rbegin(), order_lin_fwd.rend());
        const std::vector<std::size_t>* lin_seeds[8] = {
            &base_order, &rev_base, &order_phys, &rev_phys,
            &order_lin_fwd, &order_lin_rev, &order_dist, &order_iso
        };
        for (int k = 0; k < 8; ++k) {
            if (seen.insert(*lin_seeds[k]).second) seeds.push_back(*lin_seeds[k]);
        }
        expand_bases.push_back(base_order);
        expand_bases.push_back(rev_base);
        expand_bases.push_back(order_phys);
        expand_bases.push_back(order_lin_fwd);
    } else {
        const double ratio_12 = std::min(6.0, sig[0] / std::max(0.25, sig[1]));
        const double lat_scale = 0.25 * std::min(2.0, std::max(0.5, ratio_12 / 3.0));
        std::vector<double> svd_sc(count);
        std::vector<double> svd_ec(count, 0.0);
        std::vector<std::vector<double> > svd_lc(count, std::vector<double>(count, 0.0));
        for (std::size_t i = 0; i < count; ++i) {
            svd_sc[i] = p_start[i] + lat_scale * std::sqrt(z_pts[i][1] * z_pts[i][1] + z_pts[i][2] * z_pts[i][2]);
            if (goal_pos) {
                const double dy = z_goal[1] - z_pts[i][1];
                const double dz = z_goal[2] - z_pts[i][2];
                svd_ec[i] = p_end[i] + lat_scale * std::sqrt(dy * dy + dz * dz);
            }
            for (std::size_t j = 0; j < count; ++j) {
                if (i != j) {
                    const double dy = z_pts[j][1] - z_pts[i][1];
                    const double dz = z_pts[j][2] - z_pts[i][2];
                    svd_lc[i][j] = p_leg[i][j] + lat_scale * std::sqrt(dy * dy + dz * dz);
                }
            }
        }
        const std::vector<std::size_t> order_svd_dp = solveTspOrder(count, svd_sc, svd_lc, svd_ec);

        std::vector<std::size_t> pool_svd(count);
        for (std::size_t k = 0; k < count; ++k) pool_svd[k] = k;
        std::vector<std::size_t> order_svd_fwd;
        order_svd_fwd.reserve(count);
        geometry_msgs::Point p_cur = start_pos;
        std::array<double, 3> z_cur = {{0.0, 0.0, 0.0}};
        while (!pool_svd.empty()) {
            std::size_t best_j = 0;
            double best_c = std::numeric_limits<double>::infinity();
            for (std::size_t j = 0; j < pool_svd.size(); ++j) {
                const std::size_t i = pool_svd[j];
                const double d = pointDistance(p_cur, rem_pos[i]);
                const double dz1 = z_pts[i][0] - z_cur[0];
                const double dy = z_pts[i][1] - z_cur[1];
                const double dz = z_pts[i][2] - z_cur[2];
                const double dlat = std::sqrt(dy * dy + dz * dz);
                const double c = d + (dz1 < -0.20 ? 1.6 * (-dz1) : 0.0) + 0.35 * dlat;
                if (c < best_c) {
                    best_c = c;
                    best_j = j;
                }
            }
            const std::size_t best_i = pool_svd[best_j];
            order_svd_fwd.push_back(best_i);
            p_cur = rem_pos[best_i];
            z_cur = z_pts[best_i];
            pool_svd.erase(pool_svd.begin() + static_cast<std::ptrdiff_t>(best_j));
        }

        std::vector<std::size_t> order_svd_strict(count);
        for (std::size_t k = 0; k < count; ++k) order_svd_strict[k] = k;
        std::sort(order_svd_strict.begin(), order_svd_strict.end(),
                  [&](std::size_t a, std::size_t b) {
                      const long long ba = static_cast<long long>(std::floor(z_pts[a][0] * 10.0 + 0.5));
                      const long long bb = static_cast<long long>(std::floor(z_pts[b][0] * 10.0 + 0.5));
                      if (ba != bb) return ba < bb;
                      const double ra = z_pts[a][1] * z_pts[a][1] + z_pts[a][2] * z_pts[a][2];
                      const double rb = z_pts[b][1] * z_pts[b][1] + z_pts[b][2] * z_pts[b][2];
                      if (ra != rb) return ra < rb;
                      return a < b;
                  });

        const std::vector<std::size_t>* svd_seeds[9] = {
            &base_order, &rev_base, &order_phys, &rev_phys, &order_dist, &order_iso,
            &order_svd_dp, &order_svd_fwd, &order_svd_strict
        };
        for (int k = 0; k < 9; ++k) {
            if (seen.insert(*svd_seeds[k]).second) seeds.push_back(*svd_seeds[k]);
        }
        expand_bases.push_back(base_order);
        expand_bases.push_back(rev_base);
        expand_bases.push_back(order_phys);
        expand_bases.push_back(order_svd_dp);
        expand_bases.push_back(order_svd_fwd);
    }

    std::vector<std::pair<double, std::vector<std::size_t> > > neighbors;
    for (std::size_t b = 0; b < expand_bases.size(); ++b) {
        const std::vector<std::size_t>& seed = expand_bases[b];
        const std::size_t m = seed.size();
        for (std::size_t i = 0; i + 1 < m; ++i) {
            for (std::size_t j = i + 1; j < m; ++j) {
                std::vector<std::size_t> cand = seed;
                std::reverse(cand.begin() + i, cand.begin() + j + 1);
                if (seen.insert(cand).second) {
                    neighbors.push_back(std::make_pair(
                        scoreRouteSequence(cand, start_pos, rem_pos, goal_pos, phys_tables), cand));
                }
            }
        }
        for (std::size_t i = 0; i < m; ++i) {
            const std::size_t item = seed[i];
            std::vector<std::size_t> stripped;
            stripped.reserve(m - 1);
            for (std::size_t k = 0; k < m; ++k) {
                if (k != i) stripped.push_back(seed[k]);
            }
            for (std::size_t j = 0; j < m; ++j) {
                if (j == i) continue;
                std::vector<std::size_t> cand;
                cand.reserve(m);
                for (std::size_t k = 0; k < j; ++k) cand.push_back(stripped[k]);
                cand.push_back(item);
                for (std::size_t k = j; k < stripped.size(); ++k) cand.push_back(stripped[k]);
                if (seen.insert(cand).second) {
                    neighbors.push_back(std::make_pair(
                        scoreRouteSequence(cand, start_pos, rem_pos, goal_pos, phys_tables), cand));
                }
            }
        }
    }

    std::sort(neighbors.begin(), neighbors.end());
    for (std::size_t k = 0; k < neighbors.size() && seeds.size() < max_cands; ++k) {
        seeds.push_back(neighbors[k].second);
    }
    if (seeds.size() > max_cands) seeds.resize(max_cands);
    return seeds;
}

struct RolloutNavState {
    double px, py, pz;
    double qx, qy, qz, qw;
    double vx, vy, vz;
    double ox, oy, oz;
};

void spanMinMax(const std::array<double, 8>& v, double* out_min, double* out_max) {
    double mn = v[0];
    double mx = v[0];
    for (int i = 1; i < 8; ++i) {
        if (v[i] < mn) mn = v[i];
        if (v[i] > mx) mx = v[i];
    }
    *out_min = mn;
    *out_max = mx;
}

std::array<double, 8> fanForceVec(double f0, double f1, double f2) {
    std::array<double, 8> fl = {{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
    const double wf0 = kFanWp[4][0];
    const double wf1 = kFanWp[1][1];
    const double wf2 = kFanWp[2][2];
    if (f0 > 0.0) {
        const double v = wf0 * f0; fl[4] += v; fl[5] += v; fl[6] += v; fl[7] += v;
    } else if (f0 < 0.0) {
        const double v = -wf0 * f0; fl[0] += v; fl[1] += v; fl[2] += v; fl[3] += v;
    }
    if (f1 > 0.0) {
        const double v = wf1 * f1; fl[1] += v; fl[2] += v; fl[6] += v; fl[7] += v;
    } else if (f1 < 0.0) {
        const double v = -wf1 * f1; fl[0] += v; fl[3] += v; fl[4] += v; fl[5] += v;
    }
    if (f2 > 0.0) {
        const double v = wf2 * f2; fl[2] += v; fl[3] += v; fl[4] += v; fl[7] += v;
    } else if (f2 < 0.0) {
        const double v = -wf2 * f2; fl[0] += v; fl[1] += v; fl[5] += v; fl[6] += v;
    }
    return fl;
}

std::array<double, 8> fanTorqueVec(double t0, double t1, double t2) {
    std::array<double, 8> fl = {{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
    const double wt0 = kFanWp[1][3];
    const double wt1 = kFanWp[2][4];
    const double wt2 = kFanWp[0][5];
    if (t0 > 0.0) {
        const double v = wt0 * t0; fl[1] += v; fl[3] += v; fl[4] += v; fl[6] += v;
    } else if (t0 < 0.0) {
        const double v = -wt0 * t0; fl[0] += v; fl[2] += v; fl[5] += v; fl[7] += v;
    }
    if (t1 > 0.0) {
        const double v = wt1 * t1; fl[2] += v; fl[3] += v; fl[5] += v; fl[6] += v;
    } else if (t1 < 0.0) {
        const double v = -wt1 * t1; fl[0] += v; fl[1] += v; fl[4] += v; fl[7] += v;
    }
    if (t2 > 0.0) {
        const double v = wt2 * t2; fl[0] += v; fl[3] += v; fl[6] += v; fl[7] += v;
    } else if (t2 < 0.0) {
        const double v = -wt2 * t2; fl[1] += v; fl[2] += v; fl[4] += v; fl[5] += v;
    }
    return fl;
}

double bisectFanSpan(const std::array<double, 8>& a, const std::array<double, 8>& c,
                     double ra, double rc, double upper) {
    double lo = std::max(0.0, std::min(upper, (kWrenchFanTotalLimit - rc) / ra));
    double hi = std::min(upper, (kWrenchFanTotalLimit + rc) / ra);
    for (int iter = 0; iter < 6; ++iter) {
        const double m = 0.5 * (lo + hi);
        std::array<double, 8> x;
        for (int i = 0; i < 8; ++i) x[i] = a[i] * m + c[i];
        double mn = 0.0, mx = 0.0;
        spanMinMax(x, &mn, &mx);
        if ((mx - mn) <= kWrenchFanTotalLimit) lo = m;
        else hi = m;
    }
    return lo;
}

double availForceFast(double d0, double d1, double d2, const std::array<double, 8>& b, double hs) {
    const std::array<double, 8> a = fanForceVec(d0, d1, d2);
    double amn = 0.0, amx = 0.0;
    spanMinMax(a, &amn, &amx);
    const double ra = amx - amn;
    if (ra < 1e-12) return 0.19;
    std::array<double, 8> c;
    for (int i = 0; i < 8; ++i) c[i] = b[i] * hs;
    double cmn = 0.0, cmx = 0.0;
    spanMinMax(c, &cmn, &cmx);
    const double lo = bisectFanSpan(a, c, ra, cmx - cmn, 0.19);
    return (lo > 0.01) ? lo : 0.01;
}

std::array<double, 3> scaleForceFast(double f0, double f1, double f2,
                                     const std::array<double, 8>& b, double rb) {
    const std::array<double, 8> a = fanForceVec(f0, f1, f2);
    std::array<double, 8> x;
    for (int i = 0; i < 8; ++i) x[i] = a[i] + b[i];
    double xmn = 0.0, xmx = 0.0;
    spanMinMax(x, &xmn, &xmx);
    if ((xmx - xmn) <= kWrenchFanTotalLimit) return {{f0, f1, f2}};
    if (rb >= kWrenchFanTotalLimit) return {{0.0, 0.0, 0.0}};
    double amn = 0.0, amx = 0.0;
    spanMinMax(a, &amn, &amx);
    const double ra = amx - amn;
    if (ra < 1e-12) return {{f0, f1, f2}};
    const double lo = bisectFanSpan(a, b, ra, rb, 1.0);
    return {{f0 * lo, f1 * lo, f2 * lo}};
}

// Fast 6-DOF closed-loop controller rollout capturing carryover and fan coupling.
double fastSimulateRoute(
        const geometry_msgs::Point& start_pos,
        const geometry_msgs::Quaternion& start_ori,
        const std::vector<CheckpointTarget>& route_items,
        const std::vector<geometry_msgs::Quaternion>& route_oris,
        const std::string& sim_mode,
        double cutoff = std::numeric_limits<double>::infinity()) {
    const double step_dt = kRouteRolloutDt;
    const int avail_stride = kRouteRolloutAvailStride;
    double pos0 = start_pos.x, pos1 = start_pos.y, pos2 = start_pos.z;
    double v0 = 0.0, v1 = 0.0, v2 = 0.0;
    const geometry_msgs::Quaternion qn = normalizedQuaternion(start_ori);
    double q0 = qn.x, q1 = qn.y, q2 = qn.z, q3 = qn.w;
    double o0 = 0.0, o1 = 0.0, o2 = 0.0;

    const std::size_t delay_n = static_cast<std::size_t>(std::max(1L, std::lround(0.10 / step_dt)));
    const RolloutNavState init_nav = {pos0, pos1, pos2, q0, q1, q2, q3, v0, v1, v2, o0, o1, o2};
    std::vector<RolloutNavState> ring(delay_n, init_nav);
    std::size_t ring_i = 0;

    const double inv_m = 1.0 / kBodyMass;
    const double inv_i = 1.0 / kBodyInertia;
    const double a_act = 1.0 - std::pow(0.5, step_dt / 0.01);
    double cfb0 = 0.0, cfb1 = 0.0, cfb2 = 0.0;
    double ctb0 = 0.0, ctb1 = 0.0, ctb2 = 0.0;

    const double k_dt = step_dt / kWrenchControlDt;
    const double ve_a = 1.0 - std::pow(1.0 - kWrenchVelEmaAlpha, k_dt);
    const double ve_keep = 1.0 - ve_a;
    const double av_up_a = 1.0 - std::pow(1.0 - kWrenchAvailUpAlpha, k_dt);
    const double av_up_keep = 1.0 - av_up_a;
    const double ie_decay = std::pow(0.85, k_dt);
    const double mx_i = kWrenchHoverIntLimit / std::max(1e-6, kWrenchHoverKi);
    const double ts_k = kAngularTorqueGain * kBodyInertia;
    const double rad2deg = 180.0 / std::acos(-1.0);

    double total_t = 0.0;
    for (std::size_t cp_idx = 0; cp_idx < route_items.size(); ++cp_idx) {
        const CheckpointTarget& cp = route_items[cp_idx];
        const double tx = cp.pose.pose.position.x;
        const double ty = cp.pose.pose.position.y;
        const double tz = cp.pose.pose.position.z;
        const geometry_msgs::Quaternion& qg = route_oris[cp_idx];
        const double qg0 = qg.x, qg1 = qg.y, qg2 = qg.z, qg3 = qg.w;
        const double db0 = cp.distance_bands.empty() ? 0.10 : cp.distance_bands.front().first;
        const double pos_tol = std::min(kWrenchPosTol, db0 * 0.68);
        const double proj_lim = std::min(std::max(kWrenchPosTol * 1.16, 0.076), db0 * 0.76);
        double att_tol = kWrenchAttTolDeg;
        if (sim_mode != "beginners") {
            if (!cp.centering_bands.empty()) {
                att_tol = std::min(att_tol, cp.centering_bands.front().first * 0.68);
            }
            if (!cp.roll_bands.empty()) {
                att_tol = std::min(att_tol, cp.roll_bands.front().first * 0.68);
            }
        }
        const bool has_mk = (sim_mode != "beginners" && cp.has_marker);
        const double cent_lim = (has_mk && !cp.centering_bands.empty())
            ? (cp.centering_bands.front().first * 0.66) : 1e9;
        const double roll_lim = (has_mk && !cp.roll_bands.empty())
            ? (cp.roll_bands.front().first * 0.66) : 1e9;
        const double db_band = db0 * kWrenchBandPosFactor;
        const double cent_band = (has_mk && !cp.centering_bands.empty())
            ? (cp.centering_bands.front().first * kWrenchBandAttFactor) : 1e9;
        const double roll_band = (has_mk && !cp.roll_bands.empty())
            ? (cp.roll_bands.front().first * kWrenchBandAttFactor) : 1e9;
        const double att_band = std::max(att_tol, kWrenchBandAttDegCap);
        const geometry_msgs::Quaternion ref_qn = normalizedQuaternion(cp.pose.pose.orientation);
        const double r_sgn = (ref_qn.w < 0.0) ? -1.0 : 1.0;
        const double rq0 = r_sgn * ref_qn.x;
        const double rq1 = r_sgn * ref_qn.y;
        const double rq2 = r_sgn * ref_qn.z;
        const double rq3 = r_sgn * ref_qn.w;

        double ve0 = 0.0, ve1 = 0.0, ve2 = 0.0;
        bool have_ve = false;
        bool have_filt = false;
        double filt_avail = 0.0;
        double last_ra = 0.09;
        double pfb0 = 0.0, pfb1 = 0.0, pfb2 = 0.0;
        double ptb0 = 0.0, ptb1 = 0.0, ptb2 = 0.0;
        double ie0 = 0.0, ie1 = 0.0, ie2 = 0.0;
        double stable_t = -1.0;
        double band_t = -1.0;
        double el = 0.0;
        int tick = 0;
        bool reached = false;
        while (el < 65.0) {
            if (total_t + el >= cutoff + 0.05) {
                return cutoff + 1.0;
            }
            const RolloutNavState& m = ring[ring_i];
            const double dx = tx - m.px;
            const double dy = ty - m.py;
            const double dz = tz - m.pz;
            const double dist = std::sqrt(dx * dx + dy * dy + dz * dz);
            if (!have_ve) {
                ve0 = m.vx; ve1 = m.vy; ve2 = m.vz;
                have_ve = true;
            } else {
                ve0 = ve_keep * ve0 + ve_a * m.vx;
                ve1 = ve_keep * ve1 + ve_a * m.vy;
                ve2 = ve_keep * ve2 + ve_a * m.vz;
            }
            const double sp_ema = std::sqrt(ve0 * ve0 + ve1 * ve1 + ve2 * ve2);
            const double dot_q = qg0 * m.qx + qg1 * m.qy + qg2 * m.qz + qg3 * m.qw;
            const double sgn = (dot_q < 0.0) ? -1.0 : 1.0;
            const double qt0 = sgn * qg0, qt1 = sgn * qg1, qt2 = sgn * qg2, qt3 = sgn * qg3;
            const double qc0 = -qt0, qc1 = -qt1, qc2 = -qt2, qc3 = qt3;
            double qe0 = qc3 * m.qx + qc0 * m.qw + qc1 * m.qz - qc2 * m.qy;
            double qe1 = qc3 * m.qy - qc0 * m.qz + qc1 * m.qw + qc2 * m.qx;
            double qe2 = qc3 * m.qz + qc0 * m.qy - qc1 * m.qx + qc2 * m.qw;
            double qe3 = qc3 * m.qw - qc0 * m.qx - qc1 * m.qy - qc2 * m.qz;
            if (qe3 < 0.0) {
                qe0 = -qe0; qe1 = -qe1; qe2 = -qe2; qe3 = -qe3;
            }
            const double sh = std::sqrt(qe0 * qe0 + qe1 * qe1 + qe2 * qe2);
            const double theta = 2.0 * std::atan2(sh, qe3);
            const double ang_deg = theta * rad2deg;
            const double sp_ang = std::sqrt(m.ox * m.ox + m.oy * m.oy + m.oz * m.oz);
            double dw0 = 0.0, dw1 = 0.0, dw2 = 0.0, va = 0.0;
            if (dist > 1e-6) {
                dw0 = dx / dist; dw1 = dy / dist; dw2 = dz / dist;
                va = ve0 * dw0 + ve1 * dw1 + ve2 * dw2;
            }

            const double pdx = (m.px + ve0 * kWrenchNavDelayComp) - tx;
            const double pdy = (m.py + ve1 * kWrenchNavDelayComp) - ty;
            const double pdz = (m.pz + ve2 * kWrenchNavDelayComp) - tz;
            const double d_proj = std::sqrt(pdx * pdx + pdy * pdy + pdz * pdz);
            double hold_u = 0.0;
            bool in_sc = (dist <= pos_tol && d_proj <= proj_lim && ang_deg <= att_tol &&
                          sp_ema <= kWrenchVelTol && sp_ang <= kWrenchOmegaTol);
            if (in_sc && has_mk && (cent_lim < 1e8 || roll_lim < 1e8)) {
                double vx = cp.marker_position.x - m.px;
                double vy = cp.marker_position.y - m.py;
                double vz = cp.marker_position.z - m.pz;
                const double vn = std::sqrt(vx * vx + vy * vy + vz * vz);
                if (vn > 1e-12) {
                    vx /= vn; vy /= vn; vz /= vn;
                    if (cent_lim < 1e8) {
                        const double cfx = 1.0 - 2.0 * (m.qy * m.qy + m.qz * m.qz);
                        const double cfy = 2.0 * (m.qx * m.qy + m.qw * m.qz);
                        const double cfz = 2.0 * (m.qx * m.qz - m.qw * m.qy);
                        const double cd = std::max(-1.0, std::min(1.0, cfx * vx + cfy * vy + cfz * vz));
                        if (std::acos(cd) * rad2deg > cent_lim) {
                            in_sc = false;
                        }
                    }
                    if (in_sc && roll_lim < 1e8) {
                        const double m_sgn = (m.qw < 0.0) ? -1.0 : 1.0;
                        const double t_act = 2.0 * std::atan2(
                            (m.qx * vx + m.qy * vy + m.qz * vz) * m_sgn, m.qw * m_sgn) * rad2deg;
                        const double t_ref = 2.0 * std::atan2(
                            rq0 * vx + rq1 * vy + rq2 * vz, rq3) * rad2deg;
                        if (wrappedAngleDifference(t_act - t_ref) > roll_lim) {
                            in_sc = false;
                        }
                    }
                }
            }
            bool in_band = (dist <= db_band && ang_deg <= att_band &&
                            sp_ema <= kWrenchBandVelTol && sp_ang <= kWrenchBandOmegaTol);
            if (in_band && has_mk && (cent_band < 1e8 || roll_band < 1e8)) {
                double vx = cp.marker_position.x - m.px;
                double vy = cp.marker_position.y - m.py;
                double vz = cp.marker_position.z - m.pz;
                const double vn = std::sqrt(vx * vx + vy * vy + vz * vz);
                if (vn > 1e-12) {
                    vx /= vn; vy /= vn; vz /= vn;
                    if (cent_band < 1e8) {
                        const double cfx = 1.0 - 2.0 * (m.qy * m.qy + m.qz * m.qz);
                        const double cfy = 2.0 * (m.qx * m.qy + m.qw * m.qz);
                        const double cfz = 2.0 * (m.qx * m.qz - m.qw * m.qy);
                        const double cd = std::max(-1.0, std::min(1.0, cfx * vx + cfy * vy + cfz * vz));
                        if (std::acos(cd) * rad2deg > cent_band) {
                            in_band = false;
                        }
                    }
                    if (in_band && roll_band < 1e8) {
                        const double m_sgn = (m.qw < 0.0) ? -1.0 : 1.0;
                        const double t_act = 2.0 * std::atan2(
                            (m.qx * vx + m.qy * vy + m.qz * vz) * m_sgn, m.qw * m_sgn) * rad2deg;
                        const double t_ref = 2.0 * std::atan2(
                            rq0 * vx + rq1 * vy + rq2 * vz, rq3) * rad2deg;
                        if (wrappedAngleDifference(t_act - t_ref) > roll_band) {
                            in_band = false;
                        }
                    }
                }
            }
            if (in_band) {
                if (band_t < 0.0) band_t = el;
            } else {
                band_t = -1.0;
            }
            if (in_sc) {
                if (stable_t < 0.0) stable_t = el;
                if (band_t >= 0.0 && el - band_t >= kWrenchHoldTime &&
                    el - stable_t >= kWrenchBandStrictMinHold) {
                    total_t += el;
                    reached = true;
                    break;
                }
                const bool fast_c = (dist <= pos_tol * 0.72 && d_proj <= proj_lim * 0.72 &&
                                     ang_deg <= att_tol * 0.75 && sp_ema <= kWrenchFastVelTol);
                const double need_h = fast_c ? kWrenchFastHoldTime : kWrenchHoldTime;
                if (el - stable_t >= need_h) {
                    total_t += el;
                    reached = true;
                    break;
                }
                hold_u = std::min(1.0, (el - stable_t + step_dt) / need_h);
            } else {
                stable_t = -1.0;
            }

            const double s_far = smoothstep(0.40, 0.70, dist) * (1.0 - smoothstep(120.0, 150.0, ang_deg));
            const double stb = (1.0 - smoothstep(0.016, 0.036, sp_ema)) *
                               (1.0 - smoothstep(0.014, 0.032, std::max(0.0, va)));
            const double s_close = (1.0 - smoothstep(0.08, 0.22, dist)) * stb;
            double base_tl = kWrenchFanTorqueLimit +
                             (kWrenchFanCloseTorqueLimit - kWrenchFanTorqueLimit) * s_close;
            base_tl += (kWrenchFanFarTorqueLimit - base_tl) * s_far;
            const double t_tr_e = 2.0 * std::sqrt(std::max(0.02, dist) / 0.036);
            const double t_rot_e = theta / 0.38 + 0.6;
            const double urg = smoothstep(0.75, 1.25, t_rot_e / std::max(0.4, t_tr_e)) *
                               std::max(smoothstep(15.0, 50.0, ang_deg),
                                        smoothstep(0.14, 0.28, sp_ang));
            const double nbr = smoothstep(0.45, 0.75, dist) *
                               (1.0 - smoothstep(0.12, 0.20, std::max(0.0, va)));
            const double boost_e = urg * std::max(stb, nbr);
            if (kWrenchFanRotBoostTorqueLimit > base_tl) {
                base_tl += (kWrenchFanRotBoostTorqueLimit - base_tl) * boost_e;
            }
            const double s_brk = (1.0 - smoothstep(0.24, 0.42, dist)) * smoothstep(0.08, 0.15, dist) *
                                 smoothstep(0.03, 0.075, va) *
                                 (1.0 - std::max(smoothstep(6.0, 18.0, ang_deg),
                                                 smoothstep(0.12, 0.24, sp_ang)));
            const double tl = base_tl + (kWrenchFanBrakeTorqueLimit - base_tl) * s_brk;
            const double t_slew = kWrenchTorqueSlew + (kWrenchCloseTorqueSlew - kWrenchTorqueSlew) * s_close;

            double wc0 = 0.0, wc1 = 0.0, wc2 = 0.0;
            if (sh > 1e-7) {
                const double ea0 = -qe0 / sh, ea1 = -qe1 / sh, ea2 = -qe2 / sh;
                const double ow = -(m.ox * ea0 + m.oy * ea1 + m.oz * ea2);
                const double te = std::max(0.0, theta - kWrenchRotLagComp * std::max(0.0, ow));
                const std::array<double, 8> ev = fanTorqueVec(ea0, ea1, ea2);
                double emn = 0.0, emx = 0.0;
                spanMinMax(ev, &emn, &emx);
                const double mt = emx - emn;
                const double max_tau = (mt > 1e-9) ? (0.026 / mt) : 0.005;
                const double aa = (max_tau * (tl / 0.026) * kWrenchRotAlphaFactor) * inv_i;
                const double ws = std::min(kAngularMaxSpeed,
                                           std::min(std::sqrt(2.0 * aa * te), kAngularRateGain * te));
                wc0 = ws * ea0; wc1 = ws * ea1; wc2 = ws * ea2;
            }
            double tb0 = ts_k * (wc0 - m.ox);
            double tb1 = ts_k * (wc1 - m.oy);
            double tb2 = ts_k * (wc2 - m.oz);
            {
                const std::array<double, 8> tf = fanTorqueVec(tb0, tb1, tb2);
                double mn = 0.0, mx = 0.0;
                spanMinMax(tf, &mn, &mx);
                const double mft_raw = mx - mn;
                if (mft_raw > tl && mft_raw > 1e-12) {
                    const double r = tl / mft_raw;
                    tb0 *= r; tb1 *= r; tb2 *= r;
                }
            }
            const double md = t_slew * step_dt;
            const double dt0 = tb0 - ptb0, dt1 = tb1 - ptb1, dt2 = tb2 - ptb2;
            const double dn = std::sqrt(dt0 * dt0 + dt1 * dt1 + dt2 * dt2);
            if (dn > md && dn > 1e-12) {
                const double r = md / dn;
                tb0 = ptb0 + dt0 * r; tb1 = ptb1 + dt1 * r; tb2 = ptb2 + dt2 * r;
            }
            std::array<double, 8> b = fanTorqueVec(tb0, tb1, tb2);
            double bmn = 0.0, bmx = 0.0;
            spanMinMax(b, &bmn, &bmx);
            double mft = bmx - bmn;
            if (mft > tl && mft > 1e-12) {
                const double r = tl / mft;
                tb0 *= r; tb1 *= r; tb2 *= r;
                b = fanTorqueVec(tb0, tb1, tb2);
                mft = tl;
            }

            double vs = 0.0, vr0 = 0.0, vr1 = 0.0, vr2 = 0.0;
            double far_boost = 0.0;
            double v_cap_now = kWrenchLinearNearMaxSpeed;
            if (dist > 1e-6) {
                if ((tick % avail_stride) == 0 || !have_filt) {
                    const double bdw0 = -dw0, bdw1 = -dw1, bdw2 = -dw2;
                    double ix = m.qw * bdw0 - m.qy * bdw2 + m.qz * bdw1;
                    double iy = m.qw * bdw1 + m.qx * bdw2 - m.qz * bdw0;
                    double iz = m.qw * bdw2 - m.qx * bdw1 + m.qy * bdw0;
                    double iw = m.qx * bdw0 + m.qy * bdw1 + m.qz * bdw2;
                    const double bdb0 = ix * m.qw + iw * m.qx + iy * m.qz - iz * m.qy;
                    const double bdb1 = iy * m.qw + iw * m.qy + iz * m.qx - ix * m.qz;
                    const double bdb2 = iz * m.qw + iw * m.qz + ix * m.qy - iy * m.qx;
                    ix = qt3 * bdw0 - qt1 * bdw2 + qt2 * bdw1;
                    iy = qt3 * bdw1 + qt0 * bdw2 - qt2 * bdw0;
                    iz = qt3 * bdw2 - qt0 * bdw1 + qt1 * bdw0;
                    iw = qt0 * bdw0 + qt1 * bdw1 + qt2 * bdw2;
                    const double bdt0 = ix * qt3 + iw * qt0 + iy * qt2 - iz * qt1;
                    const double bdt1 = iy * qt3 + iw * qt1 + iz * qt0 - ix * qt2;
                    const double bdt2 = iz * qt3 + iw * qt2 + ix * qt1 - iy * qt0;
                    const double sd = smoothstep(kWrenchRotNearDist, kWrenchRotFarDist, dist);
                    const double ns = 1.0 - (1.0 - kWrenchRotFarScale) * sd;
                    const double rn = std::max(smoothstep(5.0, 16.0, ang_deg),
                                               smoothstep(0.04, 0.10, sp_ang));
                    const double nr = (1.0 - smoothstep(0.30, 0.55, dist)) * rn;
                    const double rhs = ns + (1.0 - ns) * nr;
                    last_ra = std::min(availForceFast(bdb0, bdb1, bdb2, b, rhs),
                                       availForceFast(bdt0, bdt1, bdt2, b, rhs));
                }
                const double ra = last_ra;
                if (!have_filt || ra < filt_avail) {
                    filt_avail = ra;
                    have_filt = true;
                } else {
                    filt_avail = av_up_keep * filt_avail + av_up_a * ra;
                }
                const double st = std::max(smoothstep(8.0, 25.0, ang_deg),
                                           smoothstep(0.08, 0.25, sp_ang));
                far_boost = smoothstep(kWrenchFarBoostNearDist, kWrenchFarBoostFarDist, dist);
                const double es = std::min(
                    0.985,
                    kWrenchBrakeSafety + (kWrenchRotBrakeSafety - kWrenchBrakeSafety) * st +
                    kWrenchFarBrakeSafetyBoost * far_boost);
                const double ed = (kWrenchNavDelayComp +
                                   (kWrenchRotNavDelayComp - kWrenchNavDelayComp) * st) *
                                  (1.0 - kWrenchFarDelayRelax * far_boost);
                const double ab = (filt_avail * es) * inv_m;
                const double de = std::max(0.0, dist - ed * std::max(0.0, va));
                v_cap_now = kWrenchLinearNearMaxSpeed +
                            (kLinearMaxSpeed - kWrenchLinearNearMaxSpeed) * far_boost;
                vs = std::min(v_cap_now,
                              std::min(std::sqrt(2.0 * ab * de), kLinearVelocityGain * de));
                if (el < kWrenchStartRampTime) {
                    const double vai = std::max(0.0, va);
                    vs = vai + (vs - vai) * smoothstep(0.0, kWrenchStartRampTime, el);
                }
                vr0 = vs * dw0; vr1 = vs * dw1; vr2 = vs * dw2;
            }

            if (dist < kWrenchHoverIntDist && sp_ema < kWrenchHoverIntVel) {
                ie0 = std::max(-mx_i, std::min(mx_i, ie0 + dx * step_dt));
                ie1 = std::max(-mx_i, std::min(mx_i, ie1 + dy * step_dt));
                ie2 = std::max(-mx_i, std::min(mx_i, ie2 + dz * step_dt));
            } else {
                ie0 *= ie_decay; ie1 *= ie_decay; ie2 *= ie_decay;
            }
            const double nbz = 1.0 - smoothstep(0.65, 1.55, dist);
            const double ov = smoothstep(-0.006, 0.020, va - vs);
            const double ovm = smoothstep(v_cap_now - 0.015, v_cap_now + 0.015, sp_ema);
            const double sbr = std::max(nbz * ov, ovm);
            double ag = kLinearAccelGain +
                        kWrenchFarAccelGainBoost * far_boost * (1.0 - sbr) +
                        (kLinearBrakeAccelGain - kLinearAccelGain) * sbr;
            const double stm = (1.0 - smoothstep(0.010, kWrenchTermGainDist, dist)) *
                               (1.0 - smoothstep(0.025, 0.065, sp_ema));
            ag += (kWrenchTermAccelGain - ag) * stm;
            const double fw0 = ag * (vr0 - ve0) * kBodyMass + kWrenchHoverKi * ie0;
            const double fw1 = ag * (vr1 - ve1) * kBodyMass + kWrenchHoverKi * ie1;
            const double fw2 = ag * (vr2 - ve2) * kBodyMass + kWrenchHoverKi * ie2;
            double ix = m.qw * fw0 - m.qy * fw2 + m.qz * fw1;
            double iy = m.qw * fw1 + m.qx * fw2 - m.qz * fw0;
            double iz = m.qw * fw2 - m.qx * fw1 + m.qy * fw0;
            double iw = m.qx * fw0 + m.qy * fw1 + m.qz * fw2;
            std::array<double, 3> fb = scaleForceFast(
                ix * m.qw + iw * m.qx + iy * m.qz - iz * m.qy,
                iy * m.qw + iw * m.qy + iz * m.qx - ix * m.qz,
                iz * m.qw + iw * m.qz + ix * m.qy - iy * m.qx,
                b, mft);

            const double sbl = (1.0 - smoothstep(0.75, 1.65, dist)) *
                               smoothstep(-0.005, 0.025, va - vs);
            const double alpf_base = std::min(0.88, kWrenchForceLpfAccel + kWrenchFarLpfBoost * far_boost);
            const double alpf = alpf_base + (kWrenchForceLpfBrake - alpf_base) * sbl;
            fb[0] = (1.0 - alpf) * pfb0 + alpf * fb[0];
            fb[1] = (1.0 - alpf) * pfb1 + alpf * fb[1];
            fb[2] = (1.0 - alpf) * pfb2 + alpf * fb[2];
            const double sr_base = kWrenchForceSlewAccel + kWrenchFarSlewBoost * far_boost;
            const double sr = (sr_base + (kWrenchForceSlewBrake - sr_base) * sbl) * step_dt;
            const double df0 = fb[0] - pfb0, df1 = fb[1] - pfb1, df2 = fb[2] - pfb2;
            const double dfn = std::sqrt(df0 * df0 + df1 * df1 + df2 * df2);
            if (dfn > sr && dfn > 1e-12) {
                const double r = sr / dfn;
                fb[0] = pfb0 + df0 * r; fb[1] = pfb1 + df1 * r; fb[2] = pfb2 + df2 * r;
            }
            fb = scaleForceFast(fb[0], fb[1], fb[2], b, mft);

            if (hold_u > 0.0) {
                const double ease = 1.0 - 0.80 * (hold_u * hold_u * (3.0 - 2.0 * hold_u));
                fb[0] *= ease; fb[1] *= ease; fb[2] *= ease;
                tb0 *= ease; tb1 *= ease; tb2 *= ease;
            }
            pfb0 = fb[0]; pfb1 = fb[1]; pfb2 = fb[2];
            ptb0 = tb0; ptb1 = tb1; ptb2 = tb2;

            cfb0 += a_act * (fb[0] - cfb0); cfb1 += a_act * (fb[1] - cfb1); cfb2 += a_act * (fb[2] - cfb2);
            ctb0 += a_act * (tb0 - ctb0); ctb1 += a_act * (tb1 - ctb1); ctb2 += a_act * (tb2 - ctb2);
            ix = q3 * cfb0 + q1 * cfb2 - q2 * cfb1;
            iy = q3 * cfb1 - q0 * cfb2 + q2 * cfb0;
            iz = q3 * cfb2 + q0 * cfb1 - q1 * cfb0;
            iw = -q0 * cfb0 - q1 * cfb1 - q2 * cfb2;
            const double fx = ix * q3 - iw * q0 - iy * q2 + iz * q1;
            const double fy = iy * q3 - iw * q1 - iz * q0 + ix * q2;
            const double fz = iz * q3 - iw * q2 - ix * q1 + iy * q0;
            v0 += fx * inv_m * step_dt; v1 += fy * inv_m * step_dt; v2 += fz * inv_m * step_dt;
            pos0 += v0 * step_dt; pos1 += v1 * step_dt; pos2 += v2 * step_dt;
            o0 += ctb0 * inv_i * step_dt; o1 += ctb1 * inv_i * step_dt; o2 += ctb2 * inv_i * step_dt;
            const double om = std::sqrt(o0 * o0 + o1 * o1 + o2 * o2);
            if (om > 1e-12) {
                const double ha = om * step_dt * 0.5;
                const double s = std::sin(ha) / om;
                const double dqx = o0 * s, dqy = o1 * s, dqz = o2 * s, dqw = std::cos(ha);
                const double nq0 = q3 * dqx + q0 * dqw + q1 * dqz - q2 * dqy;
                const double nq1 = q3 * dqy - q0 * dqz + q1 * dqw + q2 * dqx;
                const double nq2 = q3 * dqz + q0 * dqy - q1 * dqx + q2 * dqw;
                const double nq3 = q3 * dqw - q0 * dqx - q1 * dqy - q2 * dqz;
                const double qn_d = std::sqrt(nq0 * nq0 + nq1 * nq1 + nq2 * nq2 + nq3 * nq3);
                q0 = nq0 / qn_d; q1 = nq1 / qn_d; q2 = nq2 / qn_d; q3 = nq3 / qn_d;
            }
            el += step_dt;
            tick += 1;
            const RolloutNavState cur_nav = {pos0, pos1, pos2, q0, q1, q2, q3, v0, v1, v2, o0, o1, o2};
            ring[ring_i] = cur_nav;
            ring_i = (ring_i + 1) % delay_n;
        }
        if (!reached) return 999.0;
        if (total_t >= cutoff) return cutoff + 1.0;
    }
    return total_t;
}

std::vector<std::size_t> screenSeedRoute(
        const geometry_msgs::Point& start_pos,
        const geometry_msgs::Quaternion& start_ori,
        const std::vector<CheckpointTarget>& remaining,
        const std::vector<geometry_msgs::Quaternion>& rem_oris,
        const CheckpointTarget* goal,
        const geometry_msgs::Quaternion& goal_ori,
        const std::string& sim_mode,
        const std::vector<std::size_t>& base_order) {
    const std::size_t count = remaining.size();
    std::vector<geometry_msgs::Point> rem_pos(count);
    for (std::size_t i = 0; i < count; ++i) rem_pos[i] = remaining[i].pose.pose.position;
    const geometry_msgs::Point* goal_pos = goal ? &goal->pose.pose.position : nullptr;
    const PhysLegTables phys_tables = computePhysLegTables(
        start_pos, start_ori, rem_pos, rem_oris, goal_pos, &goal_ori);
    std::vector<std::size_t> orders[4];
    orders[0] = base_order;
    orders[1] = solveTspOrder(count, phys_tables.start, phys_tables.leg, phys_tables.end);
    orders[2] = buildOrderWithFn(
        start_pos, start_ori, rem_pos, rem_oris, goal_pos, &goal_ori,
        [](const geometry_msgs::Point& p1, const geometry_msgs::Quaternion&,
           const geometry_msgs::Point& p2, const geometry_msgs::Quaternion&) {
            return pointDistance(p1, p2);
        });
    orders[3] = buildOrderWithFn(
        start_pos, start_ori, rem_pos, rem_oris, goal_pos, &goal_ori,
        [](const geometry_msgs::Point& p1, const geometry_msgs::Quaternion& q1,
           const geometry_msgs::Point& p2, const geometry_msgs::Quaternion& q2) {
            const double dot = std::min(1.0, std::fabs(quaternionDot(q1, q2)));
            const double ang = std::sqrt(std::max(0.0, 2.0 * std::acos(dot)));
            return pointDistance(p1, p2) / 0.38 + 0.55 * ang;
        });
    std::set<std::vector<std::size_t> > seen;
    std::vector<std::size_t> best_order = base_order;
    double best_sim = std::numeric_limits<double>::infinity();
    double best_objective = std::numeric_limits<double>::infinity();
    const auto routeObjective = [&](const std::vector<std::size_t>& order, double simulated_time) {
        double physical_time = phys_tables.start[order.front()] + phys_tables.end[order.back()];
        for (std::size_t j = 0; j + 1 < order.size(); ++j) {
            physical_time += phys_tables.leg[order[j]][order[j + 1]];
        }
        const double turn_cost = std::max(0.0, scoreRouteSequence(
            order, start_pos, rem_pos, goal_pos, phys_tables) - physical_time);
        return simulated_time + kRouteSmoothTurnWeight * turn_cost;
    };
    for (int k = 0; k < 4; ++k) {
        if (!seen.insert(orders[k]).second) continue;
        std::vector<CheckpointTarget> items;
        std::vector<geometry_msgs::Quaternion> oris;
        items.reserve(orders[k].size() + (goal ? 1 : 0));
        oris.reserve(orders[k].size() + (goal ? 1 : 0));
        for (std::size_t j = 0; j < orders[k].size(); ++j) {
            items.push_back(remaining[orders[k][j]]);
            oris.push_back(rem_oris[orders[k][j]]);
        }
        if (goal) {
            items.push_back(*goal);
            oris.push_back(goal_ori);
        }
        const double sim = fastSimulateRoute(start_pos, start_ori, items, oris, sim_mode);
        const double objective = routeObjective(orders[k], sim);
        if (objective < best_objective - 1e-6) {
            best_sim = sim;
            best_objective = objective;
            best_order = orders[k];
        }
    }

    double sig[3];
    double basis[3][3];
    computeRouteSvdBasis(start_pos, rem_pos, goal_pos, sig, basis);
    const RouteMode route_mode = classifyRouteMode(sig, count);
    const std::vector<std::vector<std::size_t> > candidates = generateRouteCandidates(
        start_pos, start_ori, remaining, rem_oris, goal, goal_ori, best_order,
        std::max<std::size_t>(12, kRouteRolloutCandidates), &phys_tables,
        sig, basis, &route_mode);
    std::vector<std::pair<double, std::vector<std::size_t> > > polish;
    for (std::size_t i = 0; i < candidates.size(); ++i) {
        if (seen.insert(candidates[i]).second) {
            polish.push_back(std::make_pair(
                scoreRouteSequence(candidates[i], start_pos, rem_pos, goal_pos, phys_tables),
                candidates[i]));
        }
    }
    std::sort(polish.begin(), polish.end());
    const std::size_t polish_count = std::min(kRouteInitialPolishCandidates, polish.size());
    for (std::size_t i = 0; i < polish_count; ++i) {
        const std::vector<std::size_t>& order = polish[i].second;
        std::vector<CheckpointTarget> items;
        std::vector<geometry_msgs::Quaternion> oris;
        for (std::size_t j = 0; j < order.size(); ++j) {
            items.push_back(remaining[order[j]]);
            oris.push_back(rem_oris[order[j]]);
        }
        if (goal) {
            items.push_back(*goal);
            oris.push_back(goal_ori);
        }
        const double sim = fastSimulateRoute(
            start_pos, start_ori, items, oris, sim_mode, best_sim + 2.0);
        if (sim >= best_sim + 2.0) continue;
        const double objective = routeObjective(order, sim);
        if (objective < best_objective - 1e-6) {
            best_order = order;
            best_sim = sim;
            best_objective = objective;
        }
    }
    return best_order;
}
}  // namespace

class UserTemplate {
public:
    explicit UserTemplate(ros::NodeHandle& nh)
        : nh_(nh),
          command_client_("/ctl/command", true),
          checkpoint_client_("/event/checkpoint_passed", true),
          stop_requested_(false),
          active_refine_cancel_(nullptr),
          action_active_(false),
          command_safe_(true),
          checkpoint_safe_(true),
          wrench_runtime_(kUseWrenchControl),
          started_(false),
          have_navigation_(false),
          have_velocity_(false),
          have_nav_stamp_(false),
          have_ctl_status_(false),
          navigation_status_(ib2_msgs::NavigationStatus::NAV_OFF),
          ctl_status_(-1),
          goalpoint_id_(-1),
          sim_mode_(toLowerCopy(std::getenv("SIM_MODE"))),
          linear_speed_(0.0),
          angular_speed_(0.0),
          nav_sim_sec_(-1.0),
          mission_started_at_sec_(-1.0) {
        current_orientation_.w = 1.0;
        wrench_pub_ = nh_.advertise<geometry_msgs::WrenchStamped>("/ctl/wrench", 1);
        ctl_status_sub_ = nh_.subscribe("/ctl/status", 1,
                                        &UserTemplate::ctlStatusCallback, this);
        start_sub_ = nh_.subscribe("/ib2_user/start", 1,
                                   &UserTemplate::startCallback, this);  // DO NOT REMOVE THIS LINE
        navigation_sub_ = nh_.subscribe("/sensor_fusion/navigation", 1,
                                        &UserTemplate::navigationCallback, this);
        stop_service_ = nh_.advertiseService("/ib2_user/stop",
                                              &UserTemplate::stopProcessing, this);  // DO NOT REMOVE THIS LINE

        mission_start_ = nh_.serviceClient<krpc_ib2_msgs::MissionStart>("/event/mission_start");
        mission_finished_ = nh_.serviceClient<krpc_ib2_msgs::MissionFinished>("/event/mission_finished");
        checkpoints_ = nh_.serviceClient<krpc_ib2_msgs::CheckPoints>("/mission/get_checkpoints");
        ros::param::set("/ib2_user/ready", true);  // DO NOT REMOVE THIS LINE
    }

    void run() {
        // startCallback blocks one thread for the whole mission, so keep spare threads
        // for navigation, the stop service and action-client callbacks.
        ros::AsyncSpinner spinner(4);
        spinner.start();
        ros::waitForShutdown();
    }

private:
    enum WrenchMoveResult {
        kWrenchFallback = -1,
        kWrenchFailed = 0,
        kWrenchSuccess = 1
    };

    ros::NodeHandle nh_;
    ros::Publisher wrench_pub_;
    ros::Subscriber ctl_status_sub_;
    ros::Subscriber start_sub_;
    ros::Subscriber navigation_sub_;
    ros::ServiceServer stop_service_;
    actionlib::SimpleActionClient<ib2_msgs::CtlCommandAction> command_client_;
    actionlib::SimpleActionClient<krpc_ib2_msgs::CheckpointPassedAction> checkpoint_client_;
    ros::ServiceClient mission_start_;
    ros::ServiceClient mission_finished_;
    ros::ServiceClient checkpoints_;
    std::mutex state_mutex_;
    std::atomic<bool> stop_requested_;
    std::atomic<bool>* active_refine_cancel_;
    bool action_active_;
    bool command_safe_;
    bool checkpoint_safe_;
    bool wrench_runtime_;
    bool started_;
    bool have_navigation_;
    bool have_velocity_;
    bool have_nav_stamp_;
    bool have_ctl_status_;
    int navigation_status_;
    int ctl_status_;
    int goalpoint_id_;
    std::string sim_mode_;
    double linear_speed_;
    double angular_speed_;
    geometry_msgs::Point current_position_;
    geometry_msgs::Quaternion current_orientation_;
    geometry_msgs::Vector3 linear_velocity_;
    geometry_msgs::Vector3 angular_velocity_;
    ros::Time nav_stamp_;
    double nav_sim_sec_;
    ros::WallTime nav_received_at_;
    double mission_started_at_sec_;

    static double nowSec() {
        const double sim_now = ros::Time::now().toSec();
        if (sim_now > 0.0) return sim_now;
        return ros::WallTime::now().toSec();
    }

    void ctlStatusCallback(const ib2_msgs::CtlStatus::ConstPtr& message) {
        std::lock_guard<std::mutex> lock(state_mutex_);
        ctl_status_ = message->type.type;
        have_ctl_status_ = true;
    }

    void navigationCallback(const ib2_msgs::Navigation::ConstPtr& message) {
        const geometry_msgs::Point& p = message->pose.pose.position;
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) return;
        const double stamp_sec = message->pose.header.stamp.toSec();
        std::lock_guard<std::mutex> lock(state_mutex_);
        current_position_ = p;
        current_orientation_ = message->pose.pose.orientation;
        const geometry_msgs::Vector3& linear = message->twist.linear;
        const geometry_msgs::Vector3& angular = message->twist.angular;
        linear_velocity_ = linear;
        angular_velocity_ = angular;
        linear_speed_ = std::sqrt(linear.x * linear.x + linear.y * linear.y + linear.z * linear.z);
        angular_speed_ = std::sqrt(angular.x * angular.x + angular.y * angular.y + angular.z * angular.z);
        have_velocity_ = std::isfinite(linear.x) && std::isfinite(linear.y) && std::isfinite(linear.z) &&
                         std::isfinite(angular.x) && std::isfinite(angular.y) && std::isfinite(angular.z);
        nav_stamp_ = message->pose.header.stamp;
        have_nav_stamp_ = true;
        nav_sim_sec_ = stamp_sec > 0.0 ? stamp_sec : nowSec();
        nav_received_at_ = ros::WallTime::now();
        navigation_status_ = message->status.status;
        have_navigation_ = true;
    }

    bool isSettled() {
        std::lock_guard<std::mutex> lock(state_mutex_);
        return have_velocity_ && linear_speed_ <= kStableLinearSpeed &&
               angular_speed_ <= kStableAngularSpeed;
    }

    bool waitUntilStable() {
        const double max_wait = std::min(kStableWaitTimeout,
                                         std::max(0.0, remainingMissionTime() - kFinishReserve));
        const double start_sim = nowSec();
        const double deadline = start_sim + max_wait;
        const ros::WallTime wall_deadline =
            ros::WallTime::now() + ros::WallDuration(std::max(2.0, max_wait * 4.0));
        double stable_since = -1.0;
        while (ros::ok() && !stop_requested_ && nowSec() < deadline &&
               ros::WallTime::now() < wall_deadline) {
            const bool stable = isSettled();
            const double now = nowSec();
            if (stable) {
                if (stable_since < 0.0) {
                    stable_since = now;
                } else if (now - stable_since >= kStableHoldTime) {
                    return true;
                }
            } else {
                stable_since = -1.0;
            }
            ros::WallDuration(0.04).sleep();
        }
        ROS_WARN("Robot did not fully settle before checkpoint evaluation; evaluating current pose");
        return false;
    }

    bool commandSafe() {
        std::lock_guard<std::mutex> lock(state_mutex_);
        return command_safe_;
    }

    bool checkpointSafe() {
        std::lock_guard<std::mutex> lock(state_mutex_);
        return checkpoint_safe_;
    }

    geometry_msgs::Quaternion checkpointRouteOrientation(
        const CheckpointTarget& checkpoint) const {
        return markerAimedQuaternion(
            checkpoint.pose.pose.position, checkpoint.marker_position,
            checkpoint.has_marker && sim_mode_ != "beginners",
            checkpoint.pose.pose.orientation);
    }

    double estimateRouteTime(const std::vector<CheckpointTarget>& route, bool use_rollout = true) {
        geometry_msgs::Point position;
        geometry_msgs::Quaternion orientation;
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            if (!have_navigation_) return std::numeric_limits<double>::infinity();
            position = current_position_;
            orientation = current_orientation_;
        }
        if (use_rollout && wrench_runtime_ && route.size() >= 5) {
            std::vector<geometry_msgs::Quaternion> oris;
            oris.reserve(route.size());
            for (std::size_t k = 0; k < route.size(); ++k) {
                oris.push_back(checkpointRouteOrientation(route[k]));
            }
            return fastSimulateRoute(position, orientation, route, oris, sim_mode_) * 1.06;
        }
        double total = 0.0;
        for (std::vector<CheckpointTarget>::const_iterator item = route.begin();
             item != route.end(); ++item) {
            total += legTime(position, orientation, item->pose.pose.position,
                             checkpointRouteOrientation(*item), wrench_runtime_);
            position = item->pose.pose.position;
            orientation = checkpointRouteOrientation(*item);
        }
        return total;
    }

    double moveTimeoutForPose(const geometry_msgs::Point& target_position,
                              const geometry_msgs::Quaternion& target_orientation,
                              bool is_goal = false) {
        const double reserve = is_goal ? 3.0 : (kFinishReserve + kCheckpointEventReserve);
        const double max_affordable = remainingMissionTime() - reserve;
        if (max_affordable <= 2.0) return 0.0;
        geometry_msgs::Point position;
        geometry_msgs::Quaternion orientation;
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            if (!have_navigation_) return std::min(kMoveTimeout, max_affordable);
            position = current_position_;
            orientation = current_orientation_;
        }
        const double leg_est = legTime(position, orientation, target_position, target_orientation,
                                       wrench_runtime_);
        const double allocation = std::max(kMinMoveTimeout, leg_est * kMoveTimeoutScale);
        return std::min(kMoveTimeout, std::min(max_affordable, allocation));
    }

    CheckpointScoreEstimate estimateCheckpointScore(const CheckpointTarget& checkpoint) {
        CheckpointScoreEstimate result;
        result.valid = false;
        result.level = 0;
        result.best_level = 0;
        result.near_margins = false;
        result.position_locked = false;
        geometry_msgs::Point position;
        geometry_msgs::Quaternion orientation;
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            if (!have_navigation_) return result;
            position = current_position_;
            orientation = current_orientation_;
        }

        std::vector<ScoreCriterion> criteria;
        const geometry_msgs::Point& target = checkpoint.pose.pose.position;
        const double dx = position.x - target.x;
        const double dy = position.y - target.y;
        const double dz = position.z - target.z;
        ScoreCriterion distance;
        distance.name = "position";
        distance.error = std::sqrt(dx*dx + dy*dy + dz*dz);
        distance.bands = checkpoint.distance_bands;
        distance.level = bandLevel(distance.error, distance.bands);
        criteria.push_back(distance);

        if (checkpoint.has_marker && sim_mode_ != "beginners") {
            const std::vector<double> view = unitVector(std::vector<double>{
                checkpoint.marker_position.x - position.x,
                checkpoint.marker_position.y - position.y,
                checkpoint.marker_position.z - position.z});
            if (!checkpoint.centering_bands.empty()) {
                ScoreCriterion centering;
                centering.name = "centering";
                centering.error = vectorAngleDeg(rotateForward(orientation), view);
                centering.bands = checkpoint.centering_bands;
                centering.level = bandLevel(centering.error, centering.bands);
                criteria.push_back(centering);
            }
            if (!checkpoint.roll_bands.empty()) {
                ScoreCriterion roll;
                roll.name = "roll";
                roll.error = wrappedAngleDifference(
                    twistAngleDeg(orientation, view) -
                    twistAngleDeg(checkpoint.pose.pose.orientation, view));
                roll.bands = checkpoint.roll_bands;
                roll.level = bandLevel(roll.error, roll.bands);
                criteria.push_back(roll);
            }
        }

        result.valid = !criteria.empty();
        result.level = std::numeric_limits<int>::max();
        result.best_level = std::numeric_limits<int>::max();
        result.near_margins = true;
        result.safely_inside_top = true;
        std::ostringstream details;
        for (std::size_t i = 0; i < criteria.size(); ++i) {
            const ScoreCriterion& criterion = criteria[i];
            result.level = criterion.level == 0 ? 0 :
                           (result.level == 0 ? 0 : std::min(result.level, criterion.level));
            int criterion_max = 0;
            for (std::size_t b = 0; b < criterion.bands.size(); ++b) {
                criterion_max = std::max(criterion_max, criterion.bands[b].second);
            }
            result.best_level = std::min(result.best_level, criterion_max);
            if (criterion.error > criterion.bands.back().first * kScoreRetryMarginFactor) {
                result.near_margins = false;
            }
            if (!criterion.bands.empty() &&
                criterion.error > criterion.bands.front().first * kTopBandSafeMarginRatio) {
                result.safely_inside_top = false;
            }
            if (i) details << ", ";
            details << criterion.name << "=" << criterion.error << ":" << criterion.level;
        }
        if (!result.valid) {
            result.level = 0;
            result.best_level = 0;
            result.near_margins = false;
            result.safely_inside_top = false;
        } else {
            if (result.level < result.best_level) {
                result.safely_inside_top = false;
            }
            if (!distance.bands.empty() &&
                distance.level >= result.best_level &&
                distance.error <= distance.bands.front().first * kPositionLockMarginRatio) {
                result.position_locked = true;
            }
        }
        result.details = details.str();
        return result;
    }

    void buildScoreCorrectionTarget(const CheckpointTarget& checkpoint,
                                    const CheckpointScoreEstimate& estimate,
                                    geometry_msgs::Point& target_position,
                                    geometry_msgs::Quaternion& target_orientation) {
        geometry_msgs::Point current_pos;
        bool have_nav = false;
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            current_pos = current_position_;
            have_nav = have_navigation_;
        }
        target_position = checkpoint.pose.pose.position;
        if (have_nav && checkpoint.has_marker && sim_mode_ != "beginners" &&
            estimate.position_locked) {
            target_position = current_pos;
        }
        if (sim_mode_ != "beginners") {
            target_orientation = markerAimedQuaternion(
                target_position, checkpoint.marker_position, checkpoint.has_marker,
                checkpoint.pose.pose.orientation);
        } else {
            target_orientation = checkpoint.pose.pose.orientation;
        }
    }

    bool scoreRetryAffordable(const CheckpointTarget& checkpoint,
                              const std::vector<CheckpointTarget>& remaining_route,
                              const CheckpointScoreEstimate& estimate,
                              geometry_msgs::Point& corr_pos,
                              geometry_msgs::Quaternion& corr_ori,
                              bool is_goal = false) {
        if (!estimate.valid || estimate.safely_inside_top || !estimate.near_margins) {
            return false;
        }
        geometry_msgs::Point position;
        geometry_msgs::Quaternion orientation;
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            if (!have_navigation_) return false;
            position = current_position_;
            orientation = current_orientation_;
        }
        buildScoreCorrectionTarget(checkpoint, estimate, corr_pos, corr_ori);
        const double retry_time = std::max(kMinMoveTimeout,
            legTime(position, orientation, corr_pos, corr_ori, wrench_runtime_));
        const double reserve_base = is_goal ? 3.0 : kFinishReserve;
        const double reserve = reserve_base + kScoreRetrySlack +
            (remaining_route.size() + 1) * kCheckpointEventReserve +
            estimateRouteTime(remaining_route) * 1.15 + retry_time * kMoveTimeoutScale;
        return remainingMissionTime() > reserve;
    }

    // Wait for a usable pose and connect to action servers before the clock starts.
    bool waitForNavigation() {
        const ros::WallTime deadline = ros::WallTime::now() + ros::WallDuration(kNavigationStartupTimeout);
        while (ros::ok() && !stop_requested_ && ros::WallTime::now() < deadline) {
            bool ready = false;
            {
                std::lock_guard<std::mutex> lock(state_mutex_);
                ready = have_navigation_ &&
                        (navigation_status_ == ib2_msgs::NavigationStatus::NAV_FUSION ||
                         navigation_status_ == ib2_msgs::NavigationStatus::NAV_SLAM);
            }
            if (ready) {
                ROS_INFO("Navigation is ready; connecting to action servers");
                if (!command_client_.waitForServer(ros::Duration(5.0)) ||
                    !checkpoint_client_.waitForServer(ros::Duration(5.0))) {
                    ROS_ERROR("Required action server unavailable before mission start");
                    return false;
                }
                ROS_INFO("Starting mission");
                return true;
            }
            ros::WallDuration(0.1).sleep();
        }
        ROS_ERROR("Navigation did not become ready before mission start");
        return false;
    }

    static Stage1PlanResult planStage1Selection(
            const geometry_msgs::Point& start_pos,
            const geometry_msgs::Quaternion& start_ori,
            const std::vector<CheckpointTarget>& remaining,
            const std::vector<geometry_msgs::Quaternion>& rem_oris,
            const CheckpointTarget* goal,
            const geometry_msgs::Quaternion& goal_ori,
            bool use_wrench,
            double* best_cost_out = nullptr) {
        const std::size_t count = remaining.size();
        std::vector<double> start_costs(count);
        std::vector<double> end_costs(count, 0.0);
        std::vector<std::vector<double> > leg(count, std::vector<double>(count, 0.0));
        std::vector<geometry_msgs::Point> rem_pos(count);
        for (std::size_t a = 0; a < count; ++a) {
            rem_pos[a] = remaining[a].pose.pose.position;
            start_costs[a] = legTime(start_pos, start_ori, rem_pos[a], rem_oris[a], use_wrench);
            if (goal) {
                end_costs[a] = legTime(rem_pos[a], rem_oris[a],
                                       goal->pose.pose.position, goal_ori, use_wrench);
            }
            for (std::size_t b = 0; b < count; ++b) {
                if (a != b) {
                    leg[a][b] = legTime(rem_pos[a], rem_oris[a],
                                        remaining[b].pose.pose.position, rem_oris[b], use_wrench);
                }
            }
        }
        std::vector<std::vector<double> > fallback_dists;
        const std::vector<std::vector<double> >* fallback_ptr = nullptr;
        if (count > kExactRouteLimit) {
            fallback_dists.assign(count, std::vector<double>(count, 0.0));
            for (std::size_t a = 0; a < count; ++a) {
                for (std::size_t b = 0; b < count; ++b) {
                    if (a != b) fallback_dists[a][b] = pointDistance(rem_pos[a], rem_pos[b]);
                }
            }
            fallback_ptr = &fallback_dists;
        }
        Stage1PlanResult res;
        res.base_order = solveTspOrder(count, start_costs, leg, end_costs, best_cost_out, fallback_ptr);
        const geometry_msgs::Point* goal_pos = goal ? &goal->pose.pose.position : nullptr;
        computeRouteSvdBasis(start_pos, rem_pos, goal_pos, res.sig, res.basis);
        res.route_mode = classifyRouteMode(res.sig, count);
        return res;
    }

    template <typename ImproveCb>
    static bool refineRouteRollouts(
            const geometry_msgs::Point& position,
            const geometry_msgs::Quaternion& orientation,
            const std::vector<CheckpointTarget>& remaining,
            const std::vector<geometry_msgs::Quaternion>& route_orientation,
            const CheckpointTarget* goal_ptr,
            const geometry_msgs::Quaternion& goal_orientation,
            const Stage1PlanResult& s1,
            const std::string& sim_mode,
            std::vector<std::size_t>* best_order_io,
            double* curr_sim_out,
            double* best_sim_out,
            bool* best_is_base_out,
            const std::atomic<bool>* cancel_flag,
            bool yield_thread,
            ImproveCb on_improve) {
        const std::size_t count = remaining.size();
        std::vector<geometry_msgs::Point> rem_pos(count);
        for (std::size_t k = 0; k < count; ++k) {
            rem_pos[k] = remaining[k].pose.pose.position;
        }
        const geometry_msgs::Point* goal_pos = goal_ptr ? &goal_ptr->pose.pose.position : nullptr;
        const geometry_msgs::Quaternion* goal_ori_ptr = goal_ptr ? &goal_orientation : nullptr;
        const PhysLegTables phys_tables = computePhysLegTables(
            position, orientation, rem_pos, route_orientation, goal_pos, goal_ori_ptr);
        const std::vector<std::vector<std::size_t> > cands = generateRouteCandidates(
            position, orientation, remaining, route_orientation,
            goal_ptr, goal_orientation, s1.base_order, kRouteRolloutCandidates,
            &phys_tables, s1.sig, s1.basis, &s1.route_mode);

        const auto should_stop = [&]() -> bool {
            if (cancel_flag && cancel_flag->load()) return true;
            if (yield_thread) std::this_thread::yield();
            return cancel_flag && cancel_flag->load();
        };

        std::vector<std::size_t> best_order = cands[0];
        if (should_stop()) {
            *best_order_io = best_order;
            *curr_sim_out = 0.0;
            *best_sim_out = 0.0;
            *best_is_base_out = true;
            return true;
        }

        const auto makeRoutePair = [&](const std::vector<std::size_t>& ord,
                                       std::vector<CheckpointTarget>* items_out,
                                       std::vector<geometry_msgs::Quaternion>* oris_out) {
            items_out->clear();
            oris_out->clear();
            items_out->reserve(ord.size() + (goal_ptr ? 1 : 0));
            oris_out->reserve(ord.size() + (goal_ptr ? 1 : 0));
            for (std::size_t k = 0; k < ord.size(); ++k) {
                items_out->push_back(remaining[ord[k]]);
                oris_out->push_back(route_orientation[ord[k]]);
            }
            if (goal_ptr) {
                items_out->push_back(*goal_ptr);
                oris_out->push_back(goal_orientation);
            }
        };

        std::vector<CheckpointTarget> cand_items;
        std::vector<geometry_msgs::Quaternion> cand_oris;
        makeRoutePair(cands[0], &cand_items, &cand_oris);
        const double curr_sim = fastSimulateRoute(
            position, orientation, cand_items, cand_oris, sim_mode);
        double best_sim = curr_sim;
        bool best_is_base = true;
        on_improve(best_order, curr_sim, best_sim);

        double cutoff = (curr_sim >= 900.0) ? curr_sim : (curr_sim - kRouteRolloutSwitchMargin);
        for (std::size_t c = 1; c < cands.size(); ++c) {
            if (should_stop()) {
                *best_order_io = best_order;
                *curr_sim_out = curr_sim;
                *best_sim_out = best_sim;
                *best_is_base_out = best_is_base;
                return true;
            }
            makeRoutePair(cands[c], &cand_items, &cand_oris);
            const double cand_sim = fastSimulateRoute(
                position, orientation, cand_items, cand_oris, sim_mode, cutoff);
            if (cand_sim < cutoff) {
                best_order = cands[c];
                best_sim = cand_sim;
                best_is_base = false;
                cutoff = cand_sim;
                on_improve(best_order, curr_sim, best_sim);
            }
        }

        if (should_stop()) {
            *best_order_io = best_order;
            *curr_sim_out = curr_sim;
            *best_sim_out = best_sim;
            *best_is_base_out = best_is_base;
            return true;
        }
        std::vector<std::size_t> pool_nn(count);
        for (std::size_t k = 0; k < count; ++k) pool_nn[k] = k;
        geometry_msgs::Point pos_nn = position;
        std::vector<std::size_t> nn_order;
        nn_order.reserve(count);
        while (!pool_nn.empty()) {
            std::size_t best_j = 0;
            double best_d = pointDistance(pos_nn, remaining[pool_nn[0]].pose.pose.position);
            for (std::size_t j = 1; j < pool_nn.size(); ++j) {
                const double d = pointDistance(pos_nn, remaining[pool_nn[j]].pose.pose.position);
                if (d < best_d) {
                    best_d = d;
                    best_j = j;
                }
            }
            const std::size_t nxt_i = pool_nn[best_j];
            nn_order.push_back(nxt_i);
            pos_nn = remaining[nxt_i].pose.pose.position;
            pool_nn.erase(pool_nn.begin() + static_cast<std::ptrdiff_t>(best_j));
        }
        makeRoutePair(nn_order, &cand_items, &cand_oris);
        const double nn_sim = fastSimulateRoute(
            position, orientation, cand_items, cand_oris, sim_mode, best_sim);
        if (nn_sim < best_sim - 1e-6) {
            best_order = nn_order;
            best_sim = nn_sim;
            best_is_base = false;
            on_improve(best_order, curr_sim, best_sim);
        }

        std::set<std::vector<std::size_t> > seen_pol;
        seen_pol.insert(best_order);
        for (int pass = 0; pass < kRoutePolishPasses; ++pass) {
            std::vector<std::pair<double, std::vector<std::size_t> > > neigh;
            for (int k_len = 1; k_len <= 2; ++k_len) {
                const std::size_t kl = static_cast<std::size_t>(k_len);
                if (count < kl) continue;
                for (std::size_t i = 0; i + kl <= count; ++i) {
                    std::vector<std::size_t> rest;
                    rest.reserve(count - kl);
                    for (std::size_t t = 0; t < i; ++t) rest.push_back(best_order[t]);
                    for (std::size_t t = i + kl; t < count; ++t) rest.push_back(best_order[t]);
                    for (std::size_t j = 0; j <= rest.size(); ++j) {
                        std::vector<std::size_t> cand;
                        cand.reserve(count);
                        for (std::size_t t = 0; t < j; ++t) cand.push_back(rest[t]);
                        for (std::size_t t = 0; t < kl; ++t) cand.push_back(best_order[i + t]);
                        for (std::size_t t = j; t < rest.size(); ++t) cand.push_back(rest[t]);
                        if (seen_pol.insert(cand).second) {
                            neigh.push_back(std::make_pair(
                                scoreRouteSequence(cand, position, rem_pos, goal_pos, phys_tables),
                                cand));
                        }
                    }
                }
            }
            for (std::size_t i = 0; i + 1 < count; ++i) {
                for (std::size_t j = i + 2; j <= count; ++j) {
                    std::vector<std::size_t> cand = best_order;
                    std::reverse(cand.begin() + static_cast<std::ptrdiff_t>(i),
                                 cand.begin() + static_cast<std::ptrdiff_t>(j));
                    if (seen_pol.insert(cand).second) {
                        neigh.push_back(std::make_pair(
                            scoreRouteSequence(cand, position, rem_pos, goal_pos, phys_tables),
                            cand));
                    }
                }
            }
            std::sort(neigh.begin(), neigh.end());
            bool improved = false;
            const std::size_t k_lim = std::min(kRoutePolishTopK, neigh.size());
            for (std::size_t k = 0; k < k_lim; ++k) {
                if (should_stop()) {
                    *best_order_io = best_order;
                    *curr_sim_out = curr_sim;
                    *best_sim_out = best_sim;
                    *best_is_base_out = best_is_base;
                    return true;
                }
                makeRoutePair(neigh[k].second, &cand_items, &cand_oris);
                const double cand_sim = fastSimulateRoute(
                    position, orientation, cand_items, cand_oris, sim_mode, best_sim);
                if (cand_sim < best_sim - 1e-4) {
                    best_order = neigh[k].second;
                    best_sim = cand_sim;
                    best_is_base = false;
                    improved = true;
                    on_improve(best_order, curr_sim, best_sim);
                }
            }
            if (!improved) break;
        }
        *best_order_io = best_order;
        *curr_sim_out = curr_sim;
        *best_sim_out = best_sim;
        *best_is_base_out = best_is_base;
        return false;
    }

    static std::vector<CheckpointTarget> splitCheckpointsForGoal(
            const std::vector<CheckpointTarget>& checkpoints,
            int goalpoint_id,
            const CheckpointTarget** goal_out,
            std::vector<CheckpointTarget>* remaining_out) {
        const std::vector<CheckpointTarget>::const_iterator goal_it = std::find_if(
            checkpoints.begin(), checkpoints.end(), [goalpoint_id](const CheckpointTarget& item) {
                return goalpoint_id >= 0 && item.id == goalpoint_id;
            });
        const CheckpointTarget* goal_ptr = (goal_it != checkpoints.end()) ? &(*goal_it) : nullptr;
        remaining_out->clear();
        remaining_out->reserve(checkpoints.size());
        for (std::vector<CheckpointTarget>::const_iterator item = checkpoints.begin();
             item != checkpoints.end(); ++item) {
            if (!goal_ptr || item->id != goalpoint_id) remaining_out->push_back(*item);
        }
        if (goal_out) *goal_out = goal_ptr;
        return *remaining_out;
    }

    std::vector<CheckpointTarget> planInitialRoute(
            const std::vector<CheckpointTarget>& checkpoints, int goalpoint_id,
            bool log_route = true) {
        const std::chrono::steady_clock::time_point t_start = std::chrono::steady_clock::now();
        geometry_msgs::Point position;
        geometry_msgs::Quaternion orientation;
        bool have_navigation = false;
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            position = current_position_;
            orientation = current_orientation_;
            have_navigation = have_navigation_;
        }
        const CheckpointTarget* goal_ptr = nullptr;
        std::vector<CheckpointTarget> remaining;
        splitCheckpointsForGoal(checkpoints, goalpoint_id, &goal_ptr, &remaining);
        if (!goal_ptr && goalpoint_id >= 0) {
            ROS_WARN("Goal checkpoint %d is missing from the checkpoint list", goalpoint_id);
        }
        std::vector<CheckpointTarget> route;
        route.reserve(checkpoints.size());
        RouteMode route_mode = kRouteLinear;
        if (remaining.empty()) {
            // Only Goal remains.
        } else if (!have_navigation) {
            ROS_WARN("Navigation pose not ready; visiting checkpoints by ID");
            route = remaining;
        } else {
            const std::size_t count = remaining.size();
            std::vector<geometry_msgs::Quaternion> route_orientation(count);
            for (std::size_t a = 0; a < count; ++a) {
                route_orientation[a] = checkpointRouteOrientation(remaining[a]);
            }
            const geometry_msgs::Quaternion goal_orientation =
                goal_ptr ? checkpointRouteOrientation(*goal_ptr) : geometry_msgs::Quaternion();
            const Stage1PlanResult s1 = planStage1Selection(
                position, orientation, remaining, route_orientation,
                goal_ptr, goal_orientation, wrench_runtime_);
            route_mode = s1.route_mode;
            std::vector<std::size_t> planned_order = s1.base_order;
            if (wrench_runtime_ && count >= 4) {
                const std::chrono::steady_clock::time_point t_screen =
                    std::chrono::steady_clock::now();
                planned_order = screenSeedRoute(
                    position, orientation, remaining, route_orientation,
                    goal_ptr, goal_orientation, sim_mode_, s1.base_order);
                const double seed_ms = std::chrono::duration<double, std::milli>(
                    std::chrono::steady_clock::now() - t_screen).count();
                ROS_INFO("Seed screening: %.1f ms", seed_ms);
            }
            for (std::size_t k = 0; k < planned_order.size(); ++k) {
                route.push_back(remaining[planned_order[k]]);
            }
        }
        if (goal_ptr) route.push_back(*goal_ptr);
        route = orderFixedCheckpointRoute(route, goalpoint_id);
        if (log_route) {
            const double elapsed_ms = std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - t_start).count();
            std::ostringstream route_ids;
            for (std::size_t index = 0; index < route.size(); ++index) {
                if (index) route_ids << ", ";
                route_ids << route[index].id;
            }
            ROS_INFO("Stage-1 route [mode=%s, %.1f ms] (%lu checkpoints): %s",
                     routeModeName(route_mode), elapsed_ms,
                     static_cast<unsigned long>(route.size()), route_ids.str().c_str());
        }
        return route;
    }

    std::vector<CheckpointTarget> planShortRoute(
            const std::vector<CheckpointTarget>& checkpoints, int goalpoint_id,
            bool log_route = true) {
        geometry_msgs::Point position;
        geometry_msgs::Quaternion orientation;
        bool have_navigation = false;
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            position = current_position_;
            orientation = current_orientation_;
            have_navigation = have_navigation_;
        }
        const CheckpointTarget* goal_ptr = nullptr;
        std::vector<CheckpointTarget> remaining;
        splitCheckpointsForGoal(checkpoints, goalpoint_id, &goal_ptr, &remaining);
        if (!goal_ptr && goalpoint_id >= 0) {
            ROS_WARN("Goal checkpoint %d is missing from the checkpoint list", goalpoint_id);
        }
        std::vector<CheckpointTarget> route;
        route.reserve(checkpoints.size());
        RouteMode route_mode = kRouteLinear;

        if (remaining.empty()) {
            // No checkpoints remain.
        } else if (!have_navigation) {
            ROS_WARN("Navigation pose not ready; visiting checkpoints by ID");
            route = remaining;  // already sorted by ID
        } else {
            const std::size_t count = remaining.size();
            std::vector<geometry_msgs::Quaternion> route_orientation(count);
            for (std::size_t a = 0; a < count; ++a) {
                route_orientation[a] = checkpointRouteOrientation(remaining[a]);
            }
            const geometry_msgs::Quaternion goal_orientation =
                goal_ptr ? checkpointRouteOrientation(*goal_ptr) : geometry_msgs::Quaternion();
            double best_cost = 0.0;
            const Stage1PlanResult s1 = planStage1Selection(
                position, orientation, remaining, route_orientation,
                goal_ptr, goal_orientation, wrench_runtime_, &best_cost);
            route_mode = s1.route_mode;
            if (log_route && count <= kExactRouteLimit) {
                ROS_INFO("Estimated cycle route time: %.1f s", best_cost);
            }

            std::vector<std::size_t> best_order = s1.base_order;
            if (wrench_runtime_ && count >= 4) {
                double curr_sim = 0.0;
                double best_sim = 0.0;
                bool best_is_base = true;
                refineRouteRollouts(
                    position, orientation, remaining, route_orientation,
                    goal_ptr, goal_orientation, s1, sim_mode_,
                    &best_order, &curr_sim, &best_sim, &best_is_base,
                    nullptr, false,
                    [](const std::vector<std::size_t>&, double, double) {});
                if (!best_is_base && log_route) {
                    ROS_INFO("Closed-loop reranker [%s] improved route: %.2f s -> %.2f s",
                             routeModeName(route_mode), curr_sim, best_sim);
                }
            }

            for (std::size_t k = 0; k < best_order.size(); ++k) {
                route.push_back(remaining[best_order[k]]);
            }
        }
        if (goal_ptr) route.push_back(*goal_ptr);
        route = orderFixedCheckpointRoute(route, goalpoint_id);
        if (log_route) {
            std::ostringstream route_ids;
            for (std::size_t index = 0; index < route.size(); ++index) {
                if (index) route_ids << ", ";
                route_ids << route[index].id;
            }
            ROS_INFO("Cycle route [%s] (%lu checkpoints): %s",
                     routeModeName(route_mode),
                     static_cast<unsigned long>(route.size()), route_ids.str().c_str());
        }
        return route;
    }

    double remainingMissionTime() const {
        if (mission_started_at_sec_ < 0.0) return kMissionLimit;
        return std::max(0.0, kMissionLimit - (nowSec() - mission_started_at_sec_));
    }

    bool notifyMissionStart() {
        const double timeout = std::min(10.0, remainingMissionTime() - kFinishReserve);
        if (timeout <= 0.0 || !mission_start_.waitForExistence(ros::Duration(timeout))) {
            ROS_ERROR("Timed out waiting for /event/mission_start");
            return false;
        }
        krpc_ib2_msgs::MissionStart service;
        if (!mission_start_.call(service)) {
            ROS_ERROR("Could not call /event/mission_start");
            return false;
        }
        ROS_INFO("mission_start: success=%s message=%s",
                 service.response.success ? "true" : "false", service.response.message.c_str());
        return service.response.success;
    }

    bool notifyMissionFinished() {
        const double timeout = std::min(5.0, remainingMissionTime());
        if (timeout <= 0.0 || !mission_finished_.waitForExistence(ros::Duration(timeout))) {
            ROS_ERROR("Timed out waiting for /event/mission_finished");
            return false;
        }
        krpc_ib2_msgs::MissionFinished service;
        if (!mission_finished_.call(service)) {
            ROS_ERROR("Could not call /event/mission_finished");
            return false;
        }
        ROS_INFO("mission_finished: success=%s message=%s",
                 service.response.success ? "true" : "false", service.response.message.c_str());
        return service.response.success;
    }

    bool getCheckpointTargets(std::vector<CheckpointTarget>& targets,
                              bool fast_start = false) {
        const double timeout = std::min(10.0, remainingMissionTime() - kFinishReserve);
        if (timeout <= 0.0 || !checkpoints_.waitForExistence(ros::Duration(timeout))) {
            ROS_ERROR("Timed out waiting for /mission/get_checkpoints");
            return false;
        }
        krpc_ib2_msgs::CheckPoints service;
        if (!checkpoints_.call(service) || !service.response.success) {
            ROS_ERROR("Could not get checkpoints: %s", service.response.message.c_str());
            return false;
        }

        int goalpoint_id = -1;
        try {
            std::istringstream json(service.response.message);
            boost::property_tree::ptree root;
            boost::property_tree::read_json(json, root);
            const boost::property_tree::ptree& const_root = root;
            goalpoint_id = const_root.get<int>("goalpoint_id", -1);
            if (goalpoint_id < 0) {
                if (const boost::optional<const boost::property_tree::ptree&> goal =
                        const_root.get_child_optional("Goal")) {
                    goalpoint_id = goal->get<int>("checkpoint_id", -1);
                }
            }
            const boost::optional<const boost::property_tree::ptree&> lower_items =
                const_root.get_child_optional("checkpoints");
            const boost::property_tree::ptree& items =
                lower_items ? *lower_items : const_root.get_child("Checkpoints");
            for (boost::property_tree::ptree::const_iterator item = items.begin();
                 item != items.end(); ++item) {
                const boost::property_tree::ptree& checkpoint = item->second;
                CheckpointTarget target;
                target.has_marker = false;
                target.id = checkpoint.get<int>("checkpoint_id",
                             checkpoint.get<int>("checkpointid", checkpoint.get<int>("id", -1)));
                if (target.id < 0) throw std::runtime_error("checkpoint has no valid ID");

                const std::vector<double> position = readArray(checkpoint, "position", 3);
                target.pose.header.frame_id = "iss_body";
                target.pose.pose.position.x = position[0];
                target.pose.pose.position.y = position[1];
                target.pose.pose.position.z = position[2];

                // A missing target attitude means keep the default identity orientation.
                std::vector<double> quaternion(4, 0.0);
                quaternion[3] = 1.0;
                const boost::optional<const boost::property_tree::ptree&> attitude =
                    checkpoint.get_child_optional("attitude");
                if (attitude && attitude->get_child_optional("quaternion")) {
                    quaternion = readArray(*attitude, "quaternion", 4);
                } else if (checkpoint.get_child_optional("quaternion")) {
                    quaternion = readArray(checkpoint, "quaternion", 4);
                }
                const double norm = std::sqrt(quaternion[0] * quaternion[0] +
                                              quaternion[1] * quaternion[1] +
                                              quaternion[2] * quaternion[2] +
                                              quaternion[3] * quaternion[3]);
                if (norm < 1e-9) throw std::runtime_error("quaternion cannot be zero");
                for (std::size_t i = 0; i < 4; ++i) quaternion[i] /= norm;
                target.pose.pose.orientation.x = quaternion[0];
                target.pose.pose.orientation.y = quaternion[1];
                target.pose.pose.orientation.z = quaternion[2];
                target.pose.pose.orientation.w = quaternion[3];

                const boost::optional<const boost::property_tree::ptree&> marker_pose =
                    checkpoint.get_child_optional("marker_pose");
                if (marker_pose && marker_pose->get_child_optional("position")) {
                    const std::vector<double> marker = readArray(*marker_pose, "position", 3);
                    target.marker_position.x = marker[0];
                    target.marker_position.y = marker[1];
                    target.marker_position.z = marker[2];
                    target.has_marker = true;
                }
                target.distance_bands = readBands(checkpoint.get_child_optional("score_bands"), false);
                if (target.distance_bands.empty()) {
                    target.distance_bands.push_back(std::make_pair(0.2, 3));
                    target.distance_bands.push_back(std::make_pair(0.4, 2));
                    target.distance_bands.push_back(std::make_pair(0.6, 1));
                }
                if (attitude) {
                    target.centering_bands = readBands(
                        attitude->get_child_optional("centering_bands"), true);
                    target.roll_bands = readBands(
                        attitude->get_child_optional("roll_bands"), true);
                }
                targets.push_back(target);
            }
        } catch (const std::exception& error) {
            ROS_ERROR("Invalid checkpoint response: %s", error.what());
            targets.clear();
            return false;
        }

        if (targets.empty()) {
            ROS_ERROR("Checkpoint response contains no checkpoints");
            return false;
        }
        std::sort(targets.begin(), targets.end(),
                  [](const CheckpointTarget& left, const CheckpointTarget& right) {
                      return left.id < right.id;
                  });
        std::set<int> ids;
        for (std::vector<CheckpointTarget>::const_iterator item = targets.begin();
             item != targets.end(); ++item) {
            if (!ids.insert(item->id).second) {
                ROS_ERROR("Checkpoint response contains duplicate ID %d", item->id);
                targets.clear();
                return false;
            }
        }
        goalpoint_id_ = goalpoint_id;
        const std::vector<CheckpointTarget> parsed_targets = targets;
        targets = fast_start ? planInitialRoute(parsed_targets, goalpoint_id)
                             : planShortRoute(parsed_targets, goalpoint_id);
        std::set<int> planned_ids;
        for (std::vector<CheckpointTarget>::const_iterator item = targets.begin();
             item != targets.end(); ++item) {
            planned_ids.insert(item->id);
        }
        if (planned_ids != ids || targets.size() != ids.size()) {
            ROS_ERROR("Route planner returned an incomplete route; falling back to checkpoint ID order");
            targets = parsed_targets;
            std::sort(targets.begin(), targets.end(),
                      [](const CheckpointTarget& left, const CheckpointTarget& right) {
                          return left.id < right.id;
                      });
            if (goalpoint_id >= 0) {
                const std::vector<CheckpointTarget>::iterator goal = std::find_if(
                    targets.begin(), targets.end(), [goalpoint_id](const CheckpointTarget& item) {
                        return item.id == goalpoint_id;
                    });
                if (goal != targets.end()) {
                    const CheckpointTarget target = *goal;
                    targets.erase(goal);
                    targets.push_back(target);
                }
            }
        }
        targets = orderFixedCheckpointRoute(targets, goalpoint_id);
        ROS_INFO("Loaded %lu checkpoints", static_cast<unsigned long>(targets.size()));
        return true;
    }

    template <typename ClientType>
    bool ensureClientIdle(const char* name, ClientType& client, double cancel_timeout,
                          double reserve = kFinishReserve) {
        if (client.getState().isDone()) return true;
        ROS_WARN("%s still has an active/pending goal; waiting before issuing next", name);
        const double wait_limit = std::min(
            cancel_timeout, std::max(0.0, remainingMissionTime() - reserve));
        if (wait_limit > 0.0 && client.waitForResult(ros::Duration(wait_limit * 0.5))) {
            return true;
        }
        client.cancelGoal();
        if (wait_limit > 0.0 && client.waitForResult(ros::Duration(wait_limit))) {
            return true;
        }
        ROS_ERROR("%s cancellation is still pending; cannot send overlapping goal", name);
        return false;
    }

    void publishWrench(const std::array<double, 3>& force_body,
                       const std::array<double, 3>& torque_body) {
        geometry_msgs::WrenchStamped msg;
        msg.header.stamp = ros::Time::now();
        msg.header.frame_id = "body";
        msg.wrench.force.x = force_body[0];
        msg.wrench.force.y = force_body[1];
        msg.wrench.force.z = force_body[2];
        msg.wrench.torque.x = torque_body[0];
        msg.wrench.torque.y = torque_body[1];
        msg.wrench.torque.z = torque_body[2];
        wrench_pub_.publish(msg);
    }

    void publishZeroWrench() {
        publishWrench({{0.0, 0.0, 0.0}}, {{0.0, 0.0, 0.0}});
    }

    struct ZeroWrenchGuard {
        UserTemplate* owner;
        explicit ZeroWrenchGuard(UserTemplate* self) : owner(self) {}
        ~ZeroWrenchGuard() { owner->publishZeroWrench(); }
    };

    bool ensureWrenchStandby() {
        bool have_ctl = false;
        int ctl_status = -1;
        bool have_stamp = false;
        ros::Time nav_stamp;
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            have_ctl = have_ctl_status_;
            ctl_status = ctl_status_;
            have_stamp = have_nav_stamp_;
            nav_stamp = nav_stamp_;
        }
        if (have_ctl && ctl_status == ib2_msgs::CtlStatusType::STAND_BY) {
            return true;
        }
        const double server_timeout = std::min(2.0, std::max(0.0, remainingMissionTime() - kFinishReserve));
        if (server_timeout <= 0.0 || !command_client_.waitForServer(ros::Duration(server_timeout))) {
            return false;
        }
        if (!ensureClientIdle("/ctl/command", command_client_, kCancelTimeout)) {
            return false;
        }
        ib2_msgs::CtlCommandGoal goal;
        goal.target.header.stamp = have_stamp ? nav_stamp : ros::Time::now();
        goal.target.header.frame_id = "iss_body";
        goal.target.pose.orientation.w = 1.0;
        goal.type.type = ib2_msgs::CtlStatusType::STAND_BY;
        command_client_.sendGoal(goal);
        if (!command_client_.waitForResult(ros::Duration(2.5))) {
            command_client_.cancelGoal();
            command_client_.waitForResult(ros::Duration(2.0));
            std::lock_guard<std::mutex> lock(state_mutex_);
            return have_ctl_status_ && ctl_status_ == ib2_msgs::CtlStatusType::STAND_BY;
        }
        const double deadline = nowSec() + 2.5;
        const ros::WallTime wall_deadline = ros::WallTime::now() + ros::WallDuration(20.0);
        while (ros::ok() && !stop_requested_ && nowSec() < deadline &&
               ros::WallTime::now() < wall_deadline) {
            bool is_standby = false;
            {
                std::lock_guard<std::mutex> lock(state_mutex_);
                is_standby = (have_ctl_status_ && ctl_status_ == ib2_msgs::CtlStatusType::STAND_BY);
            }
            if (is_standby) {
                ros::WallDuration(0.04).sleep();
                return true;
            }
            ros::WallDuration(0.02).sleep();
        }
        std::lock_guard<std::mutex> lock(state_mutex_);
        return !have_ctl_status_ || ctl_status_ == ib2_msgs::CtlStatusType::STAND_BY;
    }

    WrenchMoveResult moveToPoseWrench(int checkpoint_id,
                                      const geometry_msgs::Point& target_position,
                                      const geometry_msgs::Quaternion& aimed_orientation,
                                      double timeout,
                                      const CheckpointTarget* score_checkpoint) {
        if (!ensureWrenchStandby()) {
            ROS_WARN("Could not confirm ctl_only STAND_BY; switching to /ctl/command mode");
            wrench_runtime_ = false;
            return kWrenchFallback;
        }
        const geometry_msgs::Quaternion q_goal_static = normalizedQuaternion(aimed_orientation);
        double pos_tol = kWrenchPosTol;
        double soft_pos_limit = std::max(pos_tol, kWrenchSoftPosTol);
        double proj_pos_limit = std::max(pos_tol * 1.16, 0.076);
        double soft_proj_limit = std::max(proj_pos_limit, kWrenchSoftProjTol);
        double att_tol_deg = kWrenchAttTolDeg;
        double soft_att_tol_deg = kWrenchSoftAngTolDeg;
        bool use_dynamic_marker = false;
        geometry_msgs::Point marker_pos;
        geometry_msgs::Quaternion ref_q = q_goal_static;
        double cent_limit = -1.0;
        double roll_limit = -1.0;
        double soft_cent_limit = -1.0;
        double soft_roll_limit = -1.0;
        double band_pos_limit = pos_tol;
        double band_att_tol_deg = att_tol_deg;
        double band_cent_limit = -1.0;
        double band_roll_limit = -1.0;
        if (score_checkpoint) {
            if (!score_checkpoint->distance_bands.empty()) {
                pos_tol = std::min(pos_tol, score_checkpoint->distance_bands.front().first * 0.68);
                soft_pos_limit = std::min(
                    soft_pos_limit, score_checkpoint->distance_bands.front().first * 0.72);
                proj_pos_limit = std::min(
                    proj_pos_limit, score_checkpoint->distance_bands.front().first * 0.76);
                soft_proj_limit = std::min(
                    soft_proj_limit, score_checkpoint->distance_bands.front().first * 0.80);
                band_pos_limit = std::max(
                    pos_tol, score_checkpoint->distance_bands.front().first * kWrenchBandPosFactor);
            }
            if (sim_mode_ != "beginners") {
                if (score_checkpoint->has_marker) {
                    use_dynamic_marker = true;
                    marker_pos = score_checkpoint->marker_position;
                }
                ref_q = normalizedQuaternion(score_checkpoint->pose.pose.orientation);
                if (!score_checkpoint->centering_bands.empty()) {
                    att_tol_deg = std::min(
                        kWrenchAttTolDeg, score_checkpoint->centering_bands.front().first * 0.68);
                    soft_att_tol_deg = std::min(
                        soft_att_tol_deg, score_checkpoint->centering_bands.front().first * 0.72);
                    cent_limit = score_checkpoint->centering_bands.front().first * 0.66;
                    soft_cent_limit = std::min(
                        kWrenchSoftCritTolDeg, score_checkpoint->centering_bands.front().first * 0.70);
                    band_cent_limit =
                        score_checkpoint->centering_bands.front().first * kWrenchBandAttFactor;
                    band_att_tol_deg = std::max(
                        band_att_tol_deg, std::min(kWrenchBandAttDegCap, band_cent_limit));
                }
                if (!score_checkpoint->roll_bands.empty()) {
                    const double base_att =
                        score_checkpoint->centering_bands.empty() ? kWrenchAttTolDeg : att_tol_deg;
                    att_tol_deg = std::min(
                        base_att, score_checkpoint->roll_bands.front().first * 0.68);
                    soft_att_tol_deg = std::min(
                        soft_att_tol_deg, score_checkpoint->roll_bands.front().first * 0.72);
                    roll_limit = score_checkpoint->roll_bands.front().first * 0.66;
                    soft_roll_limit = std::min(
                        kWrenchSoftCritTolDeg, score_checkpoint->roll_bands.front().first * 0.70);
                    band_roll_limit =
                        score_checkpoint->roll_bands.front().first * kWrenchBandAttFactor;
                    band_att_tol_deg = std::max(
                        band_att_tol_deg, std::min(kWrenchBandAttDegCap, band_roll_limit));
                }
            }
        }
        band_att_tol_deg = std::min(
            band_att_tol_deg, std::max(att_tol_deg, kWrenchBandAttDegCap));
        band_pos_limit = std::max(band_pos_limit, pos_tol);

        ROS_INFO("Moving robot to checkpoint %d via simultaneous linear /ctl/wrench (timeout=%.1f s)",
                 checkpoint_id, timeout);
        const double pi = std::acos(-1.0);
        const double start_sim = nowSec();
        const double deadline = start_sim + std::max(0.0, timeout);
        const ros::WallTime wall_deadline =
            ros::WallTime::now() + ros::WallDuration(std::max(120.0, timeout * 20.0));
        double stable_since = -1.0;
        double band_since = -1.0;
        std::array<double, 3> int_err{{0.0, 0.0, 0.0}};
        std::array<double, 3> v_ema{{0.0, 0.0, 0.0}};
        std::array<double, 3> prev_fb{{0.0, 0.0, 0.0}};
        std::array<double, 3> prev_tb{{0.0, 0.0, 0.0}};
        bool have_v_ema = false;
        double filt_avail = 0.0;
        bool have_filt_avail = false;
        double last_sim = start_sim;
        double peak_speed = 0.0;
        double max_overshoot = 0.0;
        std::array<double, 3> initial_dir{{0.0, 0.0, 0.0}};
        ZeroWrenchGuard guard(this);

        while (ros::ok() && nowSec() < deadline && ros::WallTime::now() < wall_deadline) {
            const double now = nowSec();
            const double step_dt =
                (now > last_sim) ? std::max(0.01, std::min(0.20, now - last_sim)) : kWrenchControlDt;
            last_sim = now;
            const double elapsed = now - start_sim;
            bool stop_now = false;
            bool have_ctl = false;
            int ctl_status = -1;
            bool have_nav = false;
            bool have_vel = false;
            double nav_age = 999.0;
            double wall_nav_age = 999.0;
            geometry_msgs::Point pos;
            geometry_msgs::Quaternion ori;
            geometry_msgs::Vector3 vel;
            geometry_msgs::Vector3 omega;
            {
                std::lock_guard<std::mutex> lock(state_mutex_);
                stop_now = stop_requested_.load();
                have_ctl = have_ctl_status_;
                ctl_status = ctl_status_;
                have_nav = have_navigation_;
                have_vel = have_velocity_;
                pos = current_position_;
                ori = current_orientation_;
                vel = linear_velocity_;
                omega = angular_velocity_;
                if (have_nav) {
                    nav_age = std::max(0.0, now - nav_sim_sec_);
                    wall_nav_age = (ros::WallTime::now() - nav_received_at_).toSec();
                }
            }

            if (stop_now) return kWrenchFailed;
            if (have_ctl && ctl_status != ib2_msgs::CtlStatusType::STAND_BY) {
                ROS_WARN("ctl_only left STAND_BY (status=%d); stopping /ctl/wrench", ctl_status);
                publishZeroWrench();
                return kWrenchFailed;
            }
            if (!have_nav || !have_vel || nav_age > 1.5 || wall_nav_age > 20.0) {
                publishZeroWrench();
                prev_fb = {{0.0, 0.0, 0.0}};
                prev_tb = {{0.0, 0.0, 0.0}};
                have_filt_avail = false;
                ros::WallDuration(kWrenchControlDt).sleep();
                continue;
            }

            const geometry_msgs::Quaternion q_m = normalizedQuaternion(ori);
            geometry_msgs::Quaternion q_m_conj;
            q_m_conj.x = -q_m.x;
            q_m_conj.y = -q_m.y;
            q_m_conj.z = -q_m.z;
            q_m_conj.w = q_m.w;

            const double dx = target_position.x - pos.x;
            const double dy = target_position.y - pos.y;
            const double dz = target_position.z - pos.z;
            const double dist = std::sqrt(dx * dx + dy * dy + dz * dz);
            if (!have_v_ema) {
                v_ema = {{vel.x, vel.y, vel.z}};
                have_v_ema = true;
            } else {
                v_ema[0] = (1.0 - kWrenchVelEmaAlpha) * v_ema[0] + kWrenchVelEmaAlpha * vel.x;
                v_ema[1] = (1.0 - kWrenchVelEmaAlpha) * v_ema[1] + kWrenchVelEmaAlpha * vel.y;
                v_ema[2] = (1.0 - kWrenchVelEmaAlpha) * v_ema[2] + kWrenchVelEmaAlpha * vel.z;
            }
            const double speed_ema = std::sqrt(
                v_ema[0] * v_ema[0] + v_ema[1] * v_ema[1] + v_ema[2] * v_ema[2]);
            peak_speed = std::max(peak_speed, speed_ema);
            if (elapsed <= step_dt && dist > 1e-6) {
                initial_dir = {{dx / dist, dy / dist, dz / dist}};
            }
            const double passed_target = (pos.x - target_position.x) * initial_dir[0] +
                (pos.y - target_position.y) * initial_dir[1] +
                (pos.z - target_position.z) * initial_dir[2];
            max_overshoot = std::max(max_overshoot, passed_target);

            bool in_score_band = true;
            bool in_soft_score_band = true;
            bool in_band_score = true;
            if (use_dynamic_marker && (cent_limit > 0.0 || roll_limit > 0.0 ||
                                       soft_cent_limit > 0.0 || soft_roll_limit > 0.0 ||
                                       band_cent_limit > 0.0 || band_roll_limit > 0.0)) {
                const std::vector<double> view_axis = unitVector(std::vector<double>{
                    marker_pos.x - pos.x,
                    marker_pos.y - pos.y,
                    marker_pos.z - pos.z
                });
                if (cent_limit > 0.0 || soft_cent_limit > 0.0 || band_cent_limit > 0.0) {
                    const double cent_err = vectorAngleDeg(rotateForward(q_m), view_axis);
                    if (cent_limit > 0.0 && cent_err > cent_limit) {
                        in_score_band = false;
                    }
                    if (soft_cent_limit > 0.0 && cent_err > soft_cent_limit) {
                        in_soft_score_band = false;
                    }
                    if (band_cent_limit > 0.0 && cent_err > band_cent_limit) {
                        in_band_score = false;
                    }
                }
                if (roll_limit > 0.0 || soft_roll_limit > 0.0 || band_roll_limit > 0.0) {
                    const double roll_err = wrappedAngleDifference(
                        twistAngleDeg(q_m, view_axis) - twistAngleDeg(ref_q, view_axis));
                    if (roll_limit > 0.0 && roll_err > roll_limit) {
                        in_score_band = false;
                    }
                    if (soft_roll_limit > 0.0 && roll_err > soft_roll_limit) {
                        in_soft_score_band = false;
                    }
                    if (band_roll_limit > 0.0 && roll_err > band_roll_limit) {
                        in_band_score = false;
                    }
                }
            }

            const geometry_msgs::Quaternion q_goal = q_goal_static;
            // Compute attitude torque FIRST so translation knows exact remaining fan headroom.
            const double dot_q = quaternionDot(q_goal, q_m);
            geometry_msgs::Quaternion q_target = q_goal;
            if (dot_q < 0.0) {
                q_target.x = -q_target.x;
                q_target.y = -q_target.y;
                q_target.z = -q_target.z;
                q_target.w = -q_target.w;
            }
            geometry_msgs::Quaternion q_target_conj;
            q_target_conj.x = -q_target.x;
            q_target_conj.y = -q_target.y;
            q_target_conj.z = -q_target.z;
            q_target_conj.w = q_target.w;
            geometry_msgs::Quaternion qe = multiplyQuaternions(q_target_conj, q_m);
            if (qe.w < 0.0) {
                qe.x = -qe.x;
                qe.y = -qe.y;
                qe.z = -qe.z;
                qe.w = -qe.w;
            }
            const double sin_half = std::sqrt(qe.x * qe.x + qe.y * qe.y + qe.z * qe.z);
            const double theta = 2.0 * std::atan2(sin_half, qe.w);
            const double ang_deg = theta * 180.0 / pi;
            const double speed_ang = std::sqrt(
                omega.x * omega.x + omega.y * omega.y + omega.z * omega.z);
            const std::array<double, 3> dir_world =
                (dist > 1e-6) ? std::array<double, 3>{{dx / dist, dy / dist, dz / dist}}
                              : std::array<double, 3>{{0.0, 0.0, 0.0}};
            const double v_along =
                v_ema[0] * dir_world[0] + v_ema[1] * dir_world[1] + v_ema[2] * dir_world[2];
            // Smooth C1 torque-limit blending: conservative far/braking, early boost on rotation-bound legs,
            // and high close-hover torque only once nearly stationary so braking headroom is preserved.
            const double s_far = smoothstep(0.40, 0.70, dist) * (1.0 - smoothstep(120.0, 150.0, ang_deg));
            const double safe_to_boost =
                (1.0 - smoothstep(0.016, 0.036, speed_ema)) *
                (1.0 - smoothstep(0.014, 0.032, std::max(0.0, v_along)));
            const double s_close = (1.0 - smoothstep(0.08, 0.22, dist)) * safe_to_boost;
            double base_tl = kWrenchFanTorqueLimit +
                (kWrenchFanCloseTorqueLimit - kWrenchFanTorqueLimit) * s_close;
            base_tl += (kWrenchFanFarTorqueLimit - base_tl) * s_far;
            const double t_tr_e = 2.0 * std::sqrt(std::max(0.02, dist) / 0.036);
            const double t_rot_e = theta / 0.38 + 0.6;
            const double urgency =
                smoothstep(0.75, 1.25, t_rot_e / std::max(0.4, t_tr_e)) *
                std::max(smoothstep(15.0, 50.0, ang_deg),
                         smoothstep(0.14, 0.28, speed_ang));
            const double not_braking =
                smoothstep(0.45, 0.75, dist) *
                (1.0 - smoothstep(0.12, 0.20, std::max(0.0, v_along)));
            const double boost_e = urgency * std::max(safe_to_boost, not_braking);
            base_tl += std::max(0.0, kWrenchFanRotBoostTorqueLimit - base_tl) * boost_e;
            const double s_brake =
                (1.0 - smoothstep(0.24, 0.42, dist)) *
                smoothstep(0.08, 0.15, dist) *
                smoothstep(0.03, 0.075, v_along) *
                (1.0 - std::max(smoothstep(6.0, 18.0, ang_deg),
                                smoothstep(0.12, 0.24, speed_ang)));
            const double torque_limit =
                base_tl + (kWrenchFanBrakeTorqueLimit - base_tl) * s_brake;
            const double t_slew_now = kWrenchTorqueSlew +
                (kWrenchCloseTorqueSlew - kWrenchTorqueSlew) * s_close;

            std::array<double, 3> wc{{0.0, 0.0, 0.0}};
            if (sin_half > 1e-7) {
                const std::array<double, 3> err_axis{{
                    -qe.x / sin_half, -qe.y / sin_half, -qe.z / sin_half
                }};
                const double omega_toward = -(
                    omega.x * err_axis[0] + omega.y * err_axis[1] + omega.z * err_axis[2]);
                const double theta_eff = std::max(
                    0.0, theta - kWrenchRotLagComp * std::max(0.0, omega_toward));
                const double alpha_avail =
                    (maxAxisTorque(err_axis) * (torque_limit / 0.026) * kWrenchRotAlphaFactor) / kBodyInertia;
                const double w_speed = std::min(
                    kAngularMaxSpeed,
                    std::min(std::sqrt(2.0 * alpha_avail * theta_eff), kAngularRateGain * theta_eff));
                wc[0] = w_speed * err_axis[0];
                wc[1] = w_speed * err_axis[1];
                wc[2] = w_speed * err_axis[2];
            }
            const double t_scale = kAngularTorqueGain * kBodyInertia;
            std::array<double, 3> t_body{{
                t_scale * (wc[0] - omega.x),
                t_scale * (wc[1] - omega.y),
                t_scale * (wc[2] - omega.z)
            }};
            std::array<double, 8> fj_t = fanForces({{0.0, 0.0, 0.0}}, t_body);
            double max_fj_t = *std::max_element(fj_t.begin(), fj_t.end());
            if (max_fj_t > torque_limit) {
                const double ratio_t = torque_limit / max_fj_t;
                for (int i = 0; i < 3; ++i) t_body[i] *= ratio_t;
            }
            t_body = slewLimitVec3(t_body, prev_tb, t_slew_now * step_dt);
            fj_t = fanForces({{0.0, 0.0, 0.0}}, t_body);
            max_fj_t = *std::max_element(fj_t.begin(), fj_t.end());
            if (max_fj_t > torque_limit && max_fj_t > 1e-12) {
                const double ratio_t = torque_limit / max_fj_t;
                for (int i = 0; i < 3; ++i) t_body[i] *= ratio_t;
            }

            // Latency-compensated braking using worst of current and target orientations.
            double v_speed = 0.0;
            double far_boost = 0.0;
            double v_cap_now = kWrenchLinearNearMaxSpeed;
            std::array<double, 3> v_ref{{0.0, 0.0, 0.0}};
            if (dist > 1e-6) {
                const std::array<double, 3> brake_dir_world{{-dir_world[0], -dir_world[1], -dir_world[2]}};
                const std::array<double, 3> brake_dir_body = rotateVector(brake_dir_world, q_m_conj);
                const std::array<double, 3> brake_dir_target = rotateVector(brake_dir_world, q_target_conj);
                const double s_dist = smoothstep(kWrenchRotNearDist, kWrenchRotFarDist, dist);
                const double nom_scale = 1.0 - (1.0 - kWrenchRotFarScale) * s_dist;
                const double rot_need = std::max(
                    smoothstep(5.0, 16.0, ang_deg),
                    smoothstep(0.04, 0.10, speed_ang));
                const double near_rot = (1.0 - smoothstep(0.30, 0.55, dist)) * rot_need;
                const double rot_headroom_scale = nom_scale + (1.0 - nom_scale) * near_rot;
                const double raw_avail = std::min(
                    availableAxisForce(brake_dir_body, t_body, rot_headroom_scale),
                    availableAxisForce(brake_dir_target, t_body, rot_headroom_scale));
                // Filter upward headroom slowly so zero-crossings of t_body do not pulse v_speed mid-brake.
                if (!have_filt_avail || raw_avail < filt_avail) {
                    filt_avail = raw_avail;
                    have_filt_avail = true;
                } else {
                    filt_avail = (1.0 - kWrenchAvailUpAlpha) * filt_avail +
                                 kWrenchAvailUpAlpha * raw_avail;
                }
                // Rotation-aware braking: push higher braking when aligned, boost far speed/headroom cleanly.
                const double s_turning = std::max(
                    smoothstep(8.0, 25.0, ang_deg),
                    smoothstep(0.08, 0.25, speed_ang));
                far_boost = smoothstep(kWrenchFarBoostNearDist, kWrenchFarBoostFarDist, dist);
                const double eff_safety = std::min(
                    0.985,
                    kWrenchBrakeSafety +
                    (kWrenchRotBrakeSafety - kWrenchBrakeSafety) * s_turning +
                    kWrenchFarBrakeSafetyBoost * far_boost);
                const double eff_delay = (kWrenchNavDelayComp +
                    (kWrenchRotNavDelayComp - kWrenchNavDelayComp) * s_turning) *
                    (1.0 - kWrenchFarDelayRelax * far_boost);
                const double a_brake = (filt_avail * eff_safety) / kBodyMass;
                const double d_eff = std::max(0.0, dist - eff_delay * std::max(0.0, v_along));
                v_cap_now = kWrenchLinearNearMaxSpeed +
                            (kLinearMaxSpeed - kWrenchLinearNearMaxSpeed) * far_boost;
                v_speed = std::min(
                    v_cap_now,
                    std::min(std::sqrt(2.0 * a_brake * d_eff), kLinearVelocityGain * d_eff));
                if (elapsed < kWrenchStartRampTime) {
                    const double ramp_s = smoothstep(0.0, kWrenchStartRampTime, elapsed);
                    const double v_along_init = std::max(0.0, v_along);
                    v_speed = v_along_init + (v_speed - v_along_init) * ramp_s;
                }
                v_ref[0] = v_speed * dir_world[0];
                v_ref[1] = v_speed * dir_world[1];
                v_ref[2] = v_speed * dir_world[2];
            }
            if (dist < kWrenchHoverIntDist && speed_ema < kWrenchHoverIntVel) {
                const double max_i = kWrenchHoverIntLimit / std::max(1e-6, kWrenchHoverKi);
                int_err[0] = std::max(-max_i, std::min(max_i, int_err[0] + dx * step_dt));
                int_err[1] = std::max(-max_i, std::min(max_i, int_err[1] + dy * step_dt));
                int_err[2] = std::max(-max_i, std::min(max_i, int_err[2] + dz * step_dt));
            } else {
                int_err[0] *= 0.85;
                int_err[1] *= 0.85;
                int_err[2] *= 0.85;
            }
            const double near_brake_zone = 1.0 - smoothstep(0.65, 1.55, dist);
            const double over_v = smoothstep(-0.006, 0.020, v_along - v_speed);
            const double over_vmax = smoothstep(
                v_cap_now - 0.015, v_cap_now + 0.015, speed_ema);
            const double s_br = std::max(near_brake_zone * over_v, over_vmax);
            double accel_gain =
                kLinearAccelGain +
                kWrenchFarAccelGainBoost * far_boost * (1.0 - s_br) +
                (kLinearBrakeAccelGain - kLinearAccelGain) * s_br;
            // Taper feedback gain near rest so 0.1s nav delay never induces terminal chatter.
            const double s_term =
                (1.0 - smoothstep(0.010, kWrenchTermGainDist, dist)) *
                (1.0 - smoothstep(0.025, 0.065, speed_ema));
            accel_gain += (kWrenchTermAccelGain - accel_gain) * s_term;

            const std::array<double, 3> f_world{{
                accel_gain * (v_ref[0] - v_ema[0]) * kBodyMass + kWrenchHoverKi * int_err[0],
                accel_gain * (v_ref[1] - v_ema[1]) * kBodyMass + kWrenchHoverKi * int_err[1],
                accel_gain * (v_ref[2] - v_ema[2]) * kBodyMass + kWrenchHoverKi * int_err[2]
            }};
            std::array<double, 3> f_body =
                scaleForceForFanLimit(rotateVector(f_world, q_m_conj), t_body);

            const double s_br_lpf =
                (1.0 - smoothstep(0.75, 1.65, dist)) * smoothstep(-0.005, 0.025, v_along - v_speed);
            const double a_lpf_base = std::min(0.88, kWrenchForceLpfAccel + kWrenchFarLpfBoost * far_boost);
            const double a_lpf = a_lpf_base + (kWrenchForceLpfBrake - a_lpf_base) * s_br_lpf;
            for (int i = 0; i < 3; ++i) {
                f_body[i] = (1.0 - a_lpf) * prev_fb[i] + a_lpf * f_body[i];
            }
            const double slew_base = kWrenchForceSlewAccel + kWrenchFarSlewBoost * far_boost;
            const double slew_rate = slew_base + (kWrenchForceSlewBrake - slew_base) * s_br_lpf;
            f_body = scaleForceForFanLimit(
                slewLimitVec3(f_body, prev_fb, slew_rate * step_dt), t_body);

            const double proj_dx = (pos.x + v_ema[0] * kWrenchNavDelayComp) - target_position.x;
            const double proj_dy = (pos.y + v_ema[1] * kWrenchNavDelayComp) - target_position.y;
            const double proj_dz = (pos.z + v_ema[2] * kWrenchNavDelayComp) - target_position.z;
            const double dist_proj = std::sqrt(proj_dx * proj_dx + proj_dy * proj_dy + proj_dz * proj_dz);
            const double hold_now = nowSec();
            const bool in_band =
                (dist <= band_pos_limit && ang_deg <= band_att_tol_deg &&
                 in_band_score &&
                 speed_ema <= kWrenchBandVelTol && speed_ang <= kWrenchBandOmegaTol);
            if (in_band) {
                if (band_since < 0.0) band_since = hold_now;
            } else {
                band_since = -1.0;
            }
            const bool in_main_hold =
                (dist <= pos_tol && dist_proj <= proj_pos_limit &&
                 ang_deg <= att_tol_deg && in_score_band &&
                 speed_ema <= kWrenchVelTol && speed_ang <= kWrenchOmegaTol);
            double need_hold = kWrenchHoldTime;
            double hold_u = 0.0;
            if (in_main_hold) {
                if (stable_since < 0.0) {
                    stable_since = hold_now;
                }
                const bool fast_centered =
                    dist <= pos_tol * 0.72 &&
                    dist_proj <= proj_pos_limit * 0.72 &&
                    ang_deg <= att_tol_deg * 0.75 &&
                    speed_ema <= kWrenchFastVelTol;
                need_hold = fast_centered ? kWrenchFastHoldTime : kWrenchHoldTime;
                hold_u = std::min(1.0, (hold_now - stable_since + step_dt) / std::max(0.05, need_hold));
            } else {
                stable_since = -1.0;
            }
            if (hold_u > 0.0) {
                const double ease = 1.0 - 0.80 * (hold_u * hold_u * (3.0 - 2.0 * hold_u));
                for (int i = 0; i < 3; ++i) {
                    f_body[i] *= ease;
                    t_body[i] *= ease;
                }
            }
            prev_fb = f_body;
            prev_tb = t_body;
            publishWrench(f_body, t_body);

            if (in_main_hold && stable_since >= 0.0 &&
                (hold_now - stable_since >= need_hold ||
                 (band_since >= 0.0 && hold_now - band_since >= kWrenchHoldTime &&
                  hold_now - stable_since >= kWrenchBandStrictMinHold))) {
                ROS_INFO("Checkpoint %d wrench telemetry: travel=%.2f s peak_v=%.3f m/s settle=%.2f s overshoot=%.3f m",
                         checkpoint_id, elapsed, peak_speed,
                         hold_now - stable_since, max_overshoot);
                return kWrenchSuccess;
            }

            ros::WallDuration(kWrenchControlDt).sleep();
        }

        ROS_ERROR("Linear wrench movement to checkpoint %d timed out", checkpoint_id);
        return kWrenchFailed;
    }

    bool moveToPose(int checkpoint_id,
                    const geometry_msgs::Point& target_position,
                    const geometry_msgs::Quaternion& target_orientation,
                    const geometry_msgs::Point& marker_position,
                    bool has_marker,
                    double move_timeout,
                    const CheckpointTarget* score_checkpoint = nullptr,
                    bool is_goal = false) {
        if (stop_requested_ || !commandSafe()) return false;
        const geometry_msgs::Quaternion aimed_orientation =
            (sim_mode_ != "beginners" && has_marker)
                ? markerAimedQuaternion(target_position, marker_position, true, target_orientation)
                : normalizedQuaternion(target_orientation);
        const double reserve = is_goal ? 3.0 : kFinishReserve;
        const double bounded_timeout = std::min(kMoveTimeout,
            std::min(move_timeout, remainingMissionTime() - reserve));
        if (bounded_timeout <= 0.0) return false;

        if (wrench_runtime_) {
            const WrenchMoveResult wrench_result = moveToPoseWrench(
                checkpoint_id, target_position, aimed_orientation, bounded_timeout, score_checkpoint);
            if (wrench_result != kWrenchFallback) {
                return wrench_result == kWrenchSuccess;
            }
        }

        const double server_timeout = std::min(kCheckpointEventReserve,
                                               remainingMissionTime() - reserve);
        if (server_timeout <= 0.0 ||
            !command_client_.waitForServer(ros::Duration(server_timeout))) {
            ROS_ERROR("Timed out waiting for /ctl/command");
            return false;
        }
        if (!ensureClientIdle("/ctl/command", command_client_, kCancelTimeout)) {
            std::lock_guard<std::mutex> lock(state_mutex_);
            command_safe_ = false;
            return false;
        }

        ib2_msgs::CtlCommandGoal goal;
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            goal.target.header.stamp = have_nav_stamp_ ? nav_stamp_ : ros::Time::now();
        }
        goal.target.header.frame_id = "iss_body";
        goal.target.pose.position = target_position;
        goal.target.pose.orientation = aimed_orientation;
        goal.type.type = ib2_msgs::CtlStatusType::MOVE_TO_ABSOLUTE_TARGET;

        // Shortest arc: q and -q are the same rotation; pick the sign closest to the
        // current orientation so the controller does not rotate the long way round.
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            if (stop_requested_) return false;
            if (have_navigation_ &&
                quaternionDot(current_orientation_, goal.target.pose.orientation) < 0.0) {
                goal.target.pose.orientation.x = -goal.target.pose.orientation.x;
                goal.target.pose.orientation.y = -goal.target.pose.orientation.y;
                goal.target.pose.orientation.z = -goal.target.pose.orientation.z;
                goal.target.pose.orientation.w = -goal.target.pose.orientation.w;
            }
            action_active_ = true;
            command_safe_ = false;
        }

        const double action_timeout = std::min(kMoveTimeout,
            std::min(move_timeout, remainingMissionTime() - kFinishReserve));
        if (action_timeout <= 0.0) {
            std::lock_guard<std::mutex> lock(state_mutex_);
            action_active_ = false;
            command_safe_ = true;
            return false;
        }
        ROS_INFO("Moving robot to checkpoint %d while aiming camera at marker (timeout=%.1f s)",
                 checkpoint_id, action_timeout);
        command_client_.sendGoal(goal);
        const bool finished = !stop_requested_ &&
            command_client_.waitForResult(ros::Duration(action_timeout));
        if (!finished) {
            ROS_ERROR("Movement to checkpoint %d timed out or was stopped", checkpoint_id);
            command_client_.cancelGoal();
            const double cancel_timeout = std::min(kCancelTimeout,
                std::max(0.0, remainingMissionTime() - kFinishReserve));
            const bool cancelled = cancel_timeout > 0.0 &&
                command_client_.waitForResult(ros::Duration(cancel_timeout));
            {
                std::lock_guard<std::mutex> lock(state_mutex_);
                action_active_ = false;
                command_safe_ = cancelled;
            }
            if (!cancelled) ROS_ERROR("Movement cancellation is still pending; stopping route attempts");
            return false;
        }
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            action_active_ = false;
            command_safe_ = true;
        }
        const ib2_msgs::CtlCommandResultConstPtr result = command_client_.getResult();
        const bool success = result && result->type == ib2_msgs::CtlCommandResult::TERMINATE_SUCCESS;
        if (!success) {
            ROS_ERROR("Controller did not reach checkpoint %d successfully (result=%d)",
                      checkpoint_id, result ? static_cast<int>(result->type) : -1);
        }
        return success;
    }

    bool moveToCheckpoint(const CheckpointTarget& checkpoint, double move_timeout,
                          bool is_goal = false) {
        return moveToPose(checkpoint.id,
                          checkpoint.pose.pose.position,
                          checkpoint.pose.pose.orientation,
                          checkpoint.marker_position,
                          checkpoint.has_marker,
                          move_timeout,
                          &checkpoint,
                          is_goal);
    }

    bool notifyCheckpointPassed(int checkpoint_id, bool is_goal = false) {
        if (stop_requested_ || !checkpointSafe()) return false;
        const double finish_reserve = is_goal ? 3.0 : kFinishReserve;
        const double server_timeout = std::min(kCheckpointEventReserve,
                                               remainingMissionTime() - finish_reserve);
        if (server_timeout <= 0.0 ||
            !checkpoint_client_.waitForServer(ros::Duration(server_timeout))) {
            ROS_ERROR("Timed out waiting for /event/checkpoint_passed");
            return false;
        }
        if (!ensureClientIdle("/event/checkpoint_passed", checkpoint_client_,
                              kCheckpointCancelTimeout, finish_reserve)) {
            std::lock_guard<std::mutex> lock(state_mutex_);
            checkpoint_safe_ = false;
            return false;
        }
        krpc_ib2_msgs::CheckpointPassedGoal goal;
        goal.checkpoint_id = checkpoint_id;
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            checkpoint_safe_ = false;
        }
        checkpoint_client_.sendGoal(goal);
        const double action_timeout = std::min(kCheckpointTimeout,
            std::max(0.0, remainingMissionTime() - finish_reserve));
        if (action_timeout <= 0.0 ||
            !checkpoint_client_.waitForResult(ros::Duration(action_timeout))) {
            ROS_ERROR("Checkpoint evaluation timed out for ID %d", checkpoint_id);
            checkpoint_client_.cancelGoal();
            const double cancel_timeout = std::min(kCheckpointCancelTimeout,
                std::max(0.0, remainingMissionTime() - finish_reserve));
            const bool cancelled = cancel_timeout > 0.0 &&
                checkpoint_client_.waitForResult(ros::Duration(cancel_timeout));
            {
                std::lock_guard<std::mutex> lock(state_mutex_);
                checkpoint_safe_ = cancelled;
            }
            return false;
        }
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            checkpoint_safe_ = true;
        }
        const krpc_ib2_msgs::CheckpointPassedResultConstPtr result = checkpoint_client_.getResult();
        if (!result) return false;
        ROS_INFO("Checkpoint %d event accepted=%s message=%s",
                 checkpoint_id, result->success ? "true" : "false", result->message.c_str());
        // A failed score is still a completed event; continue to collect the
        // other checkpoint scores and reach the finish for the time bonus.
        return true;
    }

    void startAsyncRouteRefiner(const std::vector<CheckpointTarget>& checkpoints,
                                int goalpoint_id,
                                AsyncRouteRefiner* refiner) {
        if (!wrench_runtime_ || checkpoints.size() < 2) return;
        geometry_msgs::Point start_pos;
        geometry_msgs::Quaternion start_ori;
        bool have_navigation = false;
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            start_pos = current_position_;
            start_ori = current_orientation_;
            have_navigation = have_navigation_;
        }
        if (!have_navigation) return;

        const CheckpointTarget cp0 = checkpoints.front();
        if (goalpoint_id >= 0 && cp0.id == goalpoint_id) return;
        const CheckpointTarget* goal_ptr = nullptr;
        std::vector<CheckpointTarget> remaining;
        splitCheckpointsForGoal(checkpoints, goalpoint_id, &goal_ptr, &remaining);
        if (remaining.size() < 4) return;
        int cp0_idx = -1;
        for (std::size_t k = 0; k < remaining.size(); ++k) {
            if (remaining[k].id == cp0.id) {
                cp0_idx = static_cast<int>(k);
                break;
            }
        }
        if (cp0_idx < 0) return;

        const bool has_goal = (goal_ptr != nullptr);
        const CheckpointTarget goal_copy = has_goal ? *goal_ptr : CheckpointTarget();
        std::vector<geometry_msgs::Quaternion> rem_oris(remaining.size());
        for (std::size_t k = 0; k < remaining.size(); ++k) {
            rem_oris[k] = checkpointRouteOrientation(remaining[k]);
        }
        const geometry_msgs::Quaternion goal_ori =
            has_goal ? checkpointRouteOrientation(goal_copy) : geometry_msgs::Quaternion();
        const std::string sim_mode_copy = sim_mode_;
        const bool use_wrench = wrench_runtime_;
        refiner->wall_start = std::chrono::steady_clock::now();
        refiner->sim_start = nowSec();

        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            active_refine_cancel_ = &refiner->cancel;
        }

        refiner->worker = std::thread(
            [refiner, start_pos, start_ori, cp0_idx, remaining, rem_oris, has_goal,
             goal_copy, goal_ori, sim_mode_copy, use_wrench]() {
                const std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
                try {
                    const CheckpointTarget* gptr = has_goal ? &goal_copy : nullptr;
                    const Stage1PlanResult s1 = planStage1Selection(
                        start_pos, start_ori, remaining, rem_oris, gptr, goal_ori, use_wrench);
                    if (refiner->cancel.load()) {
                        refiner->done.store(true);
                        return;
                    }
                    const auto buildPendingRoute = [&](const std::vector<std::size_t>& seq) {
                        std::vector<CheckpointTarget> rt;
                        if (seq.empty()) return rt;
                        rt.reserve(seq.size() - 1 + (has_goal ? 1 : 0));
                        for (std::size_t k = 1; k < seq.size(); ++k) {
                            rt.push_back(remaining[seq[k]]);
                        }
                        if (has_goal) rt.push_back(goal_copy);
                        return rt;
                    };
                    std::vector<std::size_t> best_order = s1.base_order;
                    double curr_sim = 0.0;
                    double best_sim = 0.0;
                    double best_cp0_sim = std::numeric_limits<double>::infinity();
                    bool best_is_base = true;
                    const std::size_t want_cp0 = static_cast<std::size_t>(cp0_idx);
                    const auto recordIfCp0 = [&](const std::vector<std::size_t>& seq, double cand_sim) {
                        if (seq.empty() || seq[0] != want_cp0) return;
                        std::vector<CheckpointTarget> rt = buildPendingRoute(seq);
                        std::lock_guard<std::mutex> rlock(refiner->mutex);
                        if (cand_sim < best_cp0_sim) {
                            best_cp0_sim = cand_sim;
                            refiner->best_route.swap(rt);
                            refiner->has_best = true;
                        }
                    };
                    const bool cancelled = refineRouteRollouts(
                        start_pos, start_ori, remaining, rem_oris, gptr, goal_ori,
                        s1, sim_mode_copy, &best_order, &curr_sim, &best_sim, &best_is_base,
                        &refiner->cancel, true,
                        [&](const std::vector<std::size_t>& seq, double, double cand_sim) {
                            recordIfCp0(seq, cand_sim);
                        });
                    if (!cancelled) {
                        if (!best_order.empty() && best_order[0] != want_cp0) {
                            std::vector<std::size_t> proj;
                            proj.reserve(best_order.size());
                            proj.push_back(want_cp0);
                            for (std::size_t k = 0; k < best_order.size(); ++k) {
                                if (best_order[k] != want_cp0) proj.push_back(best_order[k]);
                            }
                            std::vector<CheckpointTarget> p_items;
                            std::vector<geometry_msgs::Quaternion> p_oris;
                            p_items.reserve(proj.size() + (has_goal ? 1 : 0));
                            p_oris.reserve(proj.size() + (has_goal ? 1 : 0));
                            for (std::size_t k = 0; k < proj.size(); ++k) {
                                p_items.push_back(remaining[proj[k]]);
                                p_oris.push_back(rem_oris[proj[k]]);
                            }
                            if (has_goal) {
                                p_items.push_back(goal_copy);
                                p_oris.push_back(goal_ori);
                            }
                            double cur_cut = std::numeric_limits<double>::infinity();
                            {
                                std::lock_guard<std::mutex> rlock(refiner->mutex);
                                cur_cut = best_cp0_sim;
                            }
                            const double proj_sim = fastSimulateRoute(
                                start_pos, start_ori, p_items, p_oris, sim_mode_copy, cur_cut);
                            if (proj_sim < cur_cut - 1e-4) recordIfCp0(proj, proj_sim);
                        }
                        std::vector<CheckpointTarget> final_rt;
                        {
                            std::lock_guard<std::mutex> rlock(refiner->mutex);
                            final_rt = refiner->best_route;
                        }
                        const double sec = std::chrono::duration<double>(
                            std::chrono::steady_clock::now() - t0).count();
                        std::ostringstream ids;
                        for (std::size_t i = 0; i < final_rt.size(); ++i) {
                            if (i) ids << ", ";
                            ids << final_rt[i].id;
                        }
                        ROS_INFO("Background Stage-2 [%s, %.2f s] route (%.2f s -> %.2f s): %s",
                                 routeModeName(s1.route_mode), sec, curr_sim, best_cp0_sim,
                                 ids.str().c_str());
                    }
                } catch (const std::exception& exc) {
                    ROS_WARN("Background Stage-2 refinement skipped: %s", exc.what());
                }
                refiner->done.store(true);
            });
    }

    static std::vector<CheckpointTarget> consumeAsyncRouteRefiner(
            AsyncRouteRefiner* refiner,
            const std::vector<CheckpointTarget>& pending,
            int goalpoint_id) {
        if (!refiner) return pending;
        if (!refiner->done.load() && refiner->worker.joinable()) {
            const double leg1_wall = std::chrono::duration<double>(
                std::chrono::steady_clock::now() - refiner->wall_start).count();
            const double leg1_sim = nowSec() - refiner->sim_start;
            const int wait_ms = (leg1_sim >= 3.0 && leg1_wall < 0.8) ? 250 : 40;
            const std::chrono::steady_clock::time_point wait_end =
                std::chrono::steady_clock::now() + std::chrono::milliseconds(wait_ms);
            while (!refiner->done.load() && std::chrono::steady_clock::now() < wait_end) {
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
        }
        refiner->stop();
        std::vector<CheckpointTarget> refined;
        bool has_best = false;
        {
            std::lock_guard<std::mutex> rlock(refiner->mutex);
            has_best = refiner->has_best;
            if (has_best) refined = refiner->best_route;
        }
        if (!has_best || refined.size() != pending.size()) return pending;
        std::set<int> expected_ids;
        std::set<int> refined_ids;
        bool pending_has_goal = false;
        for (std::size_t i = 0; i < pending.size(); ++i) {
            expected_ids.insert(pending[i].id);
            refined_ids.insert(refined[i].id);
            if (goalpoint_id >= 0 && pending[i].id == goalpoint_id) pending_has_goal = true;
        }
        if (refined_ids != expected_ids) return pending;
        if (pending_has_goal && refined.back().id != goalpoint_id) return pending;
        return orderFixedCheckpointRoute(refined, goalpoint_id);
    }

    void startCallback(const platform_msgs::UserLogic::ConstPtr& msg) {
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            if (started_) {
                ROS_WARN("Start request already handled");
                return;
            }
            started_ = true;
        }
        ROS_INFO_STREAM("Starting mission: " << *msg);
        mission_started_at_sec_ = -1.0;

        // Wait for navigation, action servers, services, and STAND_BY BEFORE the clock starts.
        if (!waitForNavigation()) return;
        const double pre_timeout = std::min(10.0, remainingMissionTime() - kFinishReserve);
        if (pre_timeout <= 0.0 ||
            !command_client_.waitForServer(ros::Duration(pre_timeout)) ||
            !checkpoint_client_.waitForServer(ros::Duration(pre_timeout)) ||
            !mission_start_.waitForExistence(ros::Duration(pre_timeout)) ||
            !checkpoints_.waitForExistence(ros::Duration(pre_timeout))) {
            ROS_ERROR("Required mission servers/services unavailable before mission start");
            return;
        }
        if (wrench_runtime_ && !ensureWrenchStandby()) {
            ROS_WARN("Could not pre-arm ctl_only STAND_BY before mission start; switching to /ctl/command mode");
            wrench_runtime_ = false;
        }
        mission_started_at_sec_ = nowSec();

        if (!notifyMissionStart()) return;
        std::vector<CheckpointTarget> targets;
        if (!getCheckpointTargets(targets, true)) return;
        ROS_INFO("Route estimate=%.1f s wrench=%s v_max=%.2f w_max=%.2f "
                 "trans_a=%.3f rot_a=%.3f settle=%.1f s; move scale=%.2f timeout=[%.1f, %.1f] s "
                 "cancel=%.1f s; retries move=%d score=%d slack=%.1f s margin=%.2f; "
                 "event reserve=%.1f s finish reserve=%.1f s; settle thresholds=%.3f m/s %.3f rad/s "
                 "hold=%.2f s wait=%.2f s",
                 estimateRouteTime(targets, false), kUseWrenchControl ? "true" : "false",
                 kLinearMaxSpeed, kAngularMaxSpeed,
                 kTransAccelEff, kRotAccelEff, kSettleTime,
                 kMoveTimeoutScale, kMinMoveTimeout, kMoveTimeout, kCancelTimeout,
                 kMaxMoveRetries, kMaxScoreCorrections, kScoreRetrySlack, kScoreRetryMarginFactor,
                 kCheckpointEventReserve, kFinishReserve,
                 kStableLinearSpeed, kStableAngularSpeed, kStableHoldTime, kStableWaitTimeout);

        std::vector<CheckpointTarget> pending = targets;
        std::set<int> evaluated;
        std::vector<int> failed;
        AsyncRouteRefiner refiner(&state_mutex_, &active_refine_cancel_);
        bool refiner_active = false;
        startAsyncRouteRefiner(targets, goalpoint_id_, &refiner);
        refiner_active = refiner.worker.joinable();
        const auto appendPendingFailed = [&](const std::vector<CheckpointTarget>& rest) {
            for (std::size_t i = 0; i < rest.size(); ++i) {
                if (std::find(failed.begin(), failed.end(), rest[i].id) == failed.end()) {
                    failed.push_back(rest[i].id);
                }
            }
        };

        while (!pending.empty() && ros::ok() && !stop_requested_) {
            if (remainingMissionTime() <= 2.5) {
                ROS_ERROR("Out of time; skipping remaining checkpoints");
                appendPendingFailed(pending);
                break;
            }

            if (pending.size() >= 2 && goalpoint_id_ >= 0 && pending.back().id == goalpoint_id_) {
                const CheckpointTarget goal_candidate = pending.back();
                geometry_msgs::Point curr_pos;
                geometry_msgs::Quaternion curr_ori;
                bool have_nav = false;
                {
                    std::lock_guard<std::mutex> lock(state_mutex_);
                    curr_pos = current_position_;
                    curr_ori = current_orientation_;
                    have_nav = have_navigation_;
                }
                if (have_nav) {
                    const double avail = remainingMissionTime() - 3.0 - kCheckpointEventReserve;
                    const double t_next = legTime(curr_pos, curr_ori,
                                                  pending.front().pose.pose.position,
                                                  checkpointRouteOrientation(pending.front()),
                                                  wrench_runtime_);
                    const double t_next_to_goal = legTime(pending.front().pose.pose.position,
                                                          checkpointRouteOrientation(pending.front()),
                                                          goal_candidate.pose.pose.position,
                                                          checkpointRouteOrientation(goal_candidate),
                                                          wrench_runtime_);
                    const double t_direct_goal = legTime(curr_pos, curr_ori,
                                                         goal_candidate.pose.pose.position,
                                                         checkpointRouteOrientation(goal_candidate),
                                                         wrench_runtime_);
                    if (avail < t_next + t_next_to_goal * 0.85 + kCheckpointEventReserve &&
                        t_direct_goal <= avail * 1.15 &&
                        t_direct_goal < t_next + t_next_to_goal * 0.85) {
                        std::ostringstream skipped;
                        for (std::size_t i = 0; i + 1 < pending.size(); ++i) {
                            if (i) skipped << ", ";
                            skipped << pending[i].id;
                            if (std::find(failed.begin(), failed.end(), pending[i].id) == failed.end()) {
                                failed.push_back(pending[i].id);
                            }
                        }
                        ROS_WARN("Time budget tight (%.1f s avail); skipping intermediate [%s] to reach final checkpoint %d",
                                 avail, skipped.str().c_str(), goal_candidate.id);
                        pending.assign(1, goal_candidate);
                        if (refiner_active) {
                            refiner.stop();
                            refiner_active = false;
                        }
                    }
                }
            }

            const CheckpointTarget target = pending.front();
            const std::vector<CheckpointTarget> remaining_after(pending.begin() + 1, pending.end());
            ROS_INFO("Processing checkpoint %d", target.id);

            const bool is_goal_last =
                remaining_after.empty() && goalpoint_id_ >= 0 && target.id == goalpoint_id_;
            const double move_timeout = moveTimeoutForPose(
                target.pose.pose.position, checkpointRouteOrientation(target), is_goal_last);
            if (move_timeout <= 0.0) {
                ROS_ERROR("No movement budget remains for checkpoint %d", target.id);
                appendPendingFailed(pending);
                break;
            }

            pending.erase(pending.begin());
            const double leg_start = nowSec();
            bool movement_ok = moveToCheckpoint(target, move_timeout, is_goal_last);
            ROS_INFO("Leg to %d took %.1f s (ok=%s, timeout=%.1f)", target.id,
                     nowSec() - leg_start, movement_ok ? "true" : "false",
                     move_timeout);

            CheckpointScoreEstimate estimate;
            estimate.valid = false;
            if (!movement_ok) {
                ROS_WARN("First movement attempt failed for checkpoint %d", target.id);
                if (!commandSafe()) {
                    failed.push_back(target.id);
                    appendPendingFailed(pending);
                    break;
                }
                waitUntilStable();
                estimate = estimateCheckpointScore(target);
                const bool already_top_band = estimate.valid && estimate.safely_inside_top;
                if (!already_top_band) {
                    const double reserve = (is_goal_last ? 3.0 : kFinishReserve) + kScoreRetrySlack +
                        (remaining_after.size() + 1) * kCheckpointEventReserve +
                        estimateRouteTime(remaining_after) * 1.10;
                    if (kMaxMoveRetries > 0 &&
                        remainingMissionTime() > reserve + kMinMoveTimeout) {
                        geometry_msgs::Point current_position;
                        geometry_msgs::Quaternion current_orientation;
                        bool have_nav = false;
                        {
                            std::lock_guard<std::mutex> lock(state_mutex_);
                            current_position = current_position_;
                            current_orientation = current_orientation_;
                            have_nav = have_navigation_;
                        }
                        const double retry_estimate = have_nav
                            ? legTime(current_position, current_orientation,
                                      target.pose.pose.position,
                                      checkpointRouteOrientation(target), wrench_runtime_)
                            : kMinMoveTimeout;
                        const double retry_budget = remainingMissionTime() - reserve;
                        const double retry_timeout = std::min(kMoveTimeout,
                            std::min(retry_budget, std::max(kMinMoveTimeout,
                                retry_estimate * kMoveTimeoutScale)));
                        const double retry_start = nowSec();
                        movement_ok = moveToCheckpoint(target, retry_timeout, is_goal_last);
                        ROS_INFO("Retry leg to %d took %.1f s (ok=%s, timeout=%.1f)", target.id,
                                 nowSec() - retry_start,
                                 movement_ok ? "true" : "false", retry_timeout);
                        if (!commandSafe()) {
                            failed.push_back(target.id);
                            appendPendingFailed(pending);
                            break;
                        }
                    }
                }

                waitUntilStable();
                estimate = estimateCheckpointScore(target);
                if (!movement_ok && (!estimate.valid || estimate.level == 0)) {
                    ROS_ERROR("Could not reach checkpoint %d; skipping safely", target.id);
                    failed.push_back(target.id);
                    if (pending.size() > 1) {
                        int replan_goal_id = -1;
                        if (goalpoint_id_ >= 0) {
                            for (std::size_t i = 0; i < pending.size(); ++i) {
                                if (pending[i].id == goalpoint_id_) {
                                    replan_goal_id = goalpoint_id_;
                                    break;
                                }
                            }
                        }
                        pending = planShortRoute(pending, replan_goal_id);
                    }
                    if (refiner_active) {
                        refiner.stop();
                        refiner_active = false;
                    }
                    continue;
                }
                if (!movement_ok && estimate.valid && estimate.level > 0) {
                    ROS_WARN("Checkpoint %d move ended incomplete, but pose is already in scoring band level=%d/%d",
                             target.id, estimate.level, estimate.best_level);
                }
            } else {
                if (!wrench_runtime_) waitUntilStable();
                estimate = estimateCheckpointScore(target);
            }

            if (estimate.valid) {
                ROS_INFO("Checkpoint %d estimated level=%d/%d criteria={%s}", target.id,
                         estimate.level, estimate.best_level, estimate.details.c_str());
            }

            int score_retry_used = 0;
            geometry_msgs::Point corr_pos;
            geometry_msgs::Quaternion corr_ori;
            if (score_retry_used < kMaxScoreCorrections &&
                scoreRetryAffordable(target, remaining_after, estimate, corr_pos, corr_ori, is_goal_last)) {
                const double correction_timeout = moveTimeoutForPose(
                    corr_pos, corr_ori, is_goal_last);
                if (correction_timeout > 0.0) {
                    ROS_INFO("Score correction for checkpoint %d: micro-adjusting toward marker (timeout=%.1f s)",
                             target.id, correction_timeout);
                    if (moveToPose(target.id, corr_pos, corr_ori,
                                   target.marker_position, target.has_marker,
                                   correction_timeout, &target, is_goal_last)) {
                        ++score_retry_used;
                        if (!wrench_runtime_) waitUntilStable();
                        estimate = estimateCheckpointScore(target);
                        if (estimate.valid) {
                            ROS_INFO("Checkpoint %d after correction estimated level=%d/%d criteria={%s}",
                                     target.id, estimate.level, estimate.best_level,
                                     estimate.details.c_str());
                        }
                    } else if (!commandSafe()) {
                        ROS_ERROR("Score-correction move is still pending; stopping route attempts");
                        failed.push_back(target.id);
                        appendPendingFailed(pending);
                        break;
                    } else {
                        waitUntilStable();
                        estimate = estimateCheckpointScore(target);
                    }
                }
            }

            if (evaluated.insert(target.id).second) {
                if (!notifyCheckpointPassed(target.id, is_goal_last)) {
                    ROS_ERROR("Checkpoint %d event could not be completed", target.id);
                    failed.push_back(target.id);
                    if (!checkpointSafe()) {
                        appendPendingFailed(pending);
                        break;
                    }
                }
            }
            if (refiner_active) {
                pending = consumeAsyncRouteRefiner(&refiner, pending, goalpoint_id_);
                refiner_active = false;
            }
        }
        if (refiner_active) {
            refiner.stop();
            refiner_active = false;
        }

        if (!failed.empty()) {
            std::ostringstream ids;
            for (std::size_t i = 0; i < failed.size(); ++i) {
                if (i) ids << ", ";
                ids << failed[i];
            }
            ROS_WARN("Checkpoints not completed: %s", ids.str().c_str());
        }
        if (stop_requested_ || !ros::ok()) return;
        if (!notifyMissionFinished()) ROS_ERROR("Mission finish notification failed");
    }

    bool stopProcessing(platform_msgs::StopProcessingUserNode::Request& request,
                        platform_msgs::StopProcessingUserNode::Response& response) {
        (void)request;
        stop_requested_ = true;
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            if (active_refine_cancel_ != nullptr) active_refine_cancel_->store(true);
        }
        publishZeroWrench();
        bool action_active = false;
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            action_active = action_active_;
        }
        if (action_active) command_client_.cancelGoal();
        if (checkpoint_client_.getState() == actionlib::SimpleClientGoalState::ACTIVE ||
            checkpoint_client_.getState() == actionlib::SimpleClientGoalState::PENDING) {
            checkpoint_client_.cancelGoal();
        }
        ROS_INFO("Stopped user mission processing");
        response.result = platform_msgs::StopProcessingUserNodeResponse::SUCCESS;
        return true;
    }
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "krpc_user_cpp");
    ros::NodeHandle nh("~");
    UserTemplate user(nh);
    user.run();
    return 0;
}
