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
#include <cmath>
#include <cstdlib>
#include <limits>
#include <mutex>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {
const bool kUseWrenchControl = true;
const double kBodyMass = 3.216;
const double kBodyInertia = 0.0136;
const double kWrenchFanTotalLimit = 0.0598;
const double kWrenchFanFarTorqueLimit = 0.012;
const double kWrenchFanTorqueLimit = 0.022;
const double kWrenchFanCloseTorqueLimit = 0.052;
const double kWrenchFanRotBoostTorqueLimit = 0.050;
const double kWrenchFanBrakeTorqueLimit = 0.011;
const double kWrenchControlDt = 0.02;
const double kLinearMaxSpeed = 0.64;
const double kLinearVelocityGain = 6.00;
const double kLinearAccelGain = 7.60;
const double kLinearBrakeAccelGain = 9.80;
const double kWrenchBrakeSafety = 0.875;
const double kWrenchRotBrakeSafety = 0.85;
const double kWrenchNavDelayComp = 0.190;
const double kWrenchRotNavDelayComp = 0.200;
const double kAngularMaxSpeed = 1.40;
const double kAngularRateGain = 3.30;
const double kAngularTorqueGain = 5.80;
const double kWrenchRotLagComp = 0.105;
const double kWrenchRotAlphaFactor = 0.89;
const double kWrenchPosTol = 0.068;
const double kWrenchAttTolDeg = 6.8;
const double kWrenchVelTol = 0.070;
const double kWrenchOmegaTol = 0.090;
const double kWrenchFastVelTol = 0.050;
const double kWrenchHoldTime = 0.10;
const double kWrenchFastHoldTime = 0.07;
const double kWrenchRotFarDist = 0.85;
const double kWrenchRotNearDist = 0.35;
const double kWrenchRotFarScale = 0.12;
const double kWrenchVelEmaAlpha = 0.30;
const double kWrenchForceLpfAccel = 0.55;
const double kWrenchForceLpfBrake = 0.75;
const double kWrenchForceSlewAccel = 1.30;
const double kWrenchForceSlewBrake = 2.60;
const double kWrenchTorqueSlew = 0.030;
const double kWrenchCloseTorqueSlew = 0.060;
const double kWrenchStartRampTime = 0.07;
const double kWrenchTermGainDist = 0.045;
const double kWrenchTermAccelGain = 2.30;
const double kWrenchAvailUpAlpha = 0.10;
const double kWrenchHoverKi = 0.80;
const double kWrenchHoverIntDist = 0.22;
const double kWrenchHoverIntVel = 0.085;
const double kWrenchHoverIntLimit = 0.020;
const double kWrenchSoftPosTol = 0.072;
const double kWrenchSoftProjTol = 0.080;
const double kWrenchSoftAngTolDeg = 7.1;
const double kWrenchSoftCritTolDeg = 6.9;
const double kWrenchSoftVelTol = 0.070;
const double kWrenchSoftOmegaTol = 0.092;
const double kWrenchSoftHoldTime = 0.10;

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
const double kTopBandSafeMarginRatio = 0.75;
const int kMaxMoveRetries = 1;
const int kMaxScoreCorrections = 1;

// Simultaneous wrench route model (or fallback ctl_only model when !kUseWrenchControl).
const double kTransSkipThreshold = 0.03;    // m
const double kTransAccelEff = 0.021;        // m/s^2 effective net accel
const double kTransCruiseDist = 1.4;        // m
const double kTransCruiseSpeed = 0.25;      // m/s
const double kRotSkipThreshold = 0.02;      // rad
const double kRotAccelEff = 0.18;           // rad/s^2 effective net alpha
const double kRotCruiseAngle = 0.9;         // rad
const double kRotCruiseSpeed = 0.45;        // rad/s
const double kSettleTime = 1.2;             // s
const double kStableLinearSpeed = 0.068;
const double kStableAngularSpeed = 0.088;
const double kStableHoldTime = 0.10;
const double kStableWaitTimeout = 0.40;
const std::size_t kExactRouteLimit = 14;  // Held-Karp cycle is used up to this many checkpoints

struct CheckpointTarget {
    int id;
    geometry_msgs::PoseStamped pose;
    geometry_msgs::Point marker_position;
    bool has_marker;
    std::vector<std::pair<double, int> > distance_bands;
    std::vector<std::pair<double, int> > centering_bands;
    std::vector<std::pair<double, int> > roll_bands;
};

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
}  // namespace

class UserTemplate {
public:
    explicit UserTemplate(ros::NodeHandle& nh)
        : nh_(nh),
          command_client_("/ctl/command", true),
          checkpoint_client_("/event/checkpoint_passed", true),
          stop_requested_(false),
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

    double estimateRouteTime(const std::vector<CheckpointTarget>& route) {
        geometry_msgs::Point position;
        geometry_msgs::Quaternion orientation;
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            if (!have_navigation_) return std::numeric_limits<double>::infinity();
            position = current_position_;
            orientation = current_orientation_;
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
        const std::vector<CheckpointTarget>::const_iterator goal_it = std::find_if(
            checkpoints.begin(), checkpoints.end(), [goalpoint_id](const CheckpointTarget& item) {
                return goalpoint_id >= 0 && item.id == goalpoint_id;
            });
        const bool has_goal = goal_it != checkpoints.end();
        // Reserve the configured gold goal as the final route point.
        std::vector<CheckpointTarget> remaining;
        for (std::vector<CheckpointTarget>::const_iterator item = checkpoints.begin();
             item != checkpoints.end(); ++item) {
            if (!has_goal || item->id != goalpoint_id) remaining.push_back(*item);
        }
        std::vector<CheckpointTarget> route;
        route.reserve(checkpoints.size());

        if (remaining.empty()) {
            // No checkpoints remain.
        } else if (!have_navigation) {
            ROS_WARN("Navigation pose not ready; visiting checkpoints by ID");
            route = remaining;  // already sorted by ID
        } else if (remaining.size() <= kExactRouteLimit) {
            // Exact shortest closed-loop cycle starting at current pose and ending at Goal (Held-Karp).
            const std::size_t count = remaining.size();
            const std::size_t state_count = static_cast<std::size_t>(1) << count;
            const double infinity = std::numeric_limits<double>::infinity();

            std::vector<geometry_msgs::Quaternion> route_orientation(count);
            std::vector<std::vector<double> > leg(count, std::vector<double>(count, 0.0));
            for (std::size_t a = 0; a < count; ++a) {
                route_orientation[a] = checkpointRouteOrientation(remaining[a]);
                for (std::size_t b = 0; b < count; ++b) {
                    leg[a][b] = legTime(remaining[a].pose.pose.position,
                                        route_orientation[a],
                                        remaining[b].pose.pose.position,
                                        checkpointRouteOrientation(remaining[b]),
                                        wrench_runtime_);
                }
            }
            std::vector<std::vector<double> > costs(
                state_count, std::vector<double>(count, infinity));
            std::vector<std::vector<int> > parents(
                state_count, std::vector<int>(count, -1));
            for (std::size_t index = 0; index < count; ++index) {
                costs[static_cast<std::size_t>(1) << index][index] =
                    legTime(position, orientation,
                            remaining[index].pose.pose.position,
                            route_orientation[index],
                            wrench_runtime_);
            }
            for (std::size_t mask = 1; mask < state_count; ++mask) {
                for (std::size_t last = 0; last < count; ++last) {
                    if (!(mask & (static_cast<std::size_t>(1) << last)) ||
                        !std::isfinite(costs[mask][last])) continue;
                    for (std::size_t next = 0; next < count; ++next) {
                        const std::size_t bit = static_cast<std::size_t>(1) << next;
                        if (mask & bit) continue;
                        const std::size_t next_mask = mask | bit;
                        const double candidate = costs[mask][last] + leg[last][next];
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
                double candidate = costs[full_mask][index];
                if (has_goal) {
                    candidate += legTime(
                        remaining[index].pose.pose.position, route_orientation[index],
                        goal_it->pose.pose.position, checkpointRouteOrientation(*goal_it),
                        wrench_runtime_);
                }
                if (candidate < best_cost) {
                    best_cost = candidate;
                    last = index;
                }
            }
            if (log_route) ROS_INFO("Estimated cycle route time: %.1f s", best_cost);

            std::vector<std::size_t> order;
            std::size_t mask = full_mask;
            int previous = static_cast<int>(last);
            while (previous >= 0) {
                const std::size_t index = static_cast<std::size_t>(previous);
                order.push_back(index);
                previous = parents[mask][index];
                mask ^= static_cast<std::size_t>(1) << index;
            }
            for (std::vector<std::size_t>::const_reverse_iterator it = order.rbegin();
                 it != order.rend(); ++it) route.push_back(remaining[*it]);
        } else {
            // Nearest-neighbor seed followed by 2-opt refinement for large custom missions.
            const geometry_msgs::Point start_pos = position;
            const geometry_msgs::Quaternion start_ori = orientation;
            while (!remaining.empty()) {
                std::size_t nearest_index = 0;
                double nearest_leg_time = std::numeric_limits<double>::max();
                for (std::size_t index = 0; index < remaining.size(); ++index) {
                    const double candidate = legTime(position, orientation,
                        remaining[index].pose.pose.position,
                        checkpointRouteOrientation(remaining[index]),
                        wrench_runtime_);
                    if (candidate < nearest_leg_time) {
                        nearest_leg_time = candidate;
                        nearest_index = index;
                    }
                }
                route.push_back(remaining[nearest_index]);
                position = remaining[nearest_index].pose.pose.position;
                orientation = checkpointRouteOrientation(remaining[nearest_index]);
                remaining.erase(remaining.begin() + nearest_index);
            }
            const auto routeCost = [&](const std::vector<CheckpointTarget>& seq) -> double {
                if (seq.empty()) return 0.0;
                double total = legTime(start_pos, start_ori,
                                       seq.front().pose.pose.position,
                                       checkpointRouteOrientation(seq.front()),
                                       wrench_runtime_);
                for (std::size_t idx = 0; idx + 1 < seq.size(); ++idx) {
                    total += legTime(seq[idx].pose.pose.position,
                                     checkpointRouteOrientation(seq[idx]),
                                     seq[idx + 1].pose.pose.position,
                                     checkpointRouteOrientation(seq[idx + 1]),
                                     wrench_runtime_);
                }
                if (has_goal) {
                    total += legTime(seq.back().pose.pose.position,
                                     checkpointRouteOrientation(seq.back()),
                                     goal_it->pose.pose.position,
                                     checkpointRouteOrientation(*goal_it),
                                     wrench_runtime_);
                }
                return total;
            };
            double best_cost = routeCost(route);
            bool improved = true;
            while (improved && route.size() > 2) {
                improved = false;
                for (std::size_t i = 0; i + 1 < route.size(); ++i) {
                    for (std::size_t j = i + 1; j < route.size(); ++j) {
                        std::vector<CheckpointTarget> candidate = route;
                        std::reverse(candidate.begin() + i, candidate.begin() + j + 1);
                        const double candidate_cost = routeCost(candidate);
                        if (candidate_cost + 1e-6 < best_cost) {
                            route = candidate;
                            best_cost = candidate_cost;
                            improved = true;
                        }
                    }
                }
            }
        }
        if (!has_goal && goalpoint_id >= 0) {
            ROS_WARN("Goal checkpoint %d is missing from the checkpoint list", goalpoint_id);
        }
        if (has_goal) route.push_back(*goal_it);
        if (log_route) {
            std::ostringstream route_ids;
            for (std::size_t index = 0; index < route.size(); ++index) {
                if (index) route_ids << ", ";
                route_ids << route[index].id;
            }
            ROS_INFO("Cycle route (%lu checkpoints): %s",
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

    bool getCheckpointTargets(std::vector<CheckpointTarget>& targets) {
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
        targets = planShortRoute(parsed_targets, goalpoint_id);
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
            {
                std::lock_guard<std::mutex> lock(state_mutex_);
                if (have_ctl_status_ && ctl_status_ == ib2_msgs::CtlStatusType::STAND_BY) {
                    ros::WallDuration(0.04).sleep();
                    return true;
                }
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
        if (score_checkpoint) {
            if (!score_checkpoint->distance_bands.empty()) {
                pos_tol = std::min(pos_tol, score_checkpoint->distance_bands.front().first * 0.68);
                soft_pos_limit = std::min(
                    soft_pos_limit, score_checkpoint->distance_bands.front().first * 0.72);
                proj_pos_limit = std::min(
                    proj_pos_limit, score_checkpoint->distance_bands.front().first * 0.76);
                soft_proj_limit = std::min(
                    soft_proj_limit, score_checkpoint->distance_bands.front().first * 0.80);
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
                }
            }
        }

        ROS_INFO("Moving robot to checkpoint %d via simultaneous linear /ctl/wrench (timeout=%.1f s)",
                 checkpoint_id, timeout);
        const double pi = std::acos(-1.0);
        const double start_sim = nowSec();
        const double deadline = start_sim + std::max(0.0, timeout);
        const double soft_deadline = start_sim + std::max(2.0, timeout * 0.85);
        const ros::WallTime wall_deadline =
            ros::WallTime::now() + ros::WallDuration(std::max(120.0, timeout * 20.0));
        double stable_since = -1.0;
        double soft_stable_since = -1.0;
        std::array<double, 3> int_err{{0.0, 0.0, 0.0}};
        std::array<double, 3> v_ema{{0.0, 0.0, 0.0}};
        std::array<double, 3> prev_fb{{0.0, 0.0, 0.0}};
        std::array<double, 3> prev_tb{{0.0, 0.0, 0.0}};
        bool have_v_ema = false;
        double filt_avail = 0.0;
        bool have_filt_avail = false;
        double last_sim = start_sim;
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

            bool in_score_band = true;
            bool in_soft_score_band = true;
            if (use_dynamic_marker && (cent_limit > 0.0 || roll_limit > 0.0 ||
                                       soft_cent_limit > 0.0 || soft_roll_limit > 0.0)) {
                const std::vector<double> view_axis = unitVector(std::vector<double>{
                    marker_pos.x - pos.x,
                    marker_pos.y - pos.y,
                    marker_pos.z - pos.z
                });
                if (cent_limit > 0.0 || soft_cent_limit > 0.0) {
                    const double cent_err = vectorAngleDeg(rotateForward(q_m), view_axis);
                    if (cent_limit > 0.0 && cent_err > cent_limit) {
                        in_score_band = false;
                    }
                    if (soft_cent_limit > 0.0 && cent_err > soft_cent_limit) {
                        in_soft_score_band = false;
                    }
                }
                if (roll_limit > 0.0 || soft_roll_limit > 0.0) {
                    const double roll_err = wrappedAngleDifference(
                        twistAngleDeg(q_m, view_axis) - twistAngleDeg(ref_q, view_axis));
                    if (roll_limit > 0.0 && roll_err > roll_limit) {
                        in_score_band = false;
                    }
                    if (soft_roll_limit > 0.0 && roll_err > soft_roll_limit) {
                        in_soft_score_band = false;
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
                (1.0 - smoothstep(0.030, 0.065, speed_ema)) *
                (1.0 - smoothstep(0.025, 0.055, std::max(0.0, v_along)));
            const double s_close = (1.0 - smoothstep(0.08, 0.22, dist)) * safe_to_boost;
            double base_tl = kWrenchFanTorqueLimit +
                (kWrenchFanCloseTorqueLimit - kWrenchFanTorqueLimit) * s_close;
            base_tl += (kWrenchFanFarTorqueLimit - base_tl) * s_far;
            const double t_tr_e = 2.0 * std::sqrt(std::max(0.02, dist) / 0.030);
            const double t_rot_e = theta / 0.38 + 0.6;
            const double urgency =
                smoothstep(0.75, 1.25, t_rot_e / std::max(0.4, t_tr_e)) *
                smoothstep(15.0, 50.0, ang_deg);
            const double not_braking =
                smoothstep(0.45, 0.75, dist) *
                (1.0 - smoothstep(0.12, 0.20, std::max(0.0, v_along)));
            const double boost_e = urgency * std::max(safe_to_boost, not_braking);
            base_tl += std::max(0.0, kWrenchFanRotBoostTorqueLimit - base_tl) * boost_e;
            const double s_brake =
                (1.0 - smoothstep(0.24, 0.42, dist)) *
                smoothstep(0.08, 0.15, dist) *
                smoothstep(0.03, 0.075, v_along) *
                (1.0 - smoothstep(6.0, 18.0, ang_deg));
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
                // Rotation-aware braking: push higher braking when aligned, keep margin while turning.
                const double s_turning = std::max(
                    smoothstep(8.0, 25.0, ang_deg),
                    smoothstep(0.08, 0.25, speed_ang));
                const double eff_safety = kWrenchBrakeSafety +
                    (kWrenchRotBrakeSafety - kWrenchBrakeSafety) * s_turning;
                const double eff_delay = kWrenchNavDelayComp +
                    (kWrenchRotNavDelayComp - kWrenchNavDelayComp) * s_turning;
                const double a_brake = (filt_avail * eff_safety) / kBodyMass;
                const double d_eff = std::max(0.0, dist - eff_delay * std::max(0.0, v_along));
                v_speed = std::min(
                    kLinearMaxSpeed,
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
            const double near_brake_zone = 1.0 - smoothstep(0.32, 0.50, dist);
            const double over_v = smoothstep(-0.006, 0.020, v_along - v_speed);
            const double over_vmax = smoothstep(
                kLinearMaxSpeed - 0.015, kLinearMaxSpeed + 0.015, speed_ema);
            const double s_br = std::max(near_brake_zone * over_v, over_vmax);
            double accel_gain =
                kLinearAccelGain + (kLinearBrakeAccelGain - kLinearAccelGain) * s_br;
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
                (1.0 - smoothstep(0.45, 0.70, dist)) * smoothstep(-0.005, 0.025, v_along - v_speed);
            const double a_lpf =
                kWrenchForceLpfAccel + (kWrenchForceLpfBrake - kWrenchForceLpfAccel) * s_br_lpf;
            for (int i = 0; i < 3; ++i) {
                f_body[i] = (1.0 - a_lpf) * prev_fb[i] + a_lpf * f_body[i];
            }
            const double slew_rate =
                kWrenchForceSlewAccel + (kWrenchForceSlewBrake - kWrenchForceSlewAccel) * s_br_lpf;
            f_body = scaleForceForFanLimit(
                slewLimitVec3(f_body, prev_fb, slew_rate * step_dt), t_body);

            const double proj_dx = (pos.x + v_ema[0] * kWrenchNavDelayComp) - target_position.x;
            const double proj_dy = (pos.y + v_ema[1] * kWrenchNavDelayComp) - target_position.y;
            const double proj_dz = (pos.z + v_ema[2] * kWrenchNavDelayComp) - target_position.z;
            const double dist_proj = std::sqrt(proj_dx * proj_dx + proj_dy * proj_dy + proj_dz * proj_dz);
            const double hold_now = nowSec();
            const bool in_main_hold =
                (dist <= pos_tol && dist_proj <= proj_pos_limit &&
                 ang_deg <= att_tol_deg && in_score_band &&
                 speed_ema <= kWrenchVelTol && speed_ang <= kWrenchOmegaTol);
            const bool in_soft_hold =
                (hold_now >= soft_deadline && dist <= soft_pos_limit &&
                 dist_proj <= soft_proj_limit &&
                 ang_deg <= soft_att_tol_deg && in_soft_score_band &&
                 speed_ema <= kWrenchSoftVelTol && speed_ang <= kWrenchSoftOmegaTol);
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
            if (in_soft_hold) {
                if (soft_stable_since < 0.0) {
                    soft_stable_since = hold_now;
                }
                hold_u = std::max(
                    hold_u,
                    std::min(1.0, (hold_now - soft_stable_since + step_dt) / std::max(0.05, kWrenchSoftHoldTime)));
            } else {
                soft_stable_since = -1.0;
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

            if (in_main_hold && stable_since >= 0.0 && hold_now - stable_since >= need_hold) {
                return kWrenchSuccess;
            }
            if (in_soft_hold && soft_stable_since >= 0.0 &&
                hold_now - soft_stable_since >= kWrenchSoftHoldTime) {
                ROS_INFO("Checkpoint %d soft-settled inside scoring band (dist=%.3f m v=%.3f m/s)",
                         checkpoint_id, dist, speed_ema);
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

        // Wait for navigation and connect to servers before the clock starts.
        if (!waitForNavigation()) return;
        mission_started_at_sec_ = nowSec();

        if (!notifyMissionStart()) return;
        std::vector<CheckpointTarget> targets;
        if (!getCheckpointTargets(targets)) return;
        ROS_INFO("Route estimate=%.1f s wrench=%s v_max=%.2f w_max=%.2f "
                 "trans_a=%.3f rot_a=%.3f settle=%.1f s; move scale=%.2f timeout=[%.1f, %.1f] s "
                 "cancel=%.1f s; retries move=%d score=%d slack=%.1f s margin=%.2f; "
                 "event reserve=%.1f s finish reserve=%.1f s; settle thresholds=%.3f m/s %.3f rad/s "
                 "hold=%.2f s wait=%.2f s",
                 estimateRouteTime(targets), kUseWrenchControl ? "true" : "false",
                 kLinearMaxSpeed, kAngularMaxSpeed,
                 kTransAccelEff, kRotAccelEff, kSettleTime,
                 kMoveTimeoutScale, kMinMoveTimeout, kMoveTimeout, kCancelTimeout,
                 kMaxMoveRetries, kMaxScoreCorrections, kScoreRetrySlack, kScoreRetryMarginFactor,
                 kCheckpointEventReserve, kFinishReserve,
                 kStableLinearSpeed, kStableAngularSpeed, kStableHoldTime, kStableWaitTimeout);

        std::vector<CheckpointTarget> pending = targets;
        std::set<int> evaluated;
        std::vector<int> failed;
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
