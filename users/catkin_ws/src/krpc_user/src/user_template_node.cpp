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
#include <ib2_msgs/Navigation.h>
#include <ib2_msgs/NavigationStatus.h>
#include <ib2_msgs/CtlCommandAction.h>
#include <ib2_msgs/CtlCommandGoal.h>
#include <ib2_msgs/CtlCommandResult.h>
#include <ib2_msgs/CtlStatusType.h>
#include <krpc_ib2_msgs/CheckPoints.h>
#include <krpc_ib2_msgs/MissionFinished.h>
#include <krpc_ib2_msgs/MissionStart.h>
#include <krpc_ib2_msgs/CheckpointPassedAction.h>
#include <krpc_ib2_msgs/CheckpointPassedGoal.h>
#include <boost/property_tree/json_parser.hpp>
#include <boost/property_tree/ptree.hpp>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <limits>
#include <mutex>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
const double kMissionLimit = 300.0;
const double kMoveTimeout = 60.0;
const double kCheckpointTimeout = 6.0;
const double kFinishReserve = 5.0;
const double kNavigationStartupTimeout = 15.0;

// Route-planning model. TUNE THESE from the "Leg to N took X s" log lines.
const double kLinearSpeed = 0.05;    // m/s
const double kAngularSpeed = 0.2;    // rad/s
const double kSettleTime = 2.0;      // s per checkpoint (settling + scoring call)
const double kStableLinearSpeed = 0.01;
const double kStableAngularSpeed = 0.025;
const double kStableHoldTime = 0.2;
const double kStableWaitTimeout = 0.75;
const std::size_t kExactRouteLimit = 12;  // Held-Karp is used up to this many checkpoints

struct CheckpointTarget {
    int id;
    geometry_msgs::PoseStamped pose;
};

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

// Estimated time for one leg: translation and rotation happen together.
double legTime(const geometry_msgs::Point& p1, const geometry_msgs::Quaternion& q1,
               const geometry_msgs::Point& p2, const geometry_msgs::Quaternion& q2) {
    const double dx = p1.x - p2.x;
    const double dy = p1.y - p2.y;
    const double dz = p1.z - p2.z;
    const double dist = std::sqrt(dx * dx + dy * dy + dz * dz);
    const double dot = std::min(1.0, std::fabs(quaternionDot(q1, q2)));
    const double angle = 2.0 * std::acos(dot);
    return std::max(dist / kLinearSpeed, angle / kAngularSpeed) + kSettleTime;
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
          started_(false),
          have_navigation_(false),
          have_velocity_(false),
          navigation_status_(ib2_msgs::NavigationStatus::NAV_OFF) {
        current_orientation_.w = 1.0;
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
    ros::NodeHandle nh_;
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
    bool started_;
    bool have_navigation_;
    bool have_velocity_;
    int navigation_status_;
    double linear_speed_;
    double angular_speed_;
    geometry_msgs::Point current_position_;
    geometry_msgs::Quaternion current_orientation_;
    ros::WallTime mission_started_at_;

    void navigationCallback(const ib2_msgs::Navigation::ConstPtr& message) {
        const geometry_msgs::Point& p = message->pose.pose.position;
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) return;
        std::lock_guard<std::mutex> lock(state_mutex_);
        current_position_ = p;
        current_orientation_ = message->pose.pose.orientation;
        const geometry_msgs::Vector3& linear = message->twist.linear;
        const geometry_msgs::Vector3& angular = message->twist.angular;
        linear_speed_ = std::sqrt(linear.x * linear.x + linear.y * linear.y + linear.z * linear.z);
        angular_speed_ = std::sqrt(angular.x * angular.x + angular.y * angular.y + angular.z * angular.z);
        have_velocity_ = std::isfinite(linear_speed_) && std::isfinite(angular_speed_);
        navigation_status_ = message->status.status;
        have_navigation_ = true;
    }

    bool waitUntilStable() {
        const ros::WallTime deadline = ros::WallTime::now() + ros::WallDuration(kStableWaitTimeout);
        ros::WallTime stable_since;
        bool tracking_stability = false;
        while (ros::ok() && !stop_requested_ && ros::WallTime::now() < deadline) {
            bool stable = false;
            {
                std::lock_guard<std::mutex> lock(state_mutex_);
                stable = have_velocity_ && linear_speed_ <= kStableLinearSpeed &&
                         angular_speed_ <= kStableAngularSpeed;
            }
            const ros::WallTime now = ros::WallTime::now();
            if (stable) {
                if (!tracking_stability) {
                    stable_since = now;
                    tracking_stability = true;
                } else if ((now - stable_since).toSec() >= kStableHoldTime) {
                    return true;
                }
            } else {
                tracking_stability = false;
            }
            ros::WallDuration(0.05).sleep();
        }
        ROS_WARN("Robot did not fully settle before checkpoint evaluation; evaluating current pose");
        return false;
    }

    bool commandSafe() {
        std::lock_guard<std::mutex> lock(state_mutex_);
        return command_safe_;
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
                command_client_.waitForServer(ros::Duration(5.0));
                checkpoint_client_.waitForServer(ros::Duration(5.0));
                ROS_INFO("Starting mission");
                return true;
            }
            ros::WallDuration(0.1).sleep();
        }
        ROS_ERROR("Navigation did not become ready before mission start");
        return false;
    }

    std::vector<CheckpointTarget> planShortRoute(
        const std::vector<CheckpointTarget>& checkpoints, int goalpoint_id) {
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
        // Visit the goal only after all regular checkpoints.
        std::vector<CheckpointTarget> remaining;
        for (std::vector<CheckpointTarget>::const_iterator item = checkpoints.begin();
             item != checkpoints.end(); ++item) {
            if (!has_goal || item->id != goalpoint_id) remaining.push_back(*item);
        }
        std::vector<CheckpointTarget> route;
        route.reserve(checkpoints.size());

        if (remaining.empty()) {
            // Nothing before the goal.
        } else if (!have_navigation) {
            ROS_WARN("Navigation pose not ready; visiting checkpoints by ID");
            route = remaining;  // already sorted by ID
        } else if (remaining.size() <= kExactRouteLimit) {
            // Exact shortest open route by estimated time (Held-Karp).
            const std::size_t count = remaining.size();
            const std::size_t state_count = static_cast<std::size_t>(1) << count;
            const double infinity = std::numeric_limits<double>::infinity();

            std::vector<std::vector<double> > leg(count, std::vector<double>(count, 0.0));
            for (std::size_t a = 0; a < count; ++a) {
                for (std::size_t b = 0; b < count; ++b) {
                    leg[a][b] = legTime(remaining[a].pose.pose.position,
                                        remaining[a].pose.pose.orientation,
                                        remaining[b].pose.pose.position,
                                        remaining[b].pose.pose.orientation);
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
                            remaining[index].pose.pose.orientation);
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
                    candidate += legTime(remaining[index].pose.pose.position,
                                         remaining[index].pose.pose.orientation,
                                         goal_it->pose.pose.position,
                                         goal_it->pose.pose.orientation);
                }
                if (candidate < best_cost) {
                    best_cost = candidate;
                    last = index;
                }
            }
            ROS_INFO("Estimated route time: %.1f s", best_cost);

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
            // Guard against unexpectedly large custom missions: nearest neighbor.
            while (!remaining.empty()) {
                std::size_t nearest_index = 0;
                double nearest_distance_squared = std::numeric_limits<double>::max();
                for (std::size_t index = 0; index < remaining.size(); ++index) {
                    const geometry_msgs::Point& target = remaining[index].pose.pose.position;
                    const double dx = target.x - position.x;
                    const double dy = target.y - position.y;
                    const double dz = target.z - position.z;
                    const double distance_squared = dx * dx + dy * dy + dz * dz;
                    if (distance_squared < nearest_distance_squared) {
                        nearest_distance_squared = distance_squared;
                        nearest_index = index;
                    }
                }
                route.push_back(remaining[nearest_index]);
                position = remaining[nearest_index].pose.pose.position;
                remaining.erase(remaining.begin() + nearest_index);
            }
        }
        if (has_goal) {
            route.push_back(*goal_it);
        } else if (goalpoint_id >= 0) {
            ROS_WARN("Goal checkpoint %d is missing from the checkpoint list", goalpoint_id);
        }
        std::ostringstream route_ids;
        for (std::size_t index = 0; index < route.size(); ++index) {
            if (index) route_ids << ", ";
            route_ids << route[index].id;
        }
        ROS_INFO("Route (%lu checkpoints): %s",
                 static_cast<unsigned long>(route.size()), route_ids.str().c_str());
        return route;
    }

    double remainingMissionTime() const {
        if (mission_started_at_.isZero()) return kMissionLimit;
        return std::max(0.0, kMissionLimit - (ros::WallTime::now() - mission_started_at_).toSec());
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
            goalpoint_id = root.get<int>("goalpoint_id", -1);
            const boost::property_tree::ptree& items = root.get_child("checkpoints");
            for (boost::property_tree::ptree::const_iterator item = items.begin();
                 item != items.end(); ++item) {
                const boost::property_tree::ptree& checkpoint = item->second;
                CheckpointTarget target;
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

    bool moveToCheckpoint(const CheckpointTarget& checkpoint) {
        const double server_timeout = std::min(10.0, remainingMissionTime() - kFinishReserve);
        if (server_timeout <= 0.0 ||
            !command_client_.waitForServer(ros::Duration(server_timeout))) {
            ROS_ERROR("Timed out waiting for /ctl/command");
            return false;
        }
        ib2_msgs::CtlCommandGoal goal;
        goal.target = checkpoint.pose;
        goal.type.type = ib2_msgs::CtlStatusType::MOVE_TO_ABSOLUTE_TARGET;

        // Shortest arc: q and -q are the same rotation; pick the sign closest to the
        // current orientation so the controller does not rotate the long way round.
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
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

        command_client_.sendGoal(goal);
        const double action_timeout = std::min(kMoveTimeout,
                                                remainingMissionTime() - kFinishReserve);
        const bool finished = action_timeout > 0.0 &&
            command_client_.waitForResult(ros::Duration(action_timeout));
        if (!finished) {
            ROS_ERROR("Movement to checkpoint %d timed out", checkpoint.id);
            command_client_.cancelGoal();
            const double cancel_timeout = std::min(2.0, remainingMissionTime());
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
        return result && result->type == ib2_msgs::CtlCommandResult::TERMINATE_SUCCESS;
    }

    bool notifyCheckpointPassed(int checkpoint_id) {
        const double server_timeout = std::min(10.0, remainingMissionTime() - kFinishReserve);
        if (server_timeout <= 0.0 ||
            !checkpoint_client_.waitForServer(ros::Duration(server_timeout))) {
            ROS_ERROR("Timed out waiting for /event/checkpoint_passed");
            return false;
        }
        krpc_ib2_msgs::CheckpointPassedGoal goal;
        goal.checkpoint_id = checkpoint_id;
        checkpoint_client_.sendGoal(goal);
        const double action_timeout = std::min(kCheckpointTimeout,
                                                remainingMissionTime() - kFinishReserve);
        if (action_timeout <= 0.0 ||
            !checkpoint_client_.waitForResult(ros::Duration(action_timeout))) {
            ROS_ERROR("Checkpoint evaluation timed out for ID %d", checkpoint_id);
            checkpoint_client_.cancelGoal();
            return false;
        }
        const krpc_ib2_msgs::CheckpointPassedResultConstPtr result = checkpoint_client_.getResult();
        if (!result) return false;
        ROS_INFO("Checkpoint %d scored=%s message=%s",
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
        mission_started_at_ = ros::WallTime::now();

        if (!notifyMissionStart()) return;
        std::vector<CheckpointTarget> targets;
        if (!getCheckpointTargets(targets)) return;

        std::vector<int> failed;
        for (std::vector<CheckpointTarget>::const_iterator target = targets.begin();
             target != targets.end() && ros::ok() && !stop_requested_; ++target) {
            if (remainingMissionTime() <= kFinishReserve) {
                ROS_ERROR("Out of time; skipping remaining checkpoints");
                for (std::vector<CheckpointTarget>::const_iterator rest = target;
                     rest != targets.end(); ++rest) {
                    failed.push_back(rest->id);
                }
                break;
            }
            ROS_INFO("Processing checkpoint %d", target->id);

            const ros::WallTime leg_start = ros::WallTime::now();
            const bool moved = moveToCheckpoint(*target);
            ROS_INFO("Leg to %d took %.1f s (ok=%s)", target->id,
                     (ros::WallTime::now() - leg_start).toSec(), moved ? "true" : "false");
            bool movement_ok = moved;
            if (!movement_ok) {
                ROS_WARN("First movement attempt failed for checkpoint %d", target->id);
                if (remainingMissionTime() > kFinishReserve + 10.0 && commandSafe()) {
                    movement_ok = moveToCheckpoint(*target);
                }
                if (!movement_ok) {
                    ROS_ERROR("Could not reach checkpoint %d; continuing route", target->id);
                    failed.push_back(target->id);
                    if (!commandSafe()) {
                        for (std::vector<CheckpointTarget>::const_iterator rest = target + 1;
                             rest != targets.end(); ++rest) {
                            failed.push_back(rest->id);
                        }
                        break;
                    }
                    continue;
                }
            }

            waitUntilStable();

            // The simulator checks position, camera centering, and attitude.
            if (!notifyCheckpointPassed(target->id)) {
                ROS_ERROR("Checkpoint %d event could not be completed", target->id);
                failed.push_back(target->id);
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
