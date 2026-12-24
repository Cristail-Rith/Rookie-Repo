#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PY_FILE="$ROOT_DIR/users/catkin_ws/src/krpc_user/scripts/user_template.py"
CPP_FILE="$ROOT_DIR/users/catkin_ws/src/krpc_user/src/user_template_node.cpp"
LATEST_DIR="$ROOT_DIR/share/logs/latest"

TMP_DIR="$(mktemp -d)"
cleanup() {
    rm -rf "$TMP_DIR"
}
trap cleanup EXIT

echo "[1/4] Python syntax check..."
python3 -B -c "import py_compile, sys; py_compile.compile(sys.argv[1], cfile=sys.argv[2], doraise=True)" "$PY_FILE" "$TMP_DIR/user_template.pyc"

echo "[2/4] Python closed-loop 6-DOF safe-speed, RTF=0.50 & marker-aiming check..."
python3 -B - "$PY_FILE" "$ROOT_DIR" <<'PYEOF'
import glob
import json
import math
import os
import random
import sys
import types

py_file = sys.argv[1]
root_dir = sys.argv[2]

sim_t = [100.0]
wall_t = [1000.0]
class RosTime:
    def __init__(self, sec=0.0): self._s = float(sec)
    def to_sec(self): return self._s

rospy = types.ModuleType('rospy')
rospy.Time = type('Time', (), {'now': staticmethod(lambda: RosTime(sim_t[0]))})
rospy.Duration = lambda d: d
class SimTimer:
    active = []
    def __init__(self, period, callback):
        self.period, self.callback = period, callback
        self.next_tick = sim_t[0] + period
        self.active.append(self)
    def shutdown(self):
        self.active.remove(self)
rospy.Timer = SimTimer
rospy.wait_for_service = lambda *a, **kw: None
for attr in ('Publisher', 'Subscriber', 'Service', 'ServiceProxy', 'init_node',
             'set_param', 'loginfo', 'logwarn', 'logerr'):
    setattr(rospy, attr, lambda *a, **kw: None)
rospy.is_shutdown = lambda: False
sys.modules['rospy'] = rospy

class DummyClient:
    def get_state(self): return 3
    def wait_for_server(self, *a): return True
    def send_goal(self, *a): pass
    def wait_for_result(self, *a): return True
    def cancel_goal(self): pass
    def get_result(self): return None

actionlib = types.ModuleType('actionlib')
actionlib.SimpleActionClient = lambda *a, **kw: DummyClient()
sys.modules['actionlib'] = actionlib

def make_msg_cls(name, defaults=None):
    defaults = defaults or {}
    def __init__(self, **kw):
        for k, v in defaults.items():
            setattr(self, k, v() if callable(v) else v)
        for k, v in kw.items():
            setattr(self, k, v)
    return type(name, (), {'__init__': __init__})

geom = types.ModuleType('geometry_msgs.msg')
Vec3 = make_msg_cls('Vector3', {'x': 0.0, 'y': 0.0, 'z': 0.0})
Quat = make_msg_cls('Quaternion', {'x': 0.0, 'y': 0.0, 'z': 0.0, 'w': 1.0})
Pt = make_msg_cls('Point', {'x': 0.0, 'y': 0.0, 'z': 0.0})
Pose = make_msg_cls('Pose', {'position': Pt, 'orientation': Quat})
Hdr = make_msg_cls('Header', {'stamp': 0.0, 'frame_id': ''})
geom.PoseStamped = make_msg_cls('PoseStamped', {'header': Hdr, 'pose': Pose})
Wrench = make_msg_cls('Wrench', {'force': Vec3, 'torque': Vec3})
geom.WrenchStamped = make_msg_cls('WrenchStamped', {'header': Hdr, 'wrench': Wrench})
sys.modules['geometry_msgs'] = types.ModuleType('geometry_msgs')
sys.modules['geometry_msgs.msg'] = geom

ib2 = types.ModuleType('ib2_msgs.msg')
ib2.CtlCommandAction = object
ib2.CtlStatusType = type('CtlStatusType', (), {
    'STAND_BY': 0, 'KEEP_POSE': 10, 'STOP_MOVING': 20, 'MOVE_TO_ABSOLUTE_TARGET': 40
})
ib2.CtlCommandGoal = make_msg_cls('CtlCommandGoal', {
    'target': geom.PoseStamped, 'type': lambda: make_msg_cls('T', {'type': 0})()
})
ib2.CtlCommandResult = type('CtlCommandResult', (), {'TERMINATE_SUCCESS': 0})
ib2.CtlStatus = make_msg_cls('CtlStatus', {'type': lambda: make_msg_cls('T', {'type': 0})()})
ib2.Navigation = make_msg_cls('Navigation', {
    'pose': geom.PoseStamped,
    'twist': make_msg_cls('Twist', {'linear': Vec3, 'angular': Vec3}),
    'status': make_msg_cls('NS', {'status': 0}),
})
ib2.NavigationStatus = type('NavigationStatus', (), {'NAV_OFF': 0, 'NAV_FUSION': 2, 'NAV_SLAM': 3})
sys.modules['ib2_msgs'] = types.ModuleType('ib2_msgs')
sys.modules['ib2_msgs.msg'] = ib2

plat = types.ModuleType('platform_msgs.msg')
plat.UserLogic = object
platsrv = types.ModuleType('platform_msgs.srv')
platsrv.StopProcessingUserNode = object
platsrv.StopProcessingUserNodeResponse = make_msg_cls('Resp')
platsrv.StopProcessingUserNodeResponse.SUCCESS = 0
platsrv.StopProcessingUserNodeResponse.ERROR = 1
sys.modules['platform_msgs'] = types.ModuleType('platform_msgs')
sys.modules['platform_msgs.msg'] = plat
sys.modules['platform_msgs.srv'] = platsrv

krpcmsg = types.ModuleType('krpc_ib2_msgs.msg')
krpcmsg.CheckpointPassedAction = object
krpcmsg.CheckpointPassedGoal = make_msg_cls('CheckpointPassedGoal', {'checkpoint_id': 0})
krpcsrv = types.ModuleType('krpc_ib2_msgs.srv')
krpcsrv.CheckPoints = object
krpcsrv.MissionFinished = object
krpcsrv.MissionStart = object
sys.modules['krpc_ib2_msgs'] = types.ModuleType('krpc_ib2_msgs')
sys.modules['krpc_ib2_msgs.msg'] = krpcmsg
sys.modules['krpc_ib2_msgs.srv'] = krpcsrv

sys.path.insert(0, os.path.dirname(py_file))
import user_template as ut_mod
from user_template import UserTemplate

sheet_path = os.path.join(root_dir, 'share', 'logs', 'latest', 'cheat_sheet.json')
if not os.path.exists(sheet_path):
    candidates = sorted(glob.glob(os.path.join(root_dir, 'share', 'logs', '*', 'cheat_sheet.json')))
    if candidates:
        sheet_path = candidates[-1]
if os.path.exists(sheet_path):
    with open(sheet_path) as f:
        raw = json.load(f)
else:
    raw = {
        'goalpoint_id': 2,
        'checkpoints': [
            {
                'checkpoint_id': 1, 'position': [1.4, -0.5, 0.7],
                'marker_pose': {'position': [1.45, -1.0, 0.68]},
                'score_bands': [{'radius': 0.1, 'level': 3}],
                'attitude': {
                    'quaternion': [0.0, 0.0, -0.7071, 0.7071],
                    'centering_bands': [{'angle': 10.0, 'level': 3}],
                    'roll_bands': [{'angle': 10.0, 'level': 3}],
                },
            },
            {
                'checkpoint_id': 2, 'position': [2.2, 0.3, 0.4],
                'marker_pose': {'position': [2.1, 1.0, 0.4]},
                'score_bands': [{'radius': 0.1, 'level': 3}],
                'attitude': {
                    'quaternion': [0.0, 0.0, 0.7071, 0.7071],
                    'centering_bands': [{'angle': 10.0, 'level': 3}],
                    'roll_bands': [{'angle': 10.0, 'level': 3}],
                },
            },
        ],
    }

node = UserTemplate()
dt = node.WRENCH_CONTROL_DT
rng = random.Random(7)

class SimState:
    pos = [0.20, 0.0, 0.0]
    vel = [0.0, 0.0, 0.0]
    quat = [0.0, 0.0, 0.0, 1.0]
    omega = [0.0, 0.0, 0.0]
    nav_buf = []
    max_speed = 0.0
    max_omega = 0.0
    max_fan = 0.0
    prev_fans = [0.0] * 8
    max_step = 0.0
    last_wrench = None

sim = SimState()

def push_nav(noisy=True):
    p, q, v, o = sim.nav_buf[0]
    nav = ib2.Navigation()
    if noisy:
        nav.pose.pose.position.x = p[0] - 0.0021 + rng.gauss(0.0, 0.0008)
        nav.pose.pose.position.y = p[1] - 0.0018 + rng.gauss(0.0, 0.0008)
        nav.pose.pose.position.z = p[2] + rng.gauss(0.0, 0.0002)
        nav.twist.linear.x = v[0] - 0.0056 + rng.gauss(0.0, 0.0018)
        nav.twist.linear.y = v[1] - 0.0043 + rng.gauss(0.0, 0.0013)
        nav.twist.linear.z = v[2] + 0.0002 + rng.gauss(0.0, 0.0004)
    else:
        nav.pose.pose.position.x, nav.pose.pose.position.y, nav.pose.pose.position.z = p
        nav.twist.linear.x, nav.twist.linear.y, nav.twist.linear.z = v
    nav.pose.pose.orientation.x, nav.pose.pose.orientation.y, nav.pose.pose.orientation.z, nav.pose.pose.orientation.w = q
    nav.twist.angular.x, nav.twist.angular.y, nav.twist.angular.z = o
    nav.pose.header.stamp = RosTime(sim_t[0])
    nav.status.status = 2
    node._callback_navigation(nav)

sim.nav_buf = [(sim.pos[:], sim.quat[:], sim.vel[:], sim.omega[:])] * 4

class SimPub:
    def publish(self, msg):
        fb = (msg.wrench.force.x, msg.wrench.force.y, msg.wrench.force.z)
        tb = (msg.wrench.torque.x, msg.wrench.torque.y, msg.wrench.torque.z)
        sim.last_wrench = (fb, tb)
        fj = UserTemplate._fan_forces(fb, tb)
        if any(fj):  # Explicit zero-wrench stops must cut thrust immediately.
            step = max(abs(a - b) for a, b in zip(fj, sim.prev_fans))
            sim.max_step = max(sim.max_step, step)
            assert step <= node.WRENCH_FAN_SLEW * dt + 1e-9, f'Fan step: {step}'
        sim.prev_fans = fj
        sim.max_fan = max(sim.max_fan, max(fj))
        assert max(fj) <= node.WRENCH_FAN_TOTAL_LIMIT + 1e-9, f'Fan exceeded safe limit: {max(fj):.4f}'
        sim.cur_fb = fb
        sim.cur_tb = tb

sim.cur_fb = (0.0, 0.0, 0.0)
sim.cur_tb = (0.0, 0.0, 0.0)

def integrate_step(dt_wall, rtf, noisy=True):
    dt_sim = dt_wall * rtf
    n = max(1, int(round(dt_sim / 0.01)))
    sub = dt_sim / n
    for _ in range(n):
        fw = UserTemplate._rotate_vector(sim.cur_fb, sim.quat)
        df = (0.0015 * math.sin(sim_t[0] * 0.5), 0.0015 * math.cos(sim_t[0] * 0.4), 0.0)
        for i in range(3):
            sim.vel[i] += ((fw[i] + df[i]) / node.BODY_MASS) * sub
            sim.pos[i] += sim.vel[i] * sub
            sim.omega[i] += (sim.cur_tb[i] / node.BODY_INERTIA) * sub
        om = math.sqrt(sum(x * x for x in sim.omega))
        if om > 1e-12:
            ha = om * sub * 0.5
            s = math.sin(ha) / om
            dq = [sim.omega[0] * s, sim.omega[1] * s, sim.omega[2] * s, math.cos(ha)]
            sim.quat = UserTemplate._normalize_quaternion(UserTemplate._quaternion_multiply(sim.quat, dq))
        sim_t[0] += sub
        sim.max_speed = max(sim.max_speed, math.sqrt(sum(x * x for x in sim.vel)))
        sim.max_omega = max(sim.max_omega, om)
    sim.nav_buf = sim.nav_buf[1:] + [(sim.pos[:], sim.quat[:], sim.vel[:], sim.omega[:])]
    push_nav(noisy=noisy)
    for timer in list(SimTimer.active):
        if sim_t[0] >= timer.next_tick - 1e-9:
            timer.next_tick += timer.period
            timer.callback(None)
    wall_t[0] += dt_wall

node._wrench_publisher = SimPub()
with node._state_lock:
    node._ctl_status = 0
    node._mission_started_at = sim_t[0]
push_nav(noisy=False)

orig_mono = ut_mod.time.monotonic
orig_sleep = ut_mod.time.sleep
rtf_mode = [1.0]
ut_mod.time.monotonic = lambda: wall_t[0]
ut_mod.time.sleep = lambda sec: integrate_step(sec, rtf_mode[0], noisy=True)

try:
    items = raw.get('checkpoints', raw.get('Checkpoints'))
    cps = [node._parse_checkpoint(c) for c in items]
    goal_id = raw.get('goalpoint_id', (raw.get('Goal') or {}).get('checkpoint_id', 12))
    route = node._plan_short_route(cps, goal_id)
    est_route = node._estimate_route_time(route)
    non_goal_route = [c for c in route if c['checkpoint_id'] != goal_id]
    if any(c['checkpoint_id'] == goal_id for c in route):
        assert route[-1]['checkpoint_id'] == goal_id, "Goal checkpoint must be last"
    # Verify cycle optimality: total cycle time <= greedy nearest-neighbor and any 2-opt swap.
    pool_nn = list(non_goal_route)
    pos_nn = sim.pos[:]
    nn_seq = []
    while pool_nn:
        nxt_nn = min(pool_nn, key=lambda c: UserTemplate._distance_between(pos_nn, c['position']))
        nn_seq.append(nxt_nn)
        pos_nn = nxt_nn['position']
        pool_nn.remove(nxt_nn)
    if any(c['checkpoint_id'] == goal_id for c in route):
        nn_seq.append(route[-1])
    est_nn = node._estimate_route_time(nn_seq)
    assert est_route <= est_nn + 1e-6, f"Cycle slower than NN: {est_route:.1f}s vs {est_nn:.1f}s"
    for idx in range(max(0, len(non_goal_route) - 1)):
        swapped = list(non_goal_route)
        swapped[idx], swapped[idx + 1] = swapped[idx + 1], swapped[idx]
        if any(c['checkpoint_id'] == goal_id for c in route):
            swapped.append(route[-1])
        assert est_route <= node._estimate_route_time(swapped) + 1e-6, "Cycle not optimal vs adjacent swap"
    max_overshoot = 0.0
    worst_lv = 99
    t0 = sim_t[0]
    for cp in route:
        init_dir = UserTemplate._unit_vector([cp['position'][i] - sim.pos[i] for i in range(3)])
        timeout = node._move_timeout_for_pose(cp['position'], node._checkpoint_route_orientation(cp))
        ok = node._move_to_checkpoint(cp, timeout)
        assert ok, f"Checkpoint {cp['checkpoint_id']} failed (t={sim_t[0]-t0:.1f}s)"
        assert sim.last_wrench == ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
        overshoot = max(0.0, sum((sim.pos[i] - cp['position'][i]) * init_dir[i] for i in range(3)))
        max_overshoot = max(max_overshoot, overshoot)
        est = node._estimate_checkpoint_score(cp)
        worst_lv = min(worst_lv, est['level'])
        assert est['level'] == est['best_level'], f"CP {cp['checkpoint_id']} sub-top level: {est}"

    sim_elapsed = sim_t[0] - t0
    assert sim.max_speed <= node.LINEAR_MAX_SPEED + 0.015, f"Unsafe peak speed: {sim.max_speed:.3f}"
    assert sim_elapsed < 290.0, f"Too slow: {sim_elapsed:.1f}s"
    print(
        f"  PASS RTF=1.0 ({len(route)} cps): sim_time={sim_elapsed:.1f}s (route_est={est_route:.1f}s) | "
        f"max_v={sim.max_speed:.3f} m/s (cap={node.LINEAR_MAX_SPEED:.2f}) | "
        f"max_w={sim.max_omega:.3f} rad/s | max_fan={sim.max_fan:.4f} N | "
        f"max_fan_step={sim.max_step:.4f} N | max_overshoot={max_overshoot:.4f} m | min_level={worst_lv}/3"
    )

    # Full mission test under slow ARM64 Web Simulator clock (RTF=0.50: 300s mission > 300 wall s)
    sim.pos = [0.20, 0.0, 0.0]; sim.vel = [0.0]*3; sim.quat = [0.0,0.0,0.0,1.0]; sim.omega = [0.0]*3
    sim.nav_buf = [(sim.pos[:], sim.quat[:], sim.vel[:], sim.omega[:])] * 4
    sim.max_speed = 0.0; sim.max_omega = 0.0; sim.max_fan = 0.0
    sim_t[0] = 500.0; wall_t[0] = 2000.0; rtf_mode[0] = 0.50
    push_nav(noisy=False)
    node._wait_for_navigation = lambda: True
    node._wait_for_server = lambda *a, **kw: True
    node._notify_mission_start = lambda: True
    evaluated_web = []
    node._notify_checkpoint_passed = lambda cid: (
        evaluated_web.append((cid, node._estimate_checkpoint_score([c for c in cps if c['checkpoint_id']==cid][0])['level'])),
        True)[1]
    node._notify_mission_finished = lambda: True
    node._checkpoints = lambda: type('R', (), {'success': True, 'message': json.dumps({
        'checkpoints': items, 'goalpoint_id': raw.get('goalpoint_id', 12)
    })})()
    ok_web = node._run_mission()
    web_sim_elapsed = sim_t[0] - 500.0
    web_wall_elapsed = wall_t[0] - 2000.0
    assert ok_web, "Web Simulator RTF=0.50 mission failed"
    assert not SimTimer.active, 'Checkpoint hold still active after mission'
    assert len(evaluated_web) == len(cps), f"Expected all {len(cps)} cps at RTF=0.50, got {len(evaluated_web)}: {evaluated_web}"
    assert evaluated_web[-1][0] == raw.get('goalpoint_id', evaluated_web[-1][0])
    assert [cid for cid, _ in evaluated_web] == [c['checkpoint_id'] for c in route], (
        f"Mission execution order mismatch: {[cid for cid, _ in evaluated_web]} vs {[c['checkpoint_id'] for c in route]}"
    )
    assert min(lv for _, lv in evaluated_web) == 3, f"Sub-Lv3 on RTF=0.50: {evaluated_web}"
    hold = node._start_checkpoint_hold(route[-1])
    for _ in range(10):
        integrate_step(dt, rtf_mode[0])
    assert hold.next_tick > sim_t[0] and any(sim.prev_fans)
    assert node._stop_processing(None).result == platsrv.StopProcessingUserNodeResponse.SUCCESS
    assert not any(sim.prev_fans), 'Stop did not immediately cut active hover thrust'
    integrate_step(dt * 2, rtf_mode[0])
    hold.shutdown()
    node._publish_wrench((0.1, 0.0, 0.0), (0.0, 0.0, 0.0))
    assert not any(sim.prev_fans), 'Late command restored thrust after stop'
    print(
        f"  PASS RTF=0.50 WebSim ({len(evaluated_web)}/{len(cps)} cps): "
        f"sim_time={web_sim_elapsed:.1f}s (wall={web_wall_elapsed:.1f}s) | min_level=3/3"
    )
finally:
    ut_mod.time.monotonic = orig_mono
    ut_mod.time.sleep = orig_sleep
PYEOF

echo "[3/4] C++ syntax & 6-DOF closed-loop parity check..."
mkdir -p "$TMP_DIR/inc/ros" "$TMP_DIR/inc/actionlib/client" "$TMP_DIR/inc/platform_msgs" \
         "$TMP_DIR/inc/geometry_msgs" "$TMP_DIR/inc/ib2_msgs" "$TMP_DIR/inc/krpc_ib2_msgs" \
         "$TMP_DIR/inc/boost/property_tree"

cat <<'EOF' > "$TMP_DIR/inc/ros/ros.h"
#pragma once
#include <functional>
#include <iostream>
#include <sstream>
#include <string>
namespace ros {
inline void consume_args() {}
template<typename T, typename... Args> inline void consume_args(const T&, const Args&... rest) { consume_args(rest...); }
struct Duration { double s; Duration(double v = 0.0) : s(v) {} void sleep() const {} double toSec() const { return s; } };
struct Time { double s = 0.0; static Time now(); bool isZero() const { return s == 0.0; } double toSec() const { return s; } };
struct WallDuration {
    double s;
    WallDuration(double v = 0.0) : s(v) {}
    void sleep() const;
    double toSec() const { return s; }
};
struct WallTime {
    double s;
    WallTime(double v = 0.0) : s(v) {}
    static WallTime now();
    bool isZero() const { return s == 0.0; }
    double toSec() const { return s; }
    WallTime operator+(const WallDuration& d) const { return WallTime(s + d.s); }
    WallDuration operator-(const WallTime& o) const { return WallDuration(s - o.s); }
    bool operator<(const WallTime& o) const { return s < o.s; }
};
inline double& sim_now_s() { static double v = 1.0; return v; }
inline Time Time::now() { Time t; t.s = sim_now_s(); return t; }
inline WallTime WallTime::now() { return WallTime(sim_now_s()); }
inline void WallDuration::sleep() const { sim_now_s() += s; }
struct Publisher {
    std::function<void(const void*)>* hook = nullptr;
    template<typename T> void publish(const T& m) const { if (hook && *hook) (*hook)(&m); }
};
struct Subscriber {};
struct ServiceServer {};
struct ServiceClient { template<typename T> bool call(T&) { return true; } bool waitForExistence(Duration = Duration()) { return true; } };
struct NodeHandle {
    explicit NodeHandle(const std::string& = "") {}
    template<typename T> Publisher advertise(const std::string&, int) { return Publisher(); }
    template<typename MsgPtr, typename C> Subscriber subscribe(const std::string&, int, void (C::*)(MsgPtr), C*) { return Subscriber(); }
    template<typename R, typename Q, typename C> ServiceServer advertiseService(const std::string&, bool (C::*)(R&, Q&), C*) { return ServiceServer(); }
    template<typename S> ServiceClient serviceClient(const std::string&) { return ServiceClient(); }
};
struct AsyncSpinner { explicit AsyncSpinner(int) {} void start() {} };
inline void init(int&, char**, const std::string&) {}
inline bool ok() { return true; }
inline void waitForShutdown() {}
namespace param { inline void set(const std::string&, bool) {} }
}
#define ROS_INFO(...) do { ros::consume_args(__VA_ARGS__); } while(0)
#define ROS_WARN(...) do { ros::consume_args(__VA_ARGS__); } while(0)
#define ROS_ERROR(...) do { ros::consume_args(__VA_ARGS__); } while(0)
#define ROS_INFO_STREAM(x) do { std::ostringstream _s; _s << x; } while(0)
EOF
cat <<'EOF' > "$TMP_DIR/inc/actionlib/client/simple_action_client.h"
#pragma once
#include <memory>
#include <ros/ros.h>
namespace actionlib {
struct SimpleClientGoalState {
    enum StateEnum { PENDING, ACTIVE, RECALLED, REJECTED, PREEMPTED, ABORTED, SUCCEEDED, LOST };
    StateEnum state_ = LOST;
    bool operator==(StateEnum s) const { return state_ == s; }
    bool isDone() const { return state_ != PENDING && state_ != ACTIVE; }
};
template<typename ActionSpec>
struct SimpleActionClient {
    using Goal = typename ActionSpec::Goal;
    using ResultConstPtr = typename ActionSpec::ResultConstPtr;
    bool mock_wait_ok = true;
    int last_type = -1;
    double last_stamp = -1.0;
    void (*on_goal)(SimpleActionClient&, const Goal&) = nullptr;
    SimpleActionClient(const std::string&, bool) {}
    bool waitForServer(ros::Duration = ros::Duration()) { return true; }
    SimpleClientGoalState getState() const { return SimpleClientGoalState(); }
    void sendGoal(const Goal& g) { if (on_goal) on_goal(*this, g); }
    bool waitForResult(ros::Duration = ros::Duration()) { return mock_wait_ok; }
    void cancelGoal() {}
    ResultConstPtr getResult() const { return ResultConstPtr(); }
};
}
EOF
cat <<'EOF' > "$TMP_DIR/inc/platform_msgs/UserLogic.h"
#pragma once
#include <memory>
#include <ostream>
namespace platform_msgs {
struct UserLogic { using Ptr = std::shared_ptr<UserLogic>; using ConstPtr = std::shared_ptr<const UserLogic>; };
inline std::ostream& operator<<(std::ostream& os, const UserLogic&) { return os; }
}
EOF
cat <<'EOF' > "$TMP_DIR/inc/platform_msgs/StopProcessingUserNode.h"
#pragma once
namespace platform_msgs {
struct StopProcessingUserNode { struct Request {}; struct Response { enum { SUCCESS = 0, ERROR = 1 }; int result; }; };
using StopProcessingUserNodeResponse = StopProcessingUserNode::Response;
}
EOF
cat <<'EOF' > "$TMP_DIR/inc/geometry_msgs/PoseStamped.h"
#pragma once
#include <string>
#include <ros/ros.h>
namespace geometry_msgs {
struct Header { ros::Time stamp; std::string frame_id; };
struct Point { double x = 0, y = 0, z = 0; };
struct Vector3 { double x = 0, y = 0, z = 0; };
struct Quaternion { double x = 0, y = 0, z = 0, w = 1; };
struct Pose { Point position; Quaternion orientation; };
struct PoseStamped { Header header; Pose pose; };
}
EOF
cat <<'EOF' > "$TMP_DIR/inc/geometry_msgs/WrenchStamped.h"
#pragma once
#include <geometry_msgs/PoseStamped.h>
namespace geometry_msgs {
struct Wrench { Vector3 force; Vector3 torque; };
struct WrenchStamped { Header header; Wrench wrench; };
}
EOF
cat <<'EOF' > "$TMP_DIR/inc/ib2_msgs/NavigationStatus.h"
#pragma once
namespace ib2_msgs { struct NavigationStatus { enum { NAV_OFF = 0, NAV_FUSION = 2, NAV_SLAM = 3 }; int status = 0; }; }
EOF
cat <<'EOF' > "$TMP_DIR/inc/ib2_msgs/Navigation.h"
#pragma once
#include <memory>
#include <geometry_msgs/PoseStamped.h>
#include <ib2_msgs/NavigationStatus.h>
namespace ib2_msgs {
struct Twist { geometry_msgs::Vector3 linear; geometry_msgs::Vector3 angular; };
struct Navigation {
    using ConstPtr = std::shared_ptr<const Navigation>;
    geometry_msgs::PoseStamped pose;
    Twist twist;
    NavigationStatus status;
};
}
EOF
cat <<'EOF' > "$TMP_DIR/inc/ib2_msgs/CtlStatusType.h"
#pragma once
namespace ib2_msgs { struct CtlStatusType { enum { STAND_BY = 0, KEEP_POSE = 10, STOP_MOVING = 20, MOVE_TO_ABSOLUTE_TARGET = 40 }; int type = 0; }; }
EOF
cat <<'EOF' > "$TMP_DIR/inc/ib2_msgs/CtlStatus.h"
#pragma once
#include <memory>
#include <geometry_msgs/PoseStamped.h>
#include <ib2_msgs/CtlStatusType.h>
namespace ib2_msgs {
struct CtlStatus {
    using ConstPtr = std::shared_ptr<const CtlStatus>;
    geometry_msgs::PoseStamped pose;
    geometry_msgs::Vector3 twist;
    geometry_msgs::Vector3 a;
    CtlStatusType type;
};
}
EOF
cat <<'EOF' > "$TMP_DIR/inc/ib2_msgs/CtlCommandGoal.h"
#pragma once
#include <geometry_msgs/PoseStamped.h>
#include <ib2_msgs/CtlStatusType.h>
namespace ib2_msgs { struct CtlCommandGoal { geometry_msgs::PoseStamped target; CtlStatusType type; }; }
EOF
cat <<'EOF' > "$TMP_DIR/inc/ib2_msgs/CtlCommandResult.h"
#pragma once
#include <memory>
namespace ib2_msgs { struct CtlCommandResult { enum { TERMINATE_SUCCESS = 0 }; int type = 0; }; using CtlCommandResultConstPtr = std::shared_ptr<const CtlCommandResult>; }
EOF
cat <<'EOF' > "$TMP_DIR/inc/ib2_msgs/CtlCommandAction.h"
#pragma once
#include <ib2_msgs/CtlCommandGoal.h>
#include <ib2_msgs/CtlCommandResult.h>
namespace ib2_msgs { struct CtlCommandAction { using Goal = CtlCommandGoal; using ResultConstPtr = CtlCommandResultConstPtr; }; }
EOF
cat <<'EOF' > "$TMP_DIR/inc/krpc_ib2_msgs/CheckPoints.h"
#pragma once
#include <string>
namespace krpc_ib2_msgs { struct CheckPoints { struct Request {}; struct Response { bool success = false; std::string message; }; Request request; Response response; }; }
EOF
cat <<'EOF' > "$TMP_DIR/inc/krpc_ib2_msgs/MissionStart.h"
#pragma once
#include <string>
namespace krpc_ib2_msgs { struct MissionStart { struct Request {}; struct Response { bool success = false; std::string message; }; Request request; Response response; }; }
EOF
cat <<'EOF' > "$TMP_DIR/inc/krpc_ib2_msgs/MissionFinished.h"
#pragma once
#include <string>
namespace krpc_ib2_msgs { struct MissionFinished { struct Request {}; struct Response { bool success = false; std::string message; }; Request request; Response response; }; }
EOF
cat <<'EOF' > "$TMP_DIR/inc/krpc_ib2_msgs/CheckpointPassedGoal.h"
#pragma once
namespace krpc_ib2_msgs { struct CheckpointPassedGoal { int checkpoint_id = 0; }; }
EOF
cat <<'EOF' > "$TMP_DIR/inc/krpc_ib2_msgs/CheckpointPassedAction.h"
#pragma once
#include <memory>
#include <string>
#include <krpc_ib2_msgs/CheckpointPassedGoal.h>
namespace krpc_ib2_msgs {
struct CheckpointPassedResult { bool success = false; std::string message; };
using CheckpointPassedResultConstPtr = std::shared_ptr<const CheckpointPassedResult>;
struct CheckpointPassedAction { using Goal = CheckpointPassedGoal; using ResultConstPtr = CheckpointPassedResultConstPtr; };
}
EOF
cat <<'EOF' > "$TMP_DIR/inc/boost/optional.hpp"
#pragma once
namespace boost {
template<typename T> struct optional {
    T val_;
    bool has_ = false;
    optional() : val_() {}
    optional(const T& v) : val_(v), has_(true) {}
    explicit operator bool() const { return has_; }
    const T& operator*() const { return val_; }
    const T* operator->() const { return &val_; }
};
template<typename T> struct optional<T&> {
    T* ptr_ = nullptr;
    optional() {}
    optional(T& v) : ptr_(&v) {}
    explicit operator bool() const { return ptr_ != nullptr; }
    T& operator*() const { return *ptr_; }
    T* operator->() const { return ptr_; }
};
}
EOF
cat <<'EOF' > "$TMP_DIR/inc/boost/property_tree/ptree.hpp"
#pragma once
#include <string>
#include <utility>
#include <vector>
#include <boost/optional.hpp>
namespace boost { namespace property_tree {
struct ptree {
    using const_iterator = std::vector<std::pair<std::string, ptree>>::const_iterator;
    std::vector<std::pair<std::string, ptree>> children_;
    const_iterator begin() const { return children_.begin(); }
    const_iterator end() const { return children_.end(); }
    template<typename T> T get(const std::string&, const T& def = T()) const { return def; }
    template<typename T> T get_value() const { return T(); }
    template<typename T> T get_value(const T& def) const { return def; }
    optional<const ptree&> get_child_optional(const std::string&) const { return optional<const ptree&>(); }
    const ptree& get_child(const std::string&) const { return *this; }
};
} }
EOF
cat <<'EOF' > "$TMP_DIR/inc/boost/property_tree/json_parser.hpp"
#pragma once
#include <istream>
#include <boost/property_tree/ptree.hpp>
namespace boost { namespace property_tree { inline void read_json(std::istream&, ptree&) {} } }
EOF

g++ -std=c++11 -Wall -Wextra -fsyntax-only -I"$TMP_DIR/inc" "$CPP_FILE"

cat <<EOF > "$TMP_DIR/test_cpp.cpp"
#include <cassert>
#define main krpc_user_main_disabled
#include "$CPP_FILE"
#undef main

static void recordCtlGoal(actionlib::SimpleActionClient<ib2_msgs::CtlCommandAction>& c,
                          const ib2_msgs::CtlCommandGoal& g) {
    c.last_type = g.type.type;
    c.last_stamp = g.target.header.stamp.s;
}

int main() {
    ros::NodeHandle nh("~");
    UserTemplate node(nh);
    ros::sim_now_s() = 10.0;

    node.ctl_status_ = ib2_msgs::CtlStatusType::KEEP_POSE;
    node.have_ctl_status_ = true;
    node.nav_stamp_.s = 99.5;
    node.have_nav_stamp_ = true;
    node.command_client_.mock_wait_ok = false;
    node.command_client_.on_goal = &recordCtlGoal;
    assert(!node.ensureWrenchStandby());
    assert(node.command_client_.last_type == ib2_msgs::CtlStatusType::STAND_BY);
    assert(std::fabs(node.command_client_.last_stamp - 99.5) < 1e-9);

    struct Sim {
        double pos[3] = {0.2, 0.0, 0.0};
        double vel[3] = {0.0, 0.0, 0.0};
        geometry_msgs::Quaternion quat;
        double omega[3] = {0.0, 0.0, 0.0};
        geometry_msgs::WrenchStamped last_w;
        double max_v = 0.0, max_w = 0.0, max_fan = 0.0;
        std::array<double, 8> prev_fans{};
        double max_step = 0.0;
    } sim;
    sim.quat.w = 1.0;

    auto feed_nav = [&]() {
        auto nav = std::make_shared<ib2_msgs::Navigation>();
        nav->pose.header.stamp.s = ros::sim_now_s();
        nav->pose.pose.position.x = sim.pos[0];
        nav->pose.pose.position.y = sim.pos[1];
        nav->pose.pose.position.z = sim.pos[2];
        nav->pose.pose.orientation = sim.quat;
        nav->twist.linear.x = sim.vel[0];
        nav->twist.linear.y = sim.vel[1];
        nav->twist.linear.z = sim.vel[2];
        nav->twist.angular.x = sim.omega[0];
        nav->twist.angular.y = sim.omega[1];
        nav->twist.angular.z = sim.omega[2];
        nav->status.status = ib2_msgs::NavigationStatus::NAV_FUSION;
        node.navigationCallback(nav);
    };

    std::function<void(const void*)> hook = [&](const void* ptr) {
        const auto* msg = static_cast<const geometry_msgs::WrenchStamped*>(ptr);
        sim.last_w = *msg;
        std::array<double, 3> fb{{msg->wrench.force.x, msg->wrench.force.y, msg->wrench.force.z}};
        std::array<double, 3> tb{{msg->wrench.torque.x, msg->wrench.torque.y, msg->wrench.torque.z}};
        const auto fj = fanForces(fb, tb);
        const double mf = *std::max_element(fj.begin(), fj.end());
        sim.max_fan = std::max(sim.max_fan, mf);
        assert(mf <= kWrenchFanTotalLimit + 1e-9);
        if (mf > 0.0) {
            for (std::size_t i = 0; i < fj.size(); ++i) {
                const double step = std::fabs(fj[i] - sim.prev_fans[i]);
                sim.max_step = std::max(sim.max_step, step);
                assert(step <= kWrenchFanSlew * kWrenchControlDt + 1e-9);
            }
        }
        sim.prev_fans = fj;
        const auto fw = rotateVector(fb, sim.quat);
        for (int i = 0; i < 3; ++i) {
            sim.vel[i] += (fw[i] / kBodyMass) * kWrenchControlDt;
            sim.pos[i] += sim.vel[i] * kWrenchControlDt;
            sim.omega[i] += (tb[i] / kBodyInertia) * kWrenchControlDt;
        }
        const double v = std::sqrt(sim.vel[0]*sim.vel[0] + sim.vel[1]*sim.vel[1] + sim.vel[2]*sim.vel[2]);
        const double om = std::sqrt(sim.omega[0]*sim.omega[0] + sim.omega[1]*sim.omega[1] + sim.omega[2]*sim.omega[2]);
        sim.max_v = std::max(sim.max_v, v);
        sim.max_w = std::max(sim.max_w, om);
        if (om > 1e-12) {
            const double ha = om * kWrenchControlDt * 0.5;
            const double s = std::sin(ha) / om;
            geometry_msgs::Quaternion dq;
            dq.x = sim.omega[0]*s; dq.y = sim.omega[1]*s; dq.z = sim.omega[2]*s; dq.w = std::cos(ha);
            sim.quat = normalizedQuaternion(multiplyQuaternions(sim.quat, dq));
        }
        feed_nav();
    };
    node.wrench_pub_.hook = &hook;
    node.ctl_status_ = ib2_msgs::CtlStatusType::STAND_BY;
    node.have_ctl_status_ = true;
    node.mission_started_at_sec_ = UserTemplate::nowSec();
    feed_nav();

    CheckpointTarget cp;
    cp.id = 9;
    cp.pose.pose.position.x = 2.14; cp.pose.pose.position.y = 0.56; cp.pose.pose.position.z = 0.10;
    cp.pose.pose.orientation.z = 0.7071; cp.pose.pose.orientation.w = 0.7071;
    cp.marker_position.x = 2.06; cp.marker_position.y = 1.05; cp.marker_position.z = -0.01;
    cp.has_marker = true;
    cp.distance_bands = {{0.10, 3}, {0.20, 2}, {0.30, 1}};
    cp.centering_bands = {{10.0, 3}, {20.0, 2}, {30.0, 1}};
    cp.roll_bands = {{10.0, 3}, {20.0, 2}, {30.0, 1}};

    const double t0 = ros::sim_now_s();
    assert(node.moveToCheckpoint(cp, 40.0));
    const double elapsed = ros::sim_now_s() - t0;
    assert(sim.max_v <= kLinearMaxSpeed + 0.01);
    assert(node.isSettled());
    const CheckpointScoreEstimate est = node.estimateCheckpointScore(cp);
    assert(est.valid && est.level == 3 && est.best_level == 3);
    assert(sim.last_w.wrench.force.x == 0.0 && sim.last_w.wrench.torque.x == 0.0);

    // Also test backward-yaw singularity checkpoint (qw ~ -0.097, ~180 deg)
    CheckpointTarget cp12;
    cp12.id = 12;
    cp12.pose.pose.position.x = 0.485; cp12.pose.pose.position.y = 0.004; cp12.pose.pose.position.z = 0.0;
    cp12.pose.pose.orientation.x = -0.0717; cp12.pose.pose.orientation.y = -0.3743;
    cp12.pose.pose.orientation.z = 0.9194; cp12.pose.pose.orientation.w = -0.0976;
    cp12.marker_position.x = 0.0; cp12.marker_position.y = -0.059; cp12.marker_position.z = -0.1024;
    cp12.has_marker = true;
    cp12.distance_bands = {{0.10, 3}, {0.20, 2}, {0.30, 1}};
    cp12.centering_bands = {{10.0, 3}, {20.0, 2}, {30.0, 1}};
    cp12.roll_bands = {{10.0, 3}, {20.0, 2}, {30.0, 1}};
    assert(node.moveToCheckpoint(cp12, 40.0));
    const CheckpointScoreEstimate est12 = node.estimateCheckpointScore(cp12);
    assert(est12.valid && est12.level == 3 && est12.best_level == 3);

    // Verify C++ closed-loop cycle planner forms an unbroken loop ending at Goal (cp12).
    CheckpointTarget cp7 = cp;
    cp7.id = 7;
    cp7.pose.pose.position.x = 1.40; cp7.pose.pose.position.y = -0.50; cp7.pose.pose.position.z = 0.40;
    CheckpointTarget cp10 = cp;
    cp10.id = 10;
    cp10.pose.pose.position.x = 5.70; cp10.pose.pose.position.y = 0.00; cp10.pose.pose.position.z = 1.40;
    std::vector<CheckpointTarget> route_in{cp, cp7, cp10, cp12};
    {
        std::lock_guard<std::mutex> lock(node.state_mutex_);
        node.current_position_.x = 0.2; node.current_position_.y = 0.0; node.current_position_.z = 0.0;
        node.have_navigation_ = true;
    }
    const std::vector<CheckpointTarget> r_cycle = node.planShortRoute(route_in, 12, false);
    assert(r_cycle.size() == 4 && r_cycle[1].id == 10 && r_cycle[3].id == 12);
    assert((r_cycle[0].id == 7 && r_cycle[2].id == 9) || (r_cycle[0].id == 9 && r_cycle[2].id == 7));

    node.publishWrench({{0.1, 0.0, 0.0}}, {{0.0, 0.0, 0.001}});
    assert(sim.last_w.wrench.force.x > 0.0 && sim.last_w.wrench.torque.z > 0.0);
    platform_msgs::StopProcessingUserNode::Request req;
    platform_msgs::StopProcessingUserNode::Response resp;
    assert(node.stopProcessing(req, resp));
    assert(sim.last_w.wrench.force.x == 0.0);
    assert(sim.last_w.wrench.torque.z == 0.0);
    ros::sim_now_s() += kWrenchControlDt;
    node.publishWrench({{0.1, 0.0, 0.0}}, {{0.0, 0.0, 0.001}});
    assert(sim.last_w.wrench.force.x == 0.0 && sim.last_w.wrench.torque.z == 0.0);

    std::cout << "  PASS C++ 6-DOF leg=" << elapsed << "s | max_v=" << sim.max_v
              << " m/s | max_w=" << sim.max_w << " rad/s | max_fan=" << sim.max_fan
              << " N | max_fan_step=" << sim.max_step << " N | cp9={" << est.details << "} | cp12={" << est12.details << "}\n";
    return 0;
}
EOF
g++ -std=c++11 -O2 -Wall -Wextra -fno-access-control -I"$TMP_DIR/inc" "$TMP_DIR/test_cpp.cpp" -o "$TMP_DIR/test_cpp"
"$TMP_DIR/test_cpp"

echo "[4/4] Latest simulator log summary..."
LOG_DIR="$LATEST_DIR"
if [[ ! -f "$LOG_DIR/judge_module_logs/result.json" ]]; then
    LOG_DIR="$(ls -1d "$ROOT_DIR"/share/logs/*/judge_module_logs/result.json 2>/dev/null | sort | tail -n 1 | xargs -r dirname | xargs -r dirname || true)"
fi
if [[ -n "$LOG_DIR" && -f "$LOG_DIR/judge_module_logs/result.json" ]]; then
    python3 -B - "$LOG_DIR" <<'PYEOF'
import json, math, os, re, sys
latest_dir = sys.argv[1]
res = json.load(open(os.path.join(latest_dir, 'judge_module_logs', 'result.json')))
jr = res.get('JudgeReport', {})
m = jr.get('mission', {})
cps = jr.get('checkpoint_detail', [])
lvls = [f"{c['checkpoint_id']}:Lv{c['level']}" for c in cps]
max_v = 0.0
ib2_log = os.path.join(latest_dir, 'flight_recorder_logs', 'ib2.log')
if os.path.exists(ib2_log):
    pts = []
    for line in open(ib2_log):
        mt = re.search(r'(\d{2}:\d{2}:\d{2}) x:([-\d.e+]+) y:([-\d.e+]+) z:([-\d.e+]+)', line)
        if mt:
            h, mi, s = map(int, mt.group(1).split(':'))
            pts.append((h * 3600 + mi * 60 + s, float(mt.group(2)), float(mt.group(3)), float(mt.group(4))))
    for i in range(1, len(pts)):
        dt = pts[i][0] - pts[i - 1][0]
        if dt > 0:
            v = math.sqrt(sum((pts[i][k] - pts[i - 1][k]) ** 2 for k in (1, 2, 3))) / dt
            if v > max_v:
                max_v = v
print(f"  Latest sim: finished={m.get('finished')} illegal={res.get('Illegal')} "
      f"duration={m.get('duration_sec')}s goal={jr.get('goal', {}).get('success')} "
      f"max_1s_speed={max_v:.3f} m/s")
print(f"  Levels: {', '.join(lvls)}")
PYEOF
else
    echo "  No latest result.json found yet."
fi
echo "All quick checks passed."
