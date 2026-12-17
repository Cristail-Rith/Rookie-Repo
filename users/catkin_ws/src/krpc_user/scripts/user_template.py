#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""Run the Kibo-RPC mission by visiting each checkpoint in the mission data."""

import json
import math
import os
import threading
import time

import actionlib
import rospy
from geometry_msgs.msg import PoseStamped
from ib2_msgs.msg import CtlCommandAction, CtlCommandGoal, CtlCommandResult, CtlStatusType
from ib2_msgs.msg import Navigation, NavigationStatus
from platform_msgs.msg import UserLogic
from platform_msgs.srv import StopProcessingUserNode, StopProcessingUserNodeResponse
from krpc_ib2_msgs.msg import CheckpointPassedAction, CheckpointPassedGoal
from krpc_ib2_msgs.srv import CheckPoints, MissionFinished, MissionStart


class UserTemplate:
    """ROS node that starts, performs, and reports the mission flow."""

    MISSION_LIMIT = 300.0
    MOVE_TIMEOUT = 60.0
    CHECKPOINT_TIMEOUT = 6.0
    FINISH_RESERVE = 8.0
    CHECKPOINT_EVENT_RESERVE = 2.0
    MOVE_TIMEOUT_SCALE = 1.25
    MIN_MOVE_TIMEOUT = 3.0
    MAX_MOVE_RETRIES = 1
    MAX_SCORE_CORRECTIONS = 1
    SCORE_RETRY_SLACK = 3.0
    NAVIGATION_STARTUP_TIMEOUT = 15.0
    ROUTE_LINEAR_SPEED = 0.05
    ROUTE_ANGULAR_SPEED = 0.2
    ROUTE_SETTLE_TIME = 2.0
    STABLE_LINEAR_SPEED = 0.01
    STABLE_ANGULAR_SPEED = 0.025
    STABLE_HOLD_TIME = 0.2
    STABLE_WAIT_TIMEOUT = 0.75
    READY_NAVIGATION_STATES = (
        NavigationStatus.NAV_FUSION,
        NavigationStatus.NAV_SLAM,
    )

    def __init__(self):
        rospy.init_node('krpc_user')

        self._checkpoint_client = actionlib.SimpleActionClient(
            '/event/checkpoint_passed', CheckpointPassedAction)
        self._command_client = actionlib.SimpleActionClient(
            '/ctl/command', CtlCommandAction)

        self._mission_start = rospy.ServiceProxy('/event/mission_start', MissionStart)
        self._mission_finished = rospy.ServiceProxy('/event/mission_finished', MissionFinished)
        self._checkpoints = rospy.ServiceProxy('/mission/get_checkpoints', CheckPoints)

        self._state_lock = threading.Lock()
        self._started = False
        self._action_active = False
        self._command_safe = True
        self._checkpoint_safe = True
        self._stop_requested = False
        self._mission_started_at = None
        self._sim_mode = os.getenv('SIM_MODE', 'regular').strip().lower()
        self._current_position = None
        self._current_orientation = None
        self._linear_speed = None
        self._angular_speed = None
        self._navigation_status = NavigationStatus.NAV_OFF
        self._navigation_subscriber = rospy.Subscriber(
            '/sensor_fusion/navigation', Navigation, self._callback_navigation)

        self._start_subscriber = rospy.Subscriber(
            '/ib2_user/start', UserLogic, self._callback_start)  # DO NOT REMOVE THIS LINE
        self._stop_server = rospy.Service(
            '/ib2_user/stop', StopProcessingUserNode, self._stop_processing)  # DO NOT REMOVE THIS LINE

        rospy.set_param('/ib2_user/ready', True)  # DO NOT REMOVE THIS LINE

    def _remaining_time(self):
        if self._mission_started_at is None:
            return self.MISSION_LIMIT
        return max(0.0, self.MISSION_LIMIT - (time.monotonic() - self._mission_started_at))

    def _wait_for_server(self, name, wait_function, reserve=0.0, max_wait=10.0):
        timeout = min(max_wait, self._remaining_time() - reserve)
        if timeout <= 0.0 or not wait_function(rospy.Duration(timeout)):
            rospy.logerr('Timed out waiting for %s', name)
            return False
        return True

    def _notify_mission_start(self):
        timeout = min(10.0, self._remaining_time() - self.FINISH_RESERVE)
        if timeout <= 0.0:
            return False
        rospy.wait_for_service('/event/mission_start', timeout=timeout)
        response = self._mission_start()
        rospy.loginfo('mission_start: success=%s message=%s', response.success, response.message)
        return response.success

    def _notify_mission_finished(self):
        timeout = min(5.0, self._remaining_time())
        if timeout <= 0.0:
            rospy.logerr('Mission deadline reached before finish notification')
            return False
        rospy.wait_for_service('/event/mission_finished', timeout=timeout)
        response = self._mission_finished()
        rospy.loginfo('mission_finished: success=%s message=%s', response.success, response.message)
        return response.success

    @staticmethod
    def _number_list(value, expected_length, field_name):
        if not isinstance(value, list) or len(value) < expected_length:
            raise ValueError('%s must contain at least %d numbers' % (field_name, expected_length))
        numbers = [float(item) for item in value[:expected_length]]
        if not all(math.isfinite(item) for item in numbers):
            raise ValueError('%s contains a non-finite number' % field_name)
        return numbers

    @staticmethod
    def _parse_bands(raw_bands, attitude=False):
        bands = []
        if not isinstance(raw_bands, list):
            return bands
        for item in raw_bands:
            if not isinstance(item, dict):
                continue
            key = 'angle' if attitude else 'radius'
            fallback = item.get('threshold', item.get('distance') if not attitude else None)
            threshold = item.get(key, item.get('margin', fallback))
            level = item.get('level', item.get('score', item.get('point', item.get('points'))))
            try:
                threshold, level = float(threshold), int(level)
            except (TypeError, ValueError):
                continue
            if math.isfinite(threshold) and threshold >= 0.0:
                bands.append((threshold, level))
        return sorted(bands, key=lambda item: item[0])

    def _parse_checkpoint(self, checkpoint):
        checkpoint_id = checkpoint.get(
            'checkpoint_id', checkpoint.get('checkpointid', checkpoint.get('id')))
        if checkpoint_id is None:
            raise ValueError('checkpoint is missing checkpoint_id')

        position = self._number_list(checkpoint.get('position'), 3, 'position')
        attitude = checkpoint.get('attitude') or {}
        if not isinstance(attitude, dict):
            raise ValueError('attitude must be an object')
        quaternion = attitude.get('quaternion')
        if quaternion is None:
            quaternion = checkpoint.get('quaternion')
        # A missing target attitude means keep the default identity orientation.
        if quaternion is None:
            quaternion = [0.0, 0.0, 0.0, 1.0]
        quaternion = self._number_list(quaternion, 4, 'attitude.quaternion')
        quaternion_norm = math.sqrt(sum(value * value for value in quaternion))
        if quaternion_norm < 1e-9:
            raise ValueError('attitude.quaternion cannot be a zero quaternion')
        quaternion = [value / quaternion_norm for value in quaternion]

        marker_pose = checkpoint.get('marker_pose') or {}
        marker_position = None
        if isinstance(marker_pose, dict) and marker_pose.get('position') is not None:
            marker_position = self._number_list(
                marker_pose.get('position'), 3, 'marker_pose.position')

        distance_bands = self._parse_bands(
            checkpoint.get('score_bands', checkpoint.get('bands')))
        attitude_data = attitude
        centering_bands = self._parse_bands(attitude_data.get('centering_bands'), attitude=True)
        roll_bands = self._parse_bands(attitude_data.get('roll_bands'), attitude=True)

        return {
            'checkpoint_id': int(checkpoint_id),
            'position': position,
            'quaternion': quaternion,
            'marker_position': marker_position,
            'distance_bands': distance_bands or [(0.2, 3), (0.4, 2), (0.6, 1)],
            'centering_bands': centering_bands,
            'roll_bands': roll_bands,
        }

    def _get_checkpoint_targets(self):
        timeout = min(10.0, self._remaining_time() - self.FINISH_RESERVE)
        if timeout <= 0.0:
            raise RuntimeError('mission deadline reached before checkpoint lookup')
        rospy.wait_for_service('/mission/get_checkpoints', timeout=timeout)
        response = self._checkpoints()
        rospy.loginfo('get_checkpoints: success=%s message=%s', response.success, response.message)
        if not response.success:
            raise RuntimeError('checkpoint service failed: %s' % response.message)

        payload = json.loads(response.message)
        raw_checkpoints = payload.get('checkpoints', payload.get('Checkpoints'))
        if not isinstance(raw_checkpoints, list) or not raw_checkpoints:
            raise ValueError('checkpoint response contains no checkpoints')

        targets = [self._parse_checkpoint(item) for item in raw_checkpoints
                   if isinstance(item, dict)]
        if not targets:
            raise ValueError('checkpoint response contains no valid checkpoint objects')

        targets.sort(key=lambda target: target['checkpoint_id'])
        ids = [target['checkpoint_id'] for target in targets]
        if len(ids) != len(set(ids)):
            raise ValueError('checkpoint response contains duplicate checkpoint IDs')
        goalpoint_id = payload.get('goalpoint_id')
        if goalpoint_id is not None:
            goalpoint_id = int(goalpoint_id)
        route = self._plan_short_route(targets, goalpoint_id)
        expected_ids = sorted(ids)
        route_ids = [item['checkpoint_id'] for item in route]
        if sorted(route_ids) != expected_ids or len(route_ids) != len(set(route_ids)):
            rospy.logerr('Route planner returned an incomplete route; falling back to checkpoint ID order')
            route = sorted(targets, key=lambda target: target['checkpoint_id'])
            if goalpoint_id is not None:
                route = [item for item in route if item['checkpoint_id'] != goalpoint_id] + [
                    item for item in route if item['checkpoint_id'] == goalpoint_id]
        rospy.loginfo('Checkpoint route contains all %d points: %s', len(route),
                      [item['checkpoint_id'] for item in route])
        return route

    def _callback_navigation(self, message):
        position = message.pose.pose.position
        coordinates = (position.x, position.y, position.z)
        if not all(math.isfinite(value) for value in coordinates):
            return
        with self._state_lock:
            self._current_position = coordinates
            orientation = message.pose.pose.orientation
            self._current_orientation = (
                orientation.x, orientation.y, orientation.z, orientation.w)
            linear = message.twist.linear
            angular = message.twist.angular
            self._linear_speed = math.sqrt(linear.x ** 2 + linear.y ** 2 + linear.z ** 2)
            self._angular_speed = math.sqrt(angular.x ** 2 + angular.y ** 2 + angular.z ** 2)
            self._navigation_status = message.status.status

    @staticmethod
    def _normalize_quaternion(quaternion):
        norm = math.sqrt(sum(value * value for value in quaternion))
        if norm <= 1e-9:
            return [0.0, 0.0, 0.0, 1.0]
        return [value / norm for value in quaternion]

    @staticmethod
    def _unit_vector(vector):
        norm = math.sqrt(sum(value * value for value in vector))
        if norm <= 1e-9:
            return [0.0, 0.0, 0.0]
        return [value / norm for value in vector]

    @staticmethod
    def _rotate_vector(vector, quaternion):
        x, y, z, w = quaternion
        vx, vy, vz = vector
        return [
            (w*w + x*x - y*y - z*z)*vx + 2.0*(x*y - w*z)*vy + 2.0*(x*z + w*y)*vz,
            2.0*(x*y + w*z)*vx + (w*w - x*x + y*y - z*z)*vy + 2.0*(y*z - w*x)*vz,
            2.0*(x*z - w*y)*vx + 2.0*(y*z + w*x)*vy + (w*w - x*x - y*y + z*z)*vz,
        ]

    @staticmethod
    def _vector_angle_deg(left, right):
        dot = max(-1.0, min(1.0, sum(a * b for a, b in zip(left, right))))
        return math.degrees(math.acos(dot))

    @staticmethod
    def _twist_angle_deg(quaternion, axis):
        x, y, z, w = quaternion
        if w < 0.0:
            x, y, z, w = -x, -y, -z, -w
        projection = x * axis[0] + y * axis[1] + z * axis[2]
        return math.degrees(2.0 * math.atan2(projection, w))

    @staticmethod
    def _band_level(value, bands):
        for threshold, level in bands:
            if value <= threshold:
                return level
        return 0

    def _estimate_checkpoint_score(self, checkpoint):
        """Mirror the local judge's position, camera-centering and roll checks."""
        with self._state_lock:
            position = self._current_position
            quaternion = self._current_orientation
        if position is None or quaternion is None:
            return None
        quaternion = self._normalize_quaternion(quaternion)

        position_error = math.sqrt(sum(
            (position[axis] - checkpoint['position'][axis]) ** 2 for axis in range(3)))
        measurements = [('position', position_error, checkpoint['distance_bands'])]
        if checkpoint['marker_position'] is not None and self._sim_mode != 'beginners':
            view_axis = self._unit_vector([
                checkpoint['marker_position'][axis] - position[axis] for axis in range(3)])
            camera_forward = self._unit_vector(self._rotate_vector([1.0, 0.0, 0.0], quaternion))
            centering = self._vector_angle_deg(camera_forward, view_axis)
            measurements.append(('centering', centering, checkpoint['centering_bands']))
            if checkpoint['roll_bands']:
                actual_roll = self._twist_angle_deg(quaternion, view_axis)
                target_roll = self._twist_angle_deg(checkpoint['quaternion'], view_axis)
                roll_error = abs((actual_roll - target_roll + 180.0) % 360.0 - 180.0)
                measurements.append(('roll', roll_error, checkpoint['roll_bands']))

        measured = [(name, value, bands, self._band_level(value, bands))
                    for name, value, bands in measurements if bands]
        if not measured:
            return None
        levels = [item[3] for item in measured]
        best_level = min(item[2][0][1] for item in measured)
        return {
            'level': 0 if any(level == 0 for level in levels) else min(levels),
            'best_level': best_level,
            'criteria': {name: {'error': value, 'level': level, 'bands': bands}
                         for name, value, bands, level in measured},
        }

    def _leg_time(self, left_position, left_orientation, checkpoint):
        distance = math.sqrt(sum(
            (left_position[axis] - checkpoint['position'][axis]) ** 2 for axis in range(3)))
        dot = abs(sum(left_orientation[index] * checkpoint['quaternion'][index]
                      for index in range(4)))
        angle = 2.0 * math.acos(min(1.0, dot))
        return max(distance / self.ROUTE_LINEAR_SPEED,
                   angle / self.ROUTE_ANGULAR_SPEED) + self.ROUTE_SETTLE_TIME

    def _estimate_route_time(self, checkpoints):
        with self._state_lock:
            position = self._current_position
            orientation = self._current_orientation
        if position is None:
            return float('inf')
        orientation = orientation or [0.0, 0.0, 0.0, 1.0]
        total = 0.0
        for checkpoint in checkpoints:
            total += self._leg_time(position, orientation, checkpoint)
            position = checkpoint['position']
            orientation = checkpoint['quaternion']
        return total

    def _move_timeout_for_route(self, route):
        if not route:
            return 0.0
        estimated = self._estimate_route_time(route)
        event_reserve = len(route) * self.CHECKPOINT_EVENT_RESERVE
        move_budget = self._remaining_time() - self.FINISH_RESERVE - event_reserve
        if move_budget <= 0.0:
            return 0.0
        with self._state_lock:
            position = self._current_position
            orientation = self._current_orientation
        if position is None or not math.isfinite(estimated) or estimated <= 0.0:
            return min(self.MOVE_TIMEOUT, move_budget)
        orientation = orientation or [0.0, 0.0, 0.0, 1.0]
        first_leg = self._leg_time(position, orientation, route[0])
        allocation = move_budget * first_leg / estimated * self.MOVE_TIMEOUT_SCALE
        allocation = min(move_budget, max(self.MIN_MOVE_TIMEOUT, allocation))
        return min(self.MOVE_TIMEOUT, allocation)

    def _score_retry_is_affordable(self, checkpoint, remaining_route):
        estimate = self._estimate_checkpoint_score(checkpoint)
        if estimate is None or estimate['level'] >= estimate['best_level']:
            return False, estimate

        # Avoid repeating a clearly bad approach. Retry only near the outer scoring
        # margins, where tracking correction can plausibly improve the result.
        for criterion in estimate['criteria'].values():
            bands = criterion['bands']
            if bands and criterion['error'] > bands[-1][0] * 1.25:
                return False, estimate

        route_time = self._estimate_route_time(remaining_route)
        with self._state_lock:
            position = self._current_position
            orientation = self._current_orientation
        if position is None:
            return False, estimate
        orientation = orientation or [0.0, 0.0, 0.0, 1.0]
        retry_time = min(15.0, max(self.MIN_MOVE_TIMEOUT,
                                   self._leg_time(position, orientation, checkpoint)))
        reserved = (self.FINISH_RESERVE + self.SCORE_RETRY_SLACK +
                    (len(remaining_route) + 1) * self.CHECKPOINT_EVENT_RESERVE +
                    route_time * 1.15 + retry_time * self.MOVE_TIMEOUT_SCALE)
        return self._remaining_time() > reserved, estimate

    def _wait_until_stable(self):
        """Give residual motion a short chance to settle before scoring a pass."""
        deadline = time.monotonic() + min(
            self.STABLE_WAIT_TIMEOUT,
            self._remaining_time() - self.FINISH_RESERVE)
        stable_since = None
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            with self._state_lock:
                linear_speed = self._linear_speed
                angular_speed = self._angular_speed
            stable = (linear_speed is not None and angular_speed is not None and
                      linear_speed <= self.STABLE_LINEAR_SPEED and
                      angular_speed <= self.STABLE_ANGULAR_SPEED)
            now = time.monotonic()
            if stable:
                if stable_since is None:
                    stable_since = now
                elif now - stable_since >= self.STABLE_HOLD_TIME:
                    return True
            else:
                stable_since = None
            time.sleep(0.05)

        rospy.logwarn('Robot did not fully settle before checkpoint evaluation; evaluating current pose')
        return False

    def _wait_for_navigation(self):
        """Wait for a usable pose before starting the scored mission clock."""
        deadline = time.monotonic() + self.NAVIGATION_STARTUP_TIMEOUT
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            with self._state_lock:
                ready = (self._current_position is not None and
                         self._navigation_status in self.READY_NAVIGATION_STATES)
            if ready:
                rospy.loginfo('Navigation is ready; starting mission')
                return True
            time.sleep(0.1)
        rospy.logerr('Navigation did not become ready before mission start')
        return False

    def _plan_short_route(self, checkpoints, goalpoint_id=None):
        """Minimize estimated movement time while visiting every checkpoint once."""
        with self._state_lock:
            current_position = self._current_position
            current_orientation = self._current_orientation

        goal = next((item for item in checkpoints
                     if item['checkpoint_id'] == goalpoint_id), None)
        remaining = [item for item in checkpoints if item is not goal]
        if goalpoint_id is not None and goal is None:
            rospy.logwarn('Goal checkpoint %d is missing from the checkpoint list', goalpoint_id)

        def leg_time(left_position, left_orientation, right_position, right_orientation):
            distance = math.sqrt(sum(
                (left_position[axis] - right_position[axis]) ** 2
                for axis in range(3)))
            dot = abs(sum(left_orientation[index] * right_orientation[index]
                          for index in range(4)))
            angle = 2.0 * math.acos(min(1.0, dot))
            return max(distance / self.ROUTE_LINEAR_SPEED,
                       angle / self.ROUTE_ANGULAR_SPEED) + self.ROUTE_SETTLE_TIME

        if not remaining:
            route = []
        elif current_position is None:
            rospy.logwarn('Navigation pose not ready; visiting checkpoints by ID')
            route = sorted(remaining, key=lambda item: item['checkpoint_id'])
        elif len(remaining) <= 15:
            # Estimate each leg by the slower of translation and rotation. This
            # makes the route account for camera/body reorientation as well as distance.
            count = len(remaining)
            start_orientation = current_orientation or [0.0, 0.0, 0.0, 1.0]
            start_costs = [leg_time(current_position, start_orientation,
                                    item['position'], item['quaternion'])
                           for item in remaining]
            leg_costs = [[leg_time(left['position'], left['quaternion'],
                                   right['position'], right['quaternion'])
                          for right in remaining] for left in remaining]
            costs = {}
            parents = {}
            for index in range(count):
                mask = 1 << index
                costs[(mask, index)] = start_costs[index]
                parents[(mask, index)] = None

            for mask in range(1, 1 << count):
                for last in range(count):
                    state = (mask, last)
                    current_cost = costs.get(state)
                    if current_cost is None:
                        continue
                    for next_index in range(count):
                        next_bit = 1 << next_index
                        if mask & next_bit:
                            continue
                        next_state = (mask | next_bit, next_index)
                        next_cost = current_cost + leg_costs[last][next_index]
                        if next_cost < costs.get(next_state, float('inf')):
                            costs[next_state] = next_cost
                            parents[next_state] = last

            full_mask = (1 << count) - 1
            last = min(
                range(count),
                key=lambda index: costs[(full_mask, index)] + (
                    leg_time(remaining[index]['position'], remaining[index]['quaternion'],
                             goal['position'], goal['quaternion']) if goal is not None else 0.0))
            order = []
            mask = full_mask
            while last is not None:
                order.append(last)
                previous = parents[(mask, last)]
                mask ^= 1 << last
                last = previous
            route = [remaining[index] for index in reversed(order)]
        else:
            # Guard against unexpectedly large custom missions.
            route = []
            while remaining:
                orientation = current_orientation or [0.0, 0.0, 0.0, 1.0]
                next_checkpoint = min(remaining, key=lambda item: leg_time(
                    current_position, orientation, item['position'], item['quaternion']))
                route.append(next_checkpoint)
                remaining.remove(next_checkpoint)
                current_position = next_checkpoint['position']
                current_orientation = next_checkpoint['quaternion']

        if goal is not None:
            route.append(goal)

        rospy.loginfo('Short route (%d checkpoints): %s', len(route),
                      [item['checkpoint_id'] for item in route])
        return route

    def _move_to_checkpoint(self, checkpoint, timeout=None):
        checkpoint_id = checkpoint['checkpoint_id']
        timeout = min(self.MOVE_TIMEOUT,
                      timeout if timeout is not None else self.MOVE_TIMEOUT,
                      self._remaining_time() - self.FINISH_RESERVE)
        if timeout <= 0.0:
            return False
        if not self._wait_for_server('/ctl/command', self._command_client.wait_for_server,
                                     reserve=self.FINISH_RESERVE,
                                     max_wait=self.CHECKPOINT_EVENT_RESERVE):
            return False

        target = PoseStamped()
        target.header.stamp = rospy.Time.now()
        target.header.frame_id = 'iss_body'
        target.pose.position.x, target.pose.position.y, target.pose.position.z = checkpoint['position']
        (target.pose.orientation.x, target.pose.orientation.y,
         target.pose.orientation.z, target.pose.orientation.w) = checkpoint['quaternion']
        with self._state_lock:
            current = self._current_orientation
            if current is not None and sum(current[i] * checkpoint['quaternion'][i]
                                           for i in range(4)) < 0.0:
                target.pose.orientation.x *= -1.0
                target.pose.orientation.y *= -1.0
                target.pose.orientation.z *= -1.0
                target.pose.orientation.w *= -1.0
            self._action_active = True
            self._command_safe = False

        goal = CtlCommandGoal()
        goal.target = target
        goal.type.type = CtlStatusType.MOVE_TO_ABSOLUTE_TARGET
        rospy.loginfo('Moving robot to checkpoint %d while aiming camera at marker',
                      checkpoint_id)
        self._command_client.send_goal(goal)
        timeout = min(self.MOVE_TIMEOUT, timeout,
                      self._remaining_time() - self.FINISH_RESERVE)
        with self._state_lock:
            stop_requested = self._stop_requested
        try:
            if stop_requested or timeout <= 0.0 or not self._command_client.wait_for_result(
                    rospy.Duration(timeout)):
                rospy.logerr('Movement to checkpoint %d timed out or was stopped', checkpoint_id)
                self._command_client.cancel_goal()
                cancel_timeout = min(2.0, self._remaining_time() - self.FINISH_RESERVE)
                cancelled = (cancel_timeout > 0.0 and self._command_client.wait_for_result(
                    rospy.Duration(cancel_timeout)))
                with self._state_lock:
                    self._command_safe = cancelled
                if not cancelled:
                    rospy.logerr('Movement cancellation is still pending; stopping route attempts')
                return False
            with self._state_lock:
                self._command_safe = True
            result = self._command_client.get_result()
            success = result is not None and result.type == CtlCommandResult.TERMINATE_SUCCESS
            if not success:
                rospy.logerr('Controller did not reach checkpoint %d successfully', checkpoint_id)
            return success
        finally:
            with self._state_lock:
                self._action_active = False

    def _notify_checkpoint_passed(self, checkpoint_id):
        if not self._wait_for_server('/event/checkpoint_passed', self._checkpoint_client.wait_for_server,
                                     reserve=self.FINISH_RESERVE,
                                     max_wait=self.CHECKPOINT_EVENT_RESERVE):
            return False
        goal = CheckpointPassedGoal(checkpoint_id=checkpoint_id)
        with self._state_lock:
            self._checkpoint_safe = False
        self._checkpoint_client.send_goal(goal)
        timeout = min(self.CHECKPOINT_TIMEOUT, self.CHECKPOINT_EVENT_RESERVE,
                      self._remaining_time() - self.FINISH_RESERVE)
        if timeout <= 0.0 or not self._checkpoint_client.wait_for_result(rospy.Duration(timeout)):
            rospy.logerr('Checkpoint evaluation timed out for checkpoint %d', checkpoint_id)
            self._checkpoint_client.cancel_goal()
            cancel_timeout = min(2.0, self._remaining_time() - self.FINISH_RESERVE)
            cancelled = (cancel_timeout > 0.0 and self._checkpoint_client.wait_for_result(
                rospy.Duration(cancel_timeout)))
            with self._state_lock:
                self._checkpoint_safe = cancelled
            return False
        with self._state_lock:
            self._checkpoint_safe = True
        result = self._checkpoint_client.get_result()
        if result is None:
            rospy.logerr('Checkpoint %d returned no result', checkpoint_id)
            return False
        # A low score is still a completed checkpoint event. Keep going so one
        # imperfect pass does not prevent scoring the remaining checkpoints.
        rospy.loginfo('Checkpoint %d event accepted=%s message=%s',
                      checkpoint_id, result.success, result.message)
        return True

    def _run_mission(self):
        if not self._wait_for_navigation():
            raise RuntimeError('navigation is not ready')
        if not self._wait_for_server('/ctl/command', self._command_client.wait_for_server,
                                     reserve=self.FINISH_RESERVE):
            raise RuntimeError('movement controller is unavailable')
        if not self._wait_for_server('/event/checkpoint_passed',
                                     self._checkpoint_client.wait_for_server,
                                     reserve=self.FINISH_RESERVE):
            raise RuntimeError('checkpoint evaluator is unavailable')

        # Start the five-minute budget with the simulator's mission-start event.
        self._mission_started_at = time.monotonic()
        if not self._notify_mission_start():
            raise RuntimeError('mission start was rejected')

        checkpoints = self._get_checkpoint_targets()
        rospy.loginfo('Route estimate=%.1f s model=%.3f m/s %.3f rad/s settle=%.1f s; '
                      'move scale=%.2f timeout=[%.1f, %.1f] s; retries move=%d score=%d slack=%.1f s; '
                      'event reserve=%.1f s finish reserve=%.1f s; settle thresholds=%.3f m/s %.3f rad/s '
                      'hold=%.2f s wait=%.2f s',
                      self._estimate_route_time(checkpoints), self.ROUTE_LINEAR_SPEED,
                      self.ROUTE_ANGULAR_SPEED, self.ROUTE_SETTLE_TIME,
                      self.MOVE_TIMEOUT_SCALE, self.MIN_MOVE_TIMEOUT, self.MOVE_TIMEOUT,
                      self.MAX_MOVE_RETRIES, self.MAX_SCORE_CORRECTIONS, self.SCORE_RETRY_SLACK,
                      self.CHECKPOINT_EVENT_RESERVE, self.FINISH_RESERVE,
                      self.STABLE_LINEAR_SPEED, self.STABLE_ANGULAR_SPEED,
                      self.STABLE_HOLD_TIME, self.STABLE_WAIT_TIMEOUT)
        attempted = []
        failed = []
        for index, checkpoint in enumerate(checkpoints):
            route_remaining = checkpoints[index:]
            if self._remaining_time() <= self.FINISH_RESERVE:
                rospy.logerr('Mission time is nearly exhausted; remaining checkpoints cannot be reached')
                failed.extend(item['checkpoint_id'] for item in checkpoints
                              if item['checkpoint_id'] not in attempted and
                              item['checkpoint_id'] not in failed)
                break
            if rospy.is_shutdown():
                return False
            checkpoint_id = checkpoint['checkpoint_id']
            attempted.append(checkpoint_id)
            move_timeout = self._move_timeout_for_route(route_remaining)
            if move_timeout <= 0.0:
                rospy.logerr('No movement budget remains for checkpoint %d', checkpoint_id)
                failed.append(checkpoint_id)
                failed.extend(item['checkpoint_id'] for item in checkpoints[index + 1:])
                break
            leg_started_at = time.monotonic()
            movement_ok = self._move_to_checkpoint(checkpoint, move_timeout)
            rospy.loginfo('Leg to %d took %.1f s (ok=%s timeout=%.1f)',
                          checkpoint_id, time.monotonic() - leg_started_at,
                          movement_ok, move_timeout)
            if not movement_ok:
                rospy.logwarn('First movement attempt failed for checkpoint %d', checkpoint_id)
                next_route = checkpoints[index + 1:]
                next_route_time = self._estimate_route_time(next_route)
                retry_reserve = (self.FINISH_RESERVE + self.SCORE_RETRY_SLACK +
                                 len(route_remaining) * self.CHECKPOINT_EVENT_RESERVE +
                                 next_route_time * 1.15)
                with self._state_lock:
                    command_safe = self._command_safe
                if (self.MAX_MOVE_RETRIES > 0 and command_safe and
                        self._remaining_time() > retry_reserve + self.MIN_MOVE_TIMEOUT):
                    with self._state_lock:
                        current_position = self._current_position
                        current_orientation = self._current_orientation
                    retry_estimate = self._leg_time(
                        current_position, current_orientation or [0.0, 0.0, 0.0, 1.0], checkpoint)
                    retry_budget = self._remaining_time() - retry_reserve
                    retry_timeout = min(self.MOVE_TIMEOUT, retry_budget,
                                        max(self.MIN_MOVE_TIMEOUT,
                                            retry_estimate * self.MOVE_TIMEOUT_SCALE))
                    movement_ok = self._move_to_checkpoint(checkpoint, retry_timeout)
                if not movement_ok:
                    rospy.logerr('Could not reach checkpoint %d; continuing route',
                                 checkpoint_id)
                    failed.append(checkpoint_id)
                    with self._state_lock:
                        command_safe = self._command_safe
                    if not command_safe:
                        failed.extend(item['checkpoint_id'] for item in checkpoints
                                      if item['checkpoint_id'] not in attempted and
                                      item['checkpoint_id'] not in failed)
                        break
                    continue

            # Score locally using the same three criteria as the judge before sending
            # the one-shot checkpoint event. The event result itself only means accepted.
            self._wait_until_stable()
            score_retry_used = 0
            affordable, estimate = self._score_retry_is_affordable(
                checkpoint, checkpoints[index + 1:])
            if estimate is not None:
                rospy.loginfo('Checkpoint %d estimated level=%d/%d criteria=%s',
                              checkpoint_id, estimate['level'], estimate['best_level'],
                              estimate['criteria'])
            if score_retry_used < self.MAX_SCORE_CORRECTIONS and affordable:
                with self._state_lock:
                    current_position = self._current_position
                    current_orientation = self._current_orientation
                retry_estimate = self._leg_time(
                    current_position, current_orientation or [0.0, 0.0, 0.0, 1.0], checkpoint)
                retry_timeout = min(self.MOVE_TIMEOUT, max(self.MIN_MOVE_TIMEOUT,
                    min(15.0, retry_estimate) * self.MOVE_TIMEOUT_SCALE))
                if retry_timeout > 0.0:
                    rospy.loginfo('Score correction for checkpoint %d: repeating combined pose move',
                                  checkpoint_id)
                    if self._move_to_checkpoint(checkpoint, retry_timeout):
                        score_retry_used += 1
                        self._wait_until_stable()
                        estimate = self._estimate_checkpoint_score(checkpoint)
                        if estimate is not None:
                            rospy.loginfo('Checkpoint %d after correction estimated level=%d/%d criteria=%s',
                                          checkpoint_id, estimate['level'], estimate['best_level'],
                                          estimate['criteria'])
                    else:
                        rospy.logwarn('Score correction move failed for checkpoint %d', checkpoint_id)
                        with self._state_lock:
                            command_safe = self._command_safe
                        if not command_safe:
                            failed.append(checkpoint_id)
                            failed.extend(item['checkpoint_id'] for item in checkpoints[index + 1:])
                            break
                        self._wait_until_stable()
                        estimate = self._estimate_checkpoint_score(checkpoint)
            # The simulator evaluates position, camera centering, and attitude here.
            if not self._notify_checkpoint_passed(checkpoint_id):
                rospy.logerr('Could not submit checkpoint %d result; continuing route', checkpoint_id)
                failed.append(checkpoint_id)
                with self._state_lock:
                    checkpoint_safe = self._checkpoint_safe
                if not checkpoint_safe:
                    failed.extend(item['checkpoint_id'] for item in checkpoints[index + 1:])
                    break

        rospy.loginfo('Checkpoint attempts complete: attempted=%d failed=%s',
                      len(attempted), failed)

        if rospy.is_shutdown():
            return False
        return self._notify_mission_finished()

    def _callback_start(self, msg):
        with self._state_lock:
            if self._started:
                rospy.logwarn('Start request already handled')
                return
            self._started = True

        rospy.loginfo('Starting mission: %s', msg)
        try:
            if not self._run_mission():
                rospy.logerr('Mission did not finish successfully')
        except Exception as exc:
            rospy.logerr('Mission stopped: %s', exc)

    def _stop_processing(self, request):
        try:
            with self._state_lock:
                action_active = self._action_active
                self._stop_requested = True
            if action_active:
                self._command_client.cancel_goal()
            if self._checkpoint_client.get_state() in (0, 1, 6, 7):
                self._checkpoint_client.cancel_goal()
            rospy.loginfo('Stopped user mission processing')
            return StopProcessingUserNodeResponse(
                result=StopProcessingUserNodeResponse.SUCCESS)
        except Exception as exc:
            rospy.logerr('Could not stop mission processing: %s', exc)
            return StopProcessingUserNodeResponse(
                result=StopProcessingUserNodeResponse.ERROR)

    def run(self):
        rospy.spin()


if __name__ == '__main__':
    UserTemplate().run()
