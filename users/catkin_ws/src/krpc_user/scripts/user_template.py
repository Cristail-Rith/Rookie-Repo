#!/usr/bin/python3
# -*- coding:utf-8 -*-
import json
import math
import rospy
import actionlib
from platform_msgs.msg import UserLogic
from platform_msgs.srv import StopProcessingUserNode, StopProcessingUserNodeResponse
from geometry_msgs.msg import PoseStamped
from krpc_ib2_msgs.srv import MissionStart, MissionFinished, CheckPoints
from krpc_ib2_msgs.msg import CheckpointPassedAction, CheckpointPassedGoal
from ib2_msgs.msg import CtlCommandAction, CtlCommandGoal, CtlCommandResult, CtlStatusType

# Optional IF examples. Uncomment only what your program uses.
# from std_msgs.msg import Time
# from platform_msgs.msg import UserNodeStatus
# from sensor_msgs.msg import Image
# from ib2_msgs.msg import Navigation
from ib2_msgs.msg import FanStatus, Navigation


class UserTemplate:

    def __init__(self):
        rospy.init_node('krpc_user')

        # Action client
        self.__command = actionlib.SimpleActionClient('/ctl/command', CtlCommandAction)
        self.__checkpoint_client = actionlib.SimpleActionClient('/event/checkpoint_passed', CheckpointPassedAction)

        # Service client
        self.__mission_start = rospy.ServiceProxy('/event/mission_start', MissionStart)
        self.__mission_finished = rospy.ServiceProxy('/event/mission_finished', MissionFinished)
        self.__checkpoints = rospy.ServiceProxy('/mission/get_checkpoints', CheckPoints)

        # Subscriber
        self.__subscriber_start = rospy.Subscriber('/ib2_user/start', UserLogic, self.__callback_start)  # DO NOT REMOVE THIS LINE

        self.__nav_position = None
        self.__subscriber_nav = rospy.Subscriber(
            '/sensor_fusion/navigation', Navigation, self.__callback_nav)

        # FanStatus reports the fan duty values. Int-Ball2 has eight fans.
        self.__subscriber_fans = rospy.Subscriber('/fan/status', FanStatus, self.__callback_fans)

        # Optional subscriber examples.
        # /sensor_fusion/navigation provides the current Int-Ball2 pose, velocity and acceleration.
        # self.__subscriber_nav = rospy.Subscriber('/sensor_fusion/navigation', Navigation, self.__callback_nav)
        # /camera_main/image_raw provides the main camera image.
        # self.__subscriber_camera = rospy.Subscriber('/camera_main/image_raw', Image, self.__callback_camera_image)

        # Service server
        self.__stop_processing_server = rospy.Service('/ib2_user/stop', StopProcessingUserNode, self.__stop_processing) # DO NOT REMOVE THIS LINE

        self.__started = False
        self.__action_active = False
        rospy.set_param('/ib2_user/ready', True) # DO NOT REMOVE THIS LINE

    def __notify_mission_start(self):
        rospy.wait_for_service('/event/mission_start')
        res = self.__mission_start()
        rospy.loginfo('mission_start result: success=%s message=%s', res.success, res.message)
        return res.success

    def __notify_mission_finished(self):
        rospy.wait_for_service('/event/mission_finished')
        res = self.__mission_finished()
        rospy.loginfo('mission_finished result: success=%s message=%s', res.success, res.message)
        return res.success

    def __notify_checkpoint_passed(self, checkpoint_id):
        rospy.loginfo('notify checkpoint_id=%d passed', checkpoint_id)
        self.__checkpoint_client.wait_for_server()
        goal = CheckpointPassedGoal()
        goal.checkpoint_id = checkpoint_id
        self.__checkpoint_client.send_goal(goal)
        while not rospy.is_shutdown():
            if self.__checkpoint_client.wait_for_result(rospy.Duration(0.2)):
                result = self.__checkpoint_client.get_result()
                rospy.loginfo('checkpoint_passed result: %s', result)
                return result.success
        if rospy.is_shutdown():
            self.__checkpoint_client.cancel_goal()
            rospy.logwarn('checkpoint_passed action cancelled by node shutdown')
        return False

    def __get_checkpoint_id(self, checkpoint):
        for key in ('checkpoint_id', 'checkpointid', 'id'):
            if key in checkpoint:
                return int(checkpoint[key])
        return None

    def __resolve_checkpoint_targets(self):
        rospy.wait_for_service('/mission/get_checkpoints')
        res = self.__checkpoints()
        rospy.loginfo('get_checkpoints result: success=%s message=%s', res.success, res.message)
        if not res.success:
            return []

        try:
            payload = json.loads(res.message)
            checkpoints = payload.get('checkpoints', payload.get('Checkpoints', []))
            if not checkpoints:
                rospy.logerr('No checkpoints found in payload')
                return []

            targets = []
            for checkpoint in checkpoints:
                if not isinstance(checkpoint, dict):
                    raise ValueError('checkpoint entry is not an object')
                checkpoint_id = self.__get_checkpoint_id(checkpoint)
                position = checkpoint.get('position')
                attitude = checkpoint.get('attitude')
                quaternion = attitude.get('quaternion') if isinstance(attitude, dict) else None
                if checkpoint_id is None or not isinstance(position, list) or len(position) < 3:
                    raise ValueError('checkpoint is missing a valid id or position')
                if not isinstance(quaternion, list) or len(quaternion) < 4:
                    raise ValueError('checkpoint %s is missing its target attitude' % checkpoint_id)

                target = {
                    'checkpoint_id': checkpoint_id,
                    'position': [float(position[i]) for i in range(3)],
                    'quaternion': [float(quaternion[i]) for i in range(4)],
                    'is_goal': checkpoint_id == int(payload.get('goalpoint_id', -1)),
                }
                score_bands = checkpoint.get('score_bands', [])
                radii = [float(band['radius']) for band in score_bands
                         if isinstance(band, dict) and 'radius' in band]
                target['acceptance_radius'] = max(radii) if radii else 0.3
                if not all(math.isfinite(value) for value in target['position'] + target['quaternion']):
                    raise ValueError('checkpoint %s contains a non-finite pose' % checkpoint_id)
                targets.append(target)

            if len({target['checkpoint_id'] for target in targets}) != len(targets):
                raise ValueError('duplicate checkpoint IDs in payload')
            if not any(target['is_goal'] for target in targets):
                raise ValueError('goal checkpoint is missing from payload')
            rospy.loginfo('loaded %d checkpoints: %s', len(targets),
                          [target['checkpoint_id'] for target in targets])
            return targets
        except Exception as e:
            rospy.logwarn('Failed to parse checkpoints payload: %s', e)
            return []

    def __move_to_checkpoint(self, checkpoint_target):
        position = checkpoint_target['position']
        quaternion = checkpoint_target['quaternion']
        rospy.loginfo(
            'moving to checkpoint_id=%d: x=%.3f y=%.3f z=%.3f qx=%.4f qy=%.4f qz=%.4f qw=%.4f',
            checkpoint_target['checkpoint_id'],
            position[0], position[1], position[2],
            quaternion[0], quaternion[1], quaternion[2], quaternion[3]
        )

        target = PoseStamped()
        target.pose.position.x = position[0]
        target.pose.position.y = position[1]
        target.pose.position.z = position[2]
        target.pose.orientation.x = quaternion[0]
        target.pose.orientation.y = quaternion[1]
        target.pose.orientation.z = quaternion[2]
        target.pose.orientation.w = quaternion[3]

        command_type = CtlStatusType(type=CtlStatusType.MOVE_TO_ABSOLUTE_TARGET)
        goal = CtlCommandGoal(target=target, type=command_type)
        self.__action_active = True
        try:
            self.__command.send_goal(goal)
            while not rospy.is_shutdown():
                if self.__command.wait_for_result(rospy.Duration(0.2)):
                    result = self.__command.get_result()
                    rospy.loginfo('move command result: %s', result)
                    return result.type == CtlCommandResult.TERMINATE_SUCCESS
            if rospy.is_shutdown():
                self.__command.cancel_goal()
                rospy.logwarn('move command cancelled by node shutdown')
            return False
        finally:
            self.__action_active = False

    def __callback_nav(self, data):
        p = data.pose.pose.position
        self.__nav_position = (p.x, p.y, p.z)

    def __wait_for_nav_position(self, timeout=5.0):
        deadline = rospy.get_time() + timeout
        rate = rospy.Rate(10)
        while not rospy.is_shutdown() and rospy.get_time() < deadline:
            if self.__nav_position is not None:
                return self.__nav_position
            rate.sleep()
        return None

    @staticmethod
    def __distance(a, b):
        return math.sqrt(sum((a[i] - b[i]) ** 2 for i in range(3)))

    def __plan_short_route(self, targets, start_position):
        # Exact shortest straight-line route through the checkpoints, with goal last.
        goal = next(target for target in targets if target['is_goal'])
        stops = [target for target in targets if not target['is_goal']]
        count = len(stops)
        if count == 0:
            return [goal], self.__distance(start_position, goal['position'])

        # Held-Karp dynamic programming is small for the 11 non-goal stops on Very Hard.
        costs = {}
        for i, target in enumerate(stops):
            costs[(1 << i, i)] = (self.__distance(start_position, target['position']), None)

        for mask in range(1, 1 << count):
            for last in range(count):
                state = costs.get((mask, last))
                if state is None:
                    continue
                current_cost = state[0]
                for nxt in range(count):
                    bit = 1 << nxt
                    if mask & bit:
                        continue
                    next_mask = mask | bit
                    candidate = current_cost + self.__distance(
                        stops[last]['position'], stops[nxt]['position'])
                    previous = costs.get((next_mask, nxt))
                    if previous is None or candidate < previous[0]:
                        costs[(next_mask, nxt)] = (candidate, last)

        full_mask = (1 << count) - 1
        best_last = min(
            range(count),
            key=lambda i: costs[(full_mask, i)][0] +
            self.__distance(stops[i]['position'], goal['position']))
        total_distance = costs[(full_mask, best_last)][0] + self.__distance(
            stops[best_last]['position'], goal['position'])

        order = []
        mask = full_mask
        last = best_last
        while last is not None:
            order.append(last)
            previous = costs[(mask, last)][1]
            mask ^= 1 << last
            last = previous
        order.reverse()
        route = [stops[i] for i in order] + [goal]
        return route, total_distance

    def __wait_until_near_checkpoint(self, target, timeout=5.0):
        deadline = rospy.get_time() + timeout
        radius = target['acceptance_radius']
        rate = rospy.Rate(10)
        while not rospy.is_shutdown() and rospy.get_time() < deadline:
            position = self.__nav_position
            if position is not None:
                distance = self.__distance(position, target['position'])
                if distance <= radius:
                    rospy.loginfo('checkpoint %d distance %.3f m (limit %.3f m)',
                                  target['checkpoint_id'], distance, radius)
                    return True
            rate.sleep()
        return False

    def __run_user_flow(self, msg):
        try:
            if not self.__notify_mission_start():
                return

            # USER EDIT AREA: define route planning and game-specific flow here.
            # ***********************************************
            checkpoint_targets = self.__resolve_checkpoint_targets()
            if not checkpoint_targets:
                rospy.logerr('Cannot start route without valid checkpoint data')
                return
            current_position = self.__wait_for_nav_position()
            if current_position is None:
                rospy.logerr('Navigation data unavailable; cannot plan checkpoint route')
                return
            checkpoint_targets, route_distance = self.__plan_short_route(
                checkpoint_targets, current_position)
            rospy.loginfo('shortest straight-line route: %s; estimated distance %.2f m',
                          [target['checkpoint_id'] for target in checkpoint_targets], route_distance)
            for checkpoint_target in checkpoint_targets:
                checkpoint_id = checkpoint_target['checkpoint_id']
                if rospy.is_shutdown():
                    return
                if not self.__move_to_checkpoint(checkpoint_target):
                    rospy.logerr('Movement to checkpoint %d failed; stopping route', checkpoint_id)
                    return
                if not self.__wait_until_near_checkpoint(checkpoint_target):
                    rospy.logerr('Checkpoint %d is outside its position limit; stopping route', checkpoint_id)
                    return
                if not self.__notify_checkpoint_passed(checkpoint_id):
                    rospy.logerr('Checkpoint %d was not accepted; stopping route', checkpoint_id)
                    return
            # ***********************************************

            if not rospy.is_shutdown():
                self.__notify_mission_finished()
        except Exception as exc:
            rospy.logerr('user flow failed: %s', exc)

    def __callback_start(self, msg):
        if self.__started:
            rospy.logwarn('start callback is already processed')
            return
        self.__started = True

        rospy.loginfo('start %s', msg)
        self.__run_user_flow(msg)

    # Optional subscriber callback examples.
    # def __callback_nav(self, data):
    #     position = data.pose.pose.position
    #     orientation = data.pose.pose.orientation
    #     rospy.loginfo('current pose: x=%.3f y=%.3f z=%.3f qx=%.4f qy=%.4f qz=%.4f qw=%.4f',
    #                   position.x, position.y, position.z,
    #                   orientation.x, orientation.y, orientation.z, orientation.w)
    #
    # def __callback_camera_image(self, data):
    #     rospy.loginfo('camera image: width=%d height=%d encoding=%s',
    #                   data.width, data.height, data.encoding)

    def __callback_fans(self, data):
        duties = list(data.duty.data)
        if len(duties) != 8:
            rospy.logwarn('fan status has %d duty values; expected 8', len(duties))
        if any(not math.isfinite(value) for value in duties):
            rospy.logwarn('fan status contains a non-finite duty value: %s', duties)
        rospy.loginfo('fan duty values (fan1..fan%d): %s', len(duties), duties)

    def __stop_processing(self, request):
        try:
            if self.__action_active:
                self.__command.cancel_goal()
            rospy.loginfo('finish processing')
            return StopProcessingUserNodeResponse(result=StopProcessingUserNodeResponse.SUCCESS)
        except Exception as exc:
            rospy.logerr('stop processing failed: %s', exc)
            return StopProcessingUserNodeResponse(result=StopProcessingUserNodeResponse.ERROR)

    def run(self):
        rospy.spin()


if __name__ == '__main__':
    UserTemplate().run()
