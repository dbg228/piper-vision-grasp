#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
订阅视觉 3D 目标并发布一个末端位姿命令，用于让机械臂先移动到目标上方。
"""

import numpy as np
import rospy
from gazebo_msgs.msg import LinkStates, ModelStates
from geometry_msgs.msg import Point
from piper_msgs.msg import PosCmd
from piper_vision.msg import DetectionArray, Target3D
from tf.transformations import quaternion_matrix
from tf2_ros import Buffer, TransformListener, TransformException


class TargetPoseCommander:
    @staticmethod
    def parse_bool(value):
        if isinstance(value, bool):
            return value
        if isinstance(value, str):
            return value.strip().lower() in ('true', '1', 'yes', 'on')
        return bool(value)

    def __init__(self):
        rospy.init_node('target_pose_commander')

        self.source_topic = rospy.get_param('~source_topic', '/vision/target_3d')
        self.detection_topic = rospy.get_param('~detection_topic', '/vision/detections')
        self.command_topic = rospy.get_param('~command_topic', '/pin_pos_cmd')
        self.target_class = rospy.get_param('~target_class', 'salt')
        self.target_frame = rospy.get_param('~target_frame', 'base_link')
        self.min_confidence = float(rospy.get_param('~min_confidence', 0.10))
        self.use_gazebo_truth = self.parse_bool(rospy.get_param('~use_gazebo_truth', False))
        self.gazebo_model_name = rospy.get_param('~gazebo_model_name', '')
        self.gazebo_world_frame = rospy.get_param('~gazebo_world_frame', 'world')
        self.gazebo_base_link_name = rospy.get_param('~gazebo_base_link_name', 'arm::base_link')

        self.x_offset = float(rospy.get_param('~x_offset', 0.0))
        self.y_offset = float(rospy.get_param('~y_offset', 0.0))
        self.z_offset = float(rospy.get_param('~z_offset', 0.0))
        self.hover_offset_z = float(rospy.get_param('~hover_offset_z', 0.12))
        self.min_safe_z = float(rospy.get_param('~min_safe_z', 0.18))

        self.roll = float(rospy.get_param('~roll', 0.0))
        self.pitch = float(rospy.get_param('~pitch', 1.57))
        self.yaw = float(rospy.get_param('~yaw', 0.0))
        self.gripper = float(rospy.get_param('~gripper', 0.0))

        self.publish_repeat = int(rospy.get_param('~publish_repeat', 5))
        self.publish_rate = float(rospy.get_param('~publish_rate', 5.0))
        self.one_shot = self.parse_bool(rospy.get_param('~one_shot', True))

        self.sent_command = False
        self.latest_model_states = None
        self.latest_link_states = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer)
        self.cmd_pub = rospy.Publisher(self.command_topic, PosCmd, queue_size=1)
        if self.use_gazebo_truth:
            rospy.Subscriber('/gazebo/model_states', ModelStates, self.model_states_callback, queue_size=1)
            rospy.Subscriber('/gazebo/link_states', LinkStates, self.link_states_callback, queue_size=1)
            rospy.Subscriber(self.detection_topic, DetectionArray, self.detection_callback, queue_size=1)
        else:
            rospy.Subscriber(self.source_topic, Target3D, self.target_callback, queue_size=1)

        rospy.loginfo("Target Pose Commander started")
        rospy.loginfo("Source topic: %s", self.detection_topic if self.use_gazebo_truth else self.source_topic)
        rospy.loginfo("Command topic: %s", self.command_topic)
        rospy.loginfo("Target class: %s", self.target_class)
        rospy.loginfo("Target frame: %s", self.target_frame)
        rospy.loginfo("Use Gazebo truth: %s", self.use_gazebo_truth)

    def model_states_callback(self, msg):
        self.latest_model_states = msg

    def link_states_callback(self, msg):
        self.latest_link_states = msg

    def gazebo_model_candidates(self):
        if self.gazebo_model_name:
            return [self.gazebo_model_name]
        if self.target_class == 'eraser':
            return ['eraser', 'eraser_1']
        return [f'{self.target_class}_1', self.target_class]

    def world_point_to_gazebo_base(self, point_world):
        if self.latest_link_states is None:
            try:
                self.latest_link_states = rospy.wait_for_message(
                    '/gazebo/link_states',
                    LinkStates,
                    timeout=1.0,
                )
            except rospy.ROSException as exc:
                rospy.logwarn_throttle(2.0, "No Gazebo link states yet: %s", exc)
                return None

        if self.gazebo_base_link_name not in self.latest_link_states.name:
            rospy.logwarn_throttle(
                2.0,
                "Gazebo base link %s not found in /gazebo/link_states",
                self.gazebo_base_link_name,
            )
            return None

        idx = self.latest_link_states.name.index(self.gazebo_base_link_name)
        base_pose = self.latest_link_states.pose[idx]
        q = base_pose.orientation
        transform_base_to_world = quaternion_matrix([q.x, q.y, q.z, q.w])
        transform_base_to_world[0, 3] = base_pose.position.x
        transform_base_to_world[1, 3] = base_pose.position.y
        transform_base_to_world[2, 3] = base_pose.position.z

        point_world_vec = np.array([point_world.x, point_world.y, point_world.z, 1.0], dtype=float)
        point_base = np.linalg.inv(transform_base_to_world).dot(point_world_vec)
        return Point(x=float(point_base[0]), y=float(point_base[1]), z=float(point_base[2]))

    def get_gazebo_target_point(self):
        if self.latest_model_states is None:
            try:
                self.latest_model_states = rospy.wait_for_message(
                    '/gazebo/model_states',
                    ModelStates,
                    timeout=1.0,
                )
            except rospy.ROSException as exc:
                rospy.logwarn_throttle(2.0, "No Gazebo model states yet: %s", exc)
                return None

        for model_name in self.gazebo_model_candidates():
            if model_name not in self.latest_model_states.name:
                continue
            idx = self.latest_model_states.name.index(model_name)
            point_base = self.world_point_to_gazebo_base(self.latest_model_states.pose[idx].position)
            if point_base is not None:
                rospy.loginfo(
                    "Gazebo target %s in %s via %s: (%.3f, %.3f, %.3f)",
                    model_name,
                    self.target_frame,
                    self.gazebo_base_link_name,
                    point_base.x,
                    point_base.y,
                    point_base.z,
                )
            return point_base

        rospy.logwarn_throttle(
            2.0,
            "Target model not found. Tried: %s",
            ', '.join(self.gazebo_model_candidates()),
        )
        return None

    def transform_point(self, point_msg, source_frame):
        try:
            transform = self.tf_buffer.lookup_transform(
                self.target_frame,
                source_frame,
                rospy.Time(0),
                timeout=rospy.Duration(1.0),
            )
        except TransformException as exc:
            rospy.logwarn_throttle(2.0, "TF transform error: %s", exc)
            return None

        translation = transform.transform.translation
        rotation = transform.transform.rotation
        transform_matrix = quaternion_matrix([rotation.x, rotation.y, rotation.z, rotation.w])
        transform_matrix[0, 3] = translation.x
        transform_matrix[1, 3] = translation.y
        transform_matrix[2, 3] = translation.z

        point_vec = np.array([point_msg.x, point_msg.y, point_msg.z, 1.0], dtype=float)
        point_base = transform_matrix.dot(point_vec)
        return Point(x=float(point_base[0]), y=float(point_base[1]), z=float(point_base[2]))

    def publish_command(self, target_point_base):
        cmd = PosCmd()
        cmd.x = target_point_base.x + self.x_offset
        cmd.y = target_point_base.y + self.y_offset
        requested_z = target_point_base.z + self.z_offset + self.hover_offset_z
        cmd.z = max(requested_z, self.min_safe_z)
        cmd.roll = self.roll
        cmd.pitch = self.pitch
        cmd.yaw = self.yaw
        cmd.gripper = self.gripper
        cmd.mode1 = 0
        cmd.mode2 = 0

        rate = rospy.Rate(self.publish_rate)
        for _ in range(max(1, self.publish_repeat)):
            self.cmd_pub.publish(cmd)
            rate.sleep()

        rospy.loginfo(
            "Published target command in %s: (%.3f, %.3f, %.3f), rpy=(%.3f, %.3f, %.3f), requested_z=%.3f",
            self.target_frame,
            cmd.x,
            cmd.y,
            cmd.z,
            cmd.roll,
            cmd.pitch,
            cmd.yaw,
            requested_z,
        )

    def finish_one_shot(self):
        self.sent_command = True
        if self.one_shot:
            rospy.loginfo("One-shot command sent, shutting down target_pose_commander")
            rospy.signal_shutdown("one-shot command sent")

    def target_callback(self, msg):
        if self.one_shot and self.sent_command:
            return
        if msg.class_name != self.target_class:
            return
        if msg.confidence < self.min_confidence:
            rospy.loginfo_throttle(
                2.0,
                "Ignoring %s because confidence %.2f < %.2f",
                msg.class_name,
                msg.confidence,
                self.min_confidence,
            )
            return

        target_point_base = self.transform_point(msg.position, msg.header.frame_id)
        if target_point_base is None:
            return

        rospy.loginfo(
            "Target %s in %s: (%.3f, %.3f, %.3f), raw %s: (%.3f, %.3f, %.3f)",
            msg.class_name,
            self.target_frame,
            target_point_base.x,
            target_point_base.y,
            target_point_base.z,
            msg.header.frame_id,
            msg.position.x,
            msg.position.y,
            msg.position.z,
        )
        self.publish_command(target_point_base)
        self.finish_one_shot()

    def detection_callback(self, msg):
        if self.one_shot and self.sent_command:
            return

        candidates = [
            det for det in msg.detections
            if det.class_name == self.target_class and det.confidence >= self.min_confidence
        ]
        if not candidates:
            return

        best_detection = max(candidates, key=lambda det: det.confidence)
        rospy.loginfo(
            "Detected %s with confidence %.2f; using Gazebo model pose for target point",
            best_detection.class_name,
            best_detection.confidence,
        )
        target_point_base = self.get_gazebo_target_point()
        if target_point_base is None:
            return

        self.publish_command(target_point_base)
        self.finish_one_shot()


if __name__ == '__main__':
    try:
        TargetPoseCommander()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
