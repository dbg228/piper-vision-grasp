#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Compare the vision-estimated 3D target against Gazebo ground truth so camera
extrinsics can be tuned with direct numeric feedback.
"""

from collections import deque

import numpy as np
import rospy
from gazebo_msgs.msg import LinkStates, ModelStates
from geometry_msgs.msg import Point
from piper_vision.msg import Target3D
from tf.transformations import euler_from_matrix, quaternion_matrix
from tf2_ros import Buffer, TransformException, TransformListener


class VisionTargetDebugger:
    def __init__(self):
        rospy.init_node("vision_target_debugger", anonymous=False)

        self.target_topic = rospy.get_param("~target_topic", "/vision/target_3d")
        self.target_class = rospy.get_param("~target_class", "salt")
        self.target_frame = rospy.get_param("~target_frame", "base_link")
        self.min_confidence = float(rospy.get_param("~min_confidence", 0.10))
        self.sample_max_age = float(rospy.get_param("~sample_max_age", 1.0))
        self.stable_sample_count = int(rospy.get_param("~stable_sample_count", 5))
        self.stable_position_tolerance = float(
            rospy.get_param("~stable_position_tolerance", 0.02)
        )
        self.use_latest_sample = bool(rospy.get_param("~use_latest_sample", False))
        self.report_rate = float(rospy.get_param("~report_rate", 1.0))

        self.gazebo_model_name = rospy.get_param("~gazebo_model_name", "")
        self.gazebo_base_link_name = rospy.get_param("~gazebo_base_link_name", "arm::base_link")
        self.camera_parent_frame = rospy.get_param("~camera_parent_frame", "gripper_base")

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer)
        self.latest_model_states = None
        self.latest_link_states = None
        self.samples = deque(maxlen=max(self.stable_sample_count * 4, 20))

        rospy.Subscriber(self.target_topic, Target3D, self.target_callback, queue_size=1)
        rospy.Subscriber("/gazebo/model_states", ModelStates, self.model_states_callback, queue_size=1)
        rospy.Subscriber("/gazebo/link_states", LinkStates, self.link_states_callback, queue_size=1)

        rospy.loginfo("Vision Target Debugger started")
        rospy.loginfo("Target topic: %s", self.target_topic)
        rospy.loginfo("Target class: %s", self.target_class)
        rospy.loginfo("Target frame: %s", self.target_frame)
        rospy.loginfo("Camera parent frame: %s", self.camera_parent_frame)

    def model_states_callback(self, msg):
        self.latest_model_states = msg

    def link_states_callback(self, msg):
        self.latest_link_states = msg

    def gazebo_model_candidates(self):
        if self.gazebo_model_name:
            return [self.gazebo_model_name]
        if self.target_class == "eraser":
            return ["eraser", "eraser_1"]
        return ["{}_1".format(self.target_class), self.target_class]

    def lookup_transform_matrix(self, target_frame, source_frame, timeout_sec=1.0):
        try:
            transform = self.tf_buffer.lookup_transform(
                target_frame,
                source_frame,
                rospy.Time(0),
                timeout=rospy.Duration(timeout_sec),
            )
        except TransformException as exc:
            rospy.logwarn_throttle(
                2.0,
                "TF lookup %s <- %s failed: %s",
                target_frame,
                source_frame,
                exc,
            )
            return None

        translation = transform.transform.translation
        rotation = transform.transform.rotation
        transform_matrix = quaternion_matrix([rotation.x, rotation.y, rotation.z, rotation.w])
        transform_matrix[0, 3] = translation.x
        transform_matrix[1, 3] = translation.y
        transform_matrix[2, 3] = translation.z
        return transform_matrix

    def transform_point(self, point_msg, source_frame, target_frame):
        transform_matrix = self.lookup_transform_matrix(target_frame, source_frame)
        if transform_matrix is None:
            return None

        point_vec = np.array([point_msg.x, point_msg.y, point_msg.z, 1.0], dtype=float)
        point_target = transform_matrix.dot(point_vec)
        return Point(
            x=float(point_target[0]),
            y=float(point_target[1]),
            z=float(point_target[2]),
        )

    def world_point_to_gazebo_base(self, point_world):
        if self.latest_link_states is None:
            try:
                self.latest_link_states = rospy.wait_for_message(
                    "/gazebo/link_states",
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

    def truth_point_in_target_frame(self):
        if self.latest_model_states is None:
            try:
                self.latest_model_states = rospy.wait_for_message(
                    "/gazebo/model_states",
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
            if point_base is None:
                return None
            if self.target_frame == "base_link":
                return point_base
            return self.transform_point(point_base, "base_link", self.target_frame)

        rospy.logwarn_throttle(
            2.0,
            "Target model not found. Tried: %s",
            ", ".join(self.gazebo_model_candidates()),
        )
        return None

    def target_callback(self, msg):
        if msg.class_name != self.target_class or msg.confidence < self.min_confidence:
            return

        target_point = self.transform_point(msg.position, msg.header.frame_id, self.target_frame)
        if target_point is None:
            return

        self.samples.append(
            {
                "stamp": rospy.Time.now().to_sec(),
                "source_frame": msg.header.frame_id,
                "raw": np.array([msg.position.x, msg.position.y, msg.position.z], dtype=float),
                "target": np.array([target_point.x, target_point.y, target_point.z], dtype=float),
            }
        )

    def get_stable_estimate(self):
        now = rospy.Time.now().to_sec()
        recent = [sample for sample in self.samples if now - sample["stamp"] <= self.sample_max_age]
        if len(recent) < self.stable_sample_count:
            return None

        candidate_samples = recent[-self.stable_sample_count:]
        target_points = np.array([sample["target"] for sample in candidate_samples], dtype=float)
        median_target = np.median(target_points, axis=0)
        deviations = np.linalg.norm(target_points - median_target, axis=1)
        if np.max(deviations) > self.stable_position_tolerance:
            return None

        raw_points = np.array([sample["raw"] for sample in candidate_samples], dtype=float)
        median_raw = np.median(raw_points, axis=0)
        return {
            "source_frame": candidate_samples[-1]["source_frame"],
            "raw": median_raw,
            "target": median_target,
        }

    def get_latest_estimate(self):
        now = rospy.Time.now().to_sec()
        recent = [sample for sample in self.samples if now - sample["stamp"] <= self.sample_max_age]
        if not recent:
            return None

        latest = recent[-1]
        return {
            "source_frame": latest["source_frame"],
            "raw": latest["raw"],
            "target": latest["target"],
        }

    def get_mount_transform(self, source_frame):
        transform_matrix = self.lookup_transform_matrix(self.camera_parent_frame, source_frame)
        if transform_matrix is None:
            return None

        translation = transform_matrix[:3, 3]
        rpy = euler_from_matrix(transform_matrix)
        return translation, rpy

    def approximate_mount_translation_correction(self, error_target):
        transform_matrix = self.lookup_transform_matrix(self.camera_parent_frame, self.target_frame)
        if transform_matrix is None:
            return None

        rotation_target_to_parent = transform_matrix[:3, :3]
        return rotation_target_to_parent.dot(-error_target)

    @staticmethod
    def fmt_point(vec):
        return "({:.3f}, {:.3f}, {:.3f})".format(vec[0], vec[1], vec[2])

    def report(self):
        estimate = self.get_latest_estimate() if self.use_latest_sample else self.get_stable_estimate()
        if estimate is None:
            if self.use_latest_sample:
                rospy.loginfo_throttle(
                    2.0,
                    "Waiting for a recent %s sample on %s",
                    self.target_class,
                    self.target_topic,
                )
            else:
                rospy.loginfo_throttle(
                    2.0,
                    "Waiting for %d stable %s samples on %s",
                    self.stable_sample_count,
                    self.target_class,
                    self.target_topic,
                )
            return

        truth_point = self.truth_point_in_target_frame()
        if truth_point is None:
            return

        target_vec = estimate["target"]
        truth_vec = np.array([truth_point.x, truth_point.y, truth_point.z], dtype=float)
        error_vec = target_vec - truth_vec
        error_norm = float(np.linalg.norm(error_vec))

        rospy.loginfo(
            "Vision target %s raw in %s: %s",
            self.target_class,
            estimate["source_frame"],
            self.fmt_point(estimate["raw"]),
        )
        rospy.loginfo(
            "Vision target %s in %s: %s",
            self.target_class,
            self.target_frame,
            self.fmt_point(target_vec),
        )
        truth_label = self.gazebo_model_name or self.target_class
        rospy.loginfo(
            "Gazebo truth %s in %s: %s",
            truth_label,
            self.target_frame,
            self.fmt_point(truth_vec),
        )
        rospy.loginfo(
            "Alignment error in %s: d=(%.3f, %.3f, %.3f), norm=%.3f m",
            self.target_frame,
            error_vec[0],
            error_vec[1],
            error_vec[2],
            error_norm,
        )

        mount_transform = self.get_mount_transform(estimate["source_frame"])
        if mount_transform is not None:
            translation, rpy = mount_transform
            rospy.loginfo(
                "Mount TF %s <- %s: t=%s, rpy=(%.4f, %.4f, %.4f)",
                self.camera_parent_frame,
                estimate["source_frame"],
                self.fmt_point(translation),
                rpy[0],
                rpy[1],
                rpy[2],
            )

        approx_correction = self.approximate_mount_translation_correction(error_vec)
        if approx_correction is not None:
            rospy.loginfo(
                "Approx camera translation correction in %s (translation-only first pass): dxyz=%s",
                self.camera_parent_frame,
                self.fmt_point(approx_correction),
            )

    def spin(self):
        rate = rospy.Rate(max(self.report_rate, 0.2))
        while not rospy.is_shutdown():
            self.report()
            rate.sleep()


if __name__ == "__main__":
    try:
        VisionTargetDebugger().spin()
    except rospy.ROSInterruptException:
        pass
