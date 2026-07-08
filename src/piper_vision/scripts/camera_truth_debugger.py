#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Print Gazebo ground-truth object coordinates in both the robot base frame and a
camera frame, using Gazebo's real spawned base pose instead of assuming
world == base_link.
"""

import numpy as np
import rospy
from gazebo_msgs.msg import LinkStates, ModelStates
from sensor_msgs.msg import CameraInfo
from tf.transformations import euler_from_matrix, quaternion_matrix
from tf2_ros import Buffer, TransformException, TransformListener


class CameraTruthDebugger:
    @staticmethod
    def parse_bool(value):
        if isinstance(value, bool):
            return value
        if isinstance(value, str):
            return value.strip().lower() in ("true", "1", "yes", "on")
        return bool(value)

    @staticmethod
    def parse_xyz(raw_value):
        if isinstance(raw_value, (list, tuple)):
            values = [float(item) for item in raw_value]
        else:
            tokens = str(raw_value).replace(",", " ").split()
            values = [float(token) for token in tokens]
        if len(values) != 3:
            raise ValueError("Expected 3 values, got {!r}".format(raw_value))
        return np.array(values, dtype=float)

    def __init__(self):
        rospy.init_node("camera_truth_debugger", anonymous=False)

        self.target_class = rospy.get_param("~target_class", "salt")
        self.gazebo_model_name = rospy.get_param("~gazebo_model_name", "")
        self.gazebo_base_link_name = rospy.get_param("~gazebo_base_link_name", "arm::base_link")
        self.base_frame = rospy.get_param("~base_frame", "base_link")
        self.camera_frame = rospy.get_param("~camera_frame", "camera_depth_optical_frame")
        self.camera_info_topic = rospy.get_param("~camera_info_topic", "/camera/depth/camera_info")
        self.report_rate = float(rospy.get_param("~report_rate", 1.0))
        self.report_reference_point = self.parse_bool(
            rospy.get_param("~report_reference_point", True)
        )
        self.reference_name = rospy.get_param("~reference_name", "table_center")
        self.reference_world_point = self.parse_xyz(
            rospy.get_param("~reference_world_point", "0 -0.55 0.44")
        )

        self.latest_model_states = None
        self.latest_link_states = None
        self.latest_camera_info = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer)

        rospy.Subscriber("/gazebo/model_states", ModelStates, self.model_states_callback, queue_size=1)
        rospy.Subscriber("/gazebo/link_states", LinkStates, self.link_states_callback, queue_size=1)
        rospy.Subscriber(self.camera_info_topic, CameraInfo, self.camera_info_callback, queue_size=1)

        rospy.loginfo("Camera Truth Debugger started")
        rospy.loginfo("Target class: %s", self.target_class)
        rospy.loginfo("Base frame: %s", self.base_frame)
        rospy.loginfo("Camera frame: %s", self.camera_frame)
        rospy.loginfo("Gazebo base link: %s", self.gazebo_base_link_name)
        if self.report_reference_point:
            rospy.loginfo(
                "Reference point %s in world: %s",
                self.reference_name,
                self.fmt(self.reference_world_point),
            )

    def model_states_callback(self, msg):
        self.latest_model_states = msg

    def link_states_callback(self, msg):
        self.latest_link_states = msg

    def camera_info_callback(self, msg):
        self.latest_camera_info = msg

    def gazebo_model_candidates(self):
        if self.gazebo_model_name:
            return [self.gazebo_model_name]
        if self.target_class == "eraser":
            return ["eraser", "eraser_1"]
        return ["{}_1".format(self.target_class), self.target_class]

    @staticmethod
    def pose_to_matrix(pose):
        q = pose.orientation
        mat = quaternion_matrix([q.x, q.y, q.z, q.w])
        mat[0, 3] = pose.position.x
        mat[1, 3] = pose.position.y
        mat[2, 3] = pose.position.z
        return mat

    def wait_for_state(self):
        if self.latest_model_states is None:
            self.latest_model_states = rospy.wait_for_message(
                "/gazebo/model_states",
                ModelStates,
                timeout=2.0,
            )
        if self.latest_link_states is None:
            self.latest_link_states = rospy.wait_for_message(
                "/gazebo/link_states",
                LinkStates,
                timeout=2.0,
            )

    def gazebo_base_pose(self):
        self.wait_for_state()
        if self.gazebo_base_link_name not in self.latest_link_states.name:
            raise RuntimeError(
                "Gazebo base link {} not found in /gazebo/link_states".format(
                    self.gazebo_base_link_name
                )
            )
        base_idx = self.latest_link_states.name.index(self.gazebo_base_link_name)
        return self.latest_link_states.pose[base_idx]

    def truth_point_in_base(self):
        self.wait_for_state()
        world_to_base = np.linalg.inv(self.pose_to_matrix(self.gazebo_base_pose()))

        for model_name in self.gazebo_model_candidates():
            if model_name not in self.latest_model_states.name:
                continue

            model_idx = self.latest_model_states.name.index(model_name)
            model_pose = self.latest_model_states.pose[model_idx]
            point_world = np.array(
                [model_pose.position.x, model_pose.position.y, model_pose.position.z, 1.0],
                dtype=float,
            )
            point_base = world_to_base.dot(point_world)
            return model_name, point_base

        raise RuntimeError(
            "Target model not found. Tried: {}".format(", ".join(self.gazebo_model_candidates()))
        )

    def world_point_to_base(self, point_world_xyz):
        point_world_xyz = np.asarray(point_world_xyz, dtype=float)
        if point_world_xyz.shape != (3,):
            raise ValueError("Expected a 3D point, got shape {}".format(point_world_xyz.shape))

        world_to_base = np.linalg.inv(self.pose_to_matrix(self.gazebo_base_pose()))
        point_world_h = np.array(
            [point_world_xyz[0], point_world_xyz[1], point_world_xyz[2], 1.0],
            dtype=float,
        )
        return world_to_base.dot(point_world_h)

    def base_to_camera_matrix(self):
        transform = self.tf_buffer.lookup_transform(
            self.camera_frame,
            self.base_frame,
            rospy.Time(0),
            timeout=rospy.Duration(2.0),
        )
        t = transform.transform.translation
        q = transform.transform.rotation
        mat = quaternion_matrix([q.x, q.y, q.z, q.w])
        mat[0, 3] = t.x
        mat[1, 3] = t.y
        mat[2, 3] = t.z
        return mat

    @staticmethod
    def fmt(vec):
        return "({:.3f}, {:.3f}, {:.3f})".format(vec[0], vec[1], vec[2])

    def project_camera_point(self, point_cam):
        if self.latest_camera_info is None or point_cam[2] <= 0.0:
            return None

        fx = self.latest_camera_info.K[0]
        fy = self.latest_camera_info.K[4]
        cx = self.latest_camera_info.K[2]
        cy = self.latest_camera_info.K[5]
        u = fx * point_cam[0] / point_cam[2] + cx
        v = fy * point_cam[1] / point_cam[2] + cy
        inside = 0 <= u < self.latest_camera_info.width and 0 <= v < self.latest_camera_info.height
        return u, v, inside

    def report(self):
        try:
            base_to_camera = self.base_to_camera_matrix()
        except (rospy.ROSException, RuntimeError, TransformException) as exc:
            rospy.logwarn_throttle(2.0, "Camera truth debugger waiting: %s", exc)
            return

        camera_translation = base_to_camera[:3, 3]
        camera_rpy = euler_from_matrix(base_to_camera)
        rospy.loginfo(
            "TF %s <- %s: t=%s, rpy=(%.4f, %.4f, %.4f)",
            self.camera_frame,
            self.base_frame,
            self.fmt(camera_translation),
            camera_rpy[0],
            camera_rpy[1],
            camera_rpy[2],
        )

        if self.report_reference_point:
            try:
                reference_base = self.world_point_to_base(self.reference_world_point)
                reference_cam = base_to_camera.dot(reference_base)
            except (rospy.ROSException, RuntimeError, TransformException, ValueError) as exc:
                rospy.logwarn_throttle(2.0, "Reference point projection waiting: %s", exc)
            else:
                rospy.loginfo(
                    "Reference %s in %s: %s",
                    self.reference_name,
                    self.base_frame,
                    self.fmt(reference_base[:3]),
                )
                rospy.loginfo(
                    "Reference %s in %s: %s",
                    self.reference_name,
                    self.camera_frame,
                    self.fmt(reference_cam[:3]),
                )
                pixel = self.project_camera_point(reference_cam)
                if pixel is not None:
                    u, v, inside = pixel
                    rospy.loginfo(
                        "Reference %s projected pixel in %s: (%.1f, %.1f), inside_image=%s",
                        self.reference_name,
                        self.camera_frame,
                        u,
                        v,
                        inside,
                    )

        try:
            model_name, point_base = self.truth_point_in_base()
            point_cam = base_to_camera.dot(point_base)
        except (rospy.ROSException, RuntimeError, TransformException) as exc:
            rospy.logwarn_throttle(2.0, "Object truth projection waiting: %s", exc)
            return

        rospy.loginfo(
            "Gazebo truth %s in %s: %s",
            model_name,
            self.base_frame,
            self.fmt(point_base[:3]),
        )
        rospy.loginfo(
            "Gazebo truth %s in %s: %s",
            model_name,
            self.camera_frame,
            self.fmt(point_cam[:3]),
        )
        rospy.loginfo("Positive optical z: %s", point_cam[2] > 0.0)

        pixel = self.project_camera_point(point_cam)
        if pixel is not None:
            u, v, inside = pixel
            rospy.loginfo(
                "Object truth projected pixel in %s: (%.1f, %.1f), inside_image=%s",
                self.camera_frame,
                u,
                v,
                inside,
            )

    def spin(self):
        rate = rospy.Rate(max(self.report_rate, 0.2))
        while not rospy.is_shutdown():
            self.report()
            rate.sleep()


if __name__ == "__main__":
    try:
        CameraTruthDebugger().spin()
    except rospy.ROSInterruptException:
        pass
