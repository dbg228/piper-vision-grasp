#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Execute a simple tabletop grasp from a fixed observation pose using YOLO + 3D target output.
"""

import math
import re
import xml.etree.ElementTree as ET
from collections import deque

import numpy as np
import rospy
from geometry_msgs.msg import Point, Pose, PoseStamped
from piper_msgs.msg import PosCmd
from piper_vision.msg import Target3D
from sensor_msgs.msg import JointState
from std_msgs.msg import Header
from tf.transformations import euler_from_quaternion, quaternion_from_euler, quaternion_from_matrix, quaternion_matrix
from tf2_ros import Buffer, TransformException, TransformListener

try:
    from moveit_msgs.msg import MoveItErrorCodes, PositionIKRequest
    from moveit_msgs.srv import GetPositionIK, GetPositionIKRequest

    MOVEIT_MSGS_AVAILABLE = True
except ImportError:
    MoveItErrorCodes = None
    PositionIKRequest = None
    GetPositionIK = None
    GetPositionIKRequest = None
    MOVEIT_MSGS_AVAILABLE = False

try:
    from gazebo_msgs.msg import LinkStates, ModelState, ModelStates
    from gazebo_msgs.srv import GetLinkProperties, GetLinkState, GetModelState, SetLinkProperties, SetModelState

    GAZEBO_MSGS_AVAILABLE = True
except ImportError:
    LinkStates = None
    ModelState = None
    ModelStates = None
    GetLinkProperties = None
    GetLinkState = None
    GetModelState = None
    SetLinkProperties = None
    SetModelState = None
    GAZEBO_MSGS_AVAILABLE = False


DEFAULT_JOINT_NAMES = [
    "joint1",
    "joint2",
    "joint3",
    "joint4",
    "joint5",
    "joint6",
    "joint7",
]


def parse_joint_positions(raw_value, expected_count):
    if isinstance(raw_value, list):
        positions = [float(value) for value in raw_value]
    else:
        tokens = [token for token in re.split(r"[\s,]+", str(raw_value).strip()) if token]
        positions = [float(token) for token in tokens]

    if len(positions) != expected_count:
        raise ValueError(
            "Expected {} joint positions, got {} from {!r}".format(
                expected_count, len(positions), raw_value
            )
        )
    return positions


def parse_float_sequence(raw_value):
    if isinstance(raw_value, list):
        return [float(value) for value in raw_value]

    tokens = [token for token in re.split(r"[\s,;]+", str(raw_value).strip()) if token]
    return [float(token) for token in tokens]


class VisionGraspExecutor:
    @staticmethod
    def parse_bool(value):
        if isinstance(value, bool):
            return value
        if isinstance(value, str):
            return value.strip().lower() in ("true", "1", "yes", "on")
        return bool(value)

    @staticmethod
    def normalize_angle(angle):
        return math.atan2(math.sin(angle), math.cos(angle))

    def __init__(self):
        rospy.init_node("vision_grasp_executor", anonymous=False)

        self.target_topic = rospy.get_param("~target_topic", "/vision/target_3d")
        self.command_topic = rospy.get_param("~command_topic", "/pin_pos_cmd")
        self.joint_command_topic = rospy.get_param("~joint_command_topic", "/joint_states_cmd")
        self.target_class = rospy.get_param("~target_class", "salt")
        self.target_frame = rospy.get_param("~target_frame", "base_link")
        self.min_confidence = float(rospy.get_param("~min_confidence", 0.10))
        self.move_to_observation = self.parse_bool(rospy.get_param("~move_to_observation", True))
        self.observation_joint_positions = parse_joint_positions(
            rospy.get_param("~observation_joint_positions", "0 1.3963 -1.3788 0 1.2217 0 0"),
            len(DEFAULT_JOINT_NAMES),
        )
        self.observation_open_gripper = self.parse_bool(
            rospy.get_param("~observation_open_gripper", True)
        )

        self.roll = float(rospy.get_param("~roll", math.pi))
        self.pitch = float(rospy.get_param("~pitch", 0.0))
        self.yaw = float(rospy.get_param("~yaw", 0.0))
        self.use_target_orientation = self.parse_bool(
            rospy.get_param("~use_target_orientation", True)
        )
        self.gripper_yaw_offset = float(rospy.get_param("~gripper_yaw_offset", 1.5708))

        self.x_offset = float(rospy.get_param("~x_offset", 0.0))
        self.y_offset = float(rospy.get_param("~y_offset", 0.0))
        self.z_offset = float(rospy.get_param("~z_offset", 0.0))
        self.pregrasp_offset_z = float(rospy.get_param("~pregrasp_offset_z", 0.12))
        self.grasp_offset_z = float(rospy.get_param("~grasp_offset_z", 0.06))
        self.lift_offset_z = float(rospy.get_param("~lift_offset_z", 0.18))
        self.min_safe_z = float(rospy.get_param("~min_safe_z", 0.12))
        self.candidate_yaw_offsets = parse_float_sequence(
            rospy.get_param("~candidate_yaw_offsets", "0 1.5708 -1.5708 3.1416")
        )
        if not self.candidate_yaw_offsets:
            self.candidate_yaw_offsets = [0.0]
        self.enable_moveit_ik_filter = self.parse_bool(
            rospy.get_param("~enable_moveit_ik_filter", True)
        )
        self.moveit_ik_service = str(rospy.get_param("~moveit_ik_service", "/compute_ik")).strip()
        self.moveit_group_name = str(rospy.get_param("~moveit_group_name", "arm")).strip() or "arm"
        self.moveit_ik_link_name = str(rospy.get_param("~moveit_ik_link_name", "")).strip()
        self.moveit_ik_timeout = max(0.01, float(rospy.get_param("~moveit_ik_timeout", 0.2)))
        self.moveit_avoid_collisions = self.parse_bool(
            rospy.get_param("~moveit_avoid_collisions", True)
        )
        self.approach_step_z = max(0.002, float(rospy.get_param("~approach_step_z", 0.015)))
        self.approach_publish_repeat = int(rospy.get_param("~approach_publish_repeat", 10))
        self.approach_publish_rate = float(rospy.get_param("~approach_publish_rate", 12.0))
        self.approach_settle_time = float(rospy.get_param("~approach_settle_time", 0.4))
        self.segmented_motion_enabled = self.parse_bool(
            rospy.get_param("~segmented_motion_enabled", True)
        )
        self.tool_frame = str(rospy.get_param("~tool_frame", "gripper_base")).strip() or "gripper_base"
        self.segment_step_xy = max(0.002, float(rospy.get_param("~segment_step_xy", 0.03)))
        self.segment_step_z = max(0.002, float(rospy.get_param("~segment_step_z", 0.02)))
        self.segment_step_yaw = max(0.05, float(rospy.get_param("~segment_step_yaw", 0.35)))
        self.segment_publish_repeat = int(rospy.get_param("~segment_publish_repeat", 4))
        self.segment_publish_rate = float(rospy.get_param("~segment_publish_rate", 8.0))
        self.segment_settle_time = float(rospy.get_param("~segment_settle_time", 0.15))
        self.transfer_enabled = self.parse_bool(rospy.get_param("~transfer_enabled", False))
        self.release_after_transfer = self.parse_bool(
            rospy.get_param("~release_after_transfer", True)
        )
        self.release_settle_time = float(rospy.get_param("~release_settle_time", 1.0))
        self.transfer_x = float(rospy.get_param("~transfer_x", 0.0))
        self.transfer_y = float(rospy.get_param("~transfer_y", -0.25))
        self.transfer_z = float(rospy.get_param("~transfer_z", 0.30))
        self.transfer_target_use_model = self.parse_bool(
            rospy.get_param("~transfer_target_use_model", True)
        )
        self.transfer_target_model_name = str(
            rospy.get_param("~transfer_target_model_name", "open_blue_box")
        ).strip()
        self.transfer_target_reference_entity = str(
            rospy.get_param("~transfer_target_reference_entity", "arm::base_link")
        ).strip() or "arm::base_link"

        self.enable_virtual_attach = self.parse_bool(
            rospy.get_param("~enable_virtual_attach", True)
        )
        self.virtual_attach_model_name = str(
            rospy.get_param("~virtual_attach_model_name", "")
        ).strip()
        self.virtual_attach_model_prefix = str(
            rospy.get_param("~virtual_attach_model_prefix", self.target_class)
        ).strip()
        self.virtual_attach_link_name = str(
            rospy.get_param("~virtual_attach_link_name", "gripper_base")
        ).strip()
        self.virtual_attach_object_link_name = str(
            rospy.get_param("~virtual_attach_object_link_name", "salt_link")
        ).strip() or "salt_link"
        self.virtual_attach_base_model_name = str(
            rospy.get_param("~virtual_attach_base_model_name", "arm")
        ).strip() or "arm"
        self.virtual_attach_world_frame = str(
            rospy.get_param("~virtual_attach_world_frame", "world")
        ).strip() or "world"
        self.virtual_attach_update_rate = max(
            1.0,
            float(rospy.get_param("~virtual_attach_update_rate", 30.0)),
        )
        self.virtual_attach_smoothing_alpha = min(
            1.0,
            max(0.05, float(rospy.get_param("~virtual_attach_smoothing_alpha", 1.0))),
        )
        self.virtual_attach_z_bias = float(
            rospy.get_param("~virtual_attach_z_bias", 0.0)
        )
        self.disable_attached_object_gravity = self.parse_bool(
            rospy.get_param("~disable_attached_object_gravity", True)
        )

        self.open_gripper = float(rospy.get_param("~open_gripper", 0.07))
        self.closed_gripper = float(rospy.get_param("~closed_gripper", 0.055))
        self.slow_gripper_close_enabled = self.parse_bool(
            rospy.get_param("~slow_gripper_close_enabled", True)
        )
        self.gripper_close_margin = max(0.0, float(rospy.get_param("~gripper_close_margin", 0.005)))
        self.gripper_close_step = max(0.0002, float(rospy.get_param("~gripper_close_step", 0.0005)))
        self.gripper_close_rate = max(1.0, float(rospy.get_param("~gripper_close_rate", 20.0)))
        self.gripper_hold_time = max(0.0, float(rospy.get_param("~gripper_hold_time", 1.0)))
        self.gripper_hold_rate = max(1.0, float(rospy.get_param("~gripper_hold_rate", 20.0)))
        self.min_closed_gripper = self.clamp_gripper_width(
            rospy.get_param("~min_closed_gripper", 0.005)
        )
        self.use_model_grasp_width = self.parse_bool(
            rospy.get_param("~use_model_grasp_width", True)
        )
        self.model_sdf_path = str(rospy.get_param("~model_sdf_path", "")).strip()
        self.model_grasp_width = max(
            0.0,
            float(rospy.get_param("~model_grasp_width", 0.0)),
        )
        if self.use_model_grasp_width and self.model_grasp_width <= 0.0 and self.model_sdf_path:
            parsed_width = self.load_model_grasp_width(self.model_sdf_path)
            if parsed_width is not None:
                self.model_grasp_width = parsed_width
        self.use_target_dimensions = self.parse_bool(
            rospy.get_param("~use_target_dimensions", True)
        )
        self.grasp_clearance = max(0.0, float(rospy.get_param("~grasp_clearance", 0.01)))
        self.min_open_gripper = self.clamp_gripper_width(
            rospy.get_param("~min_open_gripper", 0.02)
        )
        self.max_open_gripper = self.clamp_gripper_width(
            rospy.get_param("~max_open_gripper", self.open_gripper)
        )
        if self.max_open_gripper < self.min_open_gripper:
            self.max_open_gripper = self.min_open_gripper

        self.stable_sample_count = int(rospy.get_param("~stable_sample_count", 5))
        self.stable_position_tolerance = float(rospy.get_param("~stable_position_tolerance", 0.02))
        self.sample_max_age = float(rospy.get_param("~sample_max_age", 1.0))
        self.detection_timeout = float(rospy.get_param("~detection_timeout", 15.0))

        self.pose_publish_repeat = int(rospy.get_param("~pose_publish_repeat", 25))
        self.pose_publish_rate = float(rospy.get_param("~pose_publish_rate", 10.0))
        self.joint_publish_repeat = int(rospy.get_param("~joint_publish_repeat", 15))
        self.joint_publish_rate = float(rospy.get_param("~joint_publish_rate", 10.0))

        self.observation_settle_time = float(rospy.get_param("~observation_settle_time", 2.5))
        self.motion_settle_time = float(rospy.get_param("~motion_settle_time", 2.5))
        self.gripper_settle_time = float(rospy.get_param("~gripper_settle_time", 1.5))

        self.return_to_observation = self.parse_bool(
            rospy.get_param("~return_to_observation", False)
        )

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer)
        self.pose_pub = rospy.Publisher(self.command_topic, PosCmd, queue_size=1)
        self.joint_pub = rospy.Publisher(self.joint_command_topic, JointState, queue_size=1)

        self.samples = deque(maxlen=max(self.stable_sample_count * 3, 10))
        rospy.Subscriber(self.target_topic, Target3D, self.target_callback, queue_size=1)
        self.model_states = None
        self.link_states = None
        self.active_attachment = None
        self.set_model_state_client = None
        self.get_model_state_client = None
        self.get_link_state_client = None
        self.get_link_properties_client = None
        self.set_link_properties_client = None
        self.compute_ik_client = None
        if self.enable_virtual_attach and GAZEBO_MSGS_AVAILABLE:
            rospy.Subscriber("/gazebo/model_states", ModelStates, self.model_states_callback, queue_size=1)
            rospy.Subscriber("/gazebo/link_states", LinkStates, self.link_states_callback, queue_size=1)

        rospy.loginfo("Vision Grasp Executor started")
        rospy.loginfo("Target class: %s", self.target_class)
        rospy.loginfo("Target topic: %s", self.target_topic)
        rospy.loginfo("Command topic: %s", self.command_topic)
        rospy.loginfo("Joint command topic: %s", self.joint_command_topic)
        rospy.loginfo("Top-down tool rpy defaults: (%.3f, %.3f, %.3f)", self.roll, self.pitch, self.yaw)
        rospy.loginfo("Gripper yaw offset: %.3f rad", self.gripper_yaw_offset)
        rospy.loginfo("Candidate yaw offsets: %s", [round(v, 4) for v in self.candidate_yaw_offsets])
        rospy.loginfo(
            "Virtual attach tracking: rate=%.1f Hz, smoothing_alpha=%.2f, z_bias=%.3f, disable_gravity=%s",
            self.virtual_attach_update_rate,
            self.virtual_attach_smoothing_alpha,
            self.virtual_attach_z_bias,
            self.disable_attached_object_gravity,
        )
        rospy.loginfo(
            "Slow gripper close: enabled=%s, fallback=%.3f, margin=%.3f, step=%.4f, rate=%.1f Hz, hold=%.2fs@%.1f Hz, min=%.3f",
            self.slow_gripper_close_enabled,
            self.closed_gripper,
            self.gripper_close_margin,
            self.gripper_close_step,
            self.gripper_close_rate,
            self.gripper_hold_time,
            self.gripper_hold_rate,
            self.min_closed_gripper,
        )
        if self.use_model_grasp_width:
            rospy.loginfo(
                "Model grasp width: sdf=%s, width=%.3f",
                self.model_sdf_path or "none",
                self.model_grasp_width,
            )
        rospy.loginfo(
            "Segmented motion: enabled=%s, tool_frame=%s, step_xy=%.3f, step_z=%.3f, step_yaw=%.3f",
            self.segmented_motion_enabled,
            self.tool_frame,
            self.segment_step_xy,
            self.segment_step_z,
            self.segment_step_yaw,
        )
        if self.enable_moveit_ik_filter and not MOVEIT_MSGS_AVAILABLE:
            rospy.logwarn("moveit_msgs is unavailable, IK candidate filtering will be disabled")
            self.enable_moveit_ik_filter = False
        if self.enable_virtual_attach and not GAZEBO_MSGS_AVAILABLE:
            rospy.logwarn("gazebo_msgs is unavailable, virtual attach will be disabled")
            self.enable_virtual_attach = False

    @staticmethod
    def clamp_gripper_width(width):
        return max(0.0, min(float(width), 0.07))

    def choose_approach_gripper_width(self, target_info):
        default_width = self.clamp_gripper_width(self.open_gripper)
        if not self.use_target_dimensions or target_info is None:
            return default_width

        grasp_span = target_info.get("grasp_span")
        if grasp_span is None or grasp_span <= 0.0:
            return default_width

        requested_width = float(grasp_span) + self.grasp_clearance
        if requested_width > self.max_open_gripper + 1e-6:
            rospy.logwarn(
                "Estimated grasp span %.3f m requires %.3f m opening, clamping to %.3f m",
                grasp_span,
                requested_width,
                self.max_open_gripper,
            )

        commanded_width = min(max(requested_width, self.min_open_gripper), self.max_open_gripper)
        rospy.loginfo(
            "Adaptive pre-grasp opening for %s: grasp_span=%.3f, clearance=%.3f -> gripper=%.3f",
            self.target_class,
            grasp_span,
            self.grasp_clearance,
            commanded_width,
        )
        return commanded_width

    def load_model_grasp_width(self, sdf_path):
        try:
            root = ET.parse(sdf_path).getroot()
        except (ET.ParseError, OSError) as exc:
            rospy.logwarn("Failed to read model SDF %s: %s", sdf_path, exc)
            return None

        collision = root.find(".//collision")
        if collision is None:
            rospy.logwarn("No collision element found in model SDF %s", sdf_path)
            return None

        size_element = collision.find(".//box/size")
        if size_element is None or not size_element.text:
            rospy.logwarn("No collision box size found in model SDF %s", sdf_path)
            return None

        try:
            box_size = np.array([float(token) for token in size_element.text.split()[:3]], dtype=float)
        except ValueError as exc:
            rospy.logwarn("Invalid collision box size in %s: %s", sdf_path, exc)
            return None

        if box_size.shape[0] != 3:
            rospy.logwarn("Collision box size in %s does not contain 3 values", sdf_path)
            return None

        pose_element = collision.find("pose")
        rpy = np.zeros(3, dtype=float)
        if pose_element is not None and pose_element.text:
            try:
                pose_values = [float(token) for token in pose_element.text.split()]
                if len(pose_values) >= 6:
                    rpy = np.array(pose_values[3:6], dtype=float)
            except ValueError:
                rospy.logwarn("Invalid collision pose in %s, using unrotated box size", sdf_path)

        rotation = self.rotation_matrix_from_rpy(rpy[0], rpy[1], rpy[2])
        extents = np.abs(rotation).dot(box_size)
        tabletop_width = float(min(extents[0], extents[1]))
        rospy.loginfo(
            "Loaded model grasp width from %s: box=%s, rpy=%s, tabletop_extents=(%.3f, %.3f, %.3f), width=%.3f",
            sdf_path,
            [round(value, 4) for value in box_size],
            [round(value, 4) for value in rpy],
            extents[0],
            extents[1],
            extents[2],
            tabletop_width,
        )
        return tabletop_width

    @staticmethod
    def rotation_matrix_from_rpy(roll, pitch, yaw):
        cr = math.cos(roll)
        sr = math.sin(roll)
        cp = math.cos(pitch)
        sp = math.sin(pitch)
        cy = math.cos(yaw)
        sy = math.sin(yaw)

        return np.array(
            [
                [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                [-sp, cp * sr, cp * cr],
            ],
            dtype=float,
        )

    def choose_close_gripper_width(self, target_info):
        fallback_width = max(
            self.clamp_gripper_width(self.closed_gripper),
            self.min_closed_gripper,
        )

        grasp_span = None
        width_source = "fallback"
        if self.use_model_grasp_width and self.model_grasp_width > 0.0:
            grasp_span = self.model_grasp_width
            width_source = "model"
        elif self.use_target_dimensions and target_info is not None:
            grasp_span = target_info.get("grasp_span")
            width_source = "vision"

        if grasp_span is None or grasp_span <= 0.0:
            return fallback_width

        requested_width = float(grasp_span) - self.gripper_close_margin
        commanded_width = self.clamp_gripper_width(
            max(requested_width, self.min_closed_gripper)
        )
        rospy.loginfo(
            "Adaptive gripper close for %s: source=%s, grasp_span=%.3f, margin=%.3f -> close_gripper=%.3f",
            self.target_class,
            width_source,
            grasp_span,
            self.gripper_close_margin,
            commanded_width,
        )
        return commanded_width

    def compute_z_plan(self, target_z, target_info):
        object_height = 0.0
        if target_info is not None and target_info.get("height") is not None:
            object_height = max(0.0, float(target_info["height"]))

        reference_z = float(target_z)
        reference_name = "center_z"
        if object_height > 0.0:
            reference_z = float(target_z) + 0.5 * object_height
            reference_name = "top_z"

        pregrasp_z = max(reference_z + self.pregrasp_offset_z, self.min_safe_z)
        grasp_z = max(reference_z + self.grasp_offset_z, self.min_safe_z)
        lift_z = max(reference_z + self.lift_offset_z, pregrasp_z)
        return {
            "reference_name": reference_name,
            "reference_z": reference_z,
            "object_height": object_height,
            "pregrasp_z": pregrasp_z,
            "grasp_z": grasp_z,
            "lift_z": lift_z,
        }

    def model_states_callback(self, msg):
        self.model_states = msg

    def link_states_callback(self, msg):
        self.link_states = msg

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

    def transform_orientation(self, orientation_msg, source_frame):
        quat = np.array(
            [orientation_msg.x, orientation_msg.y, orientation_msg.z, orientation_msg.w],
            dtype=float,
        )
        if source_frame == self.target_frame:
            return quat

        try:
            transform = self.tf_buffer.lookup_transform(
                self.target_frame,
                source_frame,
                rospy.Time(0),
                timeout=rospy.Duration(1.0),
            )
        except TransformException as exc:
            rospy.logwarn_throttle(2.0, "TF orientation transform error: %s", exc)
            return None

        transform_matrix = quaternion_matrix(
            [
                transform.transform.rotation.x,
                transform.transform.rotation.y,
                transform.transform.rotation.z,
                transform.transform.rotation.w,
            ]
        )
        orientation_matrix = quaternion_matrix(quat)
        result_matrix = np.eye(4, dtype=float)
        result_matrix[:3, :3] = transform_matrix[:3, :3].dot(orientation_matrix[:3, :3])
        return quaternion_from_matrix(result_matrix)

    def target_callback(self, msg):
        if msg.class_name != self.target_class or msg.confidence < self.min_confidence:
            return

        point_base = self.transform_point(msg.position, msg.header.frame_id)
        if point_base is None:
            return

        target_yaw = None
        if self.use_target_orientation:
            target_quaternion = self.transform_orientation(msg.orientation, msg.header.frame_id)
            if target_quaternion is not None:
                _, _, target_yaw = euler_from_quaternion(target_quaternion)

        self.samples.append(
            {
                "stamp": rospy.Time.now().to_sec(),
                "confidence": float(msg.confidence),
                "point": np.array([point_base.x, point_base.y, point_base.z], dtype=float),
                "yaw": target_yaw,
                "major_length": float(getattr(msg, "major_length", 0.0)),
                "minor_length": float(getattr(msg, "minor_length", 0.0)),
                "height": float(getattr(msg, "height", 0.0)),
                "grasp_span": float(getattr(msg, "grasp_span", 0.0)),
                "frame_id": msg.header.frame_id,
            }
        )

    def get_stable_target(self):
        deadline = rospy.Time.now().to_sec() + max(self.detection_timeout, 0.0)
        rate = rospy.Rate(10.0)

        while not rospy.is_shutdown() and rospy.Time.now().to_sec() < deadline:
            now = rospy.Time.now().to_sec()
            recent = [sample for sample in self.samples if now - sample["stamp"] <= self.sample_max_age]
            if len(recent) < self.stable_sample_count:
                rate.sleep()
                continue

            window = recent[-self.stable_sample_count:]
            points = np.array([sample["point"] for sample in window], dtype=float)
            median = np.median(points, axis=0)
            deviations = np.linalg.norm(points - median, axis=1)
            if np.max(deviations) <= self.stable_position_tolerance:
                point = Point(x=float(median[0]), y=float(median[1]), z=float(median[2]))
                yaw_samples = [
                    sample["yaw"]
                    for sample in window
                    if sample.get("yaw") is not None
                ]
                target_yaw = None
                if yaw_samples:
                    target_yaw = float(
                        np.arctan2(
                            np.mean(np.sin(yaw_samples)),
                            np.mean(np.cos(yaw_samples)),
                        )
                    )
                major_lengths = [
                    sample["major_length"] for sample in window if sample.get("major_length", 0.0) > 0.0
                ]
                minor_lengths = [
                    sample["minor_length"] for sample in window if sample.get("minor_length", 0.0) > 0.0
                ]
                heights = [
                    sample["height"] for sample in window if sample.get("height", 0.0) > 0.0
                ]
                grasp_spans = [
                    sample["grasp_span"] for sample in window if sample.get("grasp_span", 0.0) > 0.0
                ]
                target_info = {
                    "point": point,
                    "yaw": target_yaw,
                    "major_length": float(np.median(major_lengths)) if major_lengths else None,
                    "minor_length": float(np.median(minor_lengths)) if minor_lengths else None,
                    "height": float(np.median(heights)) if heights else None,
                    "grasp_span": float(np.median(grasp_spans)) if grasp_spans else None,
                }
                rospy.loginfo(
                    "Stable target %s in %s: (%.3f, %.3f, %.3f)%s%s",
                    self.target_class,
                    self.target_frame,
                    point.x,
                    point.y,
                    point.z,
                    "" if target_yaw is None else ", yaw={:.3f}".format(target_yaw),
                    (
                        ""
                        if target_info["grasp_span"] is None
                        else ", size=({:.3f}, {:.3f}, {:.3f}), grasp_span={:.3f}".format(
                            target_info["major_length"] or 0.0,
                            target_info["minor_length"] or 0.0,
                            target_info["height"] or 0.0,
                            target_info["grasp_span"],
                        )
                    ),
                )
                return target_info

            rate.sleep()

        rospy.logwarn("Timed out waiting for a stable target for class %s", self.target_class)
        return None

    def publish_joint_positions(self, joint_positions):
        msg = JointState()
        msg.header = Header()
        msg.name = list(DEFAULT_JOINT_NAMES)
        msg.position = list(joint_positions)

        rate = rospy.Rate(self.joint_publish_rate)
        for _ in range(max(self.joint_publish_repeat, 1)):
            if rospy.is_shutdown():
                return
            msg.header.stamp = rospy.Time.now()
            self.joint_pub.publish(msg)
            self.maintain_virtual_attachment()
            rate.sleep()

        rospy.loginfo("Published observation joint pose: %s", [round(v, 4) for v in joint_positions])

    def publish_pose_command(
        self,
        x,
        y,
        z,
        gripper_width,
        yaw=None,
        publish_repeat=None,
        publish_rate=None,
        log_command=True,
    ):
        cmd = PosCmd()
        cmd.x = float(x)
        cmd.y = float(y)
        cmd.z = float(z)
        cmd.roll = self.roll
        cmd.pitch = self.pitch
        cmd.yaw = self.yaw if yaw is None else float(yaw)
        cmd.gripper = self.clamp_gripper_width(gripper_width)
        cmd.mode1 = 0
        cmd.mode2 = 0

        rate = rospy.Rate(self.pose_publish_rate if publish_rate is None else float(publish_rate))
        for _ in range(max(self.pose_publish_repeat if publish_repeat is None else int(publish_repeat), 1)):
            if rospy.is_shutdown():
                return
            self.pose_pub.publish(cmd)
            self.maintain_virtual_attachment()
            rate.sleep()

        if log_command:
            rospy.loginfo(
                "Published grasp pose: (%.3f, %.3f, %.3f), rpy=(%.3f, %.3f, %.3f), gripper=%.3f",
                cmd.x,
                cmd.y,
                cmd.z,
                cmd.roll,
                cmd.pitch,
                cmd.yaw,
                cmd.gripper,
            )

    def hold_gripper_position(self, target_x, target_y, grasp_z, grasp_yaw, gripper_width):
        if self.gripper_hold_time <= 1e-6:
            return

        repeats = max(1, int(math.ceil(self.gripper_hold_time * self.gripper_hold_rate)))
        rospy.loginfo(
            "Holding gripper for %s: gripper=%.3f, duration=%.2fs, rate=%.1f Hz",
            self.target_class,
            self.clamp_gripper_width(gripper_width),
            self.gripper_hold_time,
            self.gripper_hold_rate,
        )
        self.publish_pose_command(
            target_x,
            target_y,
            grasp_z,
            gripper_width,
            yaw=grasp_yaw,
            publish_repeat=repeats,
            publish_rate=self.gripper_hold_rate,
            log_command=False,
        )

    def execute_slow_gripper_close(
        self,
        target_x,
        target_y,
        grasp_z,
        grasp_yaw,
        start_width,
        close_width,
    ):
        start_width = self.clamp_gripper_width(start_width)
        close_width = self.clamp_gripper_width(max(close_width, self.min_closed_gripper))

        if not self.slow_gripper_close_enabled or close_width >= start_width - 1e-6:
            self.publish_pose_command(target_x, target_y, grasp_z, close_width, yaw=grasp_yaw)
            self.hold_gripper_position(target_x, target_y, grasp_z, grasp_yaw, close_width)
            return close_width

        rospy.loginfo(
            "Slow gripper close for %s: %.3f -> %.3f, step=%.3f, rate=%.1f Hz",
            self.target_class,
            start_width,
            close_width,
            self.gripper_close_step,
            self.gripper_close_rate,
        )

        current_width = start_width
        while current_width - close_width > 1e-6 and not rospy.is_shutdown():
            current_width = max(close_width, current_width - self.gripper_close_step)
            self.publish_pose_command(
                target_x,
                target_y,
                grasp_z,
                current_width,
                yaw=grasp_yaw,
                publish_repeat=1,
                publish_rate=self.gripper_close_rate,
                log_command=False,
            )

        rospy.loginfo("Slow gripper close completed: gripper=%.3f", close_width)
        self.hold_gripper_position(target_x, target_y, grasp_z, grasp_yaw, close_width)
        return close_width

    def sleep_with_shutdown(self, duration):
        end_time = rospy.Time.now().to_sec() + max(duration, 0.0)
        rate = rospy.Rate(20.0)
        while not rospy.is_shutdown() and rospy.Time.now().to_sec() < end_time:
            self.maintain_virtual_attachment()
            rate.sleep()

    def generate_candidate_yaws(self, target_yaw):
        if target_yaw is None:
            return [self.normalize_angle(self.yaw)]

        base_yaw = target_yaw + self.gripper_yaw_offset + self.yaw
        candidates = []
        for offset in self.candidate_yaw_offsets:
            candidate = self.normalize_angle(base_yaw + offset)
            if all(abs(self.normalize_angle(candidate - existing)) > 1e-3 for existing in candidates):
                candidates.append(candidate)
        return candidates or [self.normalize_angle(base_yaw)]

    def build_pose_stamped(self, x, y, z, yaw):
        pose_stamped = PoseStamped()
        pose_stamped.header.stamp = rospy.Time.now()
        pose_stamped.header.frame_id = self.target_frame
        pose_stamped.pose.position.x = float(x)
        pose_stamped.pose.position.y = float(y)
        pose_stamped.pose.position.z = float(z)
        quaternion = quaternion_from_euler(self.roll, self.pitch, yaw)
        pose_stamped.pose.orientation.x = float(quaternion[0])
        pose_stamped.pose.orientation.y = float(quaternion[1])
        pose_stamped.pose.orientation.z = float(quaternion[2])
        pose_stamped.pose.orientation.w = float(quaternion[3])
        return pose_stamped

    def lookup_current_tool_pose(self):
        try:
            transform = self.tf_buffer.lookup_transform(
                self.target_frame,
                self.tool_frame,
                rospy.Time(0),
                timeout=rospy.Duration(0.3),
            )
        except TransformException as exc:
            rospy.logwarn_throttle(
                2.0,
                "Failed to lookup current tool pose %s <- %s: %s",
                self.target_frame,
                self.tool_frame,
                exc,
            )
            return None

        rotation = transform.transform.rotation
        _, _, yaw = euler_from_quaternion(
            [rotation.x, rotation.y, rotation.z, rotation.w]
        )
        translation = transform.transform.translation
        return {
            "x": float(translation.x),
            "y": float(translation.y),
            "z": float(translation.z),
            "yaw": float(yaw),
        }

    def interpolate_yaw(self, start_yaw, target_yaw, alpha):
        delta = self.normalize_angle(target_yaw - start_yaw)
        return self.normalize_angle(start_yaw + alpha * delta)

    def execute_segmented_pose_motion(
        self,
        target_x,
        target_y,
        target_z,
        target_yaw,
        gripper_width,
        label="motion",
    ):
        if not self.segmented_motion_enabled:
            self.publish_pose_command(target_x, target_y, target_z, gripper_width, yaw=target_yaw)
            return

        start_pose = self.lookup_current_tool_pose()
        if start_pose is None:
            rospy.logwarn("Falling back to direct %s command because current tool pose is unavailable", label)
            self.publish_pose_command(target_x, target_y, target_z, gripper_width, yaw=target_yaw)
            return

        delta_x = float(target_x) - start_pose["x"]
        delta_y = float(target_y) - start_pose["y"]
        delta_z = float(target_z) - start_pose["z"]
        distance_xy = math.hypot(delta_x, delta_y)
        delta_yaw = abs(self.normalize_angle(float(target_yaw) - start_pose["yaw"]))
        steps = max(
            1,
            int(math.ceil(distance_xy / self.segment_step_xy)),
            int(math.ceil(abs(delta_z) / self.segment_step_z)),
            int(math.ceil(delta_yaw / self.segment_step_yaw)),
        )

        rospy.loginfo(
            "Segmented %s: start=(%.3f, %.3f, %.3f, %.3f) -> target=(%.3f, %.3f, %.3f, %.3f), steps=%d",
            label,
            start_pose["x"],
            start_pose["y"],
            start_pose["z"],
            start_pose["yaw"],
            target_x,
            target_y,
            target_z,
            target_yaw,
            steps,
        )

        for step_index in range(1, steps + 1):
            if rospy.is_shutdown():
                return

            alpha = float(step_index) / float(steps)
            cmd_x = start_pose["x"] + delta_x * alpha
            cmd_y = start_pose["y"] + delta_y * alpha
            cmd_z = start_pose["z"] + delta_z * alpha
            cmd_yaw = self.interpolate_yaw(start_pose["yaw"], float(target_yaw), alpha)
            self.publish_pose_command(
                cmd_x,
                cmd_y,
                cmd_z,
                gripper_width,
                yaw=cmd_yaw,
                publish_repeat=self.segment_publish_repeat,
                publish_rate=self.segment_publish_rate,
            )
            if step_index < steps:
                self.sleep_with_shutdown(self.segment_settle_time)

    def moveit_ik_reachable(self, x, y, z, yaw):
        if not self.enable_moveit_ik_filter or not MOVEIT_MSGS_AVAILABLE:
            return None

        if self.compute_ik_client is None:
            self.compute_ik_client = self.get_gazebo_client(self.moveit_ik_service, GetPositionIK)
        if self.compute_ik_client is None:
            return None

        request = GetPositionIKRequest()
        ik_request = PositionIKRequest()
        ik_request.group_name = self.moveit_group_name
        ik_request.pose_stamped = self.build_pose_stamped(x, y, z, yaw)
        ik_request.timeout = rospy.Duration(self.moveit_ik_timeout)
        ik_request.avoid_collisions = self.moveit_avoid_collisions
        if self.moveit_ik_link_name:
            ik_request.ik_link_name = self.moveit_ik_link_name
        request.ik_request = ik_request

        try:
            response = self.compute_ik_client(request)
        except rospy.ServiceException as exc:
            rospy.logwarn_throttle(2.0, "MoveIt IK service error: %s", exc)
            return None

        return int(response.error_code.val) == int(MoveItErrorCodes.SUCCESS)

    def choose_grasp_yaw(self, target_yaw, target_x, target_y, pregrasp_z):
        candidates = self.generate_candidate_yaws(target_yaw)
        chosen = candidates[0]
        ik_checked = False
        for candidate in candidates:
            reachable = self.moveit_ik_reachable(target_x, target_y, pregrasp_z, candidate)
            if reachable is None:
                continue
            ik_checked = True
            if reachable:
                chosen = candidate
                break
        rospy.loginfo(
            "Candidate tool yaws for %s: closing_axis=%s, yaw_offset=%.3f, candidates=%s -> choose %.3f%s",
            self.target_class,
            "None" if target_yaw is None else "{:.3f}".format(target_yaw),
            self.gripper_yaw_offset,
            [round(value, 4) for value in candidates],
            chosen,
            "" if not ik_checked else " (MoveIt IK filtered)",
        )
        return chosen

    def execute_cartesian_approach(self, target_x, target_y, pregrasp_z, grasp_z, grasp_yaw, gripper_width):
        if grasp_z >= pregrasp_z - 1e-6:
            self.publish_pose_command(target_x, target_y, grasp_z, gripper_width, yaw=grasp_yaw)
            self.sleep_with_shutdown(self.approach_settle_time)
            return

        current_z = pregrasp_z
        while current_z - grasp_z > self.approach_step_z + 1e-6 and not rospy.is_shutdown():
            current_z = max(grasp_z, current_z - self.approach_step_z)
            self.publish_pose_command(
                target_x,
                target_y,
                current_z,
                gripper_width,
                yaw=grasp_yaw,
                publish_repeat=self.approach_publish_repeat,
                publish_rate=self.approach_publish_rate,
            )
            self.sleep_with_shutdown(self.approach_settle_time)

        if current_z > grasp_z + 1e-6 and not rospy.is_shutdown():
            self.publish_pose_command(
                target_x,
                target_y,
                grasp_z,
                gripper_width,
                yaw=grasp_yaw,
                publish_repeat=self.approach_publish_repeat,
                publish_rate=self.approach_publish_rate,
            )
            self.sleep_with_shutdown(self.approach_settle_time)

    def get_gazebo_client(self, service_name, service_type):
        try:
            rospy.wait_for_service(service_name, timeout=0.5)
        except rospy.ROSException:
            return None
        return rospy.ServiceProxy(service_name, service_type)

    def get_matching_model_names(self):
        if self.model_states is None:
            return []

        names = list(getattr(self.model_states, "name", []))
        if self.virtual_attach_model_name:
            return [name for name in names if name == self.virtual_attach_model_name]

        prefix = self.virtual_attach_model_prefix or self.target_class
        lowered_prefix = prefix.lower()
        return [name for name in names if name.lower().startswith(lowered_prefix)]

    def resolve_attach_model_name(self):
        matches = self.get_matching_model_names()
        if not matches:
            rospy.logwarn("No Gazebo model matches attach prefix/name for %s", self.target_class)
            return None
        if len(matches) > 1:
            rospy.logwarn(
                "Multiple Gazebo models match attach prefix/name %s, using %s",
                matches,
                matches[0],
            )
        return matches[0]

    def resolve_gazebo_link_name(self, requested_name):
        requested_name = str(requested_name).strip()
        if not requested_name:
            return requested_name

        if self.link_states is None:
            return requested_name

        names = list(getattr(self.link_states, "name", []))
        if requested_name in names:
            return requested_name

        bare_name = requested_name.split("::")[-1]
        matches = [
            name
            for name in names
            if name == bare_name or name.endswith("::" + bare_name)
        ]
        if not matches:
            rospy.logwarn(
                "No Gazebo link matches requested %s. Available gripper/base links: %s",
                requested_name,
                [name for name in names if "gripper" in name or "base" in name],
            )
            return requested_name

        if len(matches) > 1:
            rospy.logwarn(
                "Multiple Gazebo links match %s, using %s from %s",
                requested_name,
                matches[0],
                matches,
            )

        rospy.loginfo("Resolved Gazebo link %s -> %s", requested_name, matches[0])
        return matches[0]

    def resolve_model_link_name(self, model_name, requested_link_name):
        requested_link_name = str(requested_link_name).strip()
        if "::" in requested_link_name:
            return self.resolve_gazebo_link_name(requested_link_name)

        scoped_name = "%s::%s" % (model_name, requested_link_name)
        if self.link_states is None:
            return scoped_name

        names = list(getattr(self.link_states, "name", []))
        if scoped_name in names:
            return scoped_name

        matches = [
            name
            for name in names
            if name == requested_link_name or name.endswith("::" + requested_link_name)
        ]
        if not matches:
            rospy.logwarn(
                "No Gazebo object link matches requested %s. Falling back to %s",
                requested_link_name,
                scoped_name,
            )
            return scoped_name

        if len(matches) > 1:
            model_matches = [name for name in matches if name.startswith(model_name + "::")]
            if model_matches:
                matches = model_matches
            rospy.logwarn(
                "Multiple Gazebo object links match %s, using %s from %s",
                requested_link_name,
                matches[0],
                matches,
            )

        rospy.loginfo("Resolved object link %s -> %s", requested_link_name, matches[0])
        return matches[0]

    def get_link_properties(self, link_name):
        if self.get_link_properties_client is None:
            self.get_link_properties_client = self.get_gazebo_client(
                "/gazebo/get_link_properties",
                GetLinkProperties,
            )
        if self.get_link_properties_client is None:
            return None

        try:
            response = self.get_link_properties_client(link_name)
        except rospy.ServiceException as exc:
            rospy.logwarn("Failed to get link properties for %s: %s", link_name, exc)
            return None

        if not response.success:
            rospy.logwarn(
                "Gazebo get_link_properties failed for %s: %s",
                link_name,
                response.status_message,
            )
            return None

        return response

    def set_link_gravity(self, link_name, gravity_enabled, properties=None):
        if properties is None:
            properties = self.get_link_properties(link_name)
        if properties is None:
            return False

        if self.set_link_properties_client is None:
            self.set_link_properties_client = self.get_gazebo_client(
                "/gazebo/set_link_properties",
                SetLinkProperties,
            )
        if self.set_link_properties_client is None:
            return False

        try:
            response = self.set_link_properties_client(
                link_name,
                properties.com,
                bool(gravity_enabled),
                properties.mass,
                properties.ixx,
                properties.ixy,
                properties.ixz,
                properties.iyy,
                properties.iyz,
                properties.izz,
            )
        except rospy.ServiceException as exc:
            rospy.logwarn("Failed to set gravity for %s: %s", link_name, exc)
            return False

        if not response.success:
            rospy.logwarn(
                "Gazebo set_link_properties failed for %s: %s",
                link_name,
                response.status_message,
            )
            return False

        rospy.loginfo("Set gravity for %s to %s", link_name, gravity_enabled)
        return True

    @staticmethod
    def pose_to_matrix(pose):
        matrix = quaternion_matrix(
            [
                pose.orientation.x,
                pose.orientation.y,
                pose.orientation.z,
                pose.orientation.w,
            ]
        )
        matrix[0, 3] = pose.position.x
        matrix[1, 3] = pose.position.y
        matrix[2, 3] = pose.position.z
        return matrix

    @staticmethod
    def matrix_to_pose(matrix):
        pose = Pose()
        pose.position.x = float(matrix[0, 3])
        pose.position.y = float(matrix[1, 3])
        pose.position.z = float(matrix[2, 3])
        quaternion = quaternion_from_matrix(matrix)
        pose.orientation.x = float(quaternion[0])
        pose.orientation.y = float(quaternion[1])
        pose.orientation.z = float(quaternion[2])
        pose.orientation.w = float(quaternion[3])
        return pose

    @staticmethod
    def transform_to_matrix(transform):
        rotation = transform.transform.rotation
        translation = transform.transform.translation
        matrix = quaternion_matrix([rotation.x, rotation.y, rotation.z, rotation.w])
        matrix[0, 3] = translation.x
        matrix[1, 3] = translation.y
        matrix[2, 3] = translation.z
        return matrix

    def smooth_attachment_matrix(self, target_matrix):
        if self.active_attachment is None:
            return target_matrix

        previous_matrix = self.active_attachment.get("last_matrix")
        if previous_matrix is None:
            return target_matrix

        alpha = self.virtual_attach_smoothing_alpha
        previous_quat = quaternion_from_matrix(previous_matrix)
        target_quat = quaternion_from_matrix(target_matrix)
        if float(np.dot(previous_quat, target_quat)) < 0.0:
            target_quat = -target_quat

        blended_quat = (1.0 - alpha) * previous_quat + alpha * target_quat
        norm = np.linalg.norm(blended_quat)
        if norm > 1e-9:
            blended_quat = blended_quat / norm
        else:
            blended_quat = target_quat

        smoothed_matrix = quaternion_matrix(blended_quat)
        smoothed_matrix[:3, 3] = (
            (1.0 - alpha) * previous_matrix[:3, 3]
            + alpha * target_matrix[:3, 3]
        )
        return smoothed_matrix

    def get_model_pose(self, model_name, reference_frame):
        if self.get_model_state_client is None:
            self.get_model_state_client = self.get_gazebo_client("/gazebo/get_model_state", GetModelState)
        if self.get_model_state_client is None:
            return None

        try:
            response = self.get_model_state_client(model_name, reference_frame)
        except rospy.ServiceException as exc:
            rospy.logwarn(
                "Failed to query model %s relative to %s: %s",
                model_name,
                reference_frame,
                exc,
            )
            return None

        if not response.success:
            rospy.logwarn(
                "Gazebo get_model_state failed for %s relative to %s: %s",
                model_name,
                reference_frame,
                response.status_message,
            )
            return None

        return response.pose

    def get_link_pose(self, link_name, reference_frame):
        if self.get_link_state_client is None:
            self.get_link_state_client = self.get_gazebo_client("/gazebo/get_link_state", GetLinkState)
        if self.get_link_state_client is None:
            return None

        try:
            response = self.get_link_state_client(link_name, reference_frame)
        except rospy.ServiceException as exc:
            rospy.logwarn(
                "Failed to query link %s relative to %s: %s",
                link_name,
                reference_frame,
                exc,
            )
            return None

        if not response.success:
            rospy.logwarn(
                "Gazebo get_link_state failed for %s relative to %s: %s",
                link_name,
                reference_frame,
                response.status_message,
            )
            return None

        return response.link_state.pose

    def get_attach_tool_world_matrix(self):
        base_pose_world = self.get_model_pose(
            self.virtual_attach_base_model_name,
            self.virtual_attach_world_frame,
        )
        if base_pose_world is not None:
            try:
                target_to_tool = self.tf_buffer.lookup_transform(
                    self.target_frame,
                    self.tool_frame,
                    rospy.Time(0),
                    timeout=rospy.Duration(0.3),
                )
                base_world_matrix = self.pose_to_matrix(base_pose_world)
                target_to_tool_matrix = self.transform_to_matrix(target_to_tool)
                return base_world_matrix.dot(target_to_tool_matrix), (
                    "tf %s->%s with model %s"
                    % (self.target_frame, self.tool_frame, self.virtual_attach_base_model_name)
                )
            except TransformException as exc:
                rospy.logwarn_throttle(
                    2.0,
                    "TF attach pose lookup failed for %s -> %s: %s",
                    self.target_frame,
                    self.tool_frame,
                    exc,
                )

        attach_link_name = self.resolve_gazebo_link_name(self.virtual_attach_link_name)
        link_pose_world = self.get_link_pose(attach_link_name, self.virtual_attach_world_frame)
        if link_pose_world is None:
            return None, ""

        return self.pose_to_matrix(link_pose_world), "gazebo link %s" % attach_link_name

    def start_virtual_attachment(self):
        if not self.enable_virtual_attach:
            return False
        if not GAZEBO_MSGS_AVAILABLE:
            return False

        model_name = self.resolve_attach_model_name()
        if model_name is None:
            return False

        if self.get_model_state_client is None:
            self.get_model_state_client = self.get_gazebo_client("/gazebo/get_model_state", GetModelState)
        if self.set_model_state_client is None:
            self.set_model_state_client = self.get_gazebo_client("/gazebo/set_model_state", SetModelState)
        if self.get_link_state_client is None:
            self.get_link_state_client = self.get_gazebo_client("/gazebo/get_link_state", GetLinkState)
        if self.get_model_state_client is None or self.set_model_state_client is None or self.get_link_state_client is None:
            rospy.logwarn("Gazebo attach services are unavailable, skipping virtual attach")
            return False

        model_pose_world = self.get_model_pose(model_name, self.virtual_attach_world_frame)
        tool_world_matrix, tool_source = self.get_attach_tool_world_matrix()
        if model_pose_world is None or tool_world_matrix is None:
            return False

        model_world_matrix = self.pose_to_matrix(model_pose_world)
        model_relative_to_tool = np.linalg.inv(tool_world_matrix).dot(model_world_matrix)

        self.active_attachment = {
            "model_name": model_name,
            "relative_matrix": model_relative_to_tool,
            "tool_source": tool_source,
            "world_frame": self.virtual_attach_world_frame,
            "last_matrix": model_world_matrix,
            "last_update_time": 0.0,
        }

        object_link_name = self.resolve_model_link_name(
            model_name,
            self.virtual_attach_object_link_name,
        )
        if self.disable_attached_object_gravity:
            original_properties = self.get_link_properties(object_link_name)
            if original_properties is not None:
                self.active_attachment["object_link_name"] = object_link_name
                self.active_attachment["original_link_properties"] = original_properties
                self.set_link_gravity(object_link_name, False, original_properties)

        rospy.loginfo(
            "Virtual attach enabled for %s using %s world-frame tracking",
            model_name,
            tool_source,
        )
        self.maintain_virtual_attachment(force=True)
        return True

    def resolve_transfer_target(self):
        target_x = float(self.transfer_x)
        target_y = float(self.transfer_y)

        if not self.transfer_target_use_model or not self.transfer_target_model_name:
            return target_x, target_y
        if not GAZEBO_MSGS_AVAILABLE:
            return target_x, target_y

        if self.get_model_state_client is None:
            self.get_model_state_client = self.get_gazebo_client("/gazebo/get_model_state", GetModelState)
        if self.get_model_state_client is None:
            return target_x, target_y

        try:
            response = self.get_model_state_client(
                self.transfer_target_model_name,
                self.transfer_target_reference_entity,
            )
        except rospy.ServiceException as exc:
            rospy.logwarn_throttle(2.0, "Failed to query transfer target model %s: %s", self.transfer_target_model_name, exc)
            return target_x, target_y

        if not response.success:
            rospy.logwarn_throttle(
                2.0,
                "Gazebo get_model_state failed for transfer target %s relative to %s: %s",
                self.transfer_target_model_name,
                self.transfer_target_reference_entity,
                response.status_message,
            )
            return target_x, target_y

        return float(response.pose.position.x), float(response.pose.position.y)

    def maintain_virtual_attachment(self, force=False):
        if self.active_attachment is None or self.set_model_state_client is None:
            return

        now = rospy.Time.now().to_sec()
        min_interval = 1.0 / self.virtual_attach_update_rate
        if not force and now - self.active_attachment.get("last_update_time", 0.0) < min_interval:
            return

        tool_world_matrix, _ = self.get_attach_tool_world_matrix()
        if tool_world_matrix is None:
            return

        model_world_matrix = tool_world_matrix.dot(self.active_attachment["relative_matrix"])
        if abs(self.virtual_attach_z_bias) > 1e-9:
            model_world_matrix[2, 3] += self.virtual_attach_z_bias

        model_world_matrix = self.smooth_attachment_matrix(model_world_matrix)

        model_state = ModelState()
        model_state.model_name = self.active_attachment["model_name"]
        model_state.pose = self.matrix_to_pose(model_world_matrix)
        model_state.reference_frame = self.active_attachment["world_frame"]
        model_state.twist.linear.x = 0.0
        model_state.twist.linear.y = 0.0
        model_state.twist.linear.z = 0.0
        model_state.twist.angular.x = 0.0
        model_state.twist.angular.y = 0.0
        model_state.twist.angular.z = 0.0

        try:
            response = self.set_model_state_client(model_state)
            if not response.success:
                rospy.logwarn_throttle(
                    2.0,
                    "Virtual attach update failed for %s: %s",
                    self.active_attachment["model_name"],
                    response.status_message,
                )
            else:
                self.active_attachment["last_matrix"] = model_world_matrix
                self.active_attachment["last_update_time"] = now
        except rospy.ServiceException as exc:
            rospy.logwarn_throttle(2.0, "Virtual attach service error: %s", exc)

    def stop_virtual_attachment(self):
        if self.active_attachment is None:
            return

        object_link_name = self.active_attachment.get("object_link_name")
        original_properties = self.active_attachment.get("original_link_properties")
        if object_link_name and original_properties is not None:
            self.set_link_gravity(
                object_link_name,
                original_properties.gravity_mode,
                original_properties,
            )

        rospy.loginfo(
            "Virtual attach released for %s",
            self.active_attachment["model_name"],
        )
        self.active_attachment = None

    def run(self):
        self.active_attachment = None
        final_gripper_width = self.closed_gripper

        if self.move_to_observation:
            observation_joints = list(self.observation_joint_positions)
            if self.observation_open_gripper:
                observation_joints[-1] = self.clamp_gripper_width(self.open_gripper) / 2.0
            self.publish_joint_positions(observation_joints)
            self.sleep_with_shutdown(self.observation_settle_time)

        target_info = self.get_stable_target()
        if target_info is None:
            return False

        target_point = target_info["point"]
        target_yaw = target_info["yaw"]
        target_x = target_point.x + self.x_offset
        target_y = target_point.y + self.y_offset
        target_z = target_point.z + self.z_offset
        pregrasp_gripper = self.choose_approach_gripper_width(target_info)
        close_gripper = self.choose_close_gripper_width(target_info)
        release_gripper = max(pregrasp_gripper, self.clamp_gripper_width(self.open_gripper))
        z_plan = self.compute_z_plan(target_z, target_info)
        pregrasp_z = z_plan["pregrasp_z"]
        grasp_z = z_plan["grasp_z"]
        lift_z = z_plan["lift_z"]
        grasp_yaw = self.choose_grasp_yaw(target_yaw, target_x, target_y, pregrasp_z)

        rospy.loginfo(
            "Planning grasp for %s in %s: target=(%.3f, %.3f, %.3f), closing_axis=%s, tool_yaw=%.3f, grasp_span=%s, pregrasp_gripper=%.3f, close_gripper=%.3f, %s=%.3f, height=%.3f, min_safe_z=%.3f, z_plan=[pre %.3f, grasp %.3f, lift %.3f]",
            self.target_class,
            self.target_frame,
            target_x,
            target_y,
            target_z,
            "None" if target_yaw is None else "{:.3f}".format(target_yaw),
            grasp_yaw,
            "None" if target_info["grasp_span"] is None else "{:.3f}".format(target_info["grasp_span"]),
            pregrasp_gripper,
            close_gripper,
            z_plan["reference_name"],
            z_plan["reference_z"],
            z_plan["object_height"],
            self.min_safe_z,
            pregrasp_z,
            grasp_z,
            lift_z,
        )

        self.execute_segmented_pose_motion(
            target_x,
            target_y,
            pregrasp_z,
            grasp_yaw,
            pregrasp_gripper,
            label="pregrasp",
        )
        self.sleep_with_shutdown(self.motion_settle_time)

        rospy.loginfo(
            "Cartesian approach for %s: z %.3f -> %.3f with step %.3f",
            self.target_class,
            pregrasp_z,
            grasp_z,
            self.approach_step_z,
        )
        self.execute_cartesian_approach(
            target_x,
            target_y,
            pregrasp_z,
            grasp_z,
            grasp_yaw,
            pregrasp_gripper,
        )

        actual_close_gripper = self.execute_slow_gripper_close(
            target_x,
            target_y,
            grasp_z,
            grasp_yaw,
            pregrasp_gripper,
            close_gripper,
        )
        self.sleep_with_shutdown(self.gripper_settle_time)

        attachment_started = self.start_virtual_attachment()
        if self.enable_virtual_attach and not attachment_started:
            rospy.logwarn(
                "Virtual attach did not start for %s; object may remain on the table during lift",
                self.target_class,
            )
        self.execute_segmented_pose_motion(
            target_x,
            target_y,
            lift_z,
            grasp_yaw,
            actual_close_gripper,
            label="lift",
        )
        self.sleep_with_shutdown(self.motion_settle_time)

        if self.transfer_enabled:
            transfer_x, transfer_y = self.resolve_transfer_target()
            transfer_z = max(self.transfer_z, lift_z, self.min_safe_z)
            rospy.loginfo(
                "Post-grasp transfer: move to (%.3f, %.3f, %.3f)",
                transfer_x,
                transfer_y,
                transfer_z,
            )
            self.execute_segmented_pose_motion(
                transfer_x,
                transfer_y,
                transfer_z,
                grasp_yaw,
                actual_close_gripper,
                label="transfer",
            )
            self.sleep_with_shutdown(self.motion_settle_time)

            if self.release_after_transfer:
                rospy.loginfo(
                    "Release object above transfer target at (%.3f, %.3f, %.3f)",
                    transfer_x,
                    transfer_y,
                    transfer_z,
                )
                self.publish_pose_command(
                    transfer_x,
                    transfer_y,
                    transfer_z,
                    release_gripper,
                    yaw=grasp_yaw,
                )
                self.stop_virtual_attachment()
                self.sleep_with_shutdown(self.release_settle_time)
                final_gripper_width = release_gripper
            else:
                final_gripper_width = actual_close_gripper
        else:
            final_gripper_width = actual_close_gripper

        if self.return_to_observation:
            observation_joints = list(self.observation_joint_positions)
            observation_joints[-1] = self.clamp_gripper_width(final_gripper_width) / 2.0
            self.publish_joint_positions(observation_joints)
            self.sleep_with_shutdown(self.observation_settle_time)

        rospy.loginfo("Vision grasp sequence completed for %s", self.target_class)
        return True


if __name__ == "__main__":
    try:
        executor = VisionGraspExecutor()
        success = executor.run()
        if not success:
            rospy.signal_shutdown("vision grasp failed")
    except ValueError as exc:
        rospy.logerr("Vision grasp configuration error: %s", exc)
    except rospy.ROSInterruptException:
        pass
