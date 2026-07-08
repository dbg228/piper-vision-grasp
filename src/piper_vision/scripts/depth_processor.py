#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
深度处理节点
结合YOLO检测结果和深度图，提取3D坐标
"""

import rospy
import cv2
import numpy as np
from sensor_msgs import point_cloud2
from sensor_msgs.msg import Image, CameraInfo, PointCloud2
from cv_bridge import CvBridge, CvBridgeError
from piper_vision.msg import DetectionArray, Target3D
from geometry_msgs.msg import Point, Quaternion
from std_msgs.msg import Header
from tf.transformations import quaternion_from_euler, quaternion_from_matrix, quaternion_matrix
from tf2_ros import Buffer, TransformException, TransformListener

class DepthProcessor:
    @staticmethod
    def parse_bool(value):
        if isinstance(value, bool):
            return value
        if isinstance(value, str):
            return value.strip().lower() in ('true', '1', 'yes', 'on')
        return bool(value)

    def __init__(self):
        rospy.init_node('depth_processor', anonymous=True)
        
        # 参数
        self.roi_size = rospy.get_param('~roi_size', 10)  # 提取深度时使用的ROI大小
        self.min_depth = rospy.get_param('~min_depth', 0.1)  # 最小深度（米）
        self.max_depth = rospy.get_param('~max_depth', 3.0)   # 最大深度（米）
        self.depth_topic = rospy.get_param('~depth_topic', '/camera/depth/image_raw')
        self.color_camera_info_topic = rospy.get_param('~color_camera_info_topic', '/camera/color/camera_info')
        self.depth_camera_info_topic = rospy.get_param('~depth_camera_info_topic', '/camera/depth/camera_info')
        self.base_frame = str(rospy.get_param('~base_frame', 'base_link')).strip() or 'base_link'
        self.projection_stride = max(1, int(rospy.get_param('~projection_stride', 4)))
        self.bbox_padding = max(0, int(rospy.get_param('~bbox_padding', 12)))
        self.foreground_percentile = float(rospy.get_param('~foreground_percentile', 35.0))
        self.min_projected_points = max(3, int(rospy.get_param('~min_projected_points', 12)))
        self.min_object_points = max(3, int(rospy.get_param('~min_object_points', 12)))
        self.output_frame = str(rospy.get_param('~output_frame', self.base_frame)).strip() or self.base_frame
        self.enable_grasp_pose_estimation = self.parse_bool(
            rospy.get_param('~enable_grasp_pose_estimation', True)
        )
        self.use_fixed_table_z = self.parse_bool(
            rospy.get_param('~use_fixed_table_z', True)
        )
        self.fixed_table_z = float(rospy.get_param('~fixed_table_z', 0.0))
        self.object_min_height = float(rospy.get_param('~object_min_height', 0.005))
        self.table_percentile = float(rospy.get_param('~table_percentile', 10.0))
        self.top_percentile = float(rospy.get_param('~top_percentile', 90.0))
        self.min_pca_points = max(6, int(rospy.get_param('~min_pca_points', 20)))
        self.grasp_axis_preference = str(rospy.get_param('~grasp_axis_preference', 'short')).strip().lower()
        self.axis_ratio_threshold = float(rospy.get_param('~axis_ratio_threshold', 1.15))
        self.top_slice_thickness = float(rospy.get_param('~top_slice_thickness', 0.02))
        self.top_slice_min_points = max(3, int(rospy.get_param('~top_slice_min_points', 10)))
        self.use_largest_xy_cluster = self.parse_bool(
            rospy.get_param('~use_largest_xy_cluster', True)
        )
        self.cluster_xy_tolerance = float(rospy.get_param('~cluster_xy_tolerance', 0.02))
        self.cluster_min_points = max(3, int(rospy.get_param('~cluster_min_points', 8)))
        self.enable_depth_roi_filter = self.parse_bool(
            rospy.get_param('~enable_depth_roi_filter', True)
        )
        self.depth_filter_roi_padding = max(0, int(rospy.get_param('~depth_filter_roi_padding', 4)))
        self.depth_median_kernel = max(0, int(rospy.get_param('~depth_median_kernel', 5)))
        if self.depth_median_kernel > 0 and self.depth_median_kernel % 2 == 0:
            self.depth_median_kernel += 1
        self.depth_bilateral_diameter = max(0, int(rospy.get_param('~depth_bilateral_diameter', 7)))
        self.depth_bilateral_sigma_color = float(rospy.get_param('~depth_bilateral_sigma_color', 0.02))
        self.depth_bilateral_sigma_space = float(rospy.get_param('~depth_bilateral_sigma_space', 5.0))
        self.enable_temporal_smoothing = self.parse_bool(
            rospy.get_param('~enable_temporal_smoothing', True)
        )
        self.position_smoothing_alpha = float(rospy.get_param('~position_smoothing_alpha', 0.35))
        self.max_tracking_jump = float(rospy.get_param('~max_tracking_jump', 0.05))
        self.tracking_timeout = float(rospy.get_param('~tracking_timeout', 1.0))
        self.publish_object_point_cloud = self.parse_bool(
            rospy.get_param('~publish_object_point_cloud', True)
        )
        
        self.bridge = CvBridge()
        self.depth_camera_info = None
        self.color_camera_info = None
        self.current_depth_image = None
        self.latest_detections = None
        self.tracked_objects = {}
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer)
        
        # 订阅
        rospy.Subscriber('/vision/detections', DetectionArray, self.detection_callback, queue_size=1)
        rospy.Subscriber(self.depth_topic, Image, self.depth_callback, queue_size=1)
        rospy.Subscriber(self.depth_camera_info_topic, CameraInfo, self.depth_camera_info_callback, queue_size=1)
        rospy.Subscriber(self.color_camera_info_topic, CameraInfo, self.color_camera_info_callback, queue_size=1)
        
        # 发布3D目标位置
        self.target_3d_pub = rospy.Publisher('/vision/target_3d', Target3D, queue_size=1)
        self.object_cloud_pub = rospy.Publisher('/vision/object_point_cloud', PointCloud2, queue_size=1)
        
        # 可选：发布处理后的深度图（用于可视化）
        self.depth_viz_pub = rospy.Publisher('/vision/depth_visualization', Image, queue_size=1)
        
        rospy.loginfo("Depth Processor node started")
        
    def depth_camera_info_callback(self, msg):
        """保存深度相机内参"""
        self.depth_camera_info = msg

    def color_camera_info_callback(self, msg):
        """保存彩色相机内参"""
        self.color_camera_info = msg
        
    def depth_callback(self, msg):
        """深度图回调函数"""
        try:
            # 用 passthrough 读取真实编码，兼容 16UC1/32FC1，并忽略误发到同名话题的 RGB 图像。
            depth_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')

            if depth_image.ndim != 2:
                rospy.logwarn_throttle(
                    5.0,
                    "Ignoring non-depth frame on %s with encoding %s",
                    self.depth_topic,
                    msg.encoding,
                )
                return

            if msg.encoding == '32FC1':
                self.current_depth_image = depth_image.astype(np.float32)
            elif msg.encoding in ('16UC1', 'mono16'):
                # Gazebo/OpenNI depth commonly arrives in millimeters.
                self.current_depth_image = depth_image.astype(np.float32) / 1000.0
            elif np.issubdtype(depth_image.dtype, np.floating):
                self.current_depth_image = depth_image.astype(np.float32)
            elif np.issubdtype(depth_image.dtype, np.unsignedinteger):
                self.current_depth_image = depth_image.astype(np.float32) / 1000.0
            else:
                rospy.logwarn_throttle(
                    5.0,
                    "Unsupported depth encoding %s on %s",
                    msg.encoding,
                    self.depth_topic,
                )
                return
            
            # 如果有检测结果，处理它们
            if self.latest_detections is not None:
                self.process_detections()
                
        except CvBridgeError as e:
            rospy.logerr("CvBridge error: %s", e)
        except Exception as e:
            rospy.logerr("Depth processing error: %s", e)
    
    def detection_callback(self, msg):
        """检测结果回调函数"""
        self.latest_detections = msg
        
        # 如果有深度图，立即处理
        if self.current_depth_image is not None:
            self.process_detections()

    def lookup_transform_matrix(self, target_frame, source_frame):
        try:
            transform = self.tf_buffer.lookup_transform(
                target_frame,
                source_frame,
                rospy.Time(0),
                timeout=rospy.Duration(0.5),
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
        return transform_matrix

    def resolve_output_frame(self, source_frame):
        return self.output_frame or source_frame

    def filter_object_points_in_base(self, points_base):
        points_base = np.asarray(points_base, dtype=np.float32)
        if points_base.ndim != 2 or points_base.shape[1] != 3:
            return None, None

        finite_mask = np.isfinite(points_base).all(axis=1)
        filtered_points = points_base[finite_mask]
        if len(filtered_points) < 3:
            return None, None

        if self.use_fixed_table_z:
            table_z = float(self.fixed_table_z)
        else:
            table_z = float(
                np.percentile(filtered_points[:, 2], np.clip(self.table_percentile, 0.0, 100.0))
            )

        object_points = filtered_points[filtered_points[:, 2] >= table_z + self.object_min_height]
        if len(object_points) < self.min_object_points:
            return None, table_z
        return object_points, table_z

    def build_top_slice(self, object_points):
        top_z = float(np.percentile(object_points[:, 2], np.clip(self.top_percentile, 0.0, 100.0)))
        slice_thickness = max(self.top_slice_thickness, 0.25 * self.object_min_height)
        top_slice = object_points[object_points[:, 2] >= (top_z - slice_thickness)]
        if len(top_slice) < self.top_slice_min_points:
            top_slice = object_points
        return top_slice, top_z

    def get_track_state(self, class_name):
        state = self.tracked_objects.get(class_name)
        if state is None:
            return None

        if rospy.Time.now().to_sec() - state['stamp'] > self.tracking_timeout:
            self.tracked_objects.pop(class_name, None)
            return None
        return state

    def find_xy_clusters(self, points_xy):
        if len(points_xy) == 0:
            return []

        tolerance_sq = max(self.cluster_xy_tolerance, 1e-4) ** 2
        deltas = points_xy[:, None, :] - points_xy[None, :, :]
        distance_sq = np.sum(deltas * deltas, axis=2)
        adjacency = distance_sq <= tolerance_sq

        visited = np.zeros(len(points_xy), dtype=bool)
        clusters = []
        for start_idx in range(len(points_xy)):
            if visited[start_idx]:
                continue

            stack = [start_idx]
            visited[start_idx] = True
            cluster_indices = []

            while stack:
                current_idx = stack.pop()
                cluster_indices.append(current_idx)
                neighbors = np.where(adjacency[current_idx] & ~visited)[0]
                if len(neighbors) > 0:
                    visited[neighbors] = True
                    stack.extend(neighbors.tolist())

            clusters.append(np.array(cluster_indices, dtype=np.int32))

        return clusters

    def compute_object_center(self, object_points):
        top_slice, top_z = self.build_top_slice(object_points)
        center_xy = np.median(top_slice[:, :2], axis=0)
        center_z = float(np.median(object_points[:, 2]))
        center = np.array([center_xy[0], center_xy[1], center_z], dtype=np.float32)
        return center, top_slice, top_z

    def select_and_stabilize_object_points(self, object_points_base, class_name):
        object_points = np.asarray(object_points_base, dtype=np.float32)
        if len(object_points) < 3:
            return None

        selected_points = object_points
        cluster_count = 1

        if self.use_largest_xy_cluster and len(object_points) >= self.cluster_min_points:
            xy = object_points[:, :2]
            clusters = self.find_xy_clusters(xy)
            if clusters:
                cluster_count = len(clusters)
                candidate_clusters = [
                    cluster for cluster in clusters if len(cluster) >= self.cluster_min_points
                ] or clusters

                state = self.get_track_state(class_name)
                if state is not None:
                    previous_center_xy = state['smoothed_center'][:2]
                    ranked_clusters = []
                    for cluster in candidate_clusters:
                        cluster_center_xy = np.median(xy[cluster], axis=0)
                        distance = float(np.linalg.norm(cluster_center_xy - previous_center_xy))
                        ranked_clusters.append((distance, -len(cluster), cluster))
                    ranked_clusters.sort(key=lambda item: (item[0], item[1]))
                    selected_points = object_points[ranked_clusters[0][2]]
                else:
                    selected_cluster = max(candidate_clusters, key=len)
                    selected_points = object_points[selected_cluster]

        raw_center, top_slice, top_z = self.compute_object_center(selected_points)
        published_points = selected_points
        smoothed_center = raw_center.copy()
        reused_previous = False

        state = self.get_track_state(class_name)
        if self.enable_temporal_smoothing and state is not None:
            previous_center = state['smoothed_center']
            center_jump = float(np.linalg.norm(raw_center - previous_center))
            if center_jump > self.max_tracking_jump and 'published_points' in state:
                published_points = state['published_points']
                smoothed_center = state['smoothed_center']
                raw_center = state['raw_center']
                reused_previous = True
                _, top_slice, top_z = self.compute_object_center(published_points)
            else:
                alpha = float(np.clip(self.position_smoothing_alpha, 0.0, 1.0))
                smoothed_center = ((1.0 - alpha) * previous_center) + (alpha * raw_center)
                published_points = selected_points + (smoothed_center - raw_center)
                _, top_slice, top_z = self.compute_object_center(published_points)
        elif self.enable_temporal_smoothing:
            published_points = selected_points

        self.tracked_objects[class_name] = {
            'stamp': rospy.Time.now().to_sec(),
            'raw_center': raw_center.copy(),
            'smoothed_center': smoothed_center.copy(),
            'published_points': np.asarray(published_points, dtype=np.float32),
        }

        return {
            'published_points': np.asarray(published_points, dtype=np.float32),
            'raw_points': selected_points,
            'raw_center': raw_center,
            'smoothed_center': smoothed_center,
            'top_slice': top_slice,
            'top_z': float(top_z),
            'cluster_count': int(cluster_count),
            'reused_previous': reused_previous,
        }

    def publish_object_cloud(self, object_points_base):
        if not self.publish_object_point_cloud:
            return
        if object_points_base is None or len(object_points_base) == 0:
            return

        header = Header()
        header.stamp = rospy.Time.now()
        header.frame_id = self.base_frame
        cloud = point_cloud2.create_cloud_xyz32(
            header,
            np.asarray(object_points_base, dtype=np.float32).tolist(),
        )
        self.object_cloud_pub.publish(cloud)

    def project_depth_pixels(self, u_depth, v_depth, z_depth, transform_matrix):
        if len(u_depth) == 0 or len(v_depth) == 0 or len(z_depth) == 0:
            return None, None

        fx_depth = self.depth_camera_info.K[0]
        fy_depth = self.depth_camera_info.K[4]
        cx_depth = self.depth_camera_info.K[2]
        cy_depth = self.depth_camera_info.K[5]

        x_depth = (u_depth - cx_depth) * z_depth / fx_depth
        y_depth = (v_depth - cy_depth) * z_depth / fy_depth

        depth_points = np.stack(
            [x_depth, y_depth, z_depth, np.ones_like(z_depth)],
            axis=1,
        )
        color_points_h = (transform_matrix @ depth_points.T).T
        color_points = color_points_h[:, :3]

        positive_z_mask = (
            (color_points[:, 2] > self.min_depth)
            & np.isfinite(color_points).all(axis=1)
        )
        return color_points[positive_z_mask], positive_z_mask

    def filter_depth_roi(self, depth_roi):
        roi = np.asarray(depth_roi, dtype=np.float32)
        if roi.size == 0:
            return roi

        valid_mask = (
            np.isfinite(roi)
            & (roi > self.min_depth)
            & (roi < self.max_depth)
        )
        if not np.any(valid_mask):
            return roi

        filtered_roi = roi.copy()
        fill_value = float(np.median(filtered_roi[valid_mask]))
        filtered_roi[~valid_mask] = fill_value

        if self.depth_median_kernel >= 3:
            filtered_roi = cv2.medianBlur(filtered_roi, self.depth_median_kernel)

        if self.depth_bilateral_diameter >= 3:
            filtered_roi = cv2.bilateralFilter(
                filtered_roi,
                self.depth_bilateral_diameter,
                self.depth_bilateral_sigma_color,
                self.depth_bilateral_sigma_space,
            )

        return filtered_roi

    def filtered_depth_values_for_pixels(self, pixel_u, pixel_v):
        if self.current_depth_image is None or len(pixel_u) == 0:
            return None

        height, width = self.current_depth_image.shape
        roi_x1 = max(0, int(np.min(pixel_u)) - self.depth_filter_roi_padding)
        roi_y1 = max(0, int(np.min(pixel_v)) - self.depth_filter_roi_padding)
        roi_x2 = min(width, int(np.max(pixel_u)) + self.depth_filter_roi_padding + 1)
        roi_y2 = min(height, int(np.max(pixel_v)) + self.depth_filter_roi_padding + 1)
        if roi_x1 >= roi_x2 or roi_y1 >= roi_y2:
            return None

        depth_roi = self.current_depth_image[roi_y1:roi_y2, roi_x1:roi_x2]
        filtered_roi = self.filter_depth_roi(depth_roi)
        return filtered_roi[pixel_v - roi_y1, pixel_u - roi_x1]

    def transform_points(self, points_xyz, source_frame, target_frame):
        if source_frame == target_frame:
            return np.array(points_xyz, dtype=np.float32)

        transform_matrix = self.lookup_transform_matrix(target_frame, source_frame)
        if transform_matrix is None:
            return None

        points_xyz = np.asarray(points_xyz, dtype=np.float32)
        if points_xyz.ndim != 2 or points_xyz.shape[1] != 3:
            return None

        homogeneous = np.concatenate(
            [points_xyz, np.ones((points_xyz.shape[0], 1), dtype=np.float32)],
            axis=1,
        )
        transformed = (transform_matrix @ homogeneous.T).T
        return transformed[:, :3]

    def transform_pose_components(self, position_xyz, orientation_xyzw, source_frame, target_frame):
        if source_frame == target_frame:
            return np.array(position_xyz, dtype=np.float32), np.array(orientation_xyzw, dtype=np.float64)

        transform_matrix = self.lookup_transform_matrix(target_frame, source_frame)
        if transform_matrix is None:
            return None, None

        position_xyz = np.asarray(position_xyz, dtype=np.float32)
        position_h = np.array([position_xyz[0], position_xyz[1], position_xyz[2], 1.0], dtype=np.float32)
        transformed_position = transform_matrix.dot(position_h)[:3]

        orientation_matrix = quaternion_matrix(orientation_xyzw)
        transformed_orientation = np.eye(4, dtype=np.float64)
        transformed_orientation[:3, :3] = transform_matrix[:3, :3].dot(orientation_matrix[:3, :3])
        transformed_quaternion = quaternion_from_matrix(transformed_orientation)
        return transformed_position, transformed_quaternion

    def estimate_grasp_pose(self, object_points_base, table_z):
        object_points = np.asarray(object_points_base, dtype=np.float32)
        if len(object_points) < self.min_pca_points:
            return None

        top_slice, top_z = self.build_top_slice(object_points)
        if len(top_slice) < 3:
            return None

        object_height = max(top_z - float(table_z), self.object_min_height)
        xy = top_slice[:, :2]
        xy_mean = np.mean(xy, axis=0)
        xy_centered = xy - xy_mean
        covariance = np.cov(xy_centered.T)
        if covariance.shape != (2, 2) or not np.isfinite(covariance).all():
            return None

        eigenvalues, eigenvectors = np.linalg.eigh(covariance)
        order = np.argsort(eigenvalues)[::-1]
        eigenvectors = eigenvectors[:, order]
        major_axis = eigenvectors[:, 0]
        major_axis /= np.linalg.norm(major_axis) + 1e-8
        minor_axis = eigenvectors[:, 1]
        minor_axis /= np.linalg.norm(minor_axis) + 1e-8

        major_proj = xy.dot(major_axis)
        minor_proj = xy.dot(minor_axis)
        major_min, major_max = np.min(major_proj), np.max(major_proj)
        minor_min, minor_max = np.min(minor_proj), np.max(minor_proj)
        major_len = float(major_max - major_min)
        minor_len = float(minor_max - minor_min)

        center_xy = np.median(xy, axis=0)
        center_z = float(table_z) + 0.5 * object_height

        axis_ratio = major_len / max(minor_len, 1e-6)
        if self.grasp_axis_preference == 'long':
            chosen_axis = major_axis
            grasp_span = major_len
        else:
            chosen_axis = minor_axis
            grasp_span = minor_len
        if axis_ratio < self.axis_ratio_threshold:
            chosen_axis = np.array([1.0, 0.0], dtype=np.float32)
            grasp_span = min(major_len, minor_len)

        if chosen_axis[0] < 0.0 or (abs(chosen_axis[0]) < 1e-6 and chosen_axis[1] < 0.0):
            chosen_axis = -chosen_axis

        yaw = float(np.arctan2(chosen_axis[1], chosen_axis[0]))
        quaternion_base = quaternion_from_euler(0.0, 0.0, yaw)

        return {
            'position_base': np.array([center_xy[0], center_xy[1], center_z], dtype=np.float32),
            'orientation_base': quaternion_base,
            'yaw': yaw,
            'major_length': major_len,
            'minor_length': minor_len,
            'height': object_height,
            'grasp_span': float(grasp_span),
            'table_z': float(table_z),
            'top_z': top_z,
            'top_slice_count': int(len(top_slice)),
            'object_point_count': int(len(object_points)),
        }

    def estimate_target_from_projected_depth(self, detection):
        if self.depth_camera_info is None or self.color_camera_info is None:
            return None

        h, w = self.current_depth_image.shape
        if h == 0 or w == 0:
            return None

        depth_frame = self.depth_camera_info.header.frame_id or "camera_depth_optical_frame"
        color_frame = self.color_camera_info.header.frame_id or "camera_color_optical_frame"
        transform_matrix = self.lookup_transform_matrix(color_frame, depth_frame)
        if transform_matrix is None:
            return None

        ys = np.arange(0, h, self.projection_stride, dtype=np.int32)
        xs = np.arange(0, w, self.projection_stride, dtype=np.int32)
        grid_x, grid_y = np.meshgrid(xs, ys)
        sampled_depths = self.current_depth_image[grid_y, grid_x]

        valid_mask = (
            (sampled_depths > self.min_depth)
            & (sampled_depths < self.max_depth)
            & np.isfinite(sampled_depths)
        )
        if not np.any(valid_mask):
            return None

        u_depth = grid_x[valid_mask].astype(np.float32)
        v_depth = grid_y[valid_mask].astype(np.float32)
        z_depth = sampled_depths[valid_mask].astype(np.float32)

        color_points, positive_z_mask = self.project_depth_pixels(
            u_depth,
            v_depth,
            z_depth,
            transform_matrix,
        )
        if color_points is None or not np.any(positive_z_mask):
            return None
        u_depth = u_depth[positive_z_mask]
        v_depth = v_depth[positive_z_mask]
        z_depth = z_depth[positive_z_mask]

        fx_color = self.color_camera_info.K[0]
        fy_color = self.color_camera_info.K[4]
        cx_color = self.color_camera_info.K[2]
        cy_color = self.color_camera_info.K[5]

        u_color = fx_color * color_points[:, 0] / color_points[:, 2] + cx_color
        v_color = fy_color * color_points[:, 1] / color_points[:, 2] + cy_color

        x1 = max(0.0, float(detection.x1) - self.bbox_padding)
        y1 = max(0.0, float(detection.y1) - self.bbox_padding)
        x2 = min(float(self.color_camera_info.width - 1), float(detection.x2) + self.bbox_padding)
        y2 = min(float(self.color_camera_info.height - 1), float(detection.y2) + self.bbox_padding)

        bbox_mask = (
            (u_color >= x1)
            & (u_color <= x2)
            & (v_color >= y1)
            & (v_color <= y2)
        )
        if np.count_nonzero(bbox_mask) < self.min_projected_points:
            return None

        matched_points = color_points[bbox_mask]
        matched_u_depth = u_depth[bbox_mask].astype(np.int32)
        matched_v_depth = v_depth[bbox_mask].astype(np.int32)

        if self.enable_depth_roi_filter:
            filtered_depths = self.filtered_depth_values_for_pixels(matched_u_depth, matched_v_depth)
            if filtered_depths is not None:
                valid_filtered_mask = (
                    np.isfinite(filtered_depths)
                    & (filtered_depths > self.min_depth)
                    & (filtered_depths < self.max_depth)
                )
                if np.count_nonzero(valid_filtered_mask) >= self.min_projected_points:
                    matched_points, filtered_positive_mask = self.project_depth_pixels(
                        matched_u_depth[valid_filtered_mask].astype(np.float32),
                        matched_v_depth[valid_filtered_mask].astype(np.float32),
                        filtered_depths[valid_filtered_mask].astype(np.float32),
                        transform_matrix,
                    )
                    if matched_points is None:
                        return None
                    if filtered_positive_mask is not None and len(matched_points) < self.min_projected_points:
                        return None

        matched_points_base = self.transform_points(matched_points, color_frame, self.base_frame)
        if matched_points_base is None:
            return None

        object_points_base, table_z = self.filter_object_points_in_base(matched_points_base)
        if object_points_base is None:
            return None

        stabilized = self.select_and_stabilize_object_points(object_points_base, detection.class_name)
        if stabilized is None:
            return None

        center = stabilized['smoothed_center']
        return {
            'point': Point(
                x=float(center[0]),
                y=float(center[1]),
                z=float(center[2]),
            ),
            'frame_id': self.base_frame,
            'support_count': len(matched_points),
            'bbox_point_count': int(len(matched_points_base)),
            'object_point_count': int(len(stabilized['published_points'])),
            'table_z': float(table_z),
            'top_z': float(stabilized['top_z']),
            'cluster_count': int(stabilized['cluster_count']),
            'reused_previous': bool(stabilized['reused_previous']),
            'raw_center': stabilized['raw_center'],
            'smoothed_center': stabilized['smoothed_center'],
            'matched_points_base': matched_points_base,
            'object_points_base': stabilized['published_points'],
            'selected_points': stabilized['top_slice'],
        }

    def estimate_target_from_roi_depth(self, detection):
        if self.depth_camera_info is None:
            return None

        center_x = int(detection.center_x)
        center_y = int(detection.center_y)
        h, w = self.current_depth_image.shape
        if center_x < 0 or center_x >= w or center_y < 0 or center_y >= h:
            return None

        half_roi = max(1, int(self.roi_size // 2))
        roi_x1 = max(0, center_x - half_roi)
        roi_y1 = max(0, center_y - half_roi)
        roi_x2 = min(w, center_x + half_roi)
        roi_y2 = min(h, center_y + half_roi)
        roi = self.current_depth_image[roi_y1:roi_y2, roi_x1:roi_x2]

        x1 = max(0, int(detection.x1))
        y1 = max(0, int(detection.y1))
        x2 = min(w, int(detection.x2))
        y2 = min(h, int(detection.y2))

        valid_mask = (roi > self.min_depth) & (roi < self.max_depth) & np.isfinite(roi)
        valid_depths = roi[valid_mask]

        if len(valid_depths) == 0:
            fallback_roi = self.current_depth_image[y1:y2, x1:x2]
            valid_mask = (
                (fallback_roi > self.min_depth)
                & (fallback_roi < self.max_depth)
                & np.isfinite(fallback_roi)
            )
            valid_depths = fallback_roi[valid_mask]

        if len(valid_depths) == 0:
            return None

        depth = float(np.median(valid_depths))
        fx = self.depth_camera_info.K[0]
        fy = self.depth_camera_info.K[4]
        cx = self.depth_camera_info.K[2]
        cy = self.depth_camera_info.K[5]

        x = (center_x - cx) * depth / fx
        y = (center_y - cy) * depth / fy
        frame_id = self.depth_camera_info.header.frame_id or "camera_depth_optical_frame"
        return {
            'point': Point(x=float(x), y=float(y), z=float(depth)),
            'frame_id': frame_id,
            'support_count': len(valid_depths),
            'matched_points': None,
            'selected_points': None,
        }
    
    def process_detections(self):
        """处理检测结果，提取3D坐标"""
        if self.latest_detections is None or self.current_depth_image is None:
            return
            
        if self.depth_camera_info is None:
            rospy.logwarn_throttle(2.0, "Depth camera info not available yet")
            return
            
        if len(self.latest_detections.detections) == 0:
            return

        # 处理每个检测结果
        for detection in self.latest_detections.detections:
            try:
                projected_result = self.estimate_target_from_projected_depth(detection)
                grasp_estimate = None
                orientation = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)
                if projected_result is not None:
                    point_3d = projected_result['point']
                    frame_id = projected_result['frame_id']
                    support_count = projected_result['support_count']
                    self.publish_object_cloud(projected_result['object_points_base'])
                    rospy.loginfo_throttle(
                        2.0,
                        "Projected tabletop cloud for %s: bbox_points=%d, object_points=%d, clusters=%d, table_z=%.3f, top_z=%.3f, center_raw=(%.3f, %.3f, %.3f), center_smooth=(%.3f, %.3f, %.3f), hold_prev=%s",
                        detection.class_name,
                        projected_result['bbox_point_count'],
                        projected_result['object_point_count'],
                        projected_result['cluster_count'],
                        projected_result['table_z'],
                        projected_result['top_z'],
                        projected_result['raw_center'][0],
                        projected_result['raw_center'][1],
                        projected_result['raw_center'][2],
                        projected_result['smoothed_center'][0],
                        projected_result['smoothed_center'][1],
                        projected_result['smoothed_center'][2],
                        projected_result['reused_previous'],
                    )
                else:
                    roi_result = self.estimate_target_from_roi_depth(detection)
                    if roi_result is None:
                        rospy.logwarn_throttle(2.0, "No valid depth values for detection: %s", detection.class_name)
                        continue
                    point_3d = roi_result['point']
                    frame_id = roi_result['frame_id']
                    support_count = roi_result['support_count']
                    rospy.loginfo_throttle(
                        2.0,
                        "Fallback ROI depth for %s with %d supporting pixels",
                        detection.class_name,
                        support_count,
                    )

                publish_frame = self.resolve_output_frame(frame_id)
                if (
                    self.enable_grasp_pose_estimation
                    and projected_result is not None
                    and projected_result['object_points_base'] is not None
                ):
                    grasp_estimate = self.estimate_grasp_pose(
                        projected_result['object_points_base'],
                        projected_result['table_z'],
                    )
                    if grasp_estimate is not None:
                        position_xyz = grasp_estimate['position_base']
                        orientation_xyzw = grasp_estimate['orientation_base']
                        if publish_frame != self.base_frame:
                            position_xyz, orientation_xyzw = self.transform_pose_components(
                                position_xyz,
                                orientation_xyzw,
                                self.base_frame,
                                publish_frame,
                            )
                        if position_xyz is not None and orientation_xyzw is not None:
                            point_3d = Point(
                                x=float(position_xyz[0]),
                                y=float(position_xyz[1]),
                                z=float(position_xyz[2]),
                            )
                            orientation = Quaternion(
                                x=float(orientation_xyzw[0]),
                                y=float(orientation_xyzw[1]),
                                z=float(orientation_xyzw[2]),
                                w=float(orientation_xyzw[3]),
                            )
                            frame_id = publish_frame
                            rospy.loginfo_throttle(
                                2.0,
                                "Estimated top-grasp pose for %s in %s: center=(%.3f, %.3f, %.3f), yaw=%.3f, size=(%.3f, %.3f, %.3f), grasp_span=%.3f, table_z=%.3f, top_z=%.3f, top_slice=%d/%d",
                                detection.class_name,
                                frame_id,
                                point_3d.x,
                                point_3d.y,
                                point_3d.z,
                                grasp_estimate['yaw'],
                                grasp_estimate['major_length'],
                                grasp_estimate['minor_length'],
                                grasp_estimate['height'],
                                grasp_estimate['grasp_span'],
                                grasp_estimate['table_z'],
                                grasp_estimate['top_z'],
                                grasp_estimate['top_slice_count'],
                                grasp_estimate['object_point_count'],
                            )
                elif publish_frame != frame_id:
                    transformed_point, _ = self.transform_pose_components(
                        [point_3d.x, point_3d.y, point_3d.z],
                        [0.0, 0.0, 0.0, 1.0],
                        frame_id,
                        publish_frame,
                    )
                    if transformed_point is not None:
                        point_3d = Point(
                            x=float(transformed_point[0]),
                            y=float(transformed_point[1]),
                            z=float(transformed_point[2]),
                        )
                        frame_id = publish_frame

                # 创建3D目标消息
                target_3d = Target3D()
                target_3d.header = self.latest_detections.header
                target_3d.header.stamp = rospy.Time.now()
                target_3d.header.frame_id = frame_id
                target_3d.class_name = detection.class_name
                target_3d.confidence = detection.confidence
                target_3d.position = point_3d
                target_3d.orientation = orientation
                target_3d.major_length = 0.0
                target_3d.minor_length = 0.0
                target_3d.height = 0.0
                target_3d.grasp_span = 0.0
                if self.enable_grasp_pose_estimation and projected_result is not None and grasp_estimate is not None:
                    target_3d.major_length = float(grasp_estimate['major_length'])
                    target_3d.minor_length = float(grasp_estimate['minor_length'])
                    target_3d.height = float(grasp_estimate['height'])
                    target_3d.grasp_span = float(grasp_estimate['grasp_span'])
                
                # 发布3D目标位置
                self.target_3d_pub.publish(target_3d)
                
                rospy.loginfo(
                    "Published 3D target: %s at (%.3f, %.3f, %.3f) m in %s",
                    detection.class_name,
                    point_3d.x,
                    point_3d.y,
                    point_3d.z,
                    frame_id,
                )
                
            except Exception as e:
                rospy.logerr("Error processing detection: %s", e)
                continue

if __name__ == '__main__':
    try:
        processor = DepthProcessor()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
