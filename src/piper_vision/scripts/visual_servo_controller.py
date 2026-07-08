#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
视觉伺服控制器
订阅3D目标位置和当前末端位姿，计算控制命令
"""

import rospy
import numpy as np
from geometry_msgs.msg import PoseStamped, Point
from piper_vision.msg import Target3D
from piper_msgs.msg import PosCmd
from tf2_ros import Buffer, TransformListener, TransformException
from tf.transformations import quaternion_from_euler, euler_from_quaternion
try:
    from tf2_geometry_msgs import do_transform_point
    TF2_GEOMETRY_AVAILABLE = True
except ImportError:
    TF2_GEOMETRY_AVAILABLE = False
    rospy.logwarn("tf2_geometry_msgs not available, using simple transform")

class VisualServoController:
    def __init__(self):
        rospy.init_node('visual_servo_controller', anonymous=True)
        
        # 参数
        self.control_rate = rospy.get_param('~control_rate', 20.0)  # Hz
        self.kp_position = rospy.get_param('~kp_position', 0.5)
        self.kp_orientation = rospy.get_param('~kp_orientation', 0.3)
        self.max_velocity = rospy.get_param('~max_velocity', 0.1)  # m/s
        self.target_frame = rospy.get_param('~target_frame', 'base_link')  # 目标坐标系
        
        # 状态变量
        self.current_pose = None
        self.target_3d = None
        
        # TF变换
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer)
        
        # 订阅
        rospy.Subscriber('/vision/target_3d', Target3D, self.target_callback, queue_size=1)
        rospy.Subscriber('/end_pose', PoseStamped, self.pose_callback, queue_size=1)
        
        # 发布控制命令
        self.cmd_pub = rospy.Publisher('/pos_cmd', PosCmd, queue_size=1)
        
        # 控制循环
        self.rate = rospy.Rate(self.control_rate)
        
        rospy.loginfo("Visual Servo Controller started")
        rospy.loginfo("Control rate: %.1f Hz", self.control_rate)
        rospy.loginfo("Target frame: %s", self.target_frame)
        
        # 启动控制循环
        self.control_loop()
        
    def target_callback(self, msg):
        """目标3D位置回调"""
        self.target_3d = msg
        
    def pose_callback(self, msg):
        """当前末端位姿回调"""
        self.current_pose = msg.pose
        
    def transform_to_base_frame(self, point_camera, frame_camera="camera_optical_frame"):
        """将相机坐标系下的点转换到base_link坐标系"""
        try:
            # 等待TF变换可用
            transform = self.tf_buffer.lookup_transform(
                self.target_frame, 
                frame_camera, 
                rospy.Time(0),
                timeout=rospy.Duration(1.0)
            )
            
            if TF2_GEOMETRY_AVAILABLE:
                # 使用tf2_geometry_msgs进行精确变换
                from geometry_msgs.msg import PointStamped
                
                point_stamped = PointStamped()
                point_stamped.header.frame_id = frame_camera
                point_stamped.point = point_camera
                
                # 执行变换
                point_transformed = do_transform_point(point_stamped, transform)
                return point_transformed.point
            else:
                # 简单变换（近似，仅用于测试）
                # 注意：这假设主要是平移，实际应用中需要完整变换
                trans = transform.transform.translation
                point_base = Point()
                point_base.x = point_camera.x + trans.x
                point_base.y = point_camera.y + trans.y
                point_base.z = point_camera.z + trans.z
                return point_base
            
        except TransformException as e:
            rospy.logwarn("TF transform error: %s", e)
            return None
        except Exception as e:
            rospy.logerr("Transform error: %s", e)
            return None
    
    def compute_control_command(self):
        """计算控制命令"""
        if self.current_pose is None or self.target_3d is None:
            return None
        
        # 将目标位置从相机坐标系转换到base_link坐标系
        target_point_base = self.transform_to_base_frame(
            self.target_3d.position,
            self.target_3d.header.frame_id
        )
        
        if target_point_base is None:
            return None
        
        # 位置误差
        pos_error = np.array([
            target_point_base.x - self.current_pose.position.x,
            target_point_base.y - self.current_pose.position.y,
            target_point_base.z - self.current_pose.position.z
        ])
        
        # 姿态误差（简化处理，使用当前姿态）
        current_euler = euler_from_quaternion([
            self.current_pose.orientation.x,
            self.current_pose.orientation.y,
            self.current_pose.orientation.z,
            self.current_pose.orientation.w
        ])
        
        # 控制律：位置使用PBVS，姿态保持当前姿态（可根据需要调整）
        desired_pos = np.array([
            self.current_pose.position.x,
            self.current_pose.position.y,
            self.current_pose.position.z
        ]) + self.kp_position * pos_error
        
        # 速度限制
        pos_velocity = np.linalg.norm(pos_error) * self.kp_position
        if pos_velocity > self.max_velocity:
            desired_pos = np.array([
                self.current_pose.position.x,
                self.current_pose.position.y,
                self.current_pose.position.z
            ]) + (pos_error / np.linalg.norm(pos_error)) * self.max_velocity / self.control_rate
        
        # 创建控制命令
        cmd = PosCmd()
        cmd.x = desired_pos[0]
        cmd.y = desired_pos[1]
        cmd.z = desired_pos[2]
        cmd.roll, cmd.pitch, cmd.yaw = current_euler  # 保持当前姿态
        cmd.gripper = 0.0
        
        return cmd
    
    def control_loop(self):
        """主控制循环"""
        while not rospy.is_shutdown():
            if self.target_3d is not None and self.current_pose is not None:
                cmd = self.compute_control_command()
                
                if cmd is not None:
                    self.cmd_pub.publish(cmd)
                    
                    # 计算误差用于监控
                    pos_error = np.array([
                        self.target_3d.position.x - self.current_pose.position.x,
                        self.target_3d.position.y - self.current_pose.position.y,
                        self.target_3d.position.z - self.current_pose.position.z
                    ])
                    error_norm = np.linalg.norm(pos_error)
                    
                    if error_norm > 0.01:  # 只记录有意义的误差
                        rospy.loginfo("Position error: %.3f m, Target: %s", 
                                     error_norm, self.target_3d.class_name)
            
            self.rate.sleep()

if __name__ == '__main__':
    try:
        controller = VisualServoController()
    except rospy.ROSInterruptException:
        pass
