#!/usr/bin/env python

import rospy
from geometry_msgs.msg import Pose
from moveit_commander import MoveGroupCommander, RobotCommander, roscpp_initialize

from moveit_ctrl.srv import JointMoveitCtrl, JointMoveitCtrlResponse

class JointMoveitCtrlServer:
    def __init__(self):
        rospy.init_node("joint_moveit_ctrl_server")

        roscpp_initialize([])
        self.robot = RobotCommander()
        available_groups = set(self.robot.get_group_names())
        rospy.loginfo("Available MoveIt groups: %s", sorted(available_groups))

        self.move_groups = {
            name: MoveGroupCommander(name)
            for name in ("arm", "gripper", "piper")
            if name in available_groups
        }
        for name in sorted(self.move_groups):
            rospy.loginfo("Initialized %s move group.", name)

        rospy.Service(
            "joint_moveit_ctrl_arm", JointMoveitCtrl, self.handle_joint_moveit_ctrl_arm
        )
        rospy.Service(
            "joint_moveit_ctrl_gripper",
            JointMoveitCtrl,
            self.handle_joint_moveit_ctrl_gripper,
        )
        rospy.Service(
            "joint_moveit_ctrl_piper",
            JointMoveitCtrl,
            self.handle_joint_moveit_ctrl_piper,
        )
        rospy.Service(
            "joint_moveit_ctrl_endpose",
            JointMoveitCtrl,
            self.handle_joint_moveit_ctrl_endpose,
        )

        rospy.loginfo("Joint MoveIt Control Services Ready.")

    @staticmethod
    def _response(status, error_code=0):
        return JointMoveitCtrlResponse(status=status, error_code=error_code)

    @staticmethod
    def _clamp_scaling(value):
        return max(1e-6, min(1.0 - 1e-6, value))

    def _get_move_group(self, group_name):
        move_group = self.move_groups.get(group_name)
        if move_group is None:
            rospy.logerr("%s move group is not initialized.", group_name.capitalize())
        return move_group

    def _configure_motion(self, move_group, request):
        max_velocity = self._clamp_scaling(request.max_velocity)
        max_acceleration = self._clamp_scaling(request.max_acceleration)
        move_group.set_max_velocity_scaling_factor(max_velocity)
        move_group.set_max_acceleration_scaling_factor(max_acceleration)
        rospy.loginfo(
            "max_velocity: %s max_acceleration: %s",
            max_velocity,
            max_acceleration,
        )

    def _execute_joint_goal(self, group_name, label, joint_goal, request):
        rospy.loginfo("Received %s joint movement request.", label.lower())
        move_group = self._get_move_group(group_name)
        if move_group is None:
            return self._response(False, 1)

        try:
            move_group.set_joint_value_target(joint_goal)
            self._configure_motion(move_group, request)
            success = move_group.go(wait=True)
            move_group.stop()
            rospy.loginfo("%s movement executed successfully.", label)
            return self._response(bool(success), 0 if success else 2)
        except Exception as error:
            rospy.logerr("Exception during %s movement: %s", label.lower(), error)
            return self._response(False, 3)

    @staticmethod
    def _build_pose(endpose):
        target_pose = Pose()
        target_pose.position.x = endpose[0]
        target_pose.position.y = endpose[1]
        target_pose.position.z = endpose[2]
        target_pose.orientation.x = endpose[3]
        target_pose.orientation.y = endpose[4]
        target_pose.orientation.z = endpose[5]
        target_pose.orientation.w = endpose[6]
        return target_pose

    def handle_joint_moveit_ctrl_arm(self, request):
        return self._execute_joint_goal("arm", "Arm", request.joint_states[:6], request)

    def handle_joint_moveit_ctrl_gripper(self, request):
        return self._execute_joint_goal(
            "gripper", "Gripper", [request.gripper], request
        )

    def handle_joint_moveit_ctrl_piper(self, request):
        joint_goal = list(request.joint_states[:6]) + [request.gripper]
        return self._execute_joint_goal("piper", "Piper", joint_goal, request)

    def handle_joint_moveit_ctrl_endpose(self, request):
        rospy.loginfo("Received endpose movement request.")
        move_group = self._get_move_group("arm")
        if move_group is None:
            return self._response(False, 1)
        if len(request.joint_endpose) != 7:
            rospy.logerr(
                "Invalid joint_endpose size. It must be 7 (Quaternion), got %s.",
                len(request.joint_endpose),
            )
            return self._response(False, 1)

        quaternion = request.joint_endpose[3:]
        rospy.loginfo(
            "Using Quaternion for orientation: (qx, qy, qz, qw) -> %f, %f, %f, %f",
            *quaternion
        )
        try:
            move_group.set_pose_target(self._build_pose(request.joint_endpose))
            self._configure_motion(move_group, request)
            success = move_group.go(wait=True)
            move_group.stop()
            move_group.clear_pose_targets()
            rospy.loginfo("Endpose movement executed successfully.")
            return self._response(bool(success), 0 if success else 2)
        except Exception as error:
            rospy.logerr("Exception during endpose movement: %s", error)
            return self._response(False, 3)

if __name__ == "__main__":
    JointMoveitCtrlServer()
    rospy.spin()
