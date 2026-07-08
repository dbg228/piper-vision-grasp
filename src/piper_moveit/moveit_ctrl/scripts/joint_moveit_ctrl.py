#!/usr/bin/env python

import random
import time

import rospy
from moveit_ctrl.srv import JointMoveitCtrl, JointMoveitCtrlRequest
from tf.transformations import quaternion_from_euler

ARM_JOINT_COUNT = 6
ENDPOSE_SIZE = 7


def call_joint_moveit_ctrl(
    service_name,
    joint_states=None,
    gripper=0.0,
    joint_endpose=None,
    max_velocity=0.5,
    max_acceleration=0.5,
):
    rospy.wait_for_service(service_name)
    try:
        moveit_service = rospy.ServiceProxy(service_name, JointMoveitCtrl)
        request = JointMoveitCtrlRequest()
        request.joint_states = list(joint_states or [0.0] * ARM_JOINT_COUNT)
        request.gripper = gripper
        request.joint_endpose = list(joint_endpose or [0.0] * ENDPOSE_SIZE)
        request.max_velocity = max_velocity
        request.max_acceleration = max_acceleration

        response = moveit_service(request)
        if response.status:
            rospy.loginfo("Successfully executed %s", service_name)
        else:
            rospy.logwarn(
                "Failed to execute %s, error code: %s",
                service_name,
                response.error_code,
            )
        return response
    except rospy.ServiceException as error:
        rospy.logerr("Service call %s failed: %s", service_name, error)
        return None


def call_joint_moveit_ctrl_arm(joint_states, max_velocity=0.5, max_acceleration=0.5):
    return call_joint_moveit_ctrl(
        "joint_moveit_ctrl_arm",
        joint_states=joint_states,
        max_velocity=max_velocity,
        max_acceleration=max_acceleration,
    )


def call_joint_moveit_ctrl_gripper(
    gripper_position, max_velocity=0.5, max_acceleration=0.5
):
    return call_joint_moveit_ctrl(
        "joint_moveit_ctrl_gripper",
        gripper=gripper_position,
        max_velocity=max_velocity,
        max_acceleration=max_acceleration,
    )


def call_joint_moveit_ctrl_piper(
    joint_states, gripper_position, max_velocity=0.5, max_acceleration=0.5
):
    return call_joint_moveit_ctrl(
        "joint_moveit_ctrl_piper",
        joint_states=joint_states,
        gripper=gripper_position,
        max_velocity=max_velocity,
        max_acceleration=max_acceleration,
    )

def convert_endpose(endpose):
    if len(endpose) == 6:
        x, y, z, roll, pitch, yaw = endpose
        qx, qy, qz, qw = quaternion_from_euler(roll, pitch, yaw)
        return [x, y, z, qx, qy, qz, qw]
    if len(endpose) == 7:
        return list(endpose)
    raise ValueError("Invalid endpose format! Must be 6 (Euler) or 7 (Quaternion) values.")

def call_joint_moveit_ctrl_endpose(endpose, max_velocity=0.5, max_acceleration=0.5):
    return call_joint_moveit_ctrl(
        "joint_moveit_ctrl_endpose",
        joint_endpose=convert_endpose(endpose),
        max_velocity=max_velocity,
        max_acceleration=max_acceleration,
    )

# 此处关节限制仅为测试使用，实际关节限制以READEME中为准
def randomval():
    arm_position = [
        random.uniform(-0.2, 0.2),  # 关节1
        random.uniform(0, 0.5),  # 关节2
        random.uniform(-0.5, 0),  # 关节3
        random.uniform(-0.2, 0.2),  # 关节4
        random.uniform(-0.2, 0.2),  # 关节5
        random.uniform(-0.2, 0.2)   # 关节6
    ]
    gripper_position = random.uniform(0, 0.035)

    return arm_position, gripper_position

def main():
    rospy.init_node("test_joint_moveit_ctrl", anonymous=True)
    for _ in range(10):
        call_joint_moveit_ctrl_arm(
            [0.0] * ARM_JOINT_COUNT,
            max_velocity=0.5,
            max_acceleration=0.5,
        )
        time.sleep(1)

if __name__ == "__main__":
    main()
