#!/usr/bin/env python3

import rospy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64

DEFAULT_JOINT_NAMES = [f"joint{i}" for i in range(1, 9)]


def parse_joint_names(raw_value):
    if isinstance(raw_value, list):
        return [str(value) for value in raw_value]
    normalized = str(raw_value).replace(",", " ").replace("[", " ").replace("]", " ")
    return [token for token in normalized.split() if token]


def build_controller_command_topic(prefix, joint_name):
    normalized_prefix = prefix.rstrip("/")
    if normalized_prefix:
        return f"{normalized_prefix}/{joint_name}_position_controller/command"
    return f"/{joint_name}_position_controller/command"


class JointStatesController:
    def __init__(self):
        rospy.init_node("joint_states_ctrl", anonymous=True)

        self.command_topic = rospy.get_param("~command_topic", "/joint_states")
        self.controller_command_prefix = rospy.get_param(
            "~controller_command_prefix", ""
        )
        self.publish_rate_hz = float(rospy.get_param("~publish_rate", 20.0))
        self.joint_names = parse_joint_names(
            rospy.get_param("~joint_names", DEFAULT_JOINT_NAMES)
        )
        self.mirror_joint = rospy.get_param("~mirror_joint", "")
        self.mirror_source_joint = rospy.get_param("~mirror_source_joint", "")
        self.mirror_scale = float(rospy.get_param("~mirror_scale", -1.0))

        self.target_positions = {name: None for name in self.joint_names}
        self.publishers = {
            name: rospy.Publisher(
                build_controller_command_topic(self.controller_command_prefix, name),
                Float64,
                queue_size=10,
            )
            for name in self.joint_names
        }

        rospy.loginfo(
            "joint_states_ctrl listening on %s for joints %s",
            self.command_topic,
            ", ".join(self.joint_names),
        )
        rospy.Subscriber(
            self.command_topic, JointState, self.joint_state_callback, queue_size=1
        )

    def joint_state_callback(self, msg):
        joint_positions = dict(zip(msg.name, msg.position))
        if self.mirror_joint and self.mirror_source_joint in joint_positions:
            joint_positions[self.mirror_joint] = (
                joint_positions[self.mirror_source_joint] * self.mirror_scale
            )

        for joint_name, position in joint_positions.items():
            if joint_name in self.target_positions:
                self.target_positions[joint_name] = position

    def spin(self):
        rate = rospy.Rate(self.publish_rate_hz)
        while not rospy.is_shutdown():
            for joint_name, target_position in self.target_positions.items():
                if target_position is not None:
                    self.publishers[joint_name].publish(Float64(target_position))
            rate.sleep()


def main():
    JointStatesController().spin()


if __name__ == "__main__":
    main()
