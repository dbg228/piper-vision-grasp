#!/usr/bin/env python3

import re
import time

import rospy
from sensor_msgs.msg import JointState


DEFAULT_JOINT_NAMES = [
    "joint1",
    "joint2",
    "joint3",
    "joint4",
    "joint5",
    "joint6",
    "joint7",
]
DEFAULT_COMMAND_TOPIC = "/joint_states_cmd"


def sleep_with_shutdown(duration):
    end_time = time.time() + max(duration, 0.0)
    while not rospy.is_shutdown() and time.time() < end_time:
        time.sleep(min(0.1, end_time - time.time()))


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


def wait_for_subscribers(publisher, timeout):
    end_time = time.time() + max(timeout, 0.0)
    while not rospy.is_shutdown() and time.time() < end_time:
        if publisher.get_num_connections() > 0:
            return True
        time.sleep(0.1)
    return publisher.get_num_connections() > 0


def parse_joint_names(raw_value):
    if isinstance(raw_value, list):
        return [str(value) for value in raw_value]
    normalized = str(raw_value).replace(",", " ").replace("[", " ").replace("]", " ")
    return [token for token in normalized.split() if token]


def main():
    rospy.init_node("initial_joint_pose_publisher", anonymous=False)

    enabled = rospy.get_param("~enabled", True)
    if not enabled:
        rospy.loginfo("Initial joint pose publisher disabled.")
        return

    joint_names = parse_joint_names(
        rospy.get_param("~joint_names", DEFAULT_JOINT_NAMES)
    )
    joint_positions = parse_joint_positions(
        rospy.get_param("~joint_positions", "0 0 0 0 0 0 0"),
        len(joint_names),
    )

    delay = float(rospy.get_param("~delay", 6.0))
    repeat_count = int(rospy.get_param("~repeat_count", 8))
    publish_rate = float(rospy.get_param("~publish_rate", 5.0))
    subscriber_timeout = float(rospy.get_param("~subscriber_timeout", 5.0))
    command_topic = rospy.get_param("~command_topic", DEFAULT_COMMAND_TOPIC)

    publisher = rospy.Publisher(command_topic, JointState, queue_size=1)

    rospy.loginfo(
        "Publishing initial joint pose to %s after %.2fs: %s",
        command_topic,
        delay,
        joint_positions,
    )
    sleep_with_shutdown(delay)

    if rospy.is_shutdown():
        return

    if not wait_for_subscribers(publisher, subscriber_timeout):
        rospy.logwarn(
            "No subscribers on %s after %.2fs, publishing initial pose anyway.",
            command_topic,
            subscriber_timeout,
        )

    msg = JointState()
    msg.name = joint_names
    msg.position = joint_positions

    publish_interval = 0.0 if publish_rate <= 0 else 1.0 / publish_rate
    for index in range(max(repeat_count, 1)):
        if rospy.is_shutdown():
            return
        msg.header.stamp = rospy.Time.now()
        publisher.publish(msg)
        if index + 1 < repeat_count:
            sleep_with_shutdown(publish_interval)

    rospy.loginfo("Initial joint pose published.")


if __name__ == "__main__":
    try:
        main()
    except ValueError as error:
        rospy.logerr("Failed to publish initial joint pose: %s", error)
