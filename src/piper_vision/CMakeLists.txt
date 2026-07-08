cmake_minimum_required(VERSION 3.0.2)
project(piper_vision)

find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
  sensor_msgs
  geometry_msgs
  gazebo_msgs
  cv_bridge
  image_transport
  tf
  tf2_ros
  piper_msgs
  message_generation
)

add_message_files(
  FILES
  Detection.msg
  DetectionArray.msg
  Target3D.msg
)

generate_messages(
  DEPENDENCIES
  std_msgs
  sensor_msgs
  geometry_msgs
)

catkin_package(
  CATKIN_DEPENDS rospy std_msgs sensor_msgs geometry_msgs gazebo_msgs cv_bridge image_transport tf tf2_ros piper_msgs message_runtime
)

catkin_install_python(PROGRAMS
  scripts/yolo_detector.py
  scripts/depth_processor.py
  scripts/visual_servo_controller.py
  scripts/test_detection.py
  scripts/collect_training_data.py
  scripts/audit_yolo_dataset.py
  scripts/camera_truth_debugger.py
  scripts/target_pose_commander.py
  scripts/train_yolo.py
  scripts/vision_grasp_executor.py
  scripts/vision_target_debugger.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

include_directories(
  ${catkin_INCLUDE_DIRS}
)
