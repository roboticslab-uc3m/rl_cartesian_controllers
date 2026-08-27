cmake_minimum_required(VERSION 3.19)
project(rl_cartesian_control_msgs)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  srv/ActuateTool.srv
  srv/ChangeTool.srv
  srv/ForceControl.srv
  srv/MoveVelocity.srv
  srv/SolvePose.srv
  action/JointTrajectory.action
  action/PoseTrajectory.action
  DEPENDENCIES std_msgs geometry_msgs
)

ament_package()
