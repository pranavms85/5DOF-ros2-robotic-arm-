A 5DOF robotic arm with ros2 control

COMMANTS
Initialize ros2;
	cd [your_ws]
	source install/setup.bash
camera calibration;
  ros2 run arm_pose_goal camera_calibration
	#bring the ArUco markers to the camera (marker id:0, size = 150mm)
click to move;
  ros2 run arm_pose_goal click_to_move
	#click on robot base center and +x direction (usually 90deg base direction)
object pickup;
	ros2 run arm_pose_goal object_pickup
