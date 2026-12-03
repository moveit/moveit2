# MoveIt Servo Demos

Demos of `moveit_servo` with a simulated Panda arm and RViz:

- `ros2 launch moveit_servo_demos demo_ros_api.launch.py` starts `servo_node`, which takes commands on ROS topics.
- `ros2 launch moveit_servo_demos demo_joint_jog.launch.py`, `demo_twist.launch.py` and `demo_pose.launch.py` start the demos of the C++ interface.

Add `rviz:=false` to run a demo without RViz. The launch tests do this to check on every change that the demos still move the arm.

See the [Realtime Arm Servoing Tutorial](https://moveit.picknik.ai/main/doc/examples/realtime_servo/realtime_servo_tutorial.html) for how to use them.
