# TP programs

This folder contains two TP programs that must be installed on the robot controller to allow Ethernet/IP communication.

### ROS2.TP
This program is necessary to command the robot with the ros2_fanuc_interface.
It reads the command position written via Ethernet/IP from the remote PC, and executes a motion to the position written in Position Register 5 (PR[5]) while R[1]=1.
The driver's PR is the `target_pr` launch/xacro argument (default 5; `cmd_pos_register` is the old name and still accepted), and its run flag is `flag_register` (default 1). The ARC Mate 100iC uses PR[2] and R[72], see `arcmate100ic/CHASE_TEST.LS`. It must match the PR used in ROS2.TP on the controller. The `ROS2.TP` file in this folder is the older version that still uses PR[2]; edit the program on the pendant.

### ROS2_DMP.TP (experimental)
This program allows to switch from direct position control to DMP for small trajectory modification. To set up the robot, some additional configuration must be fixed on the robot side, to let the DMP module modify the trajectory reciving commands from the remote pc.
