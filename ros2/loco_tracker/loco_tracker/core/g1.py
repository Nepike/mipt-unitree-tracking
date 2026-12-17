"""Unitree G1 (29 DoF) constants shared by the control core and the robot process."""

WAIST_YAW, WAIST_ROLL, WAIST_PITCH = 12, 13, 14
ARM_SDK_WEIGHT = 29                 # rt/arm_sdk: motor_cmd[29].q carries the SDK weight 0..1
LEGS = tuple(range(12))
ARMS = tuple(range(15, 29))
UPPER = (WAIST_YAW, WAIST_ROLL, WAIST_PITCH) + ARMS
KP_ARM, KD_ARM = 60.0, 1.5          # official arm_sdk example
KP_WAIST, KD_WAIST = 240.0, 6.0     # official ROS2 example (x4 for waist)
FSM_WALK = 801                      # walking mode switched on with the remote (not 200/500 as in LocoClient.Start)
