"""The printed chassis' sizes, for the CAD and the software alike. Millimetres.

The designs import these. The firmware and ROS can't, so after changing anything here run

    python3 scripts/robot_sizes.py

which writes their copies. CI fails when that was forgotten.
"""

# ---- As designed: the chassis is built from these. -----------------------------
wheel_diameter = 52      # Across the rollers
wheel_width = 25
wheel_base = 61.69       # Front axle to rear axle. The rear axle stays put, the front one moves
track_width = 175        # Left wheel centre to right wheel centre, with the wheels flush with the sides

# ---- As built: for the software only. ------------------------------------------
# A printed robot never matches its drawing exactly. A size measured on the real one goes here and
# replaces the one above in the firmware, without changing the CAD: {"wheel_diameter": 51.6}
measured = {}

# Where things are on the printed robot, from the point on the floor midway between the four
# wheels: (forward, left, up). None until they are decided; ROS then refuses chassis:=printed.
base_link = None         # The chassis' centre, (0, 0, its height)
lidar = None             # The lidar's centre
imu = None               # The IMU chip on the control board
