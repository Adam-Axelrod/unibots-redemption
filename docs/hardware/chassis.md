# Chassis

We are not using Yahboom's chassis. We are 3D printing our own, and reusing
the Yahboom car's motors, control board, lidar and battery. The design is in
[`cad/`](../../cad/README.md); until it's printed the robot still drives on
Yahboom's chassis, and the firmware and ROS use that one's sizes by default.

## Size

The footprint is **200 x 200 mm**, exactly at the limit.

- **R5** At the start of a match the whole robot must fit inside a
  **200 x 200 x 200 mm** cube, checked with a sizing tool. Wheels, lidar,
  wires and the team number sign all count.
- **R6** Once the match has started it may expand to **300 x 300 x 300 mm**,
  but only by itself: nothing actuated by hand. Both sizes are inspected.

At exactly 200 mm there is no margin for print tolerance or a protruding
screw. Measure the printed robot against a 200 mm box before an event.

## Wheels

**Mecanum.** `linear.y` in `/cmd_vel` moves the robot sideways, using
[our own firmware](../../firmware/README.md). Yahboom's ignores it. Strafing needs more
power than driving forward: on the floor it stalled at a 60% PWM cap and works at 85%.

Mecanum wheels come as two left-handed and two right-handed wheels, and must
be fitted in the right pattern or the robot cannot strafe. Looking down on the
robot, the rollers on the tops of the four wheels should form an **X**. To be
sure, test it with the wheels on the floor: a pure
strafe command (`linear.y` only) should slide the robot sideways. If it spins or
barely moves instead, swap the wheels diagonally.

Mecanum wheels slip, so wheel odometry drifts, especially in heading. The IMU
on the control board can correct heading; see
[esp32-board.md](esp32-board.md#imu).

## Required by the rules

To design in from the start, all checked at inspection:

| Rule | Requirement |
|---|---|
| R7 | Team number on the side, at least 50 x 50 mm |
| R11 | An easily reached **power switch**, so a field resetter can turn the robot off. The control board has one; make sure it's reachable |
| R12, G17 | A physical **start button** on the robot. Starting over SSH or a remote is not allowed. See [esp32-board.md](esp32-board.md#buttons-switch-and-buzzer) for the options |
| R13, R14 | Battery held securely, removable, and enclosed (see [battery.md](battery.md)) |
| R15 | No loose or dangling wires |
| R16 | No sharp edges or corners |
| R10 | Collision avoidance, so we don't ram other robots |

## Sensor positions

`ws/src/robot_bringup/launch/robot.launch.py` publishes where the lidar and IMU
sit relative to the robot's centre (`base_link`). Its default, `chassis:=yahboom`,
has the numbers measured on **Yahboom's** car, which are wrong for ours. Those for
`chassis:=printed` go in [`cad/params.py`](../../cad/params.py), and are still missing:

| In `params.py` | What to measure |
|---|---|
| `base_link` | height of the chassis centre above the floor |
| `lidar` | lidar's centre: forward, left, height |
| `imu` | control board's IMU chip: forward, left, height |

All in millimetres, from the point on the floor midway between the four wheels.
Then run `python3 scripts/robot_sizes.py`. The lidar's 0° must point straight
ahead; if it's mounted rotated, the launch file needs the yaw angle too.

## Collection mechanism

Not decided yet. The control board has two PWM servo ports; anything more needs
extra hardware. Game elements are 20 mm steel balls (Atoms, magnetic) and 30 mm
printed icosahedrons (Compounds); see the rulebook for scoring.
