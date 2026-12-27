# The chassis

The printed robot's CAD, as [build123d](https://build123d.readthedocs.io) Python: 200 x 200 mm,
to replace Yahboom's car. It isn't printed yet; the parts are still in Yahboom's.

| File | |
|---|---|
| [`params.py`](params.py) | **The sizes the software needs too**: wheels, wheel base, track, where the sensors sit |
| `designs/chassis.py` | The chassis: base plate (`body`), `back_panel`, `left_claw`, `right_claw`, `left_panel`, `right_panel` |
| `designs/simplified_windmill.py` | The windmill, a simplified shape, on a revolute joint |

In the designs y = 0 is the **front**, +x is **left** and z = 0 is the floor.

## Changing a size

Change `wheel_base`, `track_width`, `wheel_diameter` or `wheel_width` in `params.py`, not in the
chassis: its arches, motor plates and motor holes follow. Then, from the repo root:

```bash
python3 scripts/robot_sizes.py
```

That updates the copies the firmware ([`chassis_printed.h`](../firmware/main/chassis_printed.h)) and
ROS (`printed_chassis.py` in `robot_bringup`) use. Commit them together. CI fails if a copy is out
of date. Nothing on today's robot changes until the switch below.

Tried and valid: wheel base 57 to 78 mm, wheels of 48 to 56 mm. The chassis is `track_width +
wheel_width` wide, so any more than 200 breaks rule R5.

**Drawing and reality differ.** Measure the printed robot and put what you find in `measured` in
`params.py`: the software then uses that, and the CAD stays as designed.

## Moving to the printed chassis

1. Decide or measure `base_link`, `lidar` and `imu` in `params.py`, and measure the wheels.
2. Run `scripts/robot_sizes.py`.
3. Set `CHASSIS_PRINTED` to 1 in [`firmware/main/chassis.h`](../firmware/main/chassis.h), build and
   flash. Check the wheel directions lifted, as the motors were rewired.
4. Start ROS with `chassis:=printed`, and make it the default in `robot.launch.py`.

## Opening it

The designs need [our version of CAAD](https://github.com/Adam-Axelrod/caad/tree/pc-service), which
runs on Adam's PC and shows this folder as the project `unibots`. It saves changes to these files
and leaves committing to you: make a branch first ([CONTRIBUTING.md](../CONTRIBUTING.md)).
