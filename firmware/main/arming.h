// Whether /cmd_vel may move the robot. Pure C, tested on a laptop.
//
// After the board starts (power on, reset button, or a reboot because the agent
// went away), a node on the Pi may still be publishing the commands it was
// sending before. Obeying them would drive the robot off again the moment the
// link comes back. So the motors ignore moving commands until there has been a
// quiet spell with none, which a node left running never gives.
#pragma once
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    int64_t quiet_us;         // How long without a moving command arms the motors
    int64_t last_moving_us;   // Last moving command, or when the session started
    int64_t last_refused_us;  // Last moving command refused; 0 means never
    bool armed;
} arming_t;

// Call when the micro-ROS session is up and commands can start arriving.
void arming_start(arming_t *a, int64_t now_us, int64_t quiet_us);

// Call for every /cmd_vel. Returns true if the command may drive the motors.
// Zero commands always pass, and do not count as moving.
bool arming_check(arming_t *a, int64_t now_us, bool moving);

// True if a moving command was refused within the last second: the robot is
// being asked to move and is not, so tell someone.
bool arming_refusing(const arming_t *a, int64_t now_us);
