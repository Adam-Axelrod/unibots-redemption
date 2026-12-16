#include "arming.h"

void arming_start(arming_t *a, int64_t now_us, int64_t quiet_us)
{
    a->quiet_us = quiet_us;
    a->last_moving_us = now_us;
    a->last_refused_us = 0;
    a->armed = false;
}

bool arming_check(arming_t *a, int64_t now_us, bool moving)
{
    if (a->armed || !moving) return true;

    if (now_us - a->last_moving_us >= a->quiet_us) {
        a->armed = true;            // A fresh start: nothing was driving us
        return true;
    }
    a->last_moving_us = now_us;     // Still a stream of moves: keep waiting
    a->last_refused_us = now_us;
    return false;
}

bool arming_refusing(const arming_t *a, int64_t now_us)
{
    return a->last_refused_us != 0 && now_us - a->last_refused_us < 1000000;
}
