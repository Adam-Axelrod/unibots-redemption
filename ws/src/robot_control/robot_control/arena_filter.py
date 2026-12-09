"""Where are we in the arena? A particle filter, in plain numpy. No ROS in here.

The arena is a square of walls. To a lidar it looks the same from all four
sides: the scoring nets are outside the walls, and the only markers are
AprilTags, which need a camera. So the lidar cannot say which wall is which
from scratch. What it can do is keep track from a known start, and the rules
give us one: touching our own wall, between the grey lines.

The filter keeps a few hundred guesses ("particles") of the robot's pose:

  predict  Move every guess by what the wheels say we moved, plus some random
           error, because mecanum wheels slip. The cloud spreads out.
  correct  Score every guess by how well the lidar scan, drawn from that guess,
           lands on the walls. Guesses that put the points on the walls score
           high. Points far from any wall (another robot, a person's leg) only
           cost a little, so a few of them do not drag the estimate away.
  resample Keep guesses in proportion to their score. The cloud tightens.

Arena frame, in metres: our own wall runs along y = 0, from x = 0 to x = size,
and the arena is the square [0, size] x [0, size]. At the start the robot sits
against that wall facing +y, into the arena, so the origin is the corner at the
left-hand end of our wall as the robot sees it. Drawn with +x right and +y up,
our wall is along the bottom and the robot starts facing up.
"""
import math

import numpy as np


class ArenaFilter:

    def __init__(self, size, particles=300, sigma_hit=0.03, outlier_weight=0.1,
                 beam_weight=25.0, trans_noise=0.05, rot_noise=0.05,
                 rot_per_metre=0.05, rng=None):
        self.size = size                    # metres, inside the walls
        self.n = particles
        self.sigma_hit = sigma_hit          # metres: lidar + arena-building error
        self.outlier_weight = outlier_weight  # floor for a point far from all walls
        self.beam_weight = beam_weight      # how many independent beams a scan counts as
        self.trans_noise = trans_noise      # fraction of distance moved
        self.rot_noise = rot_noise          # fraction of angle turned
        self.rot_per_metre = rot_per_metre  # rad of heading error per metre moved
        self.rng = rng if rng is not None else np.random.default_rng()
        self.x = self.y = self.th = None
        self.w = None

    # ------------------------------------------------------------------ setup

    def reset(self, x, y, th, spread_xy=0.02, spread_th=math.radians(2.0)):
        """Start the cloud around a known pose."""
        n = self.n
        self.x = x + self.rng.normal(0.0, spread_xy, n)
        self.y = y + self.rng.normal(0.0, spread_xy, n)
        self.th = th + self.rng.normal(0.0, spread_th, n)
        self.w = np.full(n, 1.0 / n)

    # ---------------------------------------------------------------- predict

    def predict(self, dx, dy, dth):
        """Move every particle by (dx, dy, dth): motion in the robot's own frame
        since the last call, as the wheels measured it."""
        n = self.n
        dist = math.hypot(dx, dy)
        sd_t = self.trans_noise * dist + 0.001
        sd_r = self.rot_noise * abs(dth) + self.rot_per_metre * dist + 0.002
        ndx = dx + self.rng.normal(0.0, sd_t, n)
        ndy = dy + self.rng.normal(0.0, sd_t, n)
        ndth = dth + self.rng.normal(0.0, sd_r, n)
        mid = self.th + ndth / 2.0          # move along the average heading
        c, s = np.cos(mid), np.sin(mid)
        self.x += c * ndx - s * ndy
        self.y += s * ndx + c * ndy
        self.th = _wrap(self.th + ndth)

    # ---------------------------------------------------------------- correct

    def correct(self, angles, ranges):
        """Score the particles against one scan. angles and ranges are numpy
        arrays of valid beams only, angles in the robot's frame (0 = ahead).
        Returns the fraction of beams that land on a wall for the best guess."""
        a = self.th[:, None] + angles[None, :]               # (particles, beams)
        ex = self.x[:, None] + ranges[None, :] * np.cos(a)   # where each beam hit,
        ey = self.y[:, None] + ranges[None, :] * np.sin(a)   # per particle
        d = self.wall_distance(ex, ey)

        # A Gaussian around the wall, plus a floor for points that are on
        # something else. Averaged over beams, then scaled up to beam_weight
        # beams: treating 90 beams as independent makes the filter wildly
        # overconfident, because their errors are not independent.
        lik = np.exp(-0.5 * (d / self.sigma_hit) ** 2) + self.outlier_weight
        log_w = self.beam_weight * np.log(lik).mean(axis=1)

        # The robot's centre cannot be inside a wall.
        margin = 0.05
        outside = ((self.x < margin) | (self.x > self.size - margin)
                   | (self.y < margin) | (self.y > self.size - margin))
        log_w[outside] -= 20.0

        log_w += np.log(self.w + 1e-300)
        log_w -= log_w.max()
        w = np.exp(log_w)
        self.w = w / w.sum()

        if 1.0 / np.sum(self.w ** 2) < self.n / 2.0:
            self._resample()

        best = int(np.argmax(self.w))
        return float(np.mean(d[best] < 0.05))

    def wall_distance(self, px, py):
        """Distance from points to the nearest wall face. Works inside and outside."""
        s = self.size
        inside = (px >= 0) & (px <= s) & (py >= 0) & (py <= s)
        d_in = np.minimum(np.minimum(px, s - px), np.minimum(py, s - py))
        ox = np.maximum(np.maximum(-px, px - s), 0.0)
        oy = np.maximum(np.maximum(-py, py - s), 0.0)
        return np.where(inside, d_in, np.hypot(ox, oy))

    def _resample(self):
        """Low-variance resampling, then a little jitter so copies spread apart."""
        n = self.n
        positions = (self.rng.random() + np.arange(n)) / n
        idx = np.searchsorted(np.cumsum(self.w), positions)
        idx = np.minimum(idx, n - 1)
        self.x = self.x[idx] + self.rng.normal(0.0, 0.003, n)
        self.y = self.y[idx] + self.rng.normal(0.0, 0.003, n)
        self.th = _wrap(self.th[idx] + self.rng.normal(0.0, 0.003, n))
        self.w = np.full(n, 1.0 / n)

    # --------------------------------------------------------------- estimate

    def estimate(self):
        """Weighted mean pose and spread: (x, y, th, sd_x, sd_y, sd_th)."""
        w = self.w
        x = float(np.sum(w * self.x))
        y = float(np.sum(w * self.y))
        c, s = float(np.sum(w * np.cos(self.th))), float(np.sum(w * np.sin(self.th)))
        th = math.atan2(s, c)
        sd_x = math.sqrt(float(np.sum(w * (self.x - x) ** 2)))
        sd_y = math.sqrt(float(np.sum(w * (self.y - y) ** 2)))
        # Circular spread: 0 when all agree, grows as headings scatter.
        r = min(1.0, math.hypot(c, s))
        sd_th = math.sqrt(max(0.0, -2.0 * math.log(r))) if r > 0 else math.pi
        return x, y, th, sd_x, sd_y, sd_th


def _wrap(a):
    return (a + np.pi) % (2.0 * np.pi) - np.pi
