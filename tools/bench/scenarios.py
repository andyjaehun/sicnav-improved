"""
Offline benchmark scenarios (tools/bench/bench.py).

All humans IGNORE the robot (scripted paths), so every run of a scenario sees
exactly the same human motion and only the robot's algorithm differs. This is
the hard case: the robot alone is responsible for avoiding.

Coordinates are the airport hall used in Gazebo. Robot: (136.5,-41.7), yaw 0,
goal (150.2,-39.1). Pipeline needs exactly 3 humans; unused ones stand far away.
"""

import math
import random

START = (136.5, -41.7)
GOAL = (150.2, -39.1)
_dx, _dy = GOAL[0] - START[0], GOAL[1] - START[1]
_L = math.hypot(_dx, _dy)
U = (_dx / _L, _dy / _L)          # along the robot path
N = (-U[1], U[0])                 # left of the robot path


def W(f, l=0.0):
    """Point f m along the robot path from START, l m to its left."""
    return (START[0] + f * U[0] + l * N[0], START[1] + f * U[1] + l * N[1])


FAR_A = (140.0, -47.0)            # bystanders, out of the way
FAR_B = (147.0, -33.5)


class Human:
    """Scripted walker: waits `delay` s, then walks the waypoints at `speed`.
    pauses[i] = seconds to stand at waypoint i+1 after reaching it.
    loop=True walks the waypoints back and forth forever."""

    def __init__(self, start, waypoints=(), speed=0.7, delay=0.0, loop=False, pauses=None):
        self.aware = False            # set by make(..., aware=True)
        self.x, self.y = start
        self.vx = self.vy = 0.0
        self.path = list(waypoints)
        self.speed = speed
        self.wait = delay
        self.loop = loop
        self.pauses = list(pauses or [])
        self.i = 0
        self.fwd = True

    def step(self, dt, robot=None):
        if self.aware and robot is not None:
            return self.step_aware(dt, robot)
        self.vx = self.vy = 0.0
        if self.wait > 0:
            self.wait -= dt
            return
        if self.i >= len(self.path):
            return
        tx, ty = self.path[self.i]
        dx, dy = tx - self.x, ty - self.y
        d = math.hypot(dx, dy)
        s = self.speed * dt
        if d <= s:
            self.x, self.y = tx, ty
            self.vx, self.vy = dx / dt, dy / dt
            if self.i < len(self.pauses):
                self.wait = self.pauses[self.i]
            if self.loop:
                if self.fwd and self.i == len(self.path) - 1:
                    self.fwd = False
                elif not self.fwd and self.i == 0:
                    self.fwd = True
                self.i += 1 if self.fwd else -1
            else:
                self.i += 1
        else:
            self.x += dx / d * s
            self.y += dy / d * s
            self.vx, self.vy = dx / d * self.speed, dy / d * self.speed


    def step_aware(self, dt, robot):
        """Social-force walker (Helbing): heads for its waypoint but is pushed
        away from the robot (anisotropic: mostly what is in front of it), so it
        sidesteps like the Menge human_aware agents in Gazebo."""
        px, py = self.x, self.y
        if self.wait > 0 or self.i >= len(self.path):
            if self.wait > 0:
                self.wait -= dt
            vdx = vdy = 0.0
        else:
            tx, ty = self.path[self.i]
            d = math.hypot(tx - px, ty - py)
            vdx, vdy = (tx - px) / max(d, 1e-6) * self.speed, (ty - py) / max(d, 1e-6) * self.speed
        ax = (vdx - self.vx) / 0.5
        ay = (vdy - self.vy) / 0.5
        rx, ry = px - robot.x, py - robot.y
        d = math.hypot(rx, ry)
        if d < 4.0:
            nx, ny = rx / max(d, 1e-6), ry / max(d, 1e-6)
            sp = math.hypot(self.vx, self.vy)
            cosang = (-nx * self.vx - ny * self.vy) / sp if sp > 1e-3 else 1.0
            w = 0.3 + 0.7 * (1 + cosang) / 2          # robot ahead counts fully
            f = 3.0 * math.exp((0.5 - d) / 0.5) * w
            ax += f * nx
            ay += f * ny
        self.vx += ax * dt
        self.vy += ay * dt
        sp = math.hypot(self.vx, self.vy)
        if sp > 1.0:
            self.vx, self.vy = self.vx / sp, self.vy / sp
        self.x += self.vx * dt
        self.y += self.vy * dt
        if self.i < len(self.path):
            tx, ty = self.path[self.i]
            if math.hypot(tx - self.x, ty - self.y) < 0.3:
                if self.i < len(self.pauses):
                    self.wait = self.pauses[self.i]
                if self.loop:
                    if self.fwd and self.i == len(self.path) - 1:
                        self.fwd = False
                    elif not self.fwd and self.i == 0:
                        self.fwd = True
                    self.i += 1 if self.fwd else -1
                else:
                    self.i += 1


def make(name, seed=0):
    """Return the 3 humans of scenario `name`. Suffix "_aware" makes the
    humans avoid the robot (social force) instead of ignoring it."""
    if name.endswith("_aware"):
        hs = make(name[:-6], seed)
        for h in hs:
            h.aware = True
        return hs
    if name == "static":          # one person standing on the path
        return [Human(W(5.5, 0.0)), Human(FAR_A), Human(FAR_B)]

    if name == "headon":          # walks straight at the robot on its path
        return [Human(W(12.0), [W(-3.0)]), Human(FAR_A), Human(FAR_B)]

    if name == "front3":          # triangle, launched one at a time
        return [Human(W(11.0, 0.0), [W(-1.5, 0.0)]),
                Human(W(12.2, 1.0), [W(-1.5, -2.0)], delay=10.0),
                Human(W(12.2, -1.0), [W(-1.5, 2.0)], delay=20.0)]

    if name == "crossing":        # scenarios/crossing, but blind
        return [Human((148.0, -39.4), [(134.0, -42.2), (148.0, -39.4)], loop=True),
                Human((142.0, -45.0), [(142.0, -37.0), (142.0, -45.0)], loop=True),
                Human((145.5, -35.5), [(145.5, -44.5), (145.5, -35.5)], loop=True)]

    if name == "overtake":        # slow walker ahead, same direction
        return [Human(W(2.0, 0.0), [W(16.0, 0.0)], speed=0.2), Human(FAR_A), Human(FAR_B)]

    if name == "cross2":          # two diagonal crossings at different times
        return [Human(W(6.0, 4.0), [W(3.0, -4.0)], delay=2.0),
                Human(W(12.0, -4.0), [W(8.0, 4.0)], delay=14.0),
                Human(FAR_B)]

    if name == "wander":          # random points near the path with pauses
        rng = random.Random(seed)
        hs = []
        for k in range(3):
            pts, pz = [], []
            for _ in range(10):
                pts.append(W(rng.uniform(1.0, 14.0), rng.uniform(-2.0, 2.0)))
                pz.append(rng.uniform(0.5, 3.0))
            start = W(rng.uniform(3.0, 13.0), rng.uniform(-2.5, 2.5))
            hs.append(Human(start, pts, speed=0.7, pauses=pz))
        return hs

    if name == "rand":            # randomized mix (seed = episode), for generalization
        rng = random.Random(1000 + seed)
        hs = []
        kinds = rng.sample(["headon", "cross", "cross", "slow", "stand", "headon"], 3)
        for k in kinds:
            sp = rng.uniform(0.5, 1.1)
            if k == "headon":
                f0, l0 = rng.uniform(8.0, 14.0), rng.uniform(-0.8, 0.8)
                hs.append(Human(W(f0, l0), [W(-3.0, l0 + rng.uniform(-1.0, 1.0))], speed=sp, delay=rng.uniform(0, 12)))
            elif k == "cross":
                s = rng.choice([-1, 1])
                f0 = rng.uniform(3.0, 12.0)
                hs.append(Human(W(f0, 4.5 * s), [W(f0 + rng.uniform(-2.5, 2.5), -4.5 * s)], speed=sp, delay=rng.uniform(0, 15)))
            elif k == "slow":
                f0, l0 = rng.uniform(2.0, 5.0), rng.uniform(-0.5, 0.5)
                hs.append(Human(W(f0, l0), [W(18.0, l0)], speed=rng.uniform(0.15, 0.35)))
            else:
                hs.append(Human(W(rng.uniform(3.0, 12.0), rng.uniform(-0.6, 0.6))))
        return hs

    raise ValueError(name)


ALL = ["static", "headon", "front3", "crossing", "overtake", "cross2", "wander"]
AWARE = ["headon_aware", "front3_aware", "crossing_aware", "wander_aware"]
