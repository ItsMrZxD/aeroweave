"""The exam-only brain: a potential field. It is pulled to its goal and pushed
away from every neighbour that is near. Only brains.make_brain() imports this,
and only for the exam, so that no rule is chosen with it in view.
"""

import math

from aeroweave import Command

from brains import Straight, height_hold

PUSH_RANGE = 10.0       # m
PUSH_SPEED = 8.0        # m/s of push at no distance at all
PUSH_LAYER = 3.0        # m


class Pusher(Straight):
    def step(self, obs):
        vx, vy = self.to_goal(obs)
        for n in obs.neighbours:
            d = math.hypot(n.dx, n.dy)
            if d < PUSH_RANGE and abs(n.dz) < PUSH_LAYER:
                d = max(d, 0.1)
                push = PUSH_SPEED * (1.0 - min(d / PUSH_RANGE, 1.0))
                vx -= push * n.dx / d
                vy -= push * n.dy / d
        speed = math.hypot(vx, vy)
        if speed > self.speed:
            vx, vy = vx * self.speed / speed, vy * self.speed / speed
        return Command.velocity(vx, vy, height_hold(self.height, obs))
