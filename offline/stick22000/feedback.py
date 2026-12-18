"""Causal offline feedback compensator. Call once per 2 ms motor tick."""
from collections import deque
import numpy as np
import mujoco as mj

class Feedback:
    def __init__(self, ticks, roll_kd, model, initial):
        self.ticks = ticks
        self.dt = model.opt.timestep
        assert self.dt == .002 and model.nv == 35
        # Linearize once, before the first command. No future simulated state is used.
        inverse = np.zeros((35, 35))
        mj.mj_solveM(model, initial, inverse, np.eye(35))
        self.decay = np.linalg.inv(np.eye(29) + .0016 * inverse[6:, 6:])
        self.force = (np.eye(29) - self.decay) / .8
        self.velocity = np.zeros(29)
        self.history = deque([self.velocity], maxlen=ticks+1)
        self.filtered = np.zeros(2)
        self.alpha = min(1., 2.0 / roll_kd)

    def correct(self, position, velocity):
        if self.ticks >= 2:
            velocity = velocity + .65 * (self.velocity - self.history[0])
            # Limit extrapolation as the feedback becomes stale.
            lead = .25 if self.ticks <= 4 else .1
            position = position + lead * self.dt * self.ticks * velocity
        if self.alpha < 1:
            velocity = velocity.copy()
            self.filtered += self.alpha * (velocity[[5,11]] - self.filtered)
            velocity[[5,11]] = self.filtered
        return position, velocity

    def record(self, effort):
        if self.ticks >= 2:
            self.velocity = self.decay @ self.velocity + self.force @ effort
            self.history.append(self.velocity)
