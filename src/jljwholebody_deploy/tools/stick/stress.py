"""Deterministic robustness screen. Delay units are 20 ms policy ticks."""
import numpy as np

# Case, initial pitch, initial roll, state delay, command delay, IMU pitch
# bias (deg), joint encoder bias amplitude (deg), gyro bias (rad/s).
SCENARIOS = [('control',0,0,0,0,0,0,0)]
for lag in [1,2,3]:
    SCENARIOS.extend([(f'sensor_{20*lag}ms',0,0,lag,0,0,0,0),
                      (f'target_{20*lag}ms',0,0,0,lag,0,0,0)])
for s in [-1,1]:
    SCENARIOS.extend([(f'imu_{s:+}deg',0,0,0,0,s,0,0),
                      (f'imu_{2*s:+}deg',0,0,0,0,2*s,0,0),
                      (f'encoder_{s:+}',0,0,0,0,0,s,0),
                      (f'gyro_{s:+}',0,0,0,0,0,0,s*.05),
                      (f'pitch_{s*4:+}_delay',s*4,0,1,0,0,0,0),
                      (f'combined_{s:+}',s*2,-s*2,1,1,s,.5*s,.03*s)])
CASES = [(name,p,r,0,0) for name,p,r,*_ in SCENARIOS]

class Perturb:
    def __init__(self):
        self.states, self.targets = [], []
        self.pattern = np.random.default_rng(20000).uniform(-1,1,29)

    @staticmethod
    def lag(queue, values, column):
        queue.append(values.copy())
        if len(queue)>4:
            queue.pop(0)
        return np.stack([queue[max(0,len(queue)-1-row[column])][i]
                         for i,row in enumerate(SCENARIOS)])

    def sense(self, state):
        state = self.lag(self.states,state,3)
        for i,(*_,pitch,encoder,gyro) in enumerate(SCENARIOS):
            a = np.deg2rad(pitch)
            x,z = state[i,61],state[i,63]
            state[i,61] = x*np.cos(a)-z*np.sin(a)
            state[i,63] = x*np.sin(a)+z*np.cos(a)
            state[i,59] += gyro
            state[i,:29] += self.pattern*np.deg2rad(encoder)
        return state

    def actuate(self, target):
        return self.lag(self.targets,target,4)
