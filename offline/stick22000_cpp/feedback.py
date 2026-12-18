import ctypes as ct
import numpy as np
from pathlib import Path
lib=ct.CDLL(str(Path.cwd()/'libfeedback.so'))
vec=np.ctypeslib.ndpointer(np.float64,ndim=1,shape=(29,),flags='C_CONTIGUOUS')
lib.correct_feedback.argtypes=[vec,vec,ct.c_uint,ct.c_double]
lib.record_feedback.argtypes=[vec]
for fn in [lib.correct_feedback,lib.record_feedback,lib.reset_feedback]:
    fn.restype=None
class Feedback:
    def __init__(self,ticks,roll_kd,model,initial):
        assert 0<=ticks<=5 and model.opt.timestep==.002
        self.ticks,self.kd=ticks,roll_kd
        lib.reset_feedback()
    def correct(self,pos,vel):
        q,v=pos.copy(),vel.copy()
        lib.correct_feedback(q,v,self.ticks,self.kd)
        return q,v
    def record(self,tau):
        lib.record_feedback(tau)
