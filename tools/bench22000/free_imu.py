"""Direction check for operator-labelled motion, using stationary plateaus."""
import math
from statistics import mean, pstdev


def assess(rows, axis):
    if axis not in ('pitch','roll'):
        raise ValueError('未知轴')
    other, g, a, sign = ('roll','gy','ax',-1) if axis=='pitch' else ('pitch','gx','ay',1)
    keys = [axis,other,g,a,'az','ax','ay','gx','gy','gz','tilt']
    t = [int(r['source_ns']) for r in rows]
    if len(t)<3000 or any(not 0<y-x<=10000000 for x,y in zip(t,t[1:])):
        return '需复核，数据不足或时间戳中断'
    x = {k:[float(r[k]) for r in rows] for k in keys}
    if not all(math.isfinite(v) for col in x.values() for v in col) or max(x['tilt'])>9:
        return '需复核，数据异常或倾角过大'
    integral=[0.]
    for i in range(1,len(t)):
        integral.append(integral[-1]+math.degrees((x[g][i]+x[g][i-1])*0.5*(t[i]-t[i-1])*1e-9))
    holds=[]
    for i in range(0,len(t)-499,100):
        j=i+250
        if not 0.45<(t[i+499]-t[i])*1e-9<0.56:
            continue
        def avg(k):
            return mean(x[k][i:i+500])
        if any(pstdev(x[k][i:i+500])>0.12 for k in (axis,other)):
            continue
        if any(abs(avg(k))>0.035 for k in ('gx','gy','gz')):
            continue
        if avg('az')<8 or abs(math.hypot(avg('ax'),avg('ay'),avg('az'))-9.81)>0.65:
            continue
        holds.append(((t[j]-t[0])*1e-9,-avg(axis),-avg(other),math.degrees(math.atan2(sign*avg(a),avg('az'))),integral[j],math.degrees(avg(g))))
    if not holds or holds[0][0]>2 or max(map(abs,holds[0][1:3]))>5:
        return '需复核，开始时未稳定或偏离中立'
    base=holds[0]
    peak=max(holds,key=lambda h:abs(h[1]-base[1]))
    end=holds[-1]
    def gyro(u,v):
        return v[4]-u[4]-base[5]*(v[0]-u[0])
    angle=peak[1]-base[1]
    acc=peak[3]-base[3]
    out,back=gyro(base,peak),gyro(peak,end)
    desc=f'修正角 {angle:+.2f}°，比力 {acc:+.2f}°，去程积分 {out:+.2f}°，回程 {back:+.2f}°'
    if peak[0]-base[0]<0.6 or end[0]-peak[0]<0.6 or (t[-1]-t[0])*1e-9-end[0]>1.5:
        return '需复核，缺少稳定倾斜或回中片段，'+desc
    if max(abs(end[k]-base[k]) for k in (1,2))>0.8 or abs(peak[2]-base[2])>max(0.8,0.4*abs(angle)):
        return '需复核，串轴或未回中，'+desc
    if min(abs(v) for v in (angle,acc,out,back))<1 or abs(angle)>5.5:
        return '需复核，幅度不足或过大，'+desc
    if min(angle,acc,out,-back)<=0:
        return '方向冲突，请核对动作方向和安装，'+desc
    if max(abs(v-angle) for v in (acc,out,-back))>max(0.85,0.3*angle):
        return '需复核，三种估计偏差过大，'+desc
    return '方向一致，'+desc
