"""Single-axis relative travel in rad, seconds and rad/s. No device access."""
from dataclasses import dataclass

# Distance and peak velocity. Each stage starts and ends at rest.
STAGES = ((.05,.06),(.10,.08),(.20,.10),(.30,.12),(.50,.15))
PROFILES = {3: STAGES, 6: STAGES[1:], 7: STAGES[1:]}

@dataclass(frozen=True)
class Stroke:
    motor: int
    stage: int

    def __post_init__(self):
        if self.motor not in PROFILES or not 1 <= self.stage <= len(PROFILES[self.motor]):
            raise ValueError('不支持的电机或测试档位')

    @property
    def limits(self):
        return PROFILES[self.motor][self.stage-1]

    @property
    def duration(self):
        distance, speed = self.limits
        return distance/speed + .5

    @property
    def leg(self):
        return self.duration + .95

    @property
    def end(self):
        return .25 + 2*self.leg

    def sample(self,t):
        distance,speed = self.limits
        reverse = t >= .25+self.leg
        s = t-.25-self.leg*reverse
        u = min(self.duration,max(0.,s))
        edge = min(u,self.duration-u)
        v = speed*min(1.,edge/.5)
        q = speed*(u-.25)
        if edge < .5:
            q = speed*edge**2
            if u > .5:
                q = distance-q
        return (distance-q,-v) if reverse else (q,v)

    def id3_command(self,t,x,v,last):
        if self.motor != 3:
            raise ValueError('此补偿仅适用 ID 3')
        q,vel = self.sample(t)
        sign = 1 if t < .25+self.leg else -1
        s = t-.25-(self.leg if sign<0 else 0)
        err = round((q-x)*sign,4)
        fade = min(1,max(0,(self.duration+.6-s)/.2))
        gain = 16+min(16,max(0,(s-self.duration+.15)*40))
        wish = min(.15,max(0,gain*(err-.001)),max(0,.205-5*err-.60*max(0,sign*(vel-v))))
        if err<=.001 or abs(v)>.17 or s<=0:
            wish=0
        ff=sign*min(wish,fade*.15,max(0,sign*last)+.012)
        return round(q,3),round(vel,3),round(ff,3)

if __name__ == '__main__':
    import argparse
    import csv
    import sys
    parser = argparse.ArgumentParser(description='导出单轴相对轨迹，不连接设备')
    parser.add_argument('motor', type=int, choices=PROFILES)
    parser.add_argument('stage', type=int, help="ID 3 选 1–5，ID 6、7 选 1–4")
    args=parser.parse_args()
    if not 1 <= args.stage <= len(PROFILES[args.motor]): parser.error("该电机没有此档位")
    profile=Stroke(args.motor,args.stage)
    writer=csv.writer(sys.stdout)
    writer.writerow(['seconds','relative_rad','velocity_rad_s'])
    for tick in range(int(profile.end*100)+2):
        t=min(profile.end,tick/100)
        writer.writerow([round(t,6),*map(lambda a:round(a,7),profile.sample(t))])
        if t>=profile.end:break
