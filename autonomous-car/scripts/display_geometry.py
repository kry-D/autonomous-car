"""Project a display-only lidar cloud using odometry at each ray's capture time."""
from bisect import bisect_right
from math import atan2, cos, isfinite, sin


def pose_at(history, times, stamp_ns):
    i=bisect_right(times,stamp_ns)-1
    if i<0 or stamp_ns>times[-1]:
        raise ValueError('Odometry does not cover scan capture time')
    a=history[i]
    if i==len(history)-1 or a[0]==stamp_ns:
        return a[1:]
    b=history[i+1]
    t=(stamp_ns-a[0])/(b[0]-a[0])
    yaw_delta=atan2(sin(b[4]-a[4]),cos(b[4]-a[4]))
    return (*(a[j]+t*(b[j]-a[j]) for j in (1,2,3)),a[4]+t*yaw_delta)


def scan_segments(scan, history, offset, height):
    times=[p[0] for p in history]
    start=scan.header.stamp.sec*10**9+scan.header.stamp.nanosec
    segments=[]
    for i,distance in enumerate(scan.ranges):
        if not isfinite(distance) or not scan.range_min<=distance<=scan.range_max:
            continue
        stamp=start+round(max(0.,scan.time_increment)*i*10**9)
        x,y,z,yaw=pose_at(history,times,stamp)
        sx,sy=x+offset*cos(yaw),y+offset*sin(yaw)
        angle=yaw+scan.angle_min+i*scan.angle_increment
        segments.append(((sx,sy,z+height),
                         (sx+distance*cos(angle),sy+distance*sin(angle),z+height)))
    return segments
