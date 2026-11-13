import numpy as np, pickle, sys
from pathlib import Path
from rosbags.rosbag2 import Reader
from rosbags.typesys import Stores, get_typestore
ts = get_typestore(Stores.ROS2_HUMBLE)
def yaw(q): return np.arctan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
def load(path):
    scans=[];odom=[];mp=None;odom2=[]
    with Reader(path) as r:
        for c,t,raw in r.messages():
            n=c.topic
            if n=='/scan':
                m=ts.deserialize_cdr(raw,c.msgtype)
                scans.append((m.header.stamp.sec+m.header.stamp.nanosec*1e-9,np.array(m.ranges,float),m.angle_min,m.angle_increment,m.range_min,m.range_max))
            elif n=='/calc_odom':
                m=ts.deserialize_cdr(raw,c.msgtype);p=m.pose.pose
                odom.append((m.header.stamp.sec+m.header.stamp.nanosec*1e-9,p.position.x,p.position.y,yaw(p.orientation)))
            elif n=='/odom':
                m=ts.deserialize_cdr(raw,c.msgtype);p=m.pose.pose
                odom2.append((m.header.stamp.sec+m.header.stamp.nanosec*1e-9,p.position.x,p.position.y,yaw(p.orientation)))
            elif n=='/map':
                m=ts.deserialize_cdr(raw,c.msgtype)
                mp=dict(res=m.info.resolution,w=m.info.width,h=m.info.height,ox=m.info.origin.position.x,oy=m.info.origin.position.y,oyaw=yaw(m.info.origin.orientation),data=np.array(m.data,np.int8).reshape(m.info.height,m.info.width),frame=m.header.frame_id)
    return dict(scans=scans,odom=np.array(odom),odom2=np.array(odom2),map=mp)
if __name__=='__main__':
    d=load(sys.argv[1]); pickle.dump(d,open(sys.argv[2],'wb'))
    s=d['scans'];print(len(s),'scans; t',s[0][0],s[-1][0]);print('nbeams',len(s[0][1]),'amin',s[0][2],'ainc',s[0][3],'rmin/max',s[0][4],s[0][5])
    print('odom',d['odom'].shape,d['odom'][:2],d['odom'][-1]);print('odom2',d['odom2'].shape,d['odom2'][:2] if len(d['odom2']) else '')
    m=d['map'];print({k:(v if k!='data' else (v.shape,np.unique(v,return_counts=True))) for k,v in m.items()})


def load_truth(path):
    """Pose verdadera del simulador: /odom (t, x, y, yaw)."""
    out = []
    with Reader(path) as r:
        for c, t, raw in r.messages():
            if c.topic == '/odom':
                m = ts.deserialize_cdr(raw, c.msgtype); p = m.pose.pose
                out.append((m.header.stamp.sec + m.header.stamp.nanosec*1e-9, p.position.x, p.position.y, yaw(p.orientation)))
    return np.array(out)
