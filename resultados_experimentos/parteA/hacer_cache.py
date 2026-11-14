"""Arma cache_bag_sim_2.pkl (mismo formato que leer_bag.load + truth) usando sqlite3 + rclpy, sin la libreria rosbags."""
import sqlite3, pickle, sys, numpy as np
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
db, out = sys.argv[1], sys.argv[2]
con = sqlite3.connect(db)
topics = {i: (n, get_message(t)) for i, n, t in con.execute("select id,name,type from topics")}
def yaw(q): return float(np.arctan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)))
scans, odom, odom2, mp = [], [], [], None
for tid, raw in con.execute("select topic_id,data from messages order by timestamp"):
    n, T = topics[tid]
    if n not in ("/scan", "/calc_odom", "/odom", "/map"): continue
    m = deserialize_message(raw, T)
    if n == "/scan":
        scans.append((m.header.stamp.sec+m.header.stamp.nanosec*1e-9, np.array(m.ranges, float), m.angle_min, m.angle_increment, m.range_min, m.range_max))
    elif n in ("/calc_odom", "/odom"):
        p = m.pose.pose
        (odom if n == "/calc_odom" else odom2).append((m.header.stamp.sec+m.header.stamp.nanosec*1e-9, p.position.x, p.position.y, yaw(p.orientation)))
    elif n == "/map":
        mp = dict(res=m.info.resolution, w=m.info.width, h=m.info.height, ox=m.info.origin.position.x, oy=m.info.origin.position.y,
                  oyaw=yaw(m.info.origin.orientation), data=np.array(m.data, np.int8).reshape(m.info.height, m.info.width), frame=m.header.frame_id)
d = dict(scans=scans, odom=np.array(odom), odom2=np.array(odom2), map=mp, truth=np.array(odom2))
pickle.dump(d, open(out, "wb"))
print(len(scans), "scans", d["odom"].shape, d["truth"].shape, "map", None if mp is None else (mp["w"], mp["h"], mp["res"]))
