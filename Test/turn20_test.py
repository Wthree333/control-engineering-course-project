#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
一体化 20° 小角度转向实测：
静止基线 2s -> 下发 turn_left 20 -> 记录到 DONE/BLOCKED 后再稳定 2s
输出 /tmp/turn20.csv 字段: t,yaw,cmd_wz,status
"""
import math
import time
import rospy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from std_msgs.msg import String

TURN_DEG = 20.0

def quat_to_yaw(q):
    s = 2 * (q.w * q.z + q.x * q.y)
    c = 1 - 2 * (q.y * q.y + q.z * q.z)
    return math.degrees(math.atan2(s, c))

rospy.init_node("turn20_test", anonymous=True)
st = {"yaw": None, "wz": 0.0, "status": "INIT"}
rospy.Subscriber("/odom", Odometry,
                 lambda m: st.update(yaw=quat_to_yaw(m.pose.pose.orientation)))
rospy.Subscriber("/cmd_vel", Twist, lambda m: st.update(wz=m.angular.z))
rospy.Subscriber("/move_status", String, lambda m: st.update(status=m.data))
pub = rospy.Publisher("/move_target", Twist, queue_size=1)

rows = []
t0 = time.time()
rate = rospy.Rate(20)
sent = False
done_t = None

while not rospy.is_shutdown():
    t = time.time() - t0
    # 2.0s 下发目标
    if not sent and t >= 2.0:
        msg = Twist()
        msg.angular.z = math.radians(TURN_DEG)
        pub.publish(msg)
        sent = True
    # 记录
    if st["yaw"] is not None:
        rows.append((t, st["yaw"], st["wz"], st["status"]))
    # 结束条件：收到 DONE/BLOCKED 后再稳定 2s
    if sent and st["status"] in ("DONE", "BLOCKED"):
        if done_t is None:
            done_t = t
        if t - done_t >= 2.0:
            break
    if t > 20:
        break
    rate.sleep()

with open("/tmp/turn20.csv", "w") as f:
    f.write("t,yaw,cmd_wz,status\n")
    for t, y, w, s in rows:
        f.write("%.3f,%.4f,%.4f,%s\n" % (t, y, w, s))

yaws = [r[1] for r in rows]
print("samples=%d duration=%.2f sent=%s final_status=%s" %
      (len(rows), rows[-1][0], sent, st["status"]))
print("yaw start=%.3f end=%.3f delta=%.3f" %
      (yaws[0], yaws[-1], yaws[-1] - yaws[0]))
