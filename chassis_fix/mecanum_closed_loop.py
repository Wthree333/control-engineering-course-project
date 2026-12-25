#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
mecanum_closed_loop.py
麦克纳姆轮平台 多传感器闭环运动控制节点

反馈源：
  /odom      robot_localization EKF 输出 (GY85 航向 + 四轮编码器)
  /scan      激光雷达，用于运动方向安全避障
控制输出：
  /cmd_vel   geometry_msgs/Twist (vx, vy, yaw_rate) -> STM32 逆运动学
目标接口：
  /move_target  geometry_msgs/Twist
       linear.x  = 相对前后位移 dx (m, 前正)
       linear.y  = 相对左右位移 dy (m, 左正)
       angular.z = 相对转角   dyaw (rad, 左正)
状态：
  /move_status  std_msgs/String
"""
import rospy
import math
import time
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf.transformations import euler_from_quaternion


def wrap_angle(a):
    """归一化到 [-pi, pi]"""
    return math.atan2(math.sin(a), math.cos(a))


class PID:
    def __init__(self, kp, ki, kd, out_limit, i_limit=None, deadband=0.0):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.out_limit = out_limit
        self.i_limit = i_limit if i_limit is not None else out_limit
        self.deadband = deadband
        self.integ = 0.0
        self.prev_err = 0.0
        self.has_prev = False

    def reset(self):
        self.integ = 0.0
        self.has_prev = False

    def reset_integral(self):
        self.integ = 0.0

    def compute(self, err, dt):
        self.integ += err * dt
        # 积分限幅，抗饱和
        if self.integ > self.i_limit:
            self.integ = self.i_limit
        elif self.integ < -self.i_limit:
            self.integ = -self.i_limit
        deriv = 0.0
        if self.has_prev and dt > 0:
            deriv = (err - self.prev_err) / dt
        self.prev_err = err
        self.has_prev = True
        out = self.kp * err + self.ki * self.integ + self.kd * deriv
        # 输出死区：小控制量归零，避免在零点附近抖动形成极限环
        if abs(out) < self.deadband:
            out = 0.0
        if out > self.out_limit:
            out = self.out_limit
        elif out < -self.out_limit:
            out = -self.out_limit
        return out


class MecanumClosedLoop:
    def __init__(self):
        # 当前实际位姿
        self.cur_x = 0.0
        self.cur_y = 0.0
        self.cur_yaw = 0.0
        self.got_odom = False
        self.ranges = None
        self.angle_min = 0.0
        self.angle_inc = 0.0

        # 目标 / 状态
        self.state = "IDLE"          # IDLE / RUNNING / DONE / BLOCKED
        self.start_x = 0.0
        self.start_y = 0.0
        self.start_yaw = 0.0
        self.goal_x = 0.0            # odom 系目标位置
        self.goal_y = 0.0
        self.goal_yaw = 0.0
        self.last_time = rospy.Time.now()
        self.last_odom_mono = 0.0

        # 参数
        self.pos_tol = rospy.get_param("~position_tolerance", 0.02)      # m
        self.yaw_tol = rospy.get_param("~yaw_tolerance", math.radians(2))
        self.use_lidar = rospy.get_param("~use_lidar_safety", True)
        self.enable_lateral = rospy.get_param("~enable_lateral", True)
        self.enable_rotation = rospy.get_param("~enable_rotation", True)
        self.safe_dist = rospy.get_param("~safe_distance", 0.25)         # m
        self.control_rate = rospy.get_param("~control_rate", 25.0)
        self.target_timeout = rospy.get_param("~target_timeout", 15.0)
        self.progress_timeout = rospy.get_param("~progress_timeout", 2.0)
        self.min_progress = rospy.get_param("~min_progress", 0.005)
        self.odom_timeout = rospy.get_param("~odom_timeout", 0.5)
        self.target_started_mono = 0.0
        self.last_progress_mono = 0.0
        self.best_progress_error = 0.0

        max_v = rospy.get_param("~max_linear_vel", 0.35)
        max_w = rospy.get_param("~max_angular_vel", 0.9)

        # 三个独立通道 PID（车体系）
        self.pid_x = PID(rospy.get_param("~kp_x", 1.6),
                         rospy.get_param("~ki_x", 0.05),
                         rospy.get_param("~kd_x", 0.10),
                         out_limit=max_v)
        self.pid_y = PID(rospy.get_param("~kp_y", 1.6),
                         rospy.get_param("~ki_y", 0.05),
                         rospy.get_param("~kd_y", 0.10),
                         out_limit=max_v)
        self.pid_yaw = PID(rospy.get_param("~kp_yaw", 1.5),
                           rospy.get_param("~ki_yaw", 0.02),
                           rospy.get_param("~kd_yaw", 0.08),
                           out_limit=max_w,
                           deadband=rospy.get_param("~yaw_deadband", 0.06))

        # ROS 接口
        self.cmd_pub = rospy.Publisher("/cmd_vel", Twist, queue_size=1)
        self.status_pub = rospy.Publisher("/move_status", String, queue_size=1)
        rospy.Subscriber("/odom", Odometry, self.odom_cb)
        rospy.Subscriber("/move_target", Twist, self.target_cb)
        rospy.Subscriber("/scan", LaserScan, self.scan_cb)

    def odom_cb(self, msg):
        self.cur_x = msg.pose.pose.position.x
        self.cur_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        (r, p, y) = euler_from_quaternion([q.x, q.y, q.z, q.w])
        self.cur_yaw = y
        self.got_odom = True
        self.last_odom_mono = time.monotonic()

    def scan_cb(self, msg):
        self.ranges = msg.ranges
        self.angle_min = msg.angle_min
        self.angle_inc = msg.angle_increment

    def target_cb(self, msg):
        if not self.got_odom:
            rospy.logwarn("尚未收到 /odom，忽略目标")
            return
        dx = msg.linear.x
        dy = msg.linear.y
        dyaw = msg.angular.z
        if not self.enable_lateral:
            dy = 0.0
        if not self.enable_rotation:
            dyaw = 0.0
        # 记录起点
        self.start_x = self.cur_x
        self.start_y = self.cur_y
        self.start_yaw = self.cur_yaw
        # 目标位置（按起始航向旋转到 odom 系）
        c = math.cos(self.start_yaw)
        s = math.sin(self.start_yaw)
        self.goal_x = self.start_x + c * dx - s * dy
        self.goal_y = self.start_y + s * dx + c * dy
        self.goal_yaw = wrap_angle(self.start_yaw + dyaw)
        # 复位 PID
        self.pid_x.reset()
        self.pid_y.reset()
        self.pid_yaw.reset()
        self.last_time = rospy.Time.now()
        self.target_started_mono = time.monotonic()
        self.last_progress_mono = self.target_started_mono
        self.best_progress_error = math.hypot(dx, dy) + 0.20 * abs(dyaw)
        self.state = "RUNNING"
        rospy.loginfo("新目标: dx=%.3f dy=%.3f dyaw=%.2f deg" %
                      (dx, dy, math.degrees(dyaw)))

    def lidar_blocked(self, vx, vy):
        """检查运动方向扇区是否有障碍"""
        if not self.use_lidar or self.ranges is None:
            return False
        # 纯原地旋转（无平移）时不前进，不做前向扇区避障，避免误判
        if abs(vx) < 1e-3 and abs(vy) < 1e-3:
            return False
        # 运动方向（车体系）
        move_dir = math.atan2(vy, vx)
        half = math.radians(15)
        n = len(self.ranges)
        blocked = False
        for i in range(n):
            ang = self.angle_min + i * self.angle_inc
            d = self.ranges[i]
            if math.isnan(d) or math.isinf(d):
                continue
            ang_diff = abs(wrap_angle(ang - move_dir))
            if ang_diff <= half and d < self.safe_dist:
                blocked = True
                break
        return blocked

    def run(self):
        rate = rospy.Rate(self.control_rate)
        try:
            while not rospy.is_shutdown():
                now = rospy.Time.now()
                dt = (now - self.last_time).to_sec()
                self.last_time = now

                if self.state == "RUNNING":
                # odom 系位置误差
                    ex_odom = self.goal_x - self.cur_x
                    ey_odom = self.goal_y - self.cur_y
                # 转到当前车体坐标系
                    c = math.cos(-self.cur_yaw)
                    s = math.sin(-self.cur_yaw)
                    e_x = c * ex_odom - s * ey_odom
                    e_y = s * ex_odom + c * ey_odom
                    e_yaw = wrap_angle(self.goal_yaw - self.cur_yaw)
                    mono_now = time.monotonic()
                    progress_error = math.hypot(ex_odom, ey_odom) + 0.20 * abs(e_yaw)
                    if progress_error < self.best_progress_error - self.min_progress:
                        self.best_progress_error = progress_error
                        self.last_progress_mono = mono_now

                    stalled_reason = None
                    if mono_now - self.last_odom_mono > self.odom_timeout:
                        stalled_reason = "里程计超时"
                    elif mono_now - self.target_started_mono > self.target_timeout:
                        stalled_reason = "目标超时"
                    elif mono_now - self.last_progress_mono > self.progress_timeout:
                        stalled_reason = "连续无进展"
                    if stalled_reason is not None:
                        self.cmd_pub.publish(Twist())
                        self.state = "BLOCKED"
                        rospy.logwarn("%s，已停止并输出零速度" % stalled_reason)
                        self.status_pub.publish(String(self.state))
                        rate.sleep()
                        continue

                    if abs(e_x) < self.pos_tol:
                        self.pid_x.reset_integral()
                        vx = 0.0
                    else:
                        vx = self.pid_x.compute(e_x, dt)
                    if abs(e_y) < self.pos_tol or not self.enable_lateral:
                        self.pid_y.reset_integral()
                        vy = 0.0
                    else:
                        vy = self.pid_y.compute(e_y, dt)
                # 航向进入容差即保持零输出，避免在容差边界被 PID 反复推开
                    if abs(e_yaw) < self.yaw_tol or not self.enable_rotation:
                        self.pid_yaw.reset_integral()
                        wz = 0.0
                    else:
                        wz = self.pid_yaw.compute(e_yaw, dt)

                # 雷达安全
                    if self.lidar_blocked(vx, vy):
                        self.cmd_pub.publish(Twist())
                        self.state = "BLOCKED"
                        rospy.logwarn("雷达检测到障碍，运动停止")
                    else:
                        cmd = Twist()
                        cmd.linear.x = vx
                        cmd.linear.y = vy
                        cmd.angular.z = wz
                        self.cmd_pub.publish(cmd)

                # 到达判定
                    pos_done = (
                        abs(e_x) < self.pos_tol
                        and (abs(e_y) < self.pos_tol or not self.enable_lateral)
                    )
                    yaw_done = (
                        abs(e_yaw) < self.yaw_tol or not self.enable_rotation
                    )
                    if pos_done and yaw_done:
                        self.cmd_pub.publish(Twist())
                        self.state = "DONE"
                        rospy.loginfo("到达目标，位置误差(%.3f,%.3f) 航向误差 %.2f deg" %
                                      (e_x, e_y, math.degrees(e_yaw)))
                else:
                    # IDLE / DONE / BLOCKED 不主动发速度
                    pass

                self.status_pub.publish(String(self.state))
                rate.sleep()
        finally:
            self.cmd_pub.publish(Twist())


if __name__ == "__main__":
    rospy.init_node("mecanum_closed_loop")
    node = MecanumClosedLoop()
    node.run()
