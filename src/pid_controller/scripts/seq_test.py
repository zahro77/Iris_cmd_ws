#!/usr/bin/env python3
"""Outil de test : envoie une séquence de sticks et enregistre IMU brute + odom + état contrôleur.
/odom ne sert qu'à MESURER (vérité terrain), le contrôleur ne l'utilise pas.

usage: seq_test.py out.csv ÉTAPE [ÉTAPE ...]
  "dur,fwd,left,thr,yaw"  : maintient ces sticks pendant dur secondes
  "rearm"                 : désarme puis réarme (remet l'estimation à zéro) -- au sol uniquement
  "until_z<5,thr"         : maintient thr jusqu'à ce que z (odom) passe la condition
  "goto0,0"               : pilote aux sticks jusqu'à la position (odom) donnée
  "acro" / "normal"       : mode du contrôleur Takagi-Sugeno
"""
import csv
import os
import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, Float64MultiArray, String


class SeqTest(Node):
    def __init__(self, out):
        super().__init__('seq_test')
        self.cmd = self.create_publisher(Twist, os.environ.get('CMD_TOPIC', '/cmd_vel'), 10)
        self.arm = self.create_publisher(Bool, '/drone/arm', 10)
        self.mode = self.create_publisher(String, '/drone/mode', 10)
        self.odom = None
        self.yaw = 0.0
        self.state = [0.0] * 8
        self.f = open(out, 'w', newline='')
        self.w = csv.writer(self.f)
        self.w.writerow(['src', 'stamp', 'a', 'b', 'c', 'd', 'e', 'f', 'g', 'h', 'i', 'j'])
        self.create_subscription(Imu, '/imu', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(Float64MultiArray, '/drone/state', self.on_state, 10)
        self.create_subscription(Float64MultiArray, '/quadrotor/rotors_cmd', self.on_w, 10)

    def on_imu(self, m):
        st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        o, a, g = m.orientation, m.linear_acceleration, m.angular_velocity
        self.w.writerow(['imu', st, o.x, o.y, o.z, o.w, a.x, a.y, a.z, g.x, g.y, g.z])

    def on_odom(self, m):
        self.odom = m
        q = m.pose.pose.orientation
        self.yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        p, v = m.pose.pose.position, m.twist.twist.linear
        self.w.writerow(['odom', time.time(), p.x, p.y, p.z, v.x, v.y, v.z, q.x, q.y, q.z, q.w])

    def on_state(self, m):
        self.state = list(m.data)
        self.w.writerow(['state', time.time()] + [f'{x:.4f}' for x in m.data[:8]] + ['', ''])

    def on_w(self, m):
        self.w.writerow(['motor', time.time()] + [f'{x:.1f}' for x in m.data[:4]] + [''] * 6)

    def send(self, fwd=0., left=0., thr=0., yaw=0.):
        t = Twist()
        t.linear.x, t.linear.y, t.linear.z, t.angular.z = fwd, left, thr, yaw
        self.cmd.publish(t)
        self.arm.publish(Bool(data=True))

    def hold(self, dur, *s):
        t_end = time.time() + dur
        while time.time() < t_end:
            self.send(*s)
            rclpy.spin_once(self, timeout_sec=0.02)

    def z(self):
        return self.odom.pose.pose.position.z if self.odom else float('nan')


def main():
    rclpy.init()
    n = SeqTest(sys.argv[1])
    for _ in range(20):
        rclpy.spin_once(n, timeout_sec=0.05)
    for step in sys.argv[2:]:
        n.w.writerow(['step', time.time(), step] + [''] * 9)
        if step == 'waitreset':
            # attend que la simu soit remise à zéro : drone à l'endroit, au sol, près de l'origine
            while True:
                rclpy.spin_once(n, timeout_sec=0.1)
                if n.odom is None:
                    continue
                p, q = n.odom.pose.pose.position, n.odom.pose.pose.orientation
                up = 1 - 2 * (q.x * q.x + q.y * q.y)   # composante z de l'axe z du drone
                if abs(p.x) < 0.3 and abs(p.y) < 0.3 and p.z < 0.2 and up > 0.95:
                    break
            for _ in range(10):
                n.arm.publish(Bool(data=False))
                rclpy.spin_once(n, timeout_sec=0.05)
            n.hold(1.0)
        elif step in ('acro', 'normal'):
            # mode du contrôleur Takagi-Sugeno (ignoré par PID / LQR / MPC)
            for _ in range(5):
                n.mode.publish(String(data=step))
                rclpy.spin_once(n, timeout_sec=0.02)
        elif step == 'rearm':
            for a in (False, True):
                for _ in range(3):
                    n.arm.publish(Bool(data=a))
                    rclpy.spin_once(n, timeout_sec=0.02)
            n.hold(0.3, 0., 0., 0.4, 0.)
        elif step.startswith('goto'):
            gx, gy = (float(x) for x in step[4:].split(','))
            t0 = time.time()
            while time.time() - t0 < 20:
                p = n.odom.pose.pose.position
                v = n.odom.twist.twist.linear
                ex, ey = gx - p.x, gy - p.y
                if math.hypot(ex, ey) < 0.3 and math.hypot(v.x, v.y) < 0.2:
                    break
                c, s_ = math.cos(n.yaw), math.sin(n.yaw)
                fwd, left = c * ex + s_ * ey, -s_ * ex + c * ey
                n.send(max(-1., min(1., 0.4 * fwd)), max(-1., min(1., 0.4 * left)), 0., 0.)
                rclpy.spin_once(n, timeout_sec=0.02)
        elif step.startswith('until_z'):
            cond, thr = step[len('until_z'):].split(',')
            op, val = cond[0], float(cond[1:])
            t0 = time.time()
            while time.time() - t0 < 40:
                z = n.z()
                if (op == '<' and z < val) or (op == '>' and z > val):
                    break
                n.send(0., 0., float(thr), 0.)
                rclpy.spin_once(n, timeout_sec=0.02)
        else:
            d, f, l, t, y = (float(x) for x in step.split(','))
            n.hold(d, f, l, t, y)
        o = n.odom.pose.pose.position if n.odom else None
        print(f'{step:>22} -> z={n.z():.2f} x={o.x:.2f} y={o.y:.2f} yaw={n.yaw:.2f} '
              f'est_v=({n.state[0]:.2f},{n.state[1]:.2f},{n.state[2]:.2f}) vol={n.state[7]:.0f}',
              flush=True)
    n.hold(0.3)
    n.f.close()
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
