#!/usr/bin/env python3
"""Banc de réglage : pour un jeu de paramètres, fait des créneaux de stick et mesure
(en temps simu, avec /odom comme vérité terrain) :
  - dépassement d'inclinaison, nombre d'oscillations après relâché, distance d'arrêt,
  - dérive horizontale et verticale en stationnaire, erreur de l'estimation de vitesse.
usage: tune_test.py "param=val,param=val" [axe: fwd|left|both]
Le drone doit être en vol stationnaire (décollé) avant.
"""
import math
import os
import subprocess
import sys

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, Float64MultiArray


class Bench(Node):
    def __init__(self):
        super().__init__('tune_bench')
        self.cmd = self.create_publisher(Twist, os.environ.get('CMD_TOPIC', '/test/cmd_vel'), 10)
        self.arm = self.create_publisher(Bool, '/drone/arm', 10)
        self.t = 0.0
        self.log = []   # (t, x, y, z, roll, pitch, est_vx, est_vy, est_vz)
        self.pos = None
        self.state = None
        self.create_subscription(Imu, '/imu', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(Float64MultiArray, '/drone/state', self.on_state, 10)

    def on_imu(self, m):
        self.t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9

    def on_odom(self, m):
        p = m.pose.pose.position
        self.pos = (p.x, p.y, p.z)

    def on_state(self, m):
        self.state = list(m.data)
        if self.pos:
            s = self.state
            self.log.append((self.t, *self.pos, s[3], s[4], s[0], s[1], s[2]))

    def hold_sim(self, dur, fwd=0., left=0., thr=0., yaw=0.):
        """maintient les sticks pendant dur secondes de temps SIMU"""
        while self.t == 0.0:
            rclpy.spin_once(self, timeout_sec=0.05)
        t_end = self.t + dur
        while self.t < t_end:
            c = Twist()
            c.linear.x, c.linear.y = float(fwd), float(left)
            c.linear.z, c.angular.z = float(thr), float(yaw)
            self.cmd.publish(c)
            self.arm.publish(Bool(data=True))
            rclpy.spin_once(self, timeout_sec=0.02)


def vel(log, i, k=3):
    a, b = log[max(0, i - k)], log[min(len(log) - 1, i + k)]
    dt = b[0] - a[0]
    return [(b[j] - a[j]) / dt for j in (1, 2, 3)] if dt > 0 else [0, 0, 0]


def analyse(log, t_rel, axis, dir_sign, max_tilt):
    """axis 0=x(fwd) ; analyse après relâché à t_rel"""
    seg = [i for i, r in enumerate(log) if t_rel - 1.0 <= r[0] <= t_rel + 4.0]
    after = [i for i in seg if log[i][0] >= t_rel]
    ang_idx = 5 if axis == 0 else 4         # pitch pour avancer, roll pour gauche
    ang = [abs(log[i][ang_idx]) for i in seg]
    overshoot = max(ang) / max_tilt
    v = [vel(log, i)[axis] * dir_sign for i in after]
    # distance d'arrêt : jusqu'au premier passage de v sous 0
    p0 = log[after[0]][1 + axis]
    stop = next((j for j, x in enumerate(v) if x <= 0), len(v) - 1)
    dist = abs(log[after[stop]][1 + axis] - p0)
    t_stop = log[after[stop]][0] - t_rel
    # oscillation : vitesse min (rebond arrière) après l'arrêt, puis nb de changements de signe > 5cm/s
    rebound = -min(v[stop:]) if v[stop:] else 0
    signs, last = 0, 0
    for x in v[stop:]:
        s = 1 if x > 0.05 else (-1 if x < -0.05 else 0)
        if s and s != last:
            signs += 1
            last = s
    est_err = max(abs(log[i][6 + axis] - vel(log, i)[axis]) for i in after)
    return overshoot, dist, t_stop, rebound, signs, est_err


def main():
    params = sys.argv[1] if len(sys.argv) > 1 else ''
    for kv in filter(None, params.split(',')):
        k, v = kv.split('=')
        subprocess.run(['ros2', 'param', 'set', '/drone_controller', k, v],
                       capture_output=True, check=True)
    out = subprocess.run(['ros2', 'param', 'get', '/drone_controller', 'max_tilt'],
                         capture_output=True, text=True).stdout.split()
    try:
        max_tilt = float(out[-1])
    except (IndexError, ValueError):
        max_tilt = 0.45   # contrôleur sans ce paramètre (LQR) : référence pour le dépassement

    rclpy.init()
    b = Bench()
    b.hold_sim(2.0)
    z0 = b.pos[2]
    b.log.clear()
    results = []
    for (f, l, axis) in ((1, 0, 0), (-1, 0, 0), (0, 1, 1), (0, -1, 1)):
        b.hold_sim(1.2, fwd=f, left=l)
        t_rel = b.t
        b.hold_sim(4.0)
        results.append(analyse(b.log, t_rel, axis, f + l, max_tilt))
    # stationnaire
    i0 = len(b.log)
    b.hold_sim(6.0)
    h = b.log[i0:]
    dt = h[-1][0] - h[0][0]
    drift = [(h[-1][j] - h[0][j]) / dt for j in (1, 2, 3)]
    rclpy.shutdown()

    print(f'params: {params or "(actuels)"}   z: {z0:.2f} -> {h[-1][3]:.2f}')
    print('  manoeuvre   dépass.  arrêt(m)  t_arrêt  rebond  oscill  err_est')
    for name, r in zip(('avant', 'arrière', 'gauche', 'droite'), results):
        print(f'  {name:9s}  {r[0]:5.2f}   {r[1]:6.2f}   {r[2]:5.2f}s   {r[3]:5.2f}   {r[4]:3d}    {r[5]:.2f}')
    print(f'  stationnaire 6s : dérive vx={drift[0]:+.3f} vy={drift[1]:+.3f} vz={drift[2]:+.3f} m/s')


if __name__ == '__main__':
    main()
