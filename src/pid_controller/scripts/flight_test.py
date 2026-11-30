#!/usr/bin/env python3
"""Vol de test scripté : arme, décolle, relâche, avance, tourne, descend.
Enregistre /odom (vérité terrain, juste pour mesurer) et /drone/state dans un CSV.
Usage : flight_test.py [fichier.csv]
"""
import csv
import math
import sys

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool, Float64MultiArray

# (durée s, fwd, left, thr, yaw)  -- temps réel
SEQUENCE = [
    (2.0, 0, 0, 0, 0),     # 0 armé au sol
    (2.0, 0, 0, 1, 0),     # 1 monter
    (5.0, 0, 0, 0, 0),     # 2 relâché : stationnaire
    (1.5, 1, 0, 0, 0),     # 3 avancer
    (4.0, 0, 0, 0, 0),     # 4 relâché : freinage
    (1.5, -1, 0, 0, 0),    # 5 reculer
    (4.0, 0, 0, 0, 0),     # 6
    (1.5, 0, 1, 0, 0),     # 7 gauche
    (4.0, 0, 0, 0, 0),     # 8
    (1.5, 0, -1, 0, 0),    # 9 droite
    (4.0, 0, 0, 0, 0),     # 10
    (2.0, 0, 0, 0, 1),     # 11 yaw gauche
    (4.0, 0, 0, 0, 0),     # 12
    (1.5, 1, 0, 0, 0),     # 13 avancer (dans le nouveau cap)
    (4.0, 0, 0, 0, 0),     # 14
    (6.0, 0, 0, -1, 0),    # 15 descendre / atterrir
    (2.0, 0, 0, 0, 0),     # 16
]


def quat_to_rpy(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


class Test(Node):
    def __init__(self, out):
        super().__init__('flight_test')
        self.cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.arm = self.create_publisher(Bool, '/drone/arm', 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(Float64MultiArray, '/drone/state', self.on_state, 10)
        self.create_subscription(Float64MultiArray, '/quadrotor/rotors_cmd', self.on_w, 10)
        self.odom = None
        self.state = [0.0] * 8
        self.w = [0.0] * 4
        self.f = open(out, 'w', newline='')
        self.wr = csv.writer(self.f)
        self.wr.writerow(['t', 'phase', 'x', 'y', 'z', 'vx', 'vy', 'vz', 'roll', 'pitch', 'yaw',
                          'est_vx', 'est_vy', 'est_vz', 'thrust', 'flying', 'w0', 'w1', 'w2', 'w3'])
        self.t0 = None
        self.phase = 0
        self.phase_start = 0.0
        self.create_timer(0.05, self.step)

    def on_odom(self, m):
        self.odom = m

    def on_state(self, m):
        self.state = list(m.data)

    def on_w(self, m):
        self.w = list(m.data)

    def step(self):
        if self.t0 is None:
            o = self.odom
            if o and abs(o.pose.pose.position.x) < 0.5 and abs(o.pose.pose.position.y) < 0.5 \
                    and o.pose.pose.position.z < 0.2:
                self.t0 = self.get_clock().now().nanoseconds * 1e-9
                print('drone au centre, début du test', flush=True)
            return
        t = self.get_clock().now().nanoseconds * 1e-9 - self.t0
        self.arm.publish(Bool(data=True))
        while self.phase < len(SEQUENCE) and t - self.phase_start > SEQUENCE[self.phase][0]:
            self.phase_start += SEQUENCE[self.phase][0]
            self.phase += 1
        if self.phase >= len(SEQUENCE):
            self.cmd.publish(Twist())
            self.f.close()
            raise SystemExit
        _, fwd, left, thr, yaw = SEQUENCE[self.phase]
        c = Twist()
        c.linear.x, c.linear.y, c.linear.z, c.angular.z = float(fwd), float(left), float(thr), float(yaw)
        self.cmd.publish(c)

        if self.odom:
            p = self.odom.pose.pose.position
            v = self.odom.twist.twist.linear
            r, pi, ya = quat_to_rpy(self.odom.pose.pose.orientation)
            od = [p.x, p.y, p.z, v.x, v.y, v.z, r, pi, ya]
        else:
            od = [float('nan')] * 9
        s = self.state
        self.wr.writerow([f'{t:.2f}', self.phase] + [f'{x:.3f}' for x in od] +
                         [f'{x:.3f}' for x in (s[0], s[1], s[2], s[6], s[7])] +
                         [f'{x:.0f}' for x in self.w])


def main():
    rclpy.init()
    n = Test(sys.argv[1] if len(sys.argv) > 1 else 'flight.csv')
    try:
        rclpy.spin(n)
    except SystemExit:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
