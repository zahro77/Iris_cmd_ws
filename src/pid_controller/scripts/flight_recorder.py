#!/usr/bin/env python3
"""Enregistre passivement un vol piloté : /cmd_vel, /drone/arm, /imu, /odom, /drone/state, moteurs.
usage: flight_recorder.py out.csv [durée_s]
Chaque ligne : source, temps simu (horloge /clock), données...
"""
import csv
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, Float64MultiArray


class Rec(Node):
    def __init__(self, out):
        super().__init__('flight_recorder')
        self.t = 0.0
        self.f = open(out, 'w', newline='')
        self.w = csv.writer(self.f)
        self.create_subscription(Clock, '/clock', self.on_clock, qos_profile_sensor_data)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.create_subscription(Bool, '/drone/arm', lambda m: self.row('arm', [int(m.data)]), 10)
        self.create_subscription(Imu, '/imu', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(Float64MultiArray, '/drone/state',
                                 lambda m: self.row('state', list(m.data)), 10)
        self.create_subscription(Float64MultiArray, '/quadrotor/rotors_cmd',
                                 lambda m: self.row('motor', list(m.data)), 10)

    def row(self, src, data):
        self.w.writerow([src, f'{self.t:.4f}'] + [f'{x:.5g}' for x in data])

    def on_clock(self, m):
        self.t = m.clock.sec + m.clock.nanosec * 1e-9

    def on_cmd(self, m):
        self.row('cmd', [m.linear.x, m.linear.y, m.linear.z, m.angular.z])

    def on_imu(self, m):
        o, a, g = m.orientation, m.linear_acceleration, m.angular_velocity
        self.t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.row('imu', [o.x, o.y, o.z, o.w, a.x, a.y, a.z, g.x, g.y, g.z])

    def on_odom(self, m):
        p, v, q = m.pose.pose.position, m.twist.twist.linear, m.pose.pose.orientation
        self.row('odom', [p.x, p.y, p.z, v.x, v.y, v.z, q.x, q.y, q.z, q.w])


def main():
    rclpy.init()
    n = Rec(sys.argv[1])
    dur = float(sys.argv[2]) if len(sys.argv) > 2 else 120.0
    t_end = time.time() + dur
    try:
        while time.time() < t_end:
            rclpy.spin_once(n, timeout_sec=0.05)
    finally:
        n.f.close()
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
