#!/usr/bin/env python3
"""Télécommande clavier pour le drone (fenêtre Tk : vrai appui / relâchement des touches).

  ESPACE : armer / désarmer          ÉCHAP : désarmer (arrêt d'urgence)
  Z / S  : monter / descendre        flèches : avancer / reculer / gauche / droite
  Q / D  : tourner gauche / droite
  A      : mode normal <-> mode acro (contrôleur Takagi-Sugeno ; ignoré par PID / LQR / MPC)
Touche relâchée -> stick au neutre -> le drone se stabilise et reste stationnaire.
La fenêtre doit avoir le focus pour recevoir les touches.
"""
import tkinter as tk

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Bool, String

# touche -> (axe, valeur)
KEYMAP = {
    'z': ('thr', 1.0), 's': ('thr', -1.0),
    'Up': ('fwd', 1.0), 'Down': ('fwd', -1.0),
    'Left': ('left', 1.0), 'Right': ('left', -1.0),
    'q': ('yaw', 1.0), 'd': ('yaw', -1.0),
}


class Teleop(Node):
    def __init__(self):
        super().__init__('drone_teleop')
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.arm_pub = self.create_publisher(Bool, '/drone/arm', 10)
        self.mode_pub = self.create_publisher(String, '/drone/mode', 10)
        self.acro = False
        self.held = set()
        self.pending_release = {}
        self.armed = False

        self.root = tk.Tk()
        self.root.title('Drone teleop')
        self.label = tk.Label(self.root, font=('monospace', 12), justify='left')
        self.label.pack(padx=12, pady=12)
        self.root.bind('<KeyPress>', self.on_press)
        self.root.bind('<KeyRelease>', self.on_release)
        self.root.protocol('WM_DELETE_WINDOW', self.quit)
        self.root.after(20, self.tick)

    @staticmethod
    def keyname(ev):
        return ev.keysym if ev.keysym in KEYMAP else ev.keysym.lower()

    def on_press(self, ev):
        k = self.keyname(ev)
        if k in self.pending_release:  # répétition auto de X11 : faux relâchement
            self.root.after_cancel(self.pending_release.pop(k))
        if k == 'space' and k not in self.held:
            self.set_arm(not self.armed)
        elif k == 'escape':
            self.set_arm(False)
        elif k == 'a' and k not in self.held:
            self.acro = not self.acro
        self.held.add(k)

    def on_release(self, ev):
        k = self.keyname(ev)
        # on attend un peu : si un KeyPress suit tout de suite, c'est la répétition auto
        self.pending_release[k] = self.root.after(60, lambda: self._release(k))

    def _release(self, k):
        self.pending_release.pop(k, None)
        self.held.discard(k)

    def set_arm(self, a):
        self.armed = a
        self.arm_pub.publish(Bool(data=a))

    def tick(self):
        axes = {'thr': 0.0, 'fwd': 0.0, 'left': 0.0, 'yaw': 0.0}
        for k in self.held:
            if k in KEYMAP:
                ax, v = KEYMAP[k]
                axes[ax] += v
        t = Twist()
        t.linear.x, t.linear.y, t.linear.z = axes['fwd'], axes['left'], axes['thr']
        t.angular.z = axes['yaw']
        self.cmd_pub.publish(t)
        self.mode_pub.publish(String(data='acro' if self.acro else 'normal'))
        rclpy.spin_once(self, timeout_sec=0.0)

        self.label.config(text=(
            f"{'ARMÉ' if self.armed else 'DÉSARMÉ'}   (ESPACE armer, ÉCHAP couper)\n"
            f"mode {'ACRO (grands angles)' if self.acro else 'NORMAL'}   (A pour changer)\n\n"
            f"gaz  (Z/S)      : {axes['thr']:+.0f}\n"
            f"avant (↑/↓)     : {axes['fwd']:+.0f}\n"
            f"gauche (←/→)    : {axes['left']:+.0f}\n"
            f"yaw  (Q/D)      : {axes['yaw']:+.0f}"))
        self.root.after(20, self.tick)

    def quit(self):
        self.set_arm(False)
        self.cmd_pub.publish(Twist())
        self.root.destroy()

    def run(self):
        self.root.mainloop()


def main():
    rclpy.init()
    node = Teleop()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
