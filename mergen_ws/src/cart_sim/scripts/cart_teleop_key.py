#!/usr/bin/env python3
"""Terminalden klavye ile surus -> /cart (cart_sim_msgs/CartControl).

  w/s : gaz / fren (basili tuttukca artar)
  a/d : direksiyon sol / sag
  c/x/z : ileri / bos / geri vites
  space : acil fren     r : her seyi birak     q : cikis
Plugin 0.3 s komut gelmezse pedali sifirlar; bu dugum 20 Hz'de surekli yayinlar.
"""
import sys, select, termios, tty
import rclpy
from rclpy.node import Node
from cart_sim_msgs.msg import CartControl


class Teleop(Node):
    def __init__(self):
        super().__init__('cart_teleop_key')
        self.pub = self.create_publisher(CartControl, '/cart', 10)
        self.throttle = self.brake = self.steer = 0.0
        self.gear = CartControl.FORWARD

    def send(self):
        m = CartControl()
        m.header.stamp = self.get_clock().now().to_msg()
        m.throttle, m.brake, m.steer = self.throttle, self.brake, self.steer
        m.shift_gears = self.gear
        self.pub.publish(m)

    def key(self, k):
        if k == 'w':
            self.throttle = min(1.0, self.throttle + 0.1); self.brake = 0.0
        elif k == 's':
            self.brake = min(1.0, self.brake + 0.2); self.throttle = 0.0
        elif k == 'a':
            self.steer = min(1.0, self.steer + 0.1)
        elif k == 'd':
            self.steer = max(-1.0, self.steer - 0.1)
        elif k == 'c':
            self.gear = CartControl.FORWARD
        elif k == 'x':
            self.gear = CartControl.NEUTRAL
        elif k == 'z':
            self.gear = CartControl.REVERSE
        elif k == ' ':
            self.throttle, self.brake = 0.0, 1.0
        elif k == 'r':
            self.throttle = self.brake = self.steer = 0.0


def main():
    rclpy.init()
    node = Teleop()
    old = termios.tcgetattr(sys.stdin)
    print(__doc__)
    try:
        tty.setcbreak(sys.stdin.fileno())
        while rclpy.ok():
            if select.select([sys.stdin], [], [], 0.05)[0]:
                k = sys.stdin.read(1).lower()
                if k == 'q':
                    break
                node.key(k)
            else:
                # tus birakilinca gaz yavasca duser
                node.throttle = max(0.0, node.throttle - 0.01)
            node.send()
            gear = {1: 'N', 2: 'D', 3: 'R'}.get(node.gear, '?')
            print(f'\rgaz={node.throttle:.1f} fren={node.brake:.1f} '
                  f'direksiyon={node.steer:+.1f} vites={gear}   ', end='', flush=True)
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
        node.throttle, node.brake = 0.0, 1.0
        node.send()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
