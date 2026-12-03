"""[Jazzy] Yaya adaptoru: /pedestrian/cmd_vel (Twist) -> /pedestrian/kizak_hizi (Float64).

Neden: Gazebo Classic'te yaya kutusu `gazebo_ros_planar_move` ile dogrudan Twist aliyordu.
Yeni Gazebo'da VelocityControl bu kutuyu hareket ettirmedi (olculdu: komutla/komutsuz ayni
~1 mm/s kayma). Yaya artik dunyaya sabit bir kizak eklemine (prismatic, y ekseni) bagli ve
JointController o eklemin hizini suruyor. Bu dugum pedestrian_node'un yan hiz komutunu
(linear.y) eklem hizina cevirir; pedestrian_node degismeden kalir.
"""
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Float64


class YayaKopru(Node):
    def __init__(self):
        super().__init__("yaya_kopru")
        self.pub = self.create_publisher(Float64, "/pedestrian/kizak_hizi", 10)
        self.create_subscription(Twist, "/pedestrian/cmd_vel", self._cb, 10)

    def _cb(self, m: Twist) -> None:
        self.pub.publish(Float64(data=float(m.linear.y)))


def main(args=None) -> None:
    rclpy.init(args=args)
    n = YayaKopru()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
