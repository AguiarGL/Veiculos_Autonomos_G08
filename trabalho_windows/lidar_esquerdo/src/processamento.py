import math
import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32


class ProcessamentoLidar(Node):

    def __init__(self):
        super().__init__('processamento_lidar_direito')

        self.sub = self.create_subscription(
            LaserScan,
            '/right_laser/laserscan',
            self.processar,
            qos_profile_sensor_data
        )

        self.pub = self.create_publisher(
            Float32,
            '/right_laser/distancia_minima',
            10
        )

    def processar(self, scan):

        validos = [
            r for r in scan.ranges
            if math.isfinite(r)
            and scan.range_min <= r <= scan.range_max
        ]

        if not validos:
            return

        distancia = min(validos)

        mensagem = Float32()
        mensagem.data = float(distancia)

        self.pub.publish(mensagem)


def main():
    rclpy.init()
    node = ProcessamentoLidar()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
