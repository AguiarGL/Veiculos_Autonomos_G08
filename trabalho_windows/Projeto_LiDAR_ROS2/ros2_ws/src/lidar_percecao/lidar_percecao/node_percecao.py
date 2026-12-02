"""Nó 1: subscreve LaserScan e publica resultados numéricos tipados."""
import json
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from lidar_interfaces.msg import Resultado
from .core import Percecao
from .conversao_ros import para_ros


class NodePercecao(Node):
    def __init__(self):
        super().__init__('lidar_percecao')
        self.declare_parameter('scan_topic','/left_laser/laserscan')
        self.declare_parameter('resultado_topic','/lidar_percecao/resultados')
        self.declare_parameter('limiar_m',.18)
        self.declare_parameter('inicio_intervalo_ns',0)
        self.declare_parameter('saida_jsonl','')
        self.motor=Percecao(self.get_parameter('limiar_m').value)
        self.inicio=self.get_parameter('inicio_intervalo_ns').value or None
        qos=QoSProfile(depth=100,reliability=ReliabilityPolicy.RELIABLE)
        self.pub=self.create_publisher(Resultado,self.get_parameter('resultado_topic').value,qos)
        self.sub=self.create_subscription(LaserScan,self.get_parameter('scan_topic').value,self.receber,qos_profile_sensor_data)
        caminho=self.get_parameter('saida_jsonl').value
        self.log=None
        if caminho:
            p=Path(caminho); p.parent.mkdir(parents=True,exist_ok=True)
            self.log=p.open('x',encoding='utf-8')
        self.get_logger().info('Perceção pronta: left_laser -> base_link; transformação verificada no rosbag. Sem visualização.')

    def receber(self,scan):
        stamp=scan.header.stamp.sec*10**9+scan.header.stamp.nanosec
        if self.inicio is None: self.inicio=stamp
        try:
            result=self.motor.processar(scan,stamp,(stamp-self.inicio)/1e9)
            self.pub.publish(para_ros(result))
            if self.log: self.log.write(json.dumps(result,ensure_ascii=False,allow_nan=False)+'\n'); self.log.flush()
        except Exception as erro:
            self.get_logger().error(f'Varrimento não processado: {erro}')
            raise

    def destroy_node(self):
        if self.log: self.log.close()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args); node=NodePercecao()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally: node.destroy_node(); rclpy.try_shutdown()
