"""Recebe LaserScan e publica perceção tipada, perfil polar e grelha opcional."""
import json
from dataclasses import fields
from pathlib import Path

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster

from lidar_interfaces.msg import Resultado
from .conversao_ros import para_ros
from .core import Parametros, Percecao
from .espaco_livre import grelha_observada
from .geometria import Geometria


class NodePercecao(Node):
    def __init__(self):
        super().__init__('lidar_percecao')
        p = Parametros(**{f.name: self.valor(f.name, f.default) for f in fields(Parametros)})
        geo = Geometria(**{f.name: self.valor(f.name, f.default) for f in fields(Geometria)})
        self.motor = Percecao(p, geo)
        self.passo = self.valor('passo', 1)
        if self.passo < 1:
            raise ValueError('passo deve ser positivo')
        self.inicio = self.valor('inicio_intervalo_ns', 0) or None
        self.recebidos = 0
        self.rejeitados = 0
        self.processados = 0
        self.ignorados = 0
        reliable = self.valor('entrada_reliable', False)
        qos = QoSProfile(depth=self.valor('entrada_depth', 20),
                         reliability=ReliabilityPolicy.RELIABLE if reliable else ReliabilityPolicy.BEST_EFFORT)
        self.pub = self.create_publisher(Resultado, self.valor('resultado_topic', '/lidar_percecao/resultados'), 20)
        self.perfil = self.create_publisher(LaserScan, self.valor('perfil_topic', '/lidar_percecao/perfil'), 10)
        self.grid = self.create_publisher(OccupancyGrid, self.valor('grelha_topic', '/lidar_percecao/grelha'), 2)
        self.grelha_ativa = self.valor('publicar_grelha', False)
        self.resolucao = self.valor('grelha_resolucao_m', .20)
        self.largura = self.valor('grelha_largura_m', 44.)
        self.tf = None
        if self.valor('publicar_tf', True):
            self.tf = StaticTransformBroadcaster(self)
            tf = TransformStamped()
            tf.header.stamp = self.get_clock().now().to_msg()
            tf.header.frame_id, tf.child_frame_id = geo.frame_base, geo.frame_sensor
            tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = geo.x, geo.y, geo.z
            q = geo.rotacao().as_quat()
            tf.transform.rotation.x, tf.transform.rotation.y, tf.transform.rotation.z, tf.transform.rotation.w = map(float, q)
            self.tf.sendTransform(tf)
        caminho = self.valor('saida_jsonl', '')
        self.log = None
        if caminho:
            destino = Path(caminho)
            destino.parent.mkdir(parents=True, exist_ok=True)
            self.log = destino.open('x', encoding='utf-8')
        self.sub = self.create_subscription(LaserScan, self.valor('scan_topic', '/left_laser/laserscan'),
                                            self.receber, qos)
        self.get_logger().info(f'Perceção ativa: {geo.frame_sensor} → {geo.frame_base}, passo {self.passo}')

    def valor(self, nome, valor):
        return self.declare_parameter(nome, valor).value

    def receber(self, scan):
        self.recebidos += 1
        geo = self.motor.geometria
        if scan.header.frame_id not in (geo.frame_origem, geo.frame_sensor):
            self.rejeitados += 1
            if self.rejeitados == 1:
                self.get_logger().error(f'Frame recusado: {scan.header.frame_id!r}')
            return
        if (self.recebidos - 1) % self.passo:
            self.ignorados += 1
            return
        stamp = scan.header.stamp.sec * 10**9 + scan.header.stamp.nanosec
        if self.inicio is None:
            self.inicio = stamp
        result = self.motor.processar(scan, stamp, (stamp - self.inicio) / 1e9)
        result['varrimento'] = self.recebidos
        msg = para_ros(result)
        self.pub.publish(msg)
        self.processados += 1
        if self.log:
            self.log.write(json.dumps(result, ensure_ascii=False, allow_nan=False) + '\n')
            self.log.flush()
        scan.header.frame_id = geo.frame_sensor
        self.perfil.publish(scan)
        if self.grelha_ativa:
            origem, dados = grelha_observada(scan, self.motor, self.resolucao, self.largura)
            grelha = OccupancyGrid(header=msg.header)
            grelha.info.resolution = self.resolucao
            grelha.info.height, grelha.info.width = dados.shape
            grelha.info.origin.position.x = grelha.info.origin.position.y = origem
            grelha.info.origin.orientation.w = 1.
            grelha.data = dados.ravel().tolist()
            self.grid.publish(grelha)

    def destroy_node(self):
        if self.log:
            self.log.close()
        print(f'Recebidos={self.recebidos} processados={self.processados} '
              f'ignorados={self.ignorados} rejeitados={self.rejeitados}', flush=True)
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = NodePercecao()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
