"""Converte resultados de perceção em marcadores estáveis para RViz e Foxglove."""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from visualization_msgs.msg import Marker, MarkerArray

from lidar_interfaces.msg import Resultado
from .conversao_ros import ponto

CORES = {'muro': (.11, .59, .25), 'edificio': (.11, .32, .84),
         'carro': (.81, .10, .14), 'outro': (.89, .45, .05)}
COR_ROTULO = (.40, .02, .10)


class NodeVisualizacao(Node):
    def __init__(self):
        super().__init__('lidar_visualizacao')
        entrada = self.declare_parameter('resultado_topic', '/lidar_percecao/resultados').value
        saida = self.declare_parameter('marcadores_topic', '/lidar_percecao/marcadores').value
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(MarkerArray, saida, qos)
        self.sub = self.create_subscription(Resultado, entrada, self.receber, 10)
        self.anterior = set()

    def receber(self, msg):
        out = MarkerArray()
        atuais = set()

        def marcador(ns, id_, tipo, cor, escala=.10):
            m = Marker(header=msg.header, id=id_, ns=ns, type=tipo)
            m.pose.orientation.w = 1.
            m.scale.x = m.scale.y = m.scale.z = escala
            m.color.r, m.color.g, m.color.b = cor
            m.color.a = 1.
            atuais.add((ns, id_))
            out.markers.append(m)
            return m

        pontos = marcador('pontos', 0, Marker.POINTS, (.55, .55, .55), .035)
        pontos.points = list(msg.pontos)
        for i, obj in enumerate(msg.objetos):
            cor = CORES[obj.classe]
            p = marcador('classes', i, Marker.POINTS, cor)
            p.points = list(obj.pontos)
            linha = marcador('contornos', i, Marker.LINE_STRIP, cor, .04)
            linha.points = list(obj.contorno)
        for tr in msg.tracks:
            if len(tr.trajetoria) > 1:
                linha = marcador('trajetorias', tr.id, Marker.LINE_STRIP, (.63, .03, .10), .04)
                linha.points = list(tr.trajetoria)
            # Desloca a legenda do contorno e liga-a ao centro da deteção.
            lado = 1. if tr.y_m >= 0. else -1.
            if abs(tr.y_m) > 13.:
                lado = -lado
            texto = marcador('ids', tr.id, Marker.TEXT_VIEW_FACING, COR_ROTULO, 1.18)
            texto.pose.position = ponto([tr.x_m, tr.y_m + lado * 3.8, .8])
            guia = marcador('guias_ids', tr.id, Marker.LINE_STRIP, COR_ROTULO, .07)
            guia.points = [ponto([tr.x_m, tr.y_m, .05]),
                           ponto([tr.x_m, tr.y_m + lado * 1.8, .05])]
            vel = f'{tr.velocidade_relativa_m_s:.2f} m/s' if tr.velocidade_valida else 'sem dados'
            texto.text = (f'Carro ID {tr.id}\n{tr.comprimento_m:.2f} x {tr.largura_m:.2f} m\n'
                          f'Dist. {tr.distancia_m:.2f} m\nVel. ap. {vel}')
        carro = marcador('veiculo_ilustrativo', 0, Marker.CUBE, (.23, .24, .26))
        carro.scale.x, carro.scale.y, carro.scale.z, carro.color.a = 4.5, 1.8, .03, .24
        sensor = marcador('sensor', 0, Marker.SPHERE, (.08, .08, .08), .24)
        sensor.pose.position = msg.sensor_xyz
        frente = marcador('sentido_marcha', 0, Marker.ARROW, (.12, .12, .12))
        frente.points = [ponto([0., 0., .05]), ponto([3., 0., .05])]
        resumo = marcador('resumo', 0, Marker.TEXT_VIEW_FACING, (.10, .14, .19), 1.03)
        resumo.pose.position = ponto([0., 20., .5])
        resumo.text = (f'ATLASCAR2 | t = {msg.tempo_s:.2f} s | varrimento {msg.varrimento}\n'
                       f'Muros {msg.muros} | edif. {msg.edificios} | carros {msg.carros} | outros {msg.outros}')
        for ns, id_ in self.anterior - atuais:
            out.markers.append(Marker(header=msg.header, ns=ns, id=id_, action=Marker.DELETE))
        self.anterior = atuais
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = NodeVisualizacao()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
