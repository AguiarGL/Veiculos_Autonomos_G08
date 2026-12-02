"""Verificação real de comunicação, contrato e visualização; termina com êxito/erro."""
import json
import time
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from lidar_interfaces.msg import Resultado
from visualization_msgs.msg import MarkerArray
from .conversao_ros import de_ros, para_ros


class Verificar(Node):
    def __init__(self):
        super().__init__('lidar_verificar')
        self.declare_parameter('esperados',997)
        self.declare_parameter('relatorio','/outputs/verificacao_ros.json')
        self.declare_parameter('timeout_s',180.)
        qos=QoSProfile(depth=100,reliability=ReliabilityPolicy.RELIABLE)
        self.sub=self.create_subscription(Resultado,'/lidar_percecao/resultados',self.receber,qos)
        self.viz=self.create_subscription(MarkerArray,'/lidar_percecao/marcadores',self.receber_viz,QoSProfile(depth=100,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.scans=set(); self.frames=set(); self.ultimo=time.monotonic(); self.sucesso=False
        self.timer=self.create_timer(1.,self.verificar)

    def receber(self,msg):
        ts=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        assert msg.header.frame_id=='base_link' and msg.scan_frame_id=='left_laser'
        assert msg.carros==len(msg.tracks)
        assert len(msg.pontos)==msg.pontos_depois<=msg.pontos_antes
        assert len({tr.id for tr in msg.tracks})==len(msg.tracks)
        for campo,classe in [('muros','muro'),('edificios','edificio'),('carros','carro'),('outros','outro')]:
            assert getattr(msg,campo)==sum(o.classe==classe for o in msg.objetos)
        assert de_ros(para_ros(de_ros(msg)))==de_ros(msg)
        assert ts not in self.scans, 'Timestamp duplicado'
        self.scans.add(ts); self.ultimo=time.monotonic()

    def receber_viz(self,msg):
        for m in msg.markers:
            if m.header.frame_id=='base_link':
                self.frames.add(m.header.stamp.sec*10**9+m.header.stamp.nanosec)
                break

    def verificar(self):
        esperados=self.get_parameter('esperados').value
        if len(self.scans)==esperados and self.scans<=self.frames:
            p=Path(self.get_parameter('relatorio').value); p.parent.mkdir(parents=True,exist_ok=True)
            with p.open('x',encoding='utf-8') as f:
                json.dump(dict(estado='aprovado',resultados_recebidos=len(self.scans),visualizacoes_recebidas=len(self.frames),testes=['frames','contagens','pontos','IDs únicos','conversão ROS ida e volta','todos os scans visualizados']),f,ensure_ascii=False,indent=2)
            self.sucesso=True
            self.get_logger().info(f'APROVADO: {len(self.scans)} resultados e respetivas visualizações. {p}')
            rclpy.try_shutdown()
        elif len(self.scans)>esperados:
            raise RuntimeError('Mais resultados do que o esperado')
        elif time.monotonic()-self.ultimo>self.get_parameter('timeout_s').value:
            raise TimeoutError(f'Recebidos {len(self.scans)}/{esperados}; visualizados {len(self.frames)}')


def main(args=None):
    rclpy.init(args=args); node=Verificar()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally: node.destroy_node(); rclpy.try_shutdown()
    if not node.sucesso: raise SystemExit(1)
