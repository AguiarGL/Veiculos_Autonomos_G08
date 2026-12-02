"""Nó 2: subscreve apenas resultados e publica MarkerArray para RViz."""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from visualization_msgs.msg import Marker, MarkerArray
from lidar_interfaces.msg import Resultado
from .conversao_ros import ponto

CORES={'muro':(0.,.65,0.),'edificio':(.1,.3,1.),'carro':(1.,.05,.05),'outro':(1.,.5,0.)}


class NodeVisualizacao(Node):
    def __init__(self):
        super().__init__('lidar_visualizacao')
        self.declare_parameter('resultado_topic','/lidar_percecao/resultados')
        self.declare_parameter('marcadores_topic','/lidar_percecao/marcadores')
        self.pub=self.create_publisher(MarkerArray,self.get_parameter('marcadores_topic').value,QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.sub=self.create_subscription(Resultado,self.get_parameter('resultado_topic').value,self.receber,QoSProfile(depth=100,reliability=ReliabilityPolicy.RELIABLE))

    def receber(self,msg):
        out=MarkerArray()
        apagar=Marker(); apagar.action=Marker.DELETEALL; out.markers.append(apagar)
        def marcador(tipo,cor,escala=.06):
            m=Marker(); m.header=msg.header; m.ns='lidar_percecao'; m.id=len(out.markers); m.type=tipo; m.action=Marker.ADD
            m.pose.orientation.w=1.; m.scale.x=escala; m.scale.y=escala; m.scale.z=escala
            m.color.r,m.color.g,m.color.b=cor; m.color.a=1.
            out.markers.append(m); return m
        pontos=marcador(Marker.POINTS,(.65,.65,.65)); pontos.points=list(msg.pontos)
        for ob in msg.objetos:
            cor=CORES.get(ob.classe,(.5,.5,.5))
            p=marcador(Marker.POINTS,cor); p.points=list(ob.pontos)
            linha=marcador(Marker.LINE_STRIP,cor,.04); linha.points=list(ob.contorno)
        for tr in msg.tracks:
            linha=marcador(Marker.LINE_STRIP,(.7,0.,0.),.03); linha.points=list(tr.trajetoria)
            texto=marcador(Marker.TEXT_VIEW_FACING,(.8,0.,0.),.3)
            texto.pose.position=ponto([tr.x_m,tr.y_m]); texto.pose.position.z=.6
            vel=f'{tr.velocidade_relativa_m_s:.2f} m/s' if tr.velocidade_valida else 'indisponível'
            texto.text=f'ID {tr.id} | {tr.comprimento_m:.2f} x {tr.largura_m:.2f} m\nd={tr.distancia_m:.2f} m | v aparente={vel}'
        carro=marcador(Marker.CUBE,(.25,.25,.25)); carro.scale.x=4.5; carro.scale.y=1.8; carro.scale.z=.1
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args); node=NodeVisualizacao()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally: node.destroy_node(); rclpy.try_shutdown()
