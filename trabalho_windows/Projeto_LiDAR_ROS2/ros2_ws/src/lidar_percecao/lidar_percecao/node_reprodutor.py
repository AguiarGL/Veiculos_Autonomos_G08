"""Fonte ROS de replay com confirmação: um scan em trânsito para não perder dados."""
from pathlib import Path
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from lidar_interfaces.msg import Resultado
from rosbags.highlevel import AnyReader


class Reprodutor(Node):
    def __init__(self):
        super().__init__('lidar_reprodutor')
        self.declare_parameter('bag','/data/video_1')
        self.declare_parameter('timeout_s',120.)
        self.declare_parameter('min_result_subscribers',3)
        self.reader=AnyReader([Path(self.get_parameter('bag').value)]); self.reader.open()
        cs=[c for c in self.reader.connections if c.topic=='/left_laser/laserscan']
        self.mensagens=iter(self.reader.messages(connections=cs))
        qos=QoSProfile(depth=10,reliability=ReliabilityPolicy.RELIABLE)
        self.pub=self.create_publisher(LaserScan,'/left_laser/laserscan',qos)
        self.sub=self.create_subscription(Resultado,'/lidar_percecao/resultados',self.confirmar,qos)
        self.pendente=None; self.enviado_em=0.; self.total=0; self.fim=False
        self.timer=self.create_timer(.01,self.proximo)

    def confirmar(self,r):
        ts=r.header.stamp.sec*10**9+r.header.stamp.nanosec
        if ts==self.pendente: self.pendente=None

    def proximo(self):
        if self.fim: return
        if self.pendente is not None:
            if time.monotonic()-self.enviado_em>self.get_parameter('timeout_s').value:
                raise TimeoutError('Sem confirmação de perceção; verificar nós/tópicos.')
            return
        if self.pub.get_subscription_count()==0: return
        if self.total==0 and self.count_subscribers('/lidar_percecao/resultados') < self.get_parameter('min_result_subscribers').value:
            return
        try: c,t,b=next(self.mensagens)
        except StopIteration:
            self.fim=True
            self.get_logger().info(f'CONCLUIDO: {self.total} scans confirmados. Os nós continuam disponíveis para inspeção.')
            return
        dados=self.reader.deserialize(b,c.msgtype)
        msg=LaserScan()
        msg.header.frame_id=dados.header.frame_id
        msg.header.stamp.sec=int(dados.header.stamp.sec); msg.header.stamp.nanosec=int(dados.header.stamp.nanosec)
        for k in ['angle_min','angle_max','angle_increment','time_increment','scan_time','range_min','range_max']: setattr(msg,k,float(getattr(dados,k)))
        msg.ranges=[float(v) for v in dados.ranges]; msg.intensities=[float(v) for v in dados.intensities]
        self.pendente=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        self.enviado_em=time.monotonic(); self.total+=1; self.pub.publish(msg)

    def destroy_node(self):
        self.reader.close(); return super().destroy_node()


def main(args=None):
    rclpy.init(args=args); node=Reprodutor()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally: node.destroy_node(); rclpy.try_shutdown()
