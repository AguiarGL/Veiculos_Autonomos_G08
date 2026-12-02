"""Valida replay, preservação temporal e os contratos ROS com o bag original."""
import argparse
from collections import Counter
import json
from pathlib import Path
import time

import numpy as np
import rclpy
import rosbag2_py
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import Marker, MarkerArray

from lidar_interfaces.msg import Resultado


def stamp(header):
    return header.stamp.sec * 10**9 + header.stamp.nanosec


class Verificador(Node):
    def __init__(self):
        super().__init__('lidar_verificacao')
        self.original = {}
        self.perfis = {}
        self.resultados = {}
        self.marcadores = {}
        self.grelhas = {}
        self.transforms = Counter()
        self.tf = None
        self.create_subscription(LaserScan, '/left_laser/laserscan',
                                 lambda m: self.original.__setitem__(stamp(m.header), m), 100)
        self.create_subscription(LaserScan, '/lidar_percecao/perfil',
                                 lambda m: self.perfis.__setitem__(stamp(m.header), m), 100)
        self.create_subscription(Resultado, '/lidar_percecao/resultados',
                                 lambda m: self.resultados.__setitem__(stamp(m.header), m), 100)
        self.create_subscription(MarkerArray, '/lidar_percecao/marcadores', self.receber_markers, 100)
        self.create_subscription(OccupancyGrid, '/lidar_percecao/grelha',
                                 lambda m: self.grelhas.__setitem__(stamp(m.header), m), 100)
        self.create_subscription(TFMessage, '/tf_static', self.receber_tf,
                                 QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def receber_markers(self, msg):
        ativos = [m for m in msg.markers if m.action == Marker.ADD]
        if ativos:
            self.marcadores[stamp(ativos[0].header)] = {(m.ns, m.id): m for m in ativos}

    def receber_tf(self, msg):
        for m in msg.transforms:
            self.transforms[(m.header.frame_id, m.child_frame_id)] += 1
            self.tf = m

    def verificar(self, esperados, passo):
        orig, resultados = set(self.original), set(self.resultados)
        selecionados = sorted(esperados)[::passo]
        assert esperados and orig == esperados, (len(orig), len(esperados))
        assert resultados == set(selecionados), (len(resultados), len(selecionados))
        assert resultados == set(self.perfis) == set(self.marcadores) == set(self.grelhas)
        assert set(self.transforms) == {('base_link', 'right_laser')}, self.transforms
        assert np.isclose(self.tf.transform.translation.y, -.76)
        assert np.isclose(self.tf.transform.rotation.z, np.sin(-np.pi/8))
        for t in selecionados:
            scan, perfil, r, grid = self.original[t], self.perfis[t], self.resultados[t], self.grelhas[t]
            assert scan.header.frame_id == r.scan_frame_id == 'left_laser'
            assert perfil.header.frame_id == 'right_laser' and r.header.frame_id == grid.header.frame_id == 'base_link'
            np.testing.assert_array_equal(scan.ranges, perfil.ranges)
            i = next((i for i, d in enumerate(scan.ranges) if np.isfinite(d) and .1 <= d <= 20), None)
            if i is not None:
                raio = scan.ranges[i]
                angulo = scan.angle_min + i*scan.angle_increment - np.pi/4
                np.testing.assert_allclose([r.pontos[0].x, r.pontos[0].y],
                                           [1.8575 + raio*np.cos(angulo), -.76 + raio*np.sin(angulo)])
            assert set(grid.data) <= {-1, 0, 100} and -1 in grid.data
            ativos = self.marcadores[t]
            assert {'pontos', 'sensor', 'resumo', 'veiculo_ilustrativo'} <= {ns for ns, _ in ativos}
            for tr in r.tracks:
                assert ativos['ids', tr.id].text.startswith(f'Carro ID {tr.id}\n')
                if len(tr.trajetoria) > 1:
                    assert len(ativos['trajetorias', tr.id].points) == len(tr.trajetoria)
        veiculos = [tr for r in self.resultados.values() for tr in r.tracks]
        assert veiculos and any(tr.velocidade_valida for tr in veiculos)
        assert any(not tr.velocidade_valida and np.isnan(tr.velocidade_relativa_m_s) for tr in veiculos)
        return dict(esperados=len(esperados), recebidos=len(orig), publicados=len(resultados),
                    ignorados_intencionalmente=len(orig)-len(resultados), perdidos=0,
                    perfis=len(self.perfis), marcadores=len(self.marcadores), grelhas=len(self.grelhas),
                    observacoes_carros=len(veiculos), ids=len({tr.id for tr in veiculos}),
                    tf={'parent': 'base_link', 'child': 'right_laser'},
                    timestamps_preservados=True, ponto_transformado_uma_vez=True,
                    rotulos_e_trajetorias_verificados=True)


def esperados(bag, offset, ate, inicio_minimo_ns=None):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    reader.set_filter(rosbag2_py.StorageFilter(topics=['/left_laser/laserscan']))
    de = inicio_minimo_ns or reader.get_metadata().starting_time.nanoseconds + round(offset * 1e9)
    reader.seek(de)
    valores = set()
    while reader.has_next():
        _, dados, t = reader.read_next()
        if t >= ate:
            break
        valores.add(stamp(deserialize_message(dados, LaserScan).header))
    return valores


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag', type=Path)
    parser.add_argument('saida', type=Path)
    parser.add_argument('--offset', type=float, required=True)
    parser.add_argument('--ate', type=int, required=True)
    parser.add_argument('--passo', type=int, default=3)
    parser.add_argument('--timeout', type=float, default=19.)
    args = parser.parse_args()
    esperado = esperados(args.bag, args.offset, args.ate)
    rclpy.init()
    node = Verificador()
    try:
        fim = time.monotonic() + args.timeout
        while time.monotonic() < fim:
            rclpy.spin_once(node, timeout_sec=.12)
            if len(node.original) >= len(esperado) and len(node.grelhas) >= len(sorted(esperado)[::args.passo]):
                # Deixa as últimas mensagens independentes chegarem ao verificador.
                restante = time.monotonic() + .6
                while time.monotonic() < restante:
                    rclpy.spin_once(node, timeout_sec=.03)
                break
        relatorio = node.verificar(esperado, args.passo)
        args.saida.write_text(json.dumps(relatorio, indent=2) + '\n')
        print(json.dumps(relatorio, indent=2))
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
