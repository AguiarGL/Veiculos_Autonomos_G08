import sys
import unittest
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'ros2_ws/src/lidar_percecao'))
from lidar_percecao.core import Parametros, Percecao, objeto
from lidar_percecao.espaco_livre import grelha_observada
from lidar_percecao.geometria import Geometria
from lidar_percecao.tracking import Tracker
from lidar_percecao.vendor.rectangle_fitting import LShapeFitting


def scan(ranges, frame='left_laser', amin=-1., da=.0087):
    return SimpleNamespace(header=SimpleNamespace(frame_id=frame), ranges=np.array(ranges),
                           angle_min=amin, angle_increment=da, range_min=.01, range_max=20.)


def carros(*xs):
    return [dict(centro=[x, 0.], comprimento_m=4., largura_m=2., distancia_m=abs(x), orientacao_rad=0.)
            for x in xs]


class TestCore(unittest.TestCase):
    def test_scans_invalidos_e_vazios(self):
        for limiar in (0., .18):
            motor = Percecao(replace(Parametros(), limiar_m=limiar))
            for ranges in ([np.nan, np.inf, 0., 30.], []):
                r = motor.processar(scan(ranges), 1000)
                self.assertEqual(r['pontos'], [])
                self.assertEqual(sum(r['contagens'].values()), 0)
                self.assertEqual(r['tracks'], [])

    def test_frame_inesperado_e_compatibilidade_do_alias(self):
        p = Percecao()
        with self.assertRaises(ValueError):
            p.processar(scan([2., 2.], 'base_link'), 1000)
        self.assertEqual(p.processar(scan([1.], 'right_laser'), 1001)['scan_frame_id'], 'right_laser')

    def test_filtra_ilha_sem_apagar_par_proximo(self):
        r = Percecao(Parametros(limiar_m=.18)).processar(scan([2., 2., np.inf, 5., np.inf]), 1000)
        self.assertEqual(r['pontos_antes'], 3)
        self.assertEqual(r['pontos_depois'], 2)
        self.assertEqual(r['pontos_sem_classe'], 3)

    def test_extrinseca_do_sensor_direito_aplicada_uma_vez(self):
        r = Percecao().processar(scan([2.], amin=0.), 1000)
        np.testing.assert_allclose(r['pontos'][0], [1.8575 + np.sqrt(2), -.76 - np.sqrt(2)])
        np.testing.assert_allclose(r['sensor_xyz'], [1.8575, -.76, .37])

    def test_ransac_classifica_muro(self):
        a = np.linspace(-.75, .75, 181)
        r = Percecao().processar(scan(5 / np.cos(a), amin=a[0], da=a[1]-a[0]), 1000)
        self.assertEqual(r['contagens']['muros'], 1)
        self.assertEqual(r['pontos_sem_classe'], 0)
        self.assertGreater(r['objetos'][0]['comprimento_m'], 9.)

    def test_segmentacao_reproduz_uniao_por_alcance(self):
        alg = LShapeFitting()
        alg.R0, alg.Rd = .25, .025
        self.assertEqual(alg._adoptive_range_segmentation([.5, .7, .95, 4], [0]*4),
                         [{0, 1, 2}, {3}])

    def test_dimensao_e_orientacao(self):
        p = np.array([[0, 0], [0, 3], [1, 3], [1, 0], [0, 0]])
        resultado = objeto('carro', p, p, comprimento=3, largura=1)
        self.assertAlmostEqual(abs(resultado['orientacao_rad']), np.pi / 2)
        self.assertAlmostEqual(resultado['comprimento_m'], 3)

    def test_grelha_ocupada_observada_e_desconhecida(self):
        motor = Percecao(geometria=Geometria(x=0., y=0., yaw=0.))
        origem, grid = grelha_observada(scan([3.], amin=0.), motor, resolucao=.5, largura_m=10.)
        ix = int(-origem/.5)
        self.assertEqual((grid[ix, ix+2], grid[ix, ix+6], grid[ix, ix+8], grid[ix, ix-1]),
                         (0, 100, -1, -1))
        _, sem_retorno = grelha_observada(scan([np.inf], amin=0.), motor, .5, 10.)
        self.assertTrue(np.all(sem_retorno == -1))

    def test_tracking_tempos_repetidos_descontinuos_e_expiracao(self):
        t = Tracker()
        a = t.atualizar(carros(0), 1_000_000_000)[0]
        self.assertIsNone(a['velocidade_relativa_m_s'])
        self.assertEqual(a['estado'], 'novo')
        b = t.atualizar(carros(.2), 1_200_000_000)[0]
        self.assertAlmostEqual(b['velocidade_relativa_m_s'], 1.)
        self.assertEqual(a['id'], b['id'])
        self.assertIsNone(t.atualizar(carros(.3), 1_200_000_000)[0]['velocidade_relativa_m_s'])
        for i in range(5):
            self.assertEqual(t.atualizar([], 1_250_000_000 + i * 10_000_000), [])
        c = t.atualizar(carros(.4), 1_350_000_000)[0]
        self.assertEqual((c['id'], c['estado']), (a['id'], 'reassociado'))
        for i in range(6):
            t.atualizar([], 1_400_000_000 + i * 10_000_000)
        d = t.atualizar(carros(.5), 1_500_000_000)[0]
        e = t.atualizar(carros(.5), 3_000_000_000)[0]
        f = t.atualizar(carros(.5), 1_000_000_000)[0]
        self.assertEqual([d['id'], e['id'], f['id']], [2, 3, 4])

    def test_associacao_global_resolve_conflito_sintetico(self):
        for metodo, ids in [('guloso', [1, 3]), ('hungaro', [1, 2])]:
            tracker = Tracker(metodo=metodo)
            tracker.atualizar(carros(0., 1.8), 0)
            resultado = tracker.atualizar(carros(.2, -1.7), 20_000_000)
            self.assertEqual([o['id'] for o in resultado], ids)

    def test_motores_independentes(self):
        a, b = Percecao(), Percecao()
        a.processar(scan([]), 2000)
        a.processar(scan([]), 1000)
        self.assertEqual((a.numero, b.numero), (2, 0))


if __name__ == '__main__':
    unittest.main()
