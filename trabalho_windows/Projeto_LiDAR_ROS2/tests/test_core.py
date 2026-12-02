import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'ros2_ws/src/lidar_percecao'))
from lidar_percecao.core import Percecao


def scan(ranges,frame='left_laser'):
    return SimpleNamespace(header=SimpleNamespace(frame_id=frame),ranges=np.array(ranges),angle_min=-1.,angle_increment=.0087,range_min=.01,range_max=20.)


class TestCore(unittest.TestCase):
    def test_sem_medicoes_validas_nao_cria_objetos(self):
        r=Percecao().processar(scan([np.nan,np.inf,0.,30.]),1000000000)
        self.assertEqual(r['pontos'],[])
        self.assertEqual(sum(r['contagens'].values()),0)
        self.assertEqual(r['tracks'],[])

    def test_rejeita_sensor_errado(self):
        with self.assertRaises(ValueError): Percecao().processar(scan([2.,2.], 'right_laser'),1000)

    def test_filtra_ilha_sem_apagar_par_proximo(self):
        r=Percecao(.18).processar(scan([2.,2.,np.inf,5.,np.inf]),1000)
        self.assertEqual(r['pontos_antes'],3)
        self.assertEqual(r['pontos_depois'],2)

    def test_posicao_corrigida_do_sensor(self):
        p=Percecao(0.)
        self.assertAlmostEqual(p.T[1,3],.76)
        self.assertGreater(p.T[1,0],0)

    def test_motores_independentes_e_reinicio_do_tempo(self):
        a,b=Percecao(),Percecao()
        s=scan([])
        a.processar(s,2000); a.processar(s,3000)
        self.assertEqual(b.numero,0)
        a.processar(s,1000)
        self.assertEqual(a.numero,1)

    def test_percecao_nao_depende_da_visualizacao(self):
        import ast
        import lidar_percecao.core as core
        from lidar_percecao.vendor import rectangle_fitting
        for modulo in [core,rectangle_fitting]:
            source=Path(modulo.__file__).read_text(encoding='utf-8')
            for node in ast.walk(ast.parse(source)):
                if isinstance(node,ast.Import):
                    self.assertFalse(any(x.name.startswith(('matplotlib','cv2','rclpy')) for x in node.names))
                if isinstance(node,ast.ImportFrom):
                    self.assertFalse((node.module or '').startswith(('matplotlib','cv2','rclpy')))


if __name__=='__main__': unittest.main()
