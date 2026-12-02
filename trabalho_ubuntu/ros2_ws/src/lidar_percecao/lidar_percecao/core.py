"""Perceção pura: não importa ROS, Matplotlib, OpenCV nem abre janelas."""
from dataclasses import dataclass
import time

import numpy as np
from skimage.measure import LineModelND, ransac

from .geometria import Geometria
from .tracking import Tracker
from .vendor.rectangle_fitting import LShapeFitting


@dataclass(frozen=True)
class Parametros:
    distancia_min_m: float = .10
    distancia_max_m: float = 20.
    limiar_m: float = 0.
    ransac_erro_m: float = .20
    muro_comprimento_m: float = 6.
    ransac_pontos: int = 25
    ransac_intervalo_m: float = .80
    ransac_ensaios: int = 200
    ransac_seed: int = 42
    segmento_r0: float = .25
    segmento_rd: float = .025
    segmento_pontos: int = 5
    linear_erro_m: float = .20
    colinear_angulo_graus: float = 12.
    colinear_distancia_m: float = 1.20
    canto_distancia_m: float = .80
    canto_angulo_min_graus: float = 70.
    canto_angulo_max_graus: float = 110.
    face_comprimento_min_m: float = .40
    face_comprimento_max_m: float = 6.50
    face_tolerancia_m: float = .25
    face_pontos: int = 3
    face_extensao_m: float = .25
    carro_comprimento_min_m: float = 1.50
    carro_comprimento_max_m: float = 6.50
    carro_largura_min_m: float = .50
    carro_largura_max_m: float = 3.
    carro_proporcao_min: float = 1.20
    carro_proporcao_max: float = 8.
    edificio_largura_min_m: float = 1.
    tracking_distancia_m: float = 2.
    tracking_perdidos: int = 5
    tracking_historico: int = 25
    tracking_intervalo_s: float = 1.
    tracking_metodo: str = 'guloso'

    def __post_init__(self):
        valores = [valor for nome, valor in vars(self).items() if nome != 'tracking_metodo']
        if (not np.isfinite(valores).all() or min(valores) < 0
                or not self.distancia_min_m < self.distancia_max_m
                or self.segmento_pontos < 2 or self.ransac_pontos < 2 or self.ransac_ensaios < 1
                or self.ransac_erro_m <= 0 or self.face_pontos < 2):
            raise ValueError('Parâmetros de perceção inválidos')


def objeto(classe, pontos, contorno, centro=None, comprimento=None, largura=0.):
    centro = np.mean(pontos, axis=0) if centro is None else centro
    lados = np.diff(contorno, axis=0)
    vetor = lados[np.argmax(np.linalg.norm(lados, axis=1))]
    angulo = float((np.arctan2(vetor[1], vetor[0]) + np.pi / 2) % np.pi - np.pi / 2)
    comprimento = float(np.linalg.norm(vetor)) if comprimento is None else float(comprimento)
    return dict(classe=classe, id=-1, pontos=np.asarray(pontos).tolist(),
                contorno=np.asarray(contorno).tolist(), centro=np.asarray(centro).tolist(),
                comprimento_m=comprimento, largura_m=float(largura),
                distancia_m=float(np.linalg.norm(centro)), orientacao_rad=angulo)


def pontos_polares(scan, parametros):
    r = np.asarray(scan.ranges, dtype=float)
    theta = scan.angle_min + np.arange(len(r)) * scan.angle_increment
    validos = (np.isfinite(r) & np.isfinite(theta)
               & (r >= max(parametros.distancia_min_m, scan.range_min))
               & (r <= min(parametros.distancia_max_m, scan.range_max)))
    return r, theta, validos


class Percecao:
    def __init__(self, parametros=None, geometria=None):
        self.p = parametros or Parametros()
        self.geometria = geometria or Geometria()
        self.matriz = self.geometria.matriz_homogenea()
        self.rotacao = self.matriz[:2, :2]
        self.sensor_xy = np.array([self.geometria.x, self.geometria.y])
        self.tracker = Tracker(self.p.tracking_distancia_m, self.p.tracking_perdidos,
                               self.p.tracking_historico, self.p.tracking_intervalo_s, self.p.tracking_metodo)
        self.algoritmo = LShapeFitting()
        self.algoritmo.R0 = self.p.segmento_r0
        self.algoritmo.Rd = self.p.segmento_rd
        self.algoritmo.criteria = self.algoritmo.Criteria.CLOSENESS
        self.numero = 0

    def processar(self, scan, timestamp_ns, tempo_s=0.):
        frame = scan.header.frame_id
        if frame not in (self.geometria.frame_origem, self.geometria.frame_sensor):
            raise ValueError(f'Frame LaserScan inesperado: {frame!r}')
        self.numero += 1
        inicio = time.perf_counter()
        resultado = self._processar(scan, int(timestamp_ns))
        resultado.update(timestamp_ns=int(timestamp_ns), frame_id=self.geometria.frame_base,
                         scan_frame_id=frame, sensor_frame_id=self.geometria.frame_sensor,
                         sensor_xyz=[self.geometria.x, self.geometria.y, self.geometria.z],
                         varrimento=self.numero, tempo_s=float(tempo_s),
                         processamento_ms=(time.perf_counter()-inicio)*1000, limiar_m=self.p.limiar_m)
        return resultado

    def _processar(self, scan, timestamp_ns):
        p = self.p
        objetos = []
        r, theta, validos = pontos_polares(scan, p)
        bruto = np.column_stack((r[validos] * np.cos(theta[validos]), r[validos] * np.sin(theta[validos])))
        antes = len(bruto)
        if p.limiar_m > 0 and antes:
            indices = np.flatnonzero(validos)
            vizinhos = (np.diff(indices) == 1) & (np.linalg.norm(np.diff(bruto, axis=0), axis=1) <= p.limiar_m)
            pontos_originais = bruto[np.r_[False, vizinhos] | np.r_[vizinhos, False]]
        else:
            pontos_originais = bruto
        pontos_restantes = pontos_originais.copy()
        muros_ransac = []
        while len(pontos_restantes) >= p.ransac_pontos:
            modelo, inliers = ransac(pontos_restantes, LineModelND, min_samples=2, residual_threshold=p.ransac_erro_m, max_trials=p.ransac_ensaios, rng=p.ransac_seed)
            if modelo is None or inliers is None:
                break
            if np.sum(inliers) < p.ransac_pontos:
                break
            origem, direcao = (modelo.origin, modelo.direction) if hasattr(modelo, "origin") else modelo.params
            indices_inliers = np.flatnonzero(inliers)
            candidatos = pontos_restantes[indices_inliers]
            proj = (candidatos - origem) @ direcao
            ordem = np.argsort(proj)
            proj = proj[ordem]
            candidatos = candidatos[ordem]
            indices_inliers = indices_inliers[ordem]
            cortes = np.where(np.diff(proj) > p.ransac_intervalo_m)[0] + 1
            grupos_lineares = np.split(candidatos, cortes)
            grupos_indices = np.split(indices_inliers, cortes)
            indices_remover = []
            for grupo, indices_grupo in zip(grupos_lineares, grupos_indices):
                if len(grupo) < p.ransac_pontos:
                    continue
                proj_grupo = (grupo - origem) @ direcao
                comprimento = np.ptp(proj_grupo)
                if comprimento >= p.muro_comprimento_m:
                    muros_ransac.append(grupo)
                    indices_remover.extend(indices_grupo.tolist())
            if not indices_remover:
                break
            pontos_restantes = np.delete(pontos_restantes, np.unique(indices_remover), axis=0)
        X = pontos_restantes[:, 0]
        Y = pontos_restantes[:, 1]
        algoritmo = self.algoritmo
        grupos = algoritmo._adoptive_range_segmentation(X, Y)

        def transformar(x, y):
            homogeneas = np.vstack((x, y, np.zeros(len(x)), np.ones(len(x))))
            return (self.matriz @ homogeneas)[:2].T

        def ajustar_reta(pontos):
            centro = np.mean(pontos, axis=0)
            centrados = pontos - centro
            _, _, vh = np.linalg.svd(centrados, full_matrices=False)
            direcao = vh[0]
            projecoes = centrados @ direcao
            p1 = centro + projecoes.min() * direcao
            p2 = centro + projecoes.max() * direcao
            reconstruidos = centro + np.outer(projecoes, direcao)
            erro = np.sqrt(np.mean(np.sum((pontos - reconstruidos) ** 2, axis=1)))
            comprimento = np.linalg.norm(p2 - p1)
            return (p1, p2, erro, comprimento)
        def tem_canto(pontos, contorno, margem):
            suporte = []
            for a, b in zip(contorno, contorno[1:]):
                vetor = b - a
                norma = np.linalg.norm(vetor)
                if norma < 0.01:
                    suporte.append(False)
                    continue
                u = vetor / norma
                relativo = pontos - a
                projecao = relativo @ u
                dist = np.abs(relativo[:, 0] * u[1] - relativo[:, 1] * u[0])
                perto = ((dist <= p.face_tolerancia_m) & (projecao >= -margem)
                         & (projecao <= norma + margem))
                projecoes = projecao[perto]
                suporte.append(len(projecoes) >= p.face_pontos and np.ptp(projecoes) >= p.face_extensao_m)
            return any(a and b for a, b in zip(suporte, suporte[1:] + suporte[:1]))

        def unir_segmentos(segmentos):
            alterado = True
            while alterado:
                alterado = False
                for i, (a_pontos, (a1, a2, _, la)) in enumerate(segmentos):
                    for j in range(i + 1, len(segmentos)):
                        b_pontos, (b1, b2, _, lb) = segmentos[j]
                        if min(la, lb) < 0.1:
                            continue
                        u, v = (a2 - a1) / la, (b2 - b1) / lb
                        angulo = np.degrees(np.arccos(np.clip(abs(u @ v), 0, 1)))
                        if angulo > p.colinear_angulo_graus:
                            continue
                        distancia = min(np.linalg.norm(a-b) for a in (a1, a2) for b in (b1, b2))
                        if distancia > p.colinear_distancia_m:
                            continue
                        conjunto = np.vstack((a_pontos, b_pontos))
                        reta = ajustar_reta(conjunto)
                        if reta[2] <= p.linear_erro_m:
                            segmentos[i] = (conjunto, reta)
                            segmentos.pop(j)
                            alterado = True
                            break
                    if alterado:
                        break
            return segmentos

        def preparar_grupo(ids):
            pontos = transformar(X[ids], Y[ids])
            return ids, pontos, ajustar_reta(pontos)

        segmentos = []
        obstaculos = []
        grupos_pontos = [preparar_grupo(np.array(list(grupo), dtype=int))
                         for grupo in grupos if len(grupo) >= p.segmento_pontos]
        alterado = True
        while alterado:
            alterado = False
            for i, (ids_a, _, (a1, a2, ea, la)) in enumerate(grupos_pontos):
                for j in range(i + 1, len(grupos_pontos)):
                    ids_b, _, (b1, b2, eb, lb) = grupos_pontos[j]
                    if (min(la, lb) < p.face_comprimento_min_m or max(la, lb) > p.face_comprimento_max_m
                            or max(ea, eb) > p.linear_erro_m):
                        continue
                    u, v = (a2 - a1) / la, (b2 - b1) / lb
                    angulo = np.degrees(np.arccos(np.clip(u @ v, -1, 1)))
                    if not p.canto_angulo_min_graus <= angulo <= p.canto_angulo_max_graus:
                        continue
                    distancia = min(np.linalg.norm(a-b) for a in (a1, a2) for b in (b1, b2))
                    if distancia <= p.canto_distancia_m:
                        grupos_pontos[i] = preparar_grupo(np.unique(np.concatenate((ids_a, ids_b))))
                        grupos_pontos.pop(j)
                        alterado = True
                        break
                if alterado:
                    break
        for ids, pontos, reta in grupos_pontos:
            retangulo = algoritmo._rectangle_search(X[ids], Y[ids])
            retangulo.calc_rect_contour()
            contorno = transformar(retangulo.rect_c_x, retangulo.rect_c_y)
            _, _, erro, comprimento = reta
            if (not tem_canto(pontos, contorno, margem=.1)
                    and erro <= p.linear_erro_m and comprimento >= p.face_comprimento_min_m):
                segmentos.append((pontos, reta))
            else:
                obstaculos.append((pontos, contorno))
        segmentos = unir_segmentos(segmentos)
        muros = edificios = carros = outros = 0
        for grupo in muros_ransac:
            pontos = transformar(grupo[:, 0], grupo[:, 1])
            p1, p2, _, _ = ajustar_reta(pontos)
            muros += 1
            objetos.append(objeto('muro', pontos, np.array([p1, p2])))
        for pontos, (p1, p2, _, comprimento) in segmentos:
            if comprimento >= p.muro_comprimento_m:
                cor = 'green'
                muros += 1
            else:
                cor = 'orange'
                outros += 1
            objetos.append(objeto('muro' if cor == 'green' else 'outro', pontos, np.array([p1, p2])))
        for pontos, contorno in obstaculos:
            lado1 = np.linalg.norm(contorno[1] - contorno[0])
            lado2 = np.linalg.norm(contorno[2] - contorno[1])
            comprimento = max(lado1, lado2)
            largura = min(lado1, lado2)
            proporcao = comprimento / max(largura, 0.01)
            centro = np.mean(contorno[:4], axis=0)
            canto = tem_canto(pontos, contorno, margem=0.)
            if (p.carro_comprimento_min_m <= comprimento <= p.carro_comprimento_max_m
                    and p.carro_largura_min_m <= largura <= p.carro_largura_max_m
                    and p.carro_proporcao_min <= proporcao <= p.carro_proporcao_max) and canto:
                cor = 'red'
                carros += 1
            elif comprimento > p.carro_comprimento_max_m and largura >= p.edificio_largura_min_m and canto:
                cor = 'blue'
                edificios += 1
            else:
                cor = 'orange'
                outros += 1
            objetos.append(objeto({'red': 'carro', 'blue': 'edificio', 'orange': 'outro'}[cor], pontos, contorno, centro, comprimento, largura))
        observacoes = self.tracker.atualizar([ob for ob in objetos if ob['classe'] == 'carro'], timestamp_ns)
        return dict(
            contagens=dict(muros=muros, edificios=edificios, carros=carros, outros=outros),
            objetos=objetos, tracks=observacoes, pontos=transformar(bruto[:, 0], bruto[:, 1]).tolist(),
            pontos_antes=antes, pontos_depois=len(pontos_originais),
            pontos_sem_classe=antes - sum(len(ob['pontos']) for ob in objetos),
        )
