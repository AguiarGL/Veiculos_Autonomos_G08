"""Associação de centros e velocidade aparente no referencial móvel."""
from collections import deque
from dataclasses import dataclass

import numpy as np
from scipy.optimize import linear_sum_assignment


@dataclass
class Track:
    centro: np.ndarray
    stamp: int
    historico: deque
    perdidos: int = 0


class Tracker:
    def __init__(self, distancia=2., perdidos=5, historico=25, intervalo_s=1., metodo='guloso'):
        if (distancia <= 0 or perdidos < 0 or historico < 1 or intervalo_s <= 0
                or metodo not in ('guloso', 'hungaro')):
            raise ValueError('Configuração de tracking inválida')
        self.distancia = distancia
        self.perdidos = perdidos
        self.historico = historico
        self.intervalo_ns = round(intervalo_s * 1e9)
        self.metodo = metodo
        self.tracks = {}
        self.proximo_id = 1
        self.stamp = None

    def _associar(self, carros):
        if not self.tracks or not carros:
            return {}
        ids = list(self.tracks)
        antigos = np.array([self.tracks[i].centro for i in ids])
        atuais = np.array([carro['centro'] for carro in carros])
        dist = np.linalg.norm(antigos[:, None] - atuais, axis=2)
        elegiveis = dist <= self.distancia
        if self.metodo == 'hungaro':
            # Uma associação fora do limite custa mais que todas as válidas juntas.
            custo = np.where(elegiveis, dist, (min(dist.shape) + 1) * self.distancia)
            linhas, colunas = linear_sum_assignment(custo)
            return {int(j): ids[i] for i, j in zip(linhas, colunas) if elegiveis[i, j]}

        pares = np.argwhere(elegiveis)
        ordem = np.argsort(dist[elegiveis], kind='stable')
        usados = set()
        associados = {}
        for i, j in pares[ordem]:
            if i not in usados and j not in associados:
                usados.add(i)
                associados[j] = ids[i]
        return associados

    def atualizar(self, carros, stamp):
        if self.stamp is not None and (stamp < self.stamp or stamp - self.stamp > self.intervalo_ns):
            self.tracks.clear()
        self.stamp = stamp
        associados = self._associar(carros)
        vistos = set()
        observacoes = []
        for j, carro in enumerate(carros):
            centro = np.asarray(carro['centro'])
            tid = associados.get(j)
            velocidade = None
            if tid is None:
                tid = self.proximo_id
                self.proximo_id += 1
                track = Track(centro, stamp, deque(maxlen=self.historico))
                self.tracks[tid] = track
                estado = 'novo'
            else:
                track = self.tracks[tid]
                dt = (stamp - track.stamp) / 1e9
                if dt > 0:
                    velocidade = float(np.linalg.norm(centro - track.centro) / dt)
                estado = 'reassociado' if track.perdidos else 'seguido'
                track.centro = centro
                track.stamp = stamp
                track.perdidos = 0
            track.historico.append(carro['centro'])
            vistos.add(tid)
            carro['id'] = tid
            observacoes.append({
                'id': tid, 'x_m': carro['centro'][0], 'y_m': carro['centro'][1],
                **{k: carro[k] for k in ('comprimento_m', 'largura_m', 'distancia_m', 'orientacao_rad')},
                'velocidade_relativa_m_s': velocidade, 'estado': estado,
                'trajetoria': list(track.historico),
            })
        for tid in self.tracks.keys() - vistos:
            self.tracks[tid].perdidos += 1
            if self.tracks[tid].perdidos > self.perdidos:
                del self.tracks[tid]
        return sorted(observacoes, key=lambda obs: obs['id'])
