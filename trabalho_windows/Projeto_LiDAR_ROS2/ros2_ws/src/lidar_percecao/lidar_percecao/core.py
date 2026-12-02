"""Perceção pura: não importa ROS, Matplotlib, OpenCV nem abre janelas."""
import time
import numpy as np
from .vendor.rectangle_fitting import LShapeFitting

DIST_MIN = .10
DIST_MAX = 20.
DIST_ASSOCIACAO = 2.
MAX_VARrIMENTOS_PERDIDOS = 5
COMPRIMENTO_TRAJETORIA = 25

def objeto(classe, pontos, contorno, centro=None, comprimento=None, largura=0.):
    centro = np.mean(pontos, axis=0) if centro is None else centro
    comprimento = float(np.linalg.norm(contorno[-1]-contorno[0])) if comprimento is None else float(comprimento)
    return dict(classe=classe, id=-1, pontos=np.asarray(pontos).tolist(), contorno=np.asarray(contorno).tolist(), centro=np.asarray(centro).tolist(), comprimento_m=comprimento, largura_m=float(largura), distancia_m=float(np.linalg.norm(centro)))

class Percecao:
    def __init__(self, limiar=.18, matriz=None):
        self.limiar = float(limiar)
        if not np.isfinite(self.limiar) or self.limiar < 0:
            raise ValueError('Limiar inválido')
        yaw = .7854
        self.T = np.array([[np.cos(yaw), -np.sin(yaw), 0, 1.8575], [np.sin(yaw), np.cos(yaw), 0, .76], [0,0,1,.37], [0,0,0,1]]) if matriz is None else np.asarray(matriz, dtype=float)
        self.reset()

    def reset(self):
        self.tracks = {}
        self.proximo_id = 1
        self.ultimo_timestamp = None
        self.numero = 0

    def processar(self, scan, timestamp_ns, tempo_s=0.):
        if scan.header.frame_id != 'left_laser':
            raise ValueError(f'Esperado left_laser, recebido {scan.header.frame_id!r}')
        if self.ultimo_timestamp is not None and timestamp_ns <= self.ultimo_timestamp:
            self.reset()
        self.ultimo_timestamp = int(timestamp_ns)
        self.numero += 1
        inicio = time.perf_counter()
        resultado = self._processar(scan, self.numero, timestamp_ns / 1e9)
        resultado.update(timestamp_ns=int(timestamp_ns), frame_id='base_link', scan_frame_id=scan.header.frame_id, varrimento=self.numero, tempo_s=float(tempo_s), processamento_ms=(time.perf_counter()-inicio)*1000, pontos_antes=self.pontos_antes, pontos_depois=self.pontos_depois, limiar_m=self.limiar)
        return resultado

    def _processar(self, scan, VARRIMENTO, tempo_scan):
        objetos = []
        deteccoes_carros = []
        r = np.asarray(scan.ranges, dtype=float)
        theta = scan.angle_min + np.arange(len(r)) * scan.angle_increment
        validos = np.isfinite(r) & (r >= max(DIST_MIN, scan.range_min)) & (r <= min(DIST_MAX, scan.range_max))
        antes = int(validos.sum())
        if self.limiar > 0:
            with np.errstate(invalid='ignore'):
                xy = np.column_stack((r * np.cos(theta), r * np.sin(theta)))
                d = np.linalg.norm(np.diff(xy, axis=0), axis=1)
            pares = validos[:-1] & validos[1:] & (d <= self.limiar)
            validos &= np.r_[False, pares] | np.r_[pares, False]
        pontos_sensor = np.column_stack((r[validos] * np.cos(theta[validos]), r[validos] * np.sin(theta[validos])))
        self.pontos_antes = antes
        self.pontos_depois = int(validos.sum())
        X = r[validos] * np.cos(theta[validos])
        Y = r[validos] * np.sin(theta[validos])
        from skimage.measure import LineModelND, ransac
        ERRO_RANSAC = 0.2
        COMPRIMENTO_MIN = 6.0
        PONTOS_MIN = 25
        DIST_INTERVALO = 0.8
        pontos_originais = np.column_stack((X, Y))
        pontos_restantes = pontos_originais.copy()
        muros_ransac = []
        while len(pontos_restantes) >= PONTOS_MIN:
            modelo, inliers = ransac(pontos_restantes, LineModelND, min_samples=2, residual_threshold=ERRO_RANSAC, max_trials=200, rng=42)
            if modelo is None or inliers is None:
                break
            if np.sum(inliers) < PONTOS_MIN:
                break
            origem, direcao = (modelo.origin, modelo.direction)
            indices_inliers = np.flatnonzero(inliers)
            candidatos = pontos_restantes[indices_inliers]
            proj = (candidatos - origem) @ direcao
            ordem = np.argsort(proj)
            proj = proj[ordem]
            candidatos = candidatos[ordem]
            indices_inliers = indices_inliers[ordem]
            cortes = np.where(np.diff(proj) > DIST_INTERVALO)[0] + 1
            grupos_lineares = np.split(candidatos, cortes)
            grupos_indices = np.split(indices_inliers, cortes)
            indices_remover = []
            for grupo, indices_grupo in zip(grupos_lineares, grupos_indices):
                if len(grupo) < PONTOS_MIN:
                    continue
                proj_grupo = (grupo - origem) @ direcao
                comprimento = np.ptp(proj_grupo)
                if comprimento >= COMPRIMENTO_MIN:
                    muros_ransac.append(grupo)
                    indices_remover.extend(indices_grupo.tolist())
            if not indices_remover:
                break
            pontos_restantes = np.delete(pontos_restantes, np.unique(indices_remover), axis=0)
        X = pontos_restantes[:, 0]
        Y = pontos_restantes[:, 1]
        algoritmo = LShapeFitting()
        algoritmo.R0 = 0.25
        algoritmo.Rd = 0.025
        algoritmo.criteria = algoritmo.Criteria.CLOSENESS
        if len(X) > 0:
            retangulos, grupos = algoritmo.fitting(X, Y)
        else:
            retangulos, grupos = ([], [])

        def transformar(x, y):
            P = np.vstack([x, y, np.zeros(len(x)), np.ones(len(x))])
            return (self.T @ P)[:2].T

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
        ERRO_LINEAR = 0.2
        ANGULO_UNIAO = 12
        DIST_UNIAO = 1.2
        COMPRIMENTO_MURO = 6.0
        TOLERANCIA_FACE = 0.25
        DIST_CANTO = 0.8
        ANGULO_CANTO_MIN = 70
        ANGULO_CANTO_MAX = 110

        def unir_segmentos(segmentos):
            alterado = True
            while alterado:
                alterado = False
                for i in range(len(segmentos)):
                    for j in range(i + 1, len(segmentos)):
                        A = segmentos[i]
                        B = segmentos[j]
                        a1, a2, _, la = ajustar_reta(A)
                        b1, b2, _, lb = ajustar_reta(B)
                        if min(la, lb) < 0.1:
                            continue
                        u = (a2 - a1) / la
                        v = (b2 - b1) / lb
                        angulo = np.degrees(np.arccos(np.clip(abs(u @ v), 0, 1)))
                        distancia = min((np.linalg.norm(a - b) for a in [a1, a2] for b in [b1, b2]))
                        conjunto = np.vstack([A, B])
                        _, _, erro, _ = ajustar_reta(conjunto)
                        if angulo <= ANGULO_UNIAO and distancia <= DIST_UNIAO and (erro <= ERRO_LINEAR):
                            segmentos[i] = conjunto
                            segmentos.pop(j)
                            alterado = True
                            break
                    if alterado:
                        break
            return segmentos
        segmentos = []
        obstaculos = []
        grupos_pontos = [np.array(list(grupo), dtype=int) for grupo in grupos if len(grupo) >= 5]
        alterado = True
        while alterado:
            alterado = False
            for i in range(len(grupos_pontos)):
                for j in range(i + 1, len(grupos_pontos)):
                    ids_a = grupos_pontos[i]
                    ids_b = grupos_pontos[j]
                    A = transformar(X[ids_a], Y[ids_a])
                    B = transformar(X[ids_b], Y[ids_b])
                    a1, a2, ea, la = ajustar_reta(A)
                    b1, b2, eb, lb = ajustar_reta(B)
                    if min(la, lb) < 0.4:
                        continue
                    if max(la, lb) > 6.5:
                        continue
                    if max(ea, eb) > ERRO_LINEAR:
                        continue
                    u = (a2 - a1) / la
                    v = (b2 - b1) / lb
                    angulo = np.degrees(np.arccos(np.clip(u @ v, -1, 1)))
                    distancia = min((np.linalg.norm(a - b) for a in [a1, a2] for b in [b1, b2]))
                    if ANGULO_CANTO_MIN <= angulo <= ANGULO_CANTO_MAX and distancia <= DIST_CANTO:
                        grupos_pontos[i] = np.unique(np.concatenate([ids_a, ids_b]))
                        grupos_pontos.pop(j)
                        alterado = True
                        break
                if alterado:
                    break
        for ids in grupos_pontos:
            pontos = transformar(X[ids], Y[ids])
            retangulo = algoritmo._rectangle_search(X[ids], Y[ids])
            retangulo.calc_rect_contour()
            contorno = transformar(retangulo.rect_c_x, retangulo.rect_c_y)
            suporte = []
            for k in range(4):
                a = contorno[k]
                b = contorno[(k + 1) % 4]
                vetor = b - a
                norma = np.linalg.norm(vetor)
                if norma < 0.01:
                    suporte.append(False)
                    continue
                u = vetor / norma
                relativo = pontos - a
                projecao = relativo @ u
                dist = np.abs(relativo[:, 0] * u[1] - relativo[:, 1] * u[0])
                perto = (dist <= TOLERANCIA_FACE) & (projecao >= -0.1) & (projecao <= norma + 0.1)
                p = projecao[perto]
                suporte.append(len(p) >= 3 and np.ptp(p) >= 0.25)
            tem_canto = any((suporte[k] and suporte[(k + 1) % 4] for k in range(4)))
            _, _, erro, comprimento = ajustar_reta(pontos)
            if tem_canto:
                obstaculos.append((pontos, retangulo))
            elif erro <= ERRO_LINEAR and comprimento >= 0.4:
                segmentos.append(pontos)
            else:
                obstaculos.append((pontos, retangulo))
        segmentos = unir_segmentos(segmentos)
        P = transformar(X, Y)
        muros = 0
        edificios = 0
        carros = 0
        outros = 0
        for grupo in muros_ransac:
            pontos = transformar(grupo[:, 0], grupo[:, 1])
            p1, p2, erro, comprimento = ajustar_reta(pontos)
            muros += 1
            objetos.append(objeto('muro', pontos, np.array([p1, p2])))
        for pontos in segmentos:
            p1, p2, erro, comprimento = ajustar_reta(pontos)
            if comprimento >= COMPRIMENTO_MURO:
                cor = 'green'
                muros += 1
            else:
                cor = 'orange'
                outros += 1
            objetos.append(objeto('muro' if cor == 'green' else 'outro', pontos, np.array([p1, p2])))
        for pontos, retangulo in obstaculos:
            retangulo.calc_rect_contour()
            contorno = transformar(retangulo.rect_c_x, retangulo.rect_c_y)
            lado1 = np.linalg.norm(contorno[1] - contorno[0])
            lado2 = np.linalg.norm(contorno[2] - contorno[1])
            comprimento = max(lado1, lado2)
            largura = min(lado1, lado2)
            proporcao = comprimento / max(largura, 0.01)
            centro = np.mean(contorno[:4], axis=0)
            distancia = np.linalg.norm(centro)
            suporte = []
            for k in range(4):
                a = contorno[k]
                b = contorno[(k + 1) % 4]
                vetor = b - a
                norma = np.linalg.norm(vetor)
                if norma < 0.01:
                    suporte.append(False)
                    continue
                u = vetor / norma
                relativo = pontos - a
                projecao = relativo @ u
                dist = np.abs(relativo[:, 0] * u[1] - relativo[:, 1] * u[0])
                perto = (dist <= TOLERANCIA_FACE) & (projecao >= 0) & (projecao <= norma)
                p = projecao[perto]
                suporte.append(len(p) >= 3 and np.ptp(p) >= 0.25)
            tem_canto = any((suporte[k] and suporte[(k + 1) % 4] for k in range(4)))
            if 1.5 <= comprimento <= 6.5 and 0.5 <= largura <= 3.0 and (1.2 <= proporcao <= 8.0) and tem_canto:
                cor = 'red'
                carros += 1
                deteccoes_carros.append({'centro': np.asarray(centro, dtype=float), 'comprimento': float(comprimento), 'largura': float(largura), 'distancia': float(distancia)})
            elif comprimento > 6.5 and largura >= 1.0 and tem_canto:
                cor = 'blue'
                edificios += 1
            else:
                cor = 'orange'
                outros += 1
            objetos.append(objeto({'red': 'carro', 'blue': 'edificio', 'orange': 'outro'}[cor], pontos, contorno, centro, comprimento, largura))
        pares = []
        ids_tracks = list(self.tracks.keys())
        for track_id in ids_tracks:
            centro_antigo = self.tracks[track_id]['centro']
            for indice, det in enumerate(deteccoes_carros):
                d = float(np.linalg.norm(det['centro'] - centro_antigo))
                if d <= DIST_ASSOCIACAO:
                    pares.append((d, track_id, indice))
        pares.sort(key=lambda x: x[0])
        tracks_atualizados = set()
        deteccoes_associadas = set()
        for _, track_id, indice in pares:
            if track_id in tracks_atualizados or indice in deteccoes_associadas:
                continue
            det = deteccoes_carros[indice]
            tr = self.tracks[track_id]
            dt = max(float(tempo_scan - tr['tempo']), 1e-06)
            deslocamento = float(np.linalg.norm(det['centro'] - tr['centro']))
            velocidade = deslocamento / dt
            tr['centro'] = det['centro']
            tr['tempo'] = float(tempo_scan)
            tr['perdidos'] = 0
            tr['velocidade_relativa'] = velocidade
            tr['comprimento'] = det['comprimento']
            tr['largura'] = det['largura']
            tr['distancia'] = det['distancia']
            tr['historico'].append(det['centro'].copy())
            tr['historico'] = tr['historico'][-COMPRIMENTO_TRAJETORIA:]
            tracks_atualizados.add(track_id)
            deteccoes_associadas.add(indice)
        for indice, det in enumerate(deteccoes_carros):
            if indice in deteccoes_associadas:
                continue
            self.tracks[self.proximo_id] = {'centro': det['centro'], 'tempo': float(tempo_scan), 'perdidos': 0, 'velocidade_relativa': 0.0, 'comprimento': det['comprimento'], 'largura': det['largura'], 'distancia': det['distancia'], 'historico': [det['centro'].copy()]}
            tracks_atualizados.add(self.proximo_id)
            self.proximo_id += 1
        for track_id in list(self.tracks.keys()):
            if track_id not in tracks_atualizados:
                self.tracks[track_id]['perdidos'] += 1
                if self.tracks[track_id]['perdidos'] > MAX_VARrIMENTOS_PERDIDOS:
                    del self.tracks[track_id]
        observacoes = []
        for tid in sorted(tracks_atualizados):
            tr = self.tracks[tid]
            obs = dict(id=tid, x_m=float(tr['centro'][0]), y_m=float(tr['centro'][1]), comprimento_m=tr['comprimento'], largura_m=tr['largura'], distancia_m=tr['distancia'], velocidade_relativa_m_s=tr['velocidade_relativa'] if len(tr['historico']) > 1 else None, trajetoria=np.asarray(tr['historico']).tolist())
            observacoes.append(obs)
            for ob in objetos:
                if ob['classe'] == 'carro' and np.linalg.norm(np.asarray(ob['centro']) - tr['centro']) < 1e-08:
                    ob['id'] = tid
                    break
        pontos_base = transformar(pontos_sensor[:, 0], pontos_sensor[:, 1])
        return dict(contagens=dict(muros=muros, edificios=edificios, carros=carros, outros=outros), objetos=objetos, tracks=observacoes, pontos=pontos_base.tolist())
