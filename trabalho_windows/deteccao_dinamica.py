from pathlib import Path
import sys
import numpy as np
import matplotlib.pyplot as plt
from rosbags.highlevel import AnyReader

from referenciais import T, X_SENSOR, Y_SENSOR

# 1. Importar o PythonRobotics

pasta_projeto = Path(__file__).resolve().parent

sys.path.insert(0, str(
    pasta_projeto
    / "algoritmos_externos"
    / "PythonRobotics-master"
))

from Mapping.rectangle_fitting.rectangle_fitting import LShapeFitting

# 2. Parâmetros de análise

VARRIMENTO = 41310

DIST_MIN = 0.10
DIST_MAX = 20.0

ERRO_RETA = 0.15
COMPRIMENTO_MIN_MURO = 2.0

# 3. Configuração da reprodução dinâmica

from datetime import datetime, timezone
import time

pasta_dados = (
    pasta_projeto
    / "lidar_esquerdo"
    / "data"
    / "lidar_esquerdo_20261130_142649"
)

inicio = datetime(
    2026, 11, 30, 14, 39, 44, 710000,
    tzinfo=timezone.utc
)

TEMPO_INICIO = int(inicio.timestamp() * 1e9)

DURACAO = 30

TEMPO_FIM = TEMPO_INICIO + DURACAO * 10**9

PASSO = 2
FPS = 25

# Figura para reprodução contínua

plt.ion()

fig, ax = plt.subplots(figsize=(12, 9))


def processar_varrimento(scan, VARRIMENTO):

    # 4. Conversão dos pontos

    r = np.asarray(scan.ranges, dtype=float)

    theta = (
        scan.angle_min
        + np.arange(len(r)) * scan.angle_increment
    )

    validos = (
        np.isfinite(r)
        & (r >= max(DIST_MIN, scan.range_min))
        & (r <= min(DIST_MAX, scan.range_max))
    )

    X = r[validos] * np.cos(theta[validos])
    Y = r[validos] * np.sin(theta[validos])

    # 5. Deteção de muros e segmentação adaptativa

    from skimage.measure import LineModelND, ransac

    # Parâmetros de deteção de muros

    ERRO_RANSAC = 0.20
    COMPRIMENTO_MIN = 6.0
    PONTOS_MIN = 25
    DIST_INTERVALO = 0.80

    # Coordenadas originais do sensor

    pontos_originais = np.column_stack((X, Y))

    pontos_restantes = pontos_originais.copy()

    muros_ransac = []

    # Extração iterativa de superfícies lineares

    while len(pontos_restantes) >= PONTOS_MIN:

        modelo, inliers = ransac(
            pontos_restantes,
            LineModelND,
            min_samples=2,
            residual_threshold=ERRO_RANSAC,
            max_trials=200,
            rng=42
        )

        if modelo is None or inliers is None:
            break

        if np.sum(inliers) < PONTOS_MIN:
            break

        origem, direcao = modelo.params

        candidatos = pontos_restantes[inliers]

        # Projeção dos pontos sobre a reta

        proj = (candidatos - origem) @ direcao

        ordem = np.argsort(proj)

        proj = proj[ordem]
        candidatos = candidatos[ordem]

        # Separar superfícies com grandes intervalos

        cortes = np.where(
            np.diff(proj) > DIST_INTERVALO
        )[0] + 1

        grupos_lineares = np.split(candidatos, cortes)

        muro_encontrado = False

        for grupo in grupos_lineares:

            if len(grupo) < PONTOS_MIN:
                continue

            proj_grupo = (grupo - origem) @ direcao

            comprimento = np.ptp(proj_grupo)

            if comprimento >= COMPRIMENTO_MIN:

                muros_ransac.append(grupo)

                remover = np.any(
                    np.all(
                        pontos_restantes[:, None, :]
                        == grupo[None, :, :],
                        axis=2
                    ),
                    axis=1
                )

                pontos_restantes = pontos_restantes[~remover]

                muro_encontrado = True

        if not muro_encontrado:
            break

    # Pontos restantes para deteção de veículos

    X = pontos_restantes[:, 0]
    Y = pontos_restantes[:, 1]

    # Algoritmo PythonRobotics

    algoritmo = LShapeFitting()

    algoritmo.R0 = 0.25
    algoritmo.Rd = 0.025

    algoritmo.criteria = algoritmo.Criteria.CLOSENESS

    if len(X) > 0:
        retangulos, grupos = algoritmo.fitting(X, Y)
    else:
        retangulos, grupos = [], []
    # 6. Transformação de coordenadas

    def transformar(x, y):

        P = np.vstack([
            x,
            y,
            np.zeros(len(x)),
            np.ones(len(x))
        ])

        return (T @ P)[:2].T


    # 7. Ajuste ortogonal de retas

    def ajustar_reta(pontos):

        centro = np.mean(pontos, axis=0)

        centrados = pontos - centro

        _, _, vh = np.linalg.svd(
            centrados, full_matrices=False
        )

        direcao = vh[0]

        projecoes = centrados @ direcao

        p1 = centro + projecoes.min() * direcao
        p2 = centro + projecoes.max() * direcao

        reconstruidos = (
            centro
            + np.outer(projecoes, direcao)
        )

        erro = np.sqrt(np.mean(
            np.sum((pontos - reconstruidos)**2, axis=1)
        ))

        comprimento = np.linalg.norm(p2 - p1)

        return p1, p2, erro, comprimento

    # 8. Parâmetros de classificação


    ERRO_LINEAR = 0.20
    ANGULO_UNIAO = 12
    DIST_UNIAO = 1.20
    COMPRIMENTO_MURO = 6.0
    TOLERANCIA_FACE = 0.25

    # União de faces de possíveis veículos

    DIST_CANTO = 0.80
    ANGULO_CANTO_MIN = 70
    ANGULO_CANTO_MAX = 110
    # 9. União de segmentos colineares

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

                    angulo = np.degrees(
                        np.arccos(
                            np.clip(abs(u @ v), 0, 1)
                        )
                    )

                    distancia = min(
                        np.linalg.norm(a - b)
                        for a in [a1, a2]
                        for b in [b1, b2]
                    )

                    conjunto = np.vstack([A, B])

                    _, _, erro, _ = ajustar_reta(conjunto)

                    if (
                        angulo <= ANGULO_UNIAO
                        and distancia <= DIST_UNIAO
                        and erro <= ERRO_LINEAR
                    ):

                        segmentos[i] = conjunto
                        segmentos.pop(j)

                        alterado = True
                        break

                if alterado:
                    break

        return segmentos


    # 10. Separação dos grupos lineares e não lineares

    segmentos = []
    obstaculos = []

    grupos_pontos = [
        np.array(list(grupo), dtype=int)
        for grupo in grupos
        if len(grupo) >= 5
    ]

    # União de faces aproximadamente perpendiculares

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

                angulo = np.degrees(
                    np.arccos(
                        np.clip(u @ v, -1, 1)
                    )
                )

                distancia = min(
                    np.linalg.norm(a - b)
                    for a in [a1, a2]
                    for b in [b1, b2]
                )

                if (
                    ANGULO_CANTO_MIN <= angulo <= ANGULO_CANTO_MAX
                    and distancia <= DIST_CANTO
                ):

                    grupos_pontos[i] = np.unique(
                        np.concatenate([ids_a, ids_b])
                    )

                    grupos_pontos.pop(j)

                    alterado = True
                    break

            if alterado:
                break


    # Ajuste geométrico após união dos grupos

    for ids in grupos_pontos:

        pontos = transformar(X[ids], Y[ids])

        retangulo = algoritmo._rectangle_search(
            X[ids], Y[ids]
        )

        retangulo.calc_rect_contour()

        contorno = transformar(
            retangulo.rect_c_x,
            retangulo.rect_c_y
        )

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

            dist = np.abs(
                relativo[:, 0] * u[1]
                - relativo[:, 1] * u[0]
            )

            perto = (
                (dist <= TOLERANCIA_FACE)
                & (projecao >= -0.10)
                & (projecao <= norma + 0.10)
            )

            p = projecao[perto]

            suporte.append(
                len(p) >= 3
                and np.ptp(p) >= 0.25
            )

        tem_canto = any(
            suporte[k] and suporte[(k + 1) % 4]
            for k in range(4)
        )

        _, _, erro, comprimento = ajustar_reta(pontos)

        if tem_canto:

            obstaculos.append((pontos, retangulo))

        elif erro <= ERRO_LINEAR and comprimento >= 0.4:

            segmentos.append(pontos)

        else:

            obstaculos.append((pontos, retangulo))

    segmentos = unir_segmentos(segmentos)
    # 11. Configuração da figura

    ax.clear()

    P = transformar(X, Y)

    ax.scatter(
        P[:, 0], P[:, 1],
        s=5, color="lightgray"
    )

    muros = 0
    edificios = 0
    carros = 0
    outros = 0

    # Representação dos muros detetados por RANSAC

    for grupo in muros_ransac:

        pontos = transformar(
            grupo[:, 0], grupo[:, 1]
        )

        p1, p2, erro, comprimento = ajustar_reta(pontos)

        ax.scatter(
            pontos[:, 0], pontos[:, 1],
            s=8, color="green"
        )

        ax.plot(
            [p1[0], p2[0]],
            [p1[1], p2[1]],
            color="green",
            linewidth=2.5
        )

        muros += 1

    # 12. Representação das superfícies lineares

    for pontos in segmentos:

        p1, p2, erro, comprimento = ajustar_reta(pontos)

        if comprimento >= COMPRIMENTO_MURO:

            cor = "green"
            muros += 1

        else:

            cor = "orange"
            outros += 1

        ax.scatter(
            pontos[:, 0], pontos[:, 1],
            s=8, color=cor
        )

        ax.plot(
            [p1[0], p2[0]],
            [p1[1], p2[1]],
            color=cor, linewidth=2
        )


    # 13. Classificação dos obstáculos não lineares

    for pontos, retangulo in obstaculos:

        retangulo.calc_rect_contour()

        contorno = transformar(
            retangulo.rect_c_x,
            retangulo.rect_c_y
        )

        # Dimensões aparentes do retângulo

        lado1 = np.linalg.norm(
            contorno[1] - contorno[0]
        )

        lado2 = np.linalg.norm(
            contorno[2] - contorno[1]
        )

        comprimento = max(lado1, lado2)
        largura = min(lado1, lado2)

        proporcao = comprimento / max(largura, 0.01)

        # Centro e distância ao base_link

        centro = np.mean(contorno[:4], axis=0)

        distancia = np.linalg.norm(centro)

        # Verificação das faces adjacentes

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

            dist = np.abs(
                relativo[:, 0] * u[1]
                - relativo[:, 1] * u[0]
            )

            perto = (
                (dist <= TOLERANCIA_FACE)
                & (projecao >= 0)
                & (projecao <= norma)
            )

            p = projecao[perto]

            suporte.append(
                len(p) >= 3
                and np.ptp(p) >= 0.25
            )

        tem_canto = any(
            suporte[k] and suporte[(k + 1) % 4]
            for k in range(4)
        )

        # Classificação de possíveis carros

        if (
            1.5 <= comprimento <= 6.5
            and 0.5 <= largura <= 3.0
            and 1.2 <= proporcao <= 8.0
            and tem_canto
        ):

            cor = "red"
            carros += 1

            # Identificação e dimensões

            texto = (
                f"Carro {carros}\n"
                f"{comprimento:.2f} x {largura:.2f} m\n"
                f"d = {distancia:.2f} m"
            )

            ax.annotate(
                texto,
                xy=centro,
                xytext=(0, 25),
                textcoords="offset points",
                ha="center",
                fontsize=9,
                color="red",
                bbox=dict(
                    facecolor="white",
                    edgecolor="red",
                    alpha=0.85
                )
            )

            # Centro do veículo detetado

            ax.scatter(
                centro[0], centro[1],
                color="red", marker="x", s=30
            )

            # Informação no terminal

            print(
                f"Carro {carros} | "
                f"C = {comprimento:.2f} m | "
                f"L = {largura:.2f} m | "
                f"X = {centro[0]:.2f} m | "
                f"Y = {centro[1]:.2f} m | "
                f"Distancia = {distancia:.2f} m"
            )

        # Classificação de possíveis edifícios

        elif (
            comprimento > 6.5
            and largura >= 1.0
            and tem_canto
        ):

            cor = "blue"
            edificios += 1

        # Outros obstáculos

        else:

            cor = "orange"
            outros += 1

        # Representação dos pontos

        ax.scatter(
            pontos[:, 0], pontos[:, 1],
            s=8, color=cor
        )

        # Representação do retângulo

        ax.plot(
            contorno[:, 0],
            contorno[:, 1],
            color=cor, linewidth=1.5
        )
    # 14. Configuração final

    ax.scatter(
        0, 0,
        color="black",
        marker="x",
        label="Base link"
    )

    ax.scatter(
        X_SENSOR, Y_SENSOR,
        color="black",
        label="LiDAR direito"
    )

    ax.plot([], [], color="green",
            label="Possíveis muros")

    ax.plot([], [], color="blue",
            label="Possíveis edifícios")

    ax.plot([], [], color="red",
            label="Possíveis carros")

    ax.plot([], [], color="orange",
            label="Outros obstáculos")

    ax.set_aspect("equal", adjustable="box")
    ax.set_xlim(-20, 20)
    ax.set_ylim(-20, 20)

    ax.set_xlabel("X (m) - Frente do carro")
    ax.set_ylabel("Y (m) - Esquerda do carro")

    ax.set_title(
        f"Varrimento {VARRIMENTO} | "
        f"Muros: {muros} | "
        f"Edifícios: {edificios} | "
        f"Carros: {carros} | "
        f"Outros: {outros}"
    )

    ax.grid(True)
    ax.legend()


    # Representação simplificada do ATLASCAR2

    from matplotlib.patches import Rectangle

    COMPRIMENTO_ATLAS = 4.5
    LARGURA_ATLAS = 1.8

    carro_atlas = Rectangle(
        (-COMPRIMENTO_ATLAS / 2, -LARGURA_ATLAS / 2),
        COMPRIMENTO_ATLAS,
        LARGURA_ATLAS,
        linewidth=1.5,
        edgecolor="black",
        facecolor="lightgray",
        alpha=0.35
    )

    ax.add_patch(carro_atlas)

    # Seta com o sentido da frente do carro

    ax.annotate(
        "",
        xy=(3.0, 0),
        xytext=(0, 0),
        arrowprops=dict(
            arrowstyle="->",
            color="black",
            lw=2
        )
    )

    ax.text(
        0, 1.1,
        "ATLASCAR2",
        ha="center",
        fontsize=10
    )
    # 15. Reprodução dinâmica dos dados

with AnyReader([pasta_dados]) as reader:

    connections = [
        c for c in reader.connections
        if c.topic == "/left_laser/laserscan"
    ]

    contador = 0

    for connection, timestamp, rawdata in reader.messages(
        connections=connections,
        start=TEMPO_INICIO,
        stop=TEMPO_FIM
    ):

        if not plt.fignum_exists(fig.number):
            break

        contador += 1

        if (contador - 1) % PASSO != 0:
            continue

        t0 = time.perf_counter()

        scan = reader.deserialize(
            rawdata, connection.msgtype
        )

        processar_varrimento(scan, contador)

        tempo = (timestamp - TEMPO_INICIO) / 1e9

        titulo = ax.get_title()

        ax.set_title(
            f"{titulo}\n"
            f"Tempo: {tempo:.2f} / {DURACAO} s"
        )

        fig.canvas.draw_idle()

        processamento = time.perf_counter() - t0

        plt.pause(max(0.001, 1/FPS - processamento))

plt.ioff()

if plt.fignum_exists(fig.number):
    plt.show()