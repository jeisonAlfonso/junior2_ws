"""Definicion de TODAS las piezas del HoopBot v4 (robot recolector y canasta).

Medidas en mm, tomadas de:
  - HoopBot v4 - Especificacion de fabricacion (Rev A): secciones 6, 7, 8, 11 y 15
  - HoopBot - Diseno CAD v1: masas por pieza y cambios del anexo 7.1
Donde los documentos no dan una cota, se puso un valor razonable y se marca "aprox".

Coordenadas de ensamble:
  Robot:   origen en el piso bajo el centro del eje de las ruedas. X adelante, Y izquierda, Z arriba.
  Canasta: origen en el piso sobre el eje de giro. X hacia la boca de salida.
El brazo se dibuja en su pose cero (J1..J4 = 0): eslabones verticales, garra hacia arriba.
"""
import numpy as np
from geom import (box, box_lim, cyl, tube, cone, plate, rounded_rect, sweep_rect,
                  frustum_shell, union)
from shapely.geometry import Point, box as sbox

D = np.pi / 180


class Pieza:
    def __init__(self, codigo, nombre, grupo, partes, masa, color,
                 marco=None, rpy=(0, 0, 0), local=False, col="bbox", desc=""):
        """
        codigo : codigo del plano (R-01, A-05, K-08...)
        nombre : nombre del link en el URDF
        grupo  : cuerpo rigido al que pertenece (link movil padre)
        partes : lista de mallas (mm). En coordenadas de ensamble, o locales si local=True
        masa   : kg (CAD v1)
        marco  : origen del link en coordenadas de ensamble (mm). None = centro de la pieza
        col    : 'bbox' | 'none' | 'malla' | lista de primitivas (mm): en coordenadas de
                 ensamble si la pieza no es local; en coordenadas locales si local=True
        """
        self.codigo, self.nombre, self.grupo = codigo, nombre, grupo
        self.partes, self.masa, self.color = partes, masa, color
        self.marco, self.rpy, self.local, self.col, self.desc = marco, rpy, local, col, desc


# ---------------------------------------------------------------------------
#  Marcos de los grupos (cuerpos que se mueven) en coordenadas de ensamble (mm)
# ---------------------------------------------------------------------------
J1 = np.array([140, 0, 240])
J2 = np.array([140, 0, 390])
J3 = np.array([140, 130, 810])
J4 = np.array([140, 130, 1170])
DEDOS = [0, 120, 240]  # angulo de cada dedo alrededor del eje de la garra

GRUPOS_ROBOT = {
    "base_link": np.array([0, 0, 100]),
    "rueda_izq_link": np.array([0, 290, 100]),
    "rueda_der_link": np.array([0, -290, 100]),
    "brazo_giro_link": J1,
    "eslabon1_link": J2,
    "eslabon2_link": J3,
    "garra_link": J4,
}
for i, th in enumerate(DEDOS, 1):
    GRUPOS_ROBOT[f"dedo_{i}_link"] = J4 + np.array([80 * np.cos(th * D), 80 * np.sin(th * D), 95])


def tapa_poly():
    p = sbox(-335, -235, 335, 235)
    p = p.difference(Point(140, 0).buffer(30, 48))  # paso de A-13 y cables
    for x in (-305, -25):
        for y in (-180, 180):
            p = p.difference(Point(x, y).buffer(16, 32))  # receptaculos R-17
    return p


def robot():
    P = []
    a = P.append
    # ======================= CHASIS (grupo base_link) =======================
    fondo = sbox(-350, -250, 350, 250).difference(Point(326, 0).buffer(30, 48))
    a(Pieza("R-01", "base_link", "base_link", [
        plate(fondo, 3, z0=70),
        box_lim(347, 350, -250, 250, 73, 175), box_lim(-350, -347, -250, 250, 73, 175),
        box_lim(-347, 347, 247, 250, 73, 175), box_lim(-347, 347, -250, -247, 73, 175),
        box_lim(332, 347, -247, 247, 172, 175), box_lim(-347, -332, -247, 247, 172, 175),
        box_lim(-332, 332, 232, 247, 172, 175), box_lim(-332, 332, -247, -232, 172, 175),
    ], 5.02, "aluminio", marco=GRUPOS_ROBOT["base_link"],
        col=[("box", (700, 500, 105), (0, 0, 122.5))], desc="Bandeja"))
    a(Pieza("R-02", "r02_tapa", "base_link", [
        plate(tapa_poly(), 2, z0=238),
        box_lim(333, 335, -235, 235, 175, 238), box_lim(-335, -333, -235, 235, 175, 238),
        box_lim(-333, 333, 233, 235, 175, 238), box_lim(-333, 333, -235, -233, 175, 238),
        box_lim(335, 350, -250, 250, 175, 177), box_lim(-350, -335, -250, 250, 175, 177),
        box_lim(-335, 335, 235, 250, 175, 177), box_lim(-335, 335, -250, -235, 175, 177),
    ], 2.61, "gris_claro", col=[("box", (670, 470, 65), (0, 0, 207.5))], desc="Tapa"))
    for lado, s in (("izq", 1), ("der", -1)):
        a(Pieza("R-03", f"r03_bloque_eje_{lado}", "base_link",
                [box_lim(-40, 40, s * 197 if s > 0 else -247, 247 if s > 0 else -197, 73, 127)],
                0.51, "aluminio", col="none", desc="Bloque de eje (aprox: mordaza sin detalle)"))
    techo_puente = sbox(72, -90, 208, 90).difference(Point(140, 0).buffer(30, 48))
    a(Pieza("R-04", "r04_puente_brazo", "base_link", [
        box_lim(72, 76, -90, 90, 73, 234), box_lim(204, 208, -90, 90, 73, 234),
        plate(techo_puente, 4, z0=234)], 0.94, "aluminio", col="none", desc="Puente del brazo"))
    a(Pieza("A-14", "a14_silla_j1", "base_link",
            [plate(sbox(76, -70, 204, 70).difference(Point(140, 0).buffer(20, 32)), 4, z0=186)],
            0.21, "aluminio", col="none", desc="Silla del actuador J1"))
    for nombre, x in (("del", 245), ("tras", -290)):
        a(Pieza("R-05", f"r05_calza_rodachin_{nombre}", "base_link",
                [box_lim(x - 35, x + 35, -35, 35, 66, 70)], 0.051, "aluminio", col="none",
                desc="Calza de rodachin"))
        a(Pieza("K-21", f"rodachin_{nombre}_link", "base_link", [
            box_lim(x - 25, x + 25, -22, 22, 51, 66),
            cyl(25, 18, (x, 11, 26), "y"), cyl(25, 18, (x, -11, 26), "y"),
            cyl(4, 50, (x, 0, 26), "y")], 0.25, "negro",
            marco=np.array([x, 0, 26]),
            col=[("sphere", 25, (x, 0, 26))], desc="Rodachin doble D50 (colision: esfera sin friccion)"))
    for nombre, s in (("del", 1), ("tras", -1)):
        xb = (358, 378) if s > 0 else (-378, -358)
        xe = (378, 403) if s > 0 else (-403, -378)
        a(Pieza("R-06", f"r06_barra_parachoques_{nombre}", "base_link",
                [box_lim(xb[0], xb[1], -270, 270, 115, 135)], 0.21, "aluminio", col="none",
                desc="Barra de parachoques 20x20x2"))
        a(Pieza("R-07", f"r07_espuma_parachoques_{nombre}", "base_link",
                [box_lim(xe[0], xe[1], -270, 270, 85, 165)], 0.11, "amarillo",
                desc="Espuma de parachoques"))
        for y in (-200, 200):
            xc = 354 * s
            a(Pieza("R-08", f"r08_casquillo_{nombre}_{'izq' if y > 0 else 'der'}", "base_link",
                    [tube(6, 4, 8, (xc, y, 125), "x")], 0.002, "blanco", col="none",
                    desc="Casquillo de guia (POM)"))
    for lado, s in (("izq", 1), ("der", -1)):
        y0, y1 = (250, 322.5) if s > 0 else (-322.5, -250)
        ysk = (321, 322.5) if s > 0 else (-322.5, -321)
        yin = (250, 251.5) if s > 0 else (-251.5, -250)
        a(Pieza("R-09", f"r09_guardabarros_{lado}", "base_link", [
            box_lim(-130, 130, y0, y1, 212, 213.5), box_lim(-130, 130, ysk[0], ysk[1], 150, 212),
            box_lim(-130, 130, yin[0], yin[1], 150, 212)], 0.19, "negro",
            col=[("box", (260, 72.5, 1.5), (0, s * 286.25, 212.75))], desc="Guardabarros"))
    # Mastil y LiDAR 3D (atras a la derecha)
    a(Pieza("R-10", "r10_mastil", "base_link", [
        box_lim(-325, -295, -282, -280, 216, 636), box_lim(-325, -295, -254, -252, 216, 636),
        box_lim(-325, -323, -280, -254, 216, 636), box_lim(-297, -295, -280, -254, 216, 636)],
        0.25, "aluminio", col=[("box", (30, 30, 420), (-310, -267, 426))], desc="Mastil 30x30x2"))
    a(Pieza("R-11", "r11_escuadra_mastil", "base_link", [
        box_lim(-295, -291, -284, -250, 110, 260), box_lim(-291, -231, -254, -250, 110, 260)],
        0.15, "aluminio", col="none", desc="Escuadra del mastil (aprox)"))
    a(Pieza("R-12", "r12_placa_lidar3d", "base_link", [
        box_lim(-350, -270, -307, -227, 636, 640),
        box_lim(-329, -325, -282, -252, 611, 636), box_lim(-295, -291, -282, -252, 611, 636)],
        0.084, "aluminio", col="none", desc="Placa del LiDAR 3D"))
    a(Pieza("K-08", "lidar3d_link", "base_link", [
        box(65, 65, 36, (0, 0, -12)), cyl(29, 24, (0, 0, 18))], 0.27, "gris_oscuro",
        marco=np.array([-310, -267, 670]), local=True,
        col=[("box", (65, 65, 60), (0, 0, 0))], desc="LiDAR 3D Livox Mid-360 (65x65x60)"))
    # Camara frontal
    a(Pieza("R-13", "r13_soporte_camara", "base_link", [
        box_lim(300, 335, -35, 35, 240, 246), box_lim(300, 306, -35, 35, 246, 262)],
        0.077, "negro", col="none", desc="Soporte de camara (PA12)"))
    a(Pieza("K-10", "camara_link", "base_link", [
        box(22.8, 97, 29.5), cyl(6, 2, (12.4, 37.5, 0), "x"), cyl(6, 2, (12.4, -37.5, 0), "x"),
        cyl(5, 2, (12.4, 0, 0), "x")], 0.091, "gris_oscuro",
        marco=np.array([318, 0, 262]), rpy=(0, 10 * D, 0), local=True,
        desc="Camara de profundidad OAK-D Pro, 10 grados hacia abajo"))
    # LiDAR 2D bajo la nariz
    brida = sbox(286, -40, 366, 40).difference(Point(326, 0).buffer(29, 48))
    a(Pieza("R-14", "r14_soporte_lidar2d", "base_link", [
        plate(brida, 2, z0=68), box_lim(286, 366, 38, 40, 31, 68), box_lim(286, 366, -40, -38, 31, 68),
        box_lim(286, 366, -40, 40, 29, 31)], 0.039, "aluminio",
        col=[("box", (80, 80, 2), (326, 0, 30))], desc="Soporte del LiDAR 2D con patin"))
    a(Pieza("K-09", "lidar2d_link", "base_link", [
        box(55.6, 55.6, 22.3, (0, 0, -20.15)), cyl(27, 19, (0, 0, 0.5))], 0.11, "gris_oscuro",
        marco=np.array([326, 0, 41]), rpy=(np.pi, 0, 0), local=True, col="none",
        desc="LiDAR 2D RPLIDAR C1, colgado invertido; el marco esta en el plano de barrido"))
    # Electronica interior
    a(Pieza("R-15", "r15_cuna_bateria", "base_link", [
        box_lim(-261.5, -58.5, -71.5, 71.5, 73, 74.5),
        box_lim(-261.5, -260, -71.5, 71.5, 74.5, 164.5), box_lim(-60, -58.5, -71.5, 71.5, 74.5, 164.5),
        box_lim(-260, -60, 70, 71.5, 74.5, 164.5), box_lim(-260, -60, -71.5, -70, 74.5, 164.5)],
        0.38, "aluminio", col="none", desc="Cuna de bateria (interior 200x140x90)"))
    a(Pieza("K-15P", "bateria_link", "base_link", [box_lim(-250, -70, -57.5, 57.5, 74.5, 154.5)],
            3.10, "azul", col="none", desc="Bateria 7S5P"))
    a(Pieza("K-02", "driver_ruedas_link", "base_link", [box(105, 180, 45, (0, 0, 95.5))],
            0.60, "gris_oscuro", col="none", desc="Driver ZLAC8015D"))
    a(Pieza("R-16B", "r16b_placa_potencia", "base_link", [box_lim(-250, -100, -200, -120, 73, 74.5)],
            0.048, "aluminio", col="none", desc="Placa de electronica de potencia"))
    a(Pieza("K-18P", "caja_potencia_link", "base_link", [box_lim(-250, -100, -200, -120, 74.5, 134.5)],
            0.70, "rojo_oscuro", col="none", desc="Caja de potencia: contactor, fusibles, BMS"))
    a(Pieza("R-16A", "r16a_placa_control", "base_link", [box_lim(-250, -100, 110, 210, 73, 74.5)],
            0.060, "aluminio", col="none", desc="Placa de electronica de control"))
    a(Pieza("K-12P", "control_link", "base_link", [box_lim(-250, -100, 110, 210, 74.5, 124.5)],
            0.40, "verde", col="none", desc="Electronica de control (microcontrolador)"))
    a(Pieza("K-11", "computador_link", "base_link", [box(125, 135, 60, (280, 167, 103))],
            0.45, "gris_oscuro", col="none", desc="Computador Jetson (reComputer)"))
    a(Pieza("K-17", "fuente_12v_link", "base_link", [box(130, 105, 35, (280, -182, 90.5))],
            0.40, "gris_oscuro", col="none", desc="Fuente DC-DC 12 V"))
    # Paros, baliza, acople de la canasta
    a(Pieza("K-19", "paro_arriba_link", "base_link", [
        cyl(20, 10, (270, 190, 245)), cyl(8, 12, (270, 190, 256)), cyl(20, 15, (270, 190, 269.5))],
        0.12, "rojo", col="none", desc="Hongo de paro (arriba)"))
    a(Pieza("K-19", "paro_lateral_link", "base_link", [
        cyl(20, 10, (-300, 255, 135), "y"), cyl(8, 12, (-300, 266, 135), "y"),
        cyl(20, 15, (-300, 279.5, 135), "y")], 0.12, "rojo", col="none",
        desc="Hongo de paro (pared izquierda)"))
    a(Pieza("K-24", "baliza_link", "base_link", [cyl(20, 50, (-200, -150, 265))], 0.06, "ambar",
            col="none", desc="Baliza con zumbador (posicion aprox)"))
    for x in (-305, -25):
        for y in (-180, 180):
            tag = f"{'tras' if x < -100 else 'del'}_{'izq' if y > 0 else 'der'}"
            a(Pieza("R-17", f"r17_receptaculo_{tag}", "base_link", [tube(20, 8, 12, (x, y, 246))],
                    0.020, "blanco", col="none", desc="Receptaculo de cono (POM)"))
            a(Pieza("R-18", f"r18_refuerzo_{tag}", "base_link",
                    [plate(sbox(x - 25, y - 25, x + 25, y + 25).difference(Point(x, y).buffer(16, 32)), 3, z0=235)],
                    0.013, "aluminio", col="none", desc="Refuerzo de receptaculo"))
    for y, tag in ((150, "izq"), (-150, "der")):
        a(Pieza("R-19", f"r19_gancho_{tag}", "base_link", [
            box_lim(38, 78, y - 15, y + 15, 240, 243), box_lim(75, 78, y - 15, y + 15, 243, 260),
            box_lim(55, 75, y - 15, y + 15, 257, 260)], 0.047, "acero", col="none",
            desc="Gancho delantero de acople"))
        a(Pieza("K-23", f"cierre_palanca_{tag}", "base_link", [box_lim(-355, -335, y - 20, y + 20, 200, 230)],
                0.08, "acero", col="none", desc="Cierre de palanca"))
    # ======================= RUEDAS =======================
    for lado in ("izq", "der"):
        g = f"rueda_{lado}_link"
        s = 1 if lado == "izq" else -1
        a(Pieza("K-01", g, g, [tube(100, 80, 50, (0, 0, 0), "y")], 1.40, "negro",
                marco=np.array([0, 0, 0]), local=True,
                col=[("cyl_y", (100, 50), (0, 0, 0))], desc="Motor de rueda ZLLG80ASM250: llanta D200x50"))
        a(Pieza("K-01H", f"cubo_rueda_{lado}", g, [
            cyl(80, 44, (0, 0, 0), "y"), cyl(35, 54, (0, 0, 0), "y"),
            cyl(15, 18, (0, -s * 34, 0), "y")], 2.00, "gris_oscuro",
            marco=np.array([0, 0, 0]), local=True, col="none",
            desc="Cubo del motor de rueda y eje (aprox: el eje real es fijo)"))
    # ======================= BRAZO =======================
    a(Pieza("K-03J1", "actuador_j1_link", "base_link", [cyl(40, 40, (140, 0, 210))], 0.62, "negro",
            col="none", desc="Actuador J1 CubeMars AK70-10 (bajo la tapa)"))
    a(Pieza("A-01", "a01_pedestal", "base_link", [
        tube(72.5, 30, 10, (140, 0, 245)), tube(54, 30, 22, (140, 0, 261))], 1.16, "aluminio",
        col=[("cyl", (72.5, 32), (140, 0, 256))], desc="Pedestal del rodamiento RU66"))
    a(Pieza("K-06", "rodamiento_ru66_link", "base_link", [tube(47.5, 17.5, 15, (140, 0, 279.5))],
            0.62, "acero", col="none", desc="Rodamiento de rodillos cruzados RU66"))
    # grupo brazo_giro_link (gira con J1)
    a(Pieza("A-02", "brazo_giro_link", "brazo_giro_link", [
        cyl(55, 14, (140, 0, 294)), cyl(17, 37, (140, 0, 268.5)),
        box_lim(100, 180, -27, 27, 301, 321)], 0.28, "aluminio", marco=J1,
        col=[("cyl", (55, 14), (140, 0, 294))], desc="Plato giratorio"))
    a(Pieza("A-13", "a13_adaptador_j1", "brazo_giro_link", [cyl(27.5, 20, (140, 0, 240))], 0.10,
            "aluminio", col="none", desc="Adaptador de arrastre J1"))
    for codigo, nombre, y0, m in (("A-03-1", "a03_1_horquilla_motor", -33, 0.19),
                                   ("A-03-2", "a03_2_horquilla_apoyo", 27, 0.22)):
        poly = rounded_rect(85, 195, 301, 440, 20).difference(Point(140, 390).buffer(20, 48))
        a(Pieza(codigo, nombre, "brazo_giro_link", [plate(poly, 6, plane="xz", offset=y0)], m,
                "aluminio", desc="Placa de horquilla 110x139x6"))
    a(Pieza("K-04", "actuador_j2_link", "brazo_giro_link", [cyl(49, 61.5, (140, -63.75, 390), "y")],
            0.85, "negro", col=[("cyl_y", (49, 61.5), (140, -63.75, 390))], desc="Actuador J2 CubeMars AK80-64"))
    a(Pieza("A-04", "a04_apoyo_loco", "brazo_giro_link", [tube(40, 21, 12, (140, 39, 390), "y")],
            0.067, "aluminio", col="none", desc="Apoyo loco del hombro"))
    a(Pieza("K-35A", "rodamiento_6004_link", "brazo_giro_link", [tube(21, 10, 12, (140, 39, 390), "y")],
            0.070, "acero", col="none", desc="Rodamiento 6004-2RS"))
    # grupo eslabon1_link (J2)
    a(Pieza("A-05", "eslabon1_link", "eslabon1_link", [
        cyl(35, 52, (140, 0, 390), "y"), box_lim(105, 175, -26, 26, 390, 505)], 1.03, "aluminio",
        marco=J2, col=[("box", (70, 52, 150), (140, 0, 430))], desc="Raiz del eslabon 1"))
    a(Pieza("A-06", "a06_tubo_eslabon1", "eslabon1_link", [tube(25, 23, 300, (140, 0, 620))], 0.24,
            "aluminio", col=[("cyl", (25, 300), (140, 0, 620))], desc="Tubo del eslabon 1, D50x2"))
    a(Pieza("A-07", "a07_soporte_codo", "eslabon1_link", [
        box_lim(108, 172, -26, 26, 730, 810), cyl(32, 52, (140, 0, 810), "y")], 0.46, "aluminio",
        desc="Soporte del codo"))
    a(Pieza("K-05", "actuador_j3_link", "eslabon1_link", [cyl(49, 50, (140, 51, 810), "y")], 0.96,
            "negro", col=[("cyl_y", (49, 50), (140, 51, 810))], desc="Actuador J3 CubeMars AK10-9"))
    # grupo eslabon2_link (J3)
    a(Pieza("A-08", "eslabon2_link", "eslabon2_link", [
        box_lim(110, 170, 76, 150, 775, 850), box_lim(115, 165, 110, 150, 850, 885)], 0.32,
        "aluminio", marco=J3, col=[("box", (60, 74, 110), (140, 113, 830))],
        desc="Brida del antebrazo (lleva el tubo 130 mm a +Y)"))
    a(Pieza("A-09", "a09_tubo_eslabon2", "eslabon2_link", [tube(20, 18, 250, (140, 130, 975))], 0.16,
            "aluminio", col=[("cyl", (20, 250), (140, 130, 975))], desc="Tubo del eslabon 2, D40x2"))
    a(Pieza("A-10", "a10_soporte_muneca", "eslabon2_link", [
        box_lim(115, 165, 110, 150, 1065, 1140), box_lim(110, 170, 104, 110, 1110, 1200)], 0.24,
        "aluminio", desc="Soporte de muneca"))
    a(Pieza("K-03J4", "actuador_j4_link", "eslabon2_link", [cyl(40, 40, (140, 84, 1170), "y")], 0.62,
            "negro", col=[("cyl_y", (40, 40), (140, 84, 1170))], desc="Actuador J4 CubeMars AK70-10"))
    # grupo garra_link (J4)
    a(Pieza("A-11", "garra_link", "garra_link", [
        cyl(28, 40, (140, 130, 1170), "y"), box_lim(118, 162, 112, 148, 1198, 1221)], 0.12,
        "aluminio", marco=J4, col="none", desc="Brida de garra"))
    a(Pieza("G-01", "g01_cuerpo_palma", "garra_link", [
        cyl(95, 4, (140, 130, 1223)), tube(95, 91, 46, (140, 130, 1248))], 0.22, "naranja",
        col=[("cyl", (95, 50), (140, 130, 1246))], desc="Cuerpo de la palma D190x50 (PA12)"))
    tapa_palma = Point(0, 0).buffer(95, 64)
    for th in DEDOS:
        c = np.array([np.cos(th * D), np.sin(th * D)])
        slot = sbox(70, -15, 100, 15)
        from shapely import affinity
        slot = affinity.rotate(slot, th, origin=(0, 0))
        tapa_palma = tapa_palma.difference(slot)
    from shapely import affinity
    tapa_palma = affinity.translate(tapa_palma, 140, 130)
    a(Pieza("G-02", "g02_tapa_palma", "garra_link", [plate(tapa_palma, 4, z0=1271)], 0.11, "naranja",
            col="none", desc="Tapa de la palma, con ranuras para los dedos"))
    a(Pieza("G-09", "g09_almohadilla", "garra_link", [cyl(75, 45, (140, 130, 1297.5))], 0.024, "negro",
            desc="Almohadilla de espuma D150x45"))
    a(Pieza("K-07", "servo_garra_link", "garra_link", [box(28.5, 34, 45, (140, 130, 1248))], 0.082,
            "negro", col="none", desc="Servo Dynamixel XM430-W350"))
    a(Pieza("G-05", "g05_cruceta", "garra_link", [tube(30, 24, 5, (140, 130, 1260.5))] +
      [box(16, 10, 5, (140 + 37 * np.cos(t * D), 130 + 37 * np.sin(t * D), 1260.5), rpy=(0, 0, t * D))
       for t in DEDOS], 0.051, "aluminio", col="none", desc="Cruceta"))
    for i, th in enumerate(DEDOS, 1):
        a(Pieza("G-06", f"g06_eslabon_dedo_{i}", "garra_link", [
            box(30, 6, 3, (140 + 62 * np.cos(th * D), 130 + 62 * np.sin(th * D), 1264.5), rpy=(0, 0, th * D))],
            0.002, "aluminio", col="none", desc="Eslabon de dedo (30 entre centros)"))
    a(Pieza("G-07", "g07_manivela", "garra_link", [box(12, 6, 3, (146, 130, 1268))], 0.002, "aluminio",
            col="none", desc="Manivela"))
    a(Pieza("G-08", "g08_biela", "garra_link", [box(30, 6, 3, (140, 142, 1268), rpy=(0, 0, 90 * D))],
            0.002, "aluminio", col="none", desc="Biela"))
    # dedos (cada uno gira en su pivote, eje tangencial)
    lin = [(0, 0), (42, 65), (60, 125), (60, 175), (48, 215), (30, 250)]
    col_dedo = []
    for p, q in zip(lin[:-1], lin[1:]):
        dx, dz = q[0] - p[0], q[1] - p[1]
        L = np.hypot(dx, dz)
        col_dedo.append(("box_rpy", (14, 25, L), ((p[0] + q[0]) / 2, 0, (p[1] + q[1]) / 2),
                         (0, np.arctan2(dx, dz), 0)))
    d = np.array([-18, 35]) / np.hypot(18, 35)
    n = np.array([-d[1], d[0]])  # normal hacia el eje de la garra
    c = np.array([48 - 18 * (23 / 35), 238]) + n * 11
    phi = np.arctan2(d[0], d[1])
    for i, th in enumerate(DEDOS, 1):
        g = f"dedo_{i}_link"
        a(Pieza("G-03", g, g, [sweep_rect(lin, 25, 14)], 0.10, "naranja",
                marco=np.array([0, 0, 0]), local=True, col=col_dedo,
                desc=f"Dedo {i} (PA12), pivote en D160 a 95 de J4"))
        a(Pieza("G-04", f"g04_yema_{i}", g, [box(8, 25, 40)], 0.009, "negro",
                marco=np.array([c[0], 0, c[1]]), rpy=(0, phi, 0), local=True,
                col=[("box", (8, 25, 40), (0, 0, 0))], desc="Yema TPU 85A"))
    return P


# ---------------------------------------------------------------------------
#                                  CANASTA
# ---------------------------------------------------------------------------
GRUPOS_CANASTA = {
    "canasta_base_link": np.array([0, 0, 0]),
    "torreta_link": np.array([0, 0, 37]),
    "volante_izq_link": np.array([110, 159, 215]),
    "volante_der_link": np.array([110, -159, 215]),
}
T4 = np.tan(4 * D)


def canasta():
    P = []
    a = P.append
    B = "canasta_base_link"
    T = "torreta_link"
    a(Pieza("C-01", B, B, [box_lim(-220, 220, -220, 220, 10, 16)], 2.55, "aluminio",
            marco=GRUPOS_CANASTA[B], col=[("box", (440, 440, 6), (0, 0, 13))], desc="Placa base"))
    for x in (-190, 190):
        for y in (-190, 190):
            tag = f"{'del' if x > 0 else 'tras'}_{'izq' if y > 0 else 'der'}"
            a(Pieza("K-44", f"pata_{tag}", B, [cyl(15, 10, (x, y, 5))], 0.020, "negro",
                    col=[("cyl", (15, 10), (x, y, 5))], desc="Pata de caucho"))
    for x in (-140, 140):
        for y in (-180, 180):
            tag = f"{'del' if x > 0 else 'tras'}_{'izq' if y > 0 else 'der'}"
            a(Pieza("C-32", f"c32_cono_{tag}", B, [cone(5, 15, 9, (x, y, 5.5))], 0.006, "blanco",
                    col="none", desc="Cono de acople (posicion aprox)"))
    a(Pieza("C-02", "c02_cubo_rodamiento", B, [cyl(59, 4, (0, 0, 18)), tube(50, 40, 14, (0, 0, 27))],
            0.20, "aluminio", col="none", desc="Cubo del rodamiento"))
    a(Pieza("C-04", "c04_reten_interior", B, [tube(53, 40, 3, (0, 0, 35.5))], 0.029, "aluminio",
            col="none", desc="Reten interior"))
    a(Pieza("K-34", "rodamiento_6820_link", B, [tube(62.5, 50, 13, (0, 0, 27.5))], 0.30, "acero",
            col="none", desc="Rodamiento 6820-2RS"))
    a(Pieza("K-33G", "servo_giro_link", B, [box(28.5, 34, 46.5, (0, 0, 39.25))], 0.082, "negro",
            col="none", desc="Servo de giro XM430-W350"))
    a(Pieza("C-07", "c07_soporte_servo_giro", B, [box_lim(-20, 20, -24, 24, 20, 22)], 0.048, "aluminio",
            col="none", desc="Soporte del servo de giro (aprox)"))
    # ---- torreta ----
    a(Pieza("C-06", T, T, [plate(sbox(-200, -220, 200, 220).difference(Point(0, 0).buffer(40, 48)), 4, z0=37)],
            1.78, "aluminio", marco=GRUPOS_CANASTA[T], col=[("box", (400, 440, 4), (0, 0, 39))],
            desc="Placa giratoria"))
    a(Pieza("C-03", "c03_anillo_alojamiento", T, [tube(82.5, 62.5, 13, (0, 0, 27.5))], 0.27, "aluminio",
            col="none", desc="Anillo de alojamiento"))
    a(Pieza("C-05", "c05_reten_exterior", T, [tube(82.5, 60, 3, (0, 0, 35.5))], 0.070, "aluminio",
            col="none", desc="Reten exterior"))
    a(Pieza("C-08", "c08_plato_arrastre", T, [cyl(30, 5, (0, 0, 65))], 0.036, "aluminio", col="none",
            desc="Plato de arrastre"))
    for x in (-50, 15.7):
        for y in (-45, 45):  # 8.3: columnas en (-50, +-45) y (20, +-45), alrededor del servo
            top = 80 + x * T4 - 3
            a(Pieza("C-33", f"c33_columna_{'a' if x < 0 else 'b'}_{'izq' if y > 0 else 'der'}", T,
                    [cyl(4.6, top - 41, (x, y, (41 + top) / 2))], 0.004, "aluminio", col="none",
                    desc=f"Columna del piso, largo {top - 41:.1f}"))
    a(Pieza("C-09", "c09_piso_tunel", T, [box(400, 436, 3)], 1.40, "aluminio",
            marco=np.array([0, 0, 78.5]), rpy=(0, -4 * D, 0), local=True,
            col=[("box", (400, 436, 3), (0, 0, 0))], desc="Piso del tunel, 4 grados hacia atras"))
    a(Pieza("C-10", "c10_revestimiento_eva", T, [box(400, 436, 5)], 0.13, "negro",
            marco=np.array([0, 0, 82.5]), rpy=(0, -4 * D, 0), local=True,
            col=[("box", (400, 436, 5), (0, 0, 0))], desc="Revestimiento de EVA"))
    for lado, s in (("izq", 1), ("der", -1)):
        y0, y1 = (218, 220) if s > 0 else (-220, -218)
        a(Pieza("C-11", f"c11_pared_{lado}", T, [box_lim(-200, 200, y0, y1, 41, 372)], 0.80, "gris_claro",
                desc="Pared lateral"))
    a(Pieza("C-12", "c12_pared_trasera", T, [box_lim(-202, -200, -220, 220, 41, 372)], 0.86, "gris_claro",
            desc="Pared trasera"))
    techo = sbox(-202, -220, 202, 220).difference(Point(0, 0).buffer(136.5, 96))
    a(Pieza("C-13", "c13_techo", T, [plate(techo, 3, z0=372)], 0.95, "gris_claro",
            col=[("box", (67, 440, 3), (168.5, 0, 373.5)), ("box", (67, 440, 3), (-168.5, 0, 373.5)),
                 ("box", (270, 83.5, 3), (0, 178.25, 373.5)), ("box", (270, 83.5, 3), (0, -178.25, 373.5))],
            desc="Techo con agujero D273"))
    a(Pieza("C-14", "c14_collar", T, [tube(136.5, 135, 90, (0, 0, 417))], 0.31, "aluminio",
            col="malla", desc="Collar D270 x 90"))
    for lado, s in (("izq", 1), ("der", -1)):
        yp = (209, 213) if s > 0 else (-213, -209)
        ys = (150, 213) if s > 0 else (-213, -150)
        a(Pieza("C-15", f"c15_soporte_volante_{lado}", T, [box_lim(80, 140, yp[0], yp[1], 90, 249)],
                0.091, "aluminio", col="none", desc="Soporte de volante (aprox)"))
        a(Pieza("C-18", f"c18_apoyo_sup_volante_{lado}", T, [box_lim(80, 140, ys[0], ys[1], 245, 249)],
                0.098, "aluminio", col="none", desc="Apoyo superior de volante (aprox)"))
        # volantes (giran)
        g = f"volante_{lado}_link"
        a(Pieza("C-16", g, g, [tube(42.5, 31.5, 50)], 0.26, "aluminio", marco=np.array([0, 0, 0]),
                local=True, col="none", desc="Manguito de volante (sin colision: el pase se simula dandole velocidad al balon, seccion 15.6)"))
        a(Pieza("C-17", f"c17_banda_volante_{lado}", g, [tube(45, 42.5, 50)], 0.073, "negro",
                marco=np.array([0, 0, 0]), local=True, col="none", desc="Banda de poliuretano"))
        a(Pieza("K-30", f"motor_volante_{lado}", g, [cyl(31.5, 50), cyl(4, 150, (0, 0, -3))], 0.60,
                "gris_oscuro", marco=np.array([0, 0, 0]), local=True, col="none",
                desc="Motor 6354 190 KV (outrunner)"))
        # puas (dibujadas abiertas, sin colision, para no trancar el balon en la simulacion)
        a(Pieza("C-19", f"c19_pua_{lado}", T, [cyl(5, 120, (0, s * 150, 390), "x"),
                                               cyl(5, 60, (55, s * 150, 420))], 0.18, "acero",
                col="none", desc="Pua (dibujada abierta)"))
        a(Pieza("C-20", f"c20_manguito_pua_{lado}", T, [tube(10, 5, 30, (-45, s * 150, 390), "x")], 0.034,
                "blanco", col="none", desc="Manguito de pua"))
        a(Pieza("C-22", f"c22_tope_pua_{lado}", T, [box(15, 15, 10, (20, s * 165, 380))], 0.010, "blanco",
                col="none", desc="Tope de cierre de pua"))
        a(Pieza("C-26", f"c26_tope_trasero_{lado}", T, [cyl(6, 71.3, (-164.35, s * 60, 207), "x"),
                                                         cyl(15, 20, (-118.7, s * 60, 207), "x")],
                0.037, "blanco", col=[("cyl_x", (15, 20), (-118.7, s * 60, 207))], desc="Tope trasero"))
    a(Pieza("C-23", "c23_varillaje_separador", T, [cyl(2.5, 300, (-170, 0, 430), "y"),
                                                    box(4, 10, 40, (-170, 150, 410)), box(4, 10, 40, (-170, -150, 410))],
            0.028, "aluminio", col="none", desc="Varillaje del separador (aprox)"))
    a(Pieza("K-32", "servo_separador_link", T, [box(33.5, 58.5, 44, (-170, 0, 397))], 0.17, "negro",
            col="none", desc="Servo del separador XM540-W270"))
    a(Pieza("C-24", "c24_brazo_empujador", T, [box_lim(-160, -135, -2.5, 2.5, 200, 360)], 0.072,
            "aluminio", col="none", desc="Brazo del empujador"))
    a(Pieza("C-25", "c25_rodillo_empujador", T, [cyl(15, 40, (-148, 0, 209), "y")], 0.022, "negro",
            col="none", desc="Rodillo del empujador"))
    a(Pieza("C-36", "c36_soporte_servo_empujador", T, [box_lim(-185, -150, -62, -58, 320, 372)], 0.019,
            "aluminio", col="none", desc="Soporte del servo del empujador"))
    a(Pieza("K-33E", "servo_empujador_link", T, [box(28.5, 34, 46.5, (-168, -41, 345))], 0.082, "negro",
            col="none", desc="Servo del empujador XM430-W350"))
    ang = 25 * D
    a(Pieza("C-27", "c27_rampa_salida", T, [box(150, 436, 2)], 0.28, "aluminio",
            marco=np.array([200 + 75 * np.cos(ang), 0, 99 - 75 * np.sin(ang) - 1]), rpy=(0, ang, 0),
            local=True, col=[("box", (150, 436, 2), (0, 0, 0))], desc="Rampa de salida a 25 grados"))
    a(Pieza("C-28", "c28_embudo", T, [frustum_shell(136.5, 462, 500, 900, 1.5)], 0.12, "tela",
            col="malla", desc="Embudo de nailon, del collar al aro D1000"))
    a(Pieza("C-29", "c29_aro", T, [tube(502, 500.5, 10, (0, 0, 900))], 0.20, "acero", col="none",
            desc="Aro de fleje D1000"))
    alpha = np.arctan2(364, 438)
    L = np.hypot(364, 438)
    for i, psi in enumerate((60, 180, 300), 1):
        rm = (144 + 508) / 2
        cm = (rm * np.cos(psi * D), rm * np.sin(psi * D), (462 + 900) / 2)
        a(Pieza("C-30", f"c30_puntal_{i}", T, [tube(5.5, 4.8, L, cm, rpy=(0, alpha, psi * D))], 0.038,
                "aluminio", col="none", desc="Puntal D11"))
        a(Pieza("C-31", f"c31_zocalo_{i}", T,
                [box(20, 20, 15, (146 * np.cos(psi * D), 146 * np.sin(psi * D), 462), rpy=(0, 0, psi * D))],
                0.009, "negro", col="none", desc="Zocalo de puntal"))
    # 8.3 "Bajo el piso": bateria en (105, 0, 55) y un VESC a cada lado en (100, +-140, 53,5).
    # Bandeja de 150 x 140 x 28 por dentro; la bateria 6S2P (21700 acostadas) mide unos 140 x 126 x 22.
    a(Pieza("C-34", "c34_bandeja_bateria", T, [box_lim(30, 180, -71.5, 71.5, 42.5, 44),
                                               box_lim(30, 180, 70, 71.5, 44, 72),
                                               box_lim(30, 180, -71.5, -70, 44, 72)], 0.15, "aluminio",
            col="none", desc="Bandeja de bateria, bajo el piso del tunel"))
    a(Pieza("K-39P", "bateria_canasta_link", T, [box_lim(35, 175, -63, 63, 44, 66)], 1.00, "azul",
            col="none", desc="Bateria 6S2P"))
    a(Pieza("K-36P", "caja_electronica_1", T, [box_lim(-197, -127, -195, -95, 375, 425)], 0.40, "gris_oscuro",
            col="none", desc="Caja de electronica (Raspberry Pi 5)"))
    a(Pieza("K-36P", "caja_electronica_2", T, [box_lim(130, 200, 100, 200, 375, 425)], 0.40, "gris_oscuro",
            col="none", desc="Caja de electronica"))
    a(Pieza("K-31", "vesc_1", T, [box_lim(80, 120, -170, -110, 46, 61)], 0.10, "rojo_oscuro",
            col="none", desc="Controlador VESC del volante derecho, bajo el piso"))
    a(Pieza("K-31", "vesc_2", T, [box_lim(80, 120, 110, 170, 46, 61)], 0.10, "rojo_oscuro",
            col="none", desc="Controlador VESC del volante izquierdo, bajo el piso"))
    a(Pieza("C-35", "c35_soporte_camara", T, [box_lim(165, 200, -30, 30, 375, 378)], 0.042, "negro",
            col="none", desc="Soporte de camara, 15 grados hacia arriba"))
    a(Pieza("K-37", "camara_canasta_link", T, [box(22.8, 97, 29.5), cyl(6, 2, (12.4, 37.5, 0), "x"),
                                                cyl(6, 2, (12.4, -37.5, 0), "x")], 0.091, "gris_oscuro",
            marco=np.array([185, 0, 395]), rpy=(0, -15 * D, 0), local=True, col="none",
            desc="Camara OAK-D Pro de la canasta"))
    return P


NO_MODELADAS = [
    ("A-12", "Topes mecanicos del brazo (8 x 4 g)", "Los limites de las juntas hacen ese trabajo"),
    ("G-10", "Pasadores D4 de la garra", "Muy pequenos"),
    ("K-22", "Microinterruptores del parachoques", "Van dentro de las guias"),
    ("C-21", "Casquillos de pivote de las puas", "Muy pequenos"),
    ("K-25E, K-35B", "Eje del rodillo y rodamientos 6000", "Muy pequenos"),
    ("K-42", "Barreras infrarrojas S1, S2, S3", "Se pueden simular despues con un sensor de contacto o un rayo"),
]
