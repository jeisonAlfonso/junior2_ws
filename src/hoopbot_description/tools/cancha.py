"""Genera las mallas de la cancha de baloncesto FIBA (28 x 15 m) para Gazebo.

Uso (desde tools/):  python3 cancha.py
Escribe en models/cancha_baloncesto/meshes y models/aro_baloncesto/meshes (en metros).
Medidas FIBA: lineas de 5 cm, circulo central R1,8, triple a 6,75 m, zona de 4,9 x 5,8,
tablero de 1,80 x 1,05 con el borde inferior a 2,90 m, aro D0,45 a 3,05 m.
"""
import os
import numpy as np
import trimesh
from shapely.geometry import LineString, Point
from shapely.ops import unary_union

AQUI = os.path.dirname(os.path.abspath(__file__))
MODELS = os.path.join(os.path.dirname(AQUI), "models")
W = 0.05  # ancho de linea


def arco(cx, cy, r, a0, a1, n=96):
    t = np.linspace(a0, a1, n)
    return LineString(np.c_[cx + r * np.cos(t), cy + r * np.sin(t)])


def linea(*pts):
    return LineString(pts)


def lineas_cancha():
    L, A = 14.0, 7.5
    g = []
    # Las lineas van por dentro del rectangulo de 28 x 15 (el borde exterior es el limite)
    e = W / 2
    g.append(linea((-L + e, -A + e), (L - e, -A + e), (L - e, A - e), (-L + e, A - e), (-L + e, -A + e)))
    g.append(linea((0, -A), (0, A)))
    g.append(arco(0, 0, 1.8 - e, 0, 2 * np.pi))
    for s in (-1, 1):
        xb = s * (L - 1.575)  # centro del aro proyectado en el piso
        xe = s * L
        # zona restringida 4,9 x 5,8
        xf = s * (L - 5.8)
        g.append(linea((xe, -2.45), (xf, -2.45), (xf, 2.45), (xe, 2.45)))
        # circulo de tiro libre
        g.append(arco(xf, 0, 1.8 - e, 0, 2 * np.pi))
        # triple: rectas a 0,9 m de las bandas y arco de 6,75 m
        yt = A - 0.9 - e
        r3 = 6.75 - e
        a = np.arcsin(yt / r3)
        xa = xb - s * r3 * np.cos(a)
        g.append(linea((xe, yt), (xa, yt)))
        g.append(linea((xe, -yt), (xa, -yt)))
        if s > 0:
            g.append(arco(xb, 0, r3, np.pi - a, np.pi + a))
        else:
            g.append(arco(xb, 0, r3, -a, a))
        # semicirculo de no carga
        if s > 0:
            g.append(arco(xb, 0, 1.25 + e, np.pi / 2, 3 * np.pi / 2, 48))
        else:
            g.append(arco(xb, 0, 1.25 + e, -np.pi / 2, np.pi / 2, 48))
    poly = unary_union([x.buffer(e, cap_style=2, join_style=2) for x in g])
    polys = list(poly.geoms) if hasattr(poly, "geoms") else [poly]
    return trimesh.util.concatenate([trimesh.creation.extrude_polygon(p, 0.002) for p in polys])


def aro():
    rim = trimesh.creation.torus(major_radius=0.2325, minor_radius=0.009, major_sections=64, minor_sections=12)
    return rim


def red():
    # red como cono abierto de alambre fino (solo visual)
    prof = [(0.225, 0.0), (0.229, 0.0), (0.154, -0.40), (0.150, -0.40), (0.225, 0.0)]
    return trimesh.creation.revolve(prof, sections=48)


if __name__ == "__main__":
    d1 = os.path.join(MODELS, "cancha_baloncesto", "meshes")
    d2 = os.path.join(MODELS, "aro_baloncesto", "meshes")
    os.makedirs(d1, exist_ok=True)
    os.makedirs(d2, exist_ok=True)
    lineas_cancha().export(os.path.join(d1, "lineas.stl"))
    aro().export(os.path.join(d2, "aro.stl"))
    red().export(os.path.join(d2, "red.stl"))
    print("listo")
