"""Ayudas de geometria para generar las piezas del HoopBot.

Todo se dibuja en MILIMETROS (como los planos) y se exporta a METROS
(lo que usan URDF, RViz y Gazebo). La escala se aplica solo al exportar.
"""
import numpy as np
import trimesh
from trimesh.transformations import rotation_matrix, translation_matrix
from shapely.geometry import Polygon, Point, box as sbox

SEC = 64  # caras por circulo


def _place(m, center=(0, 0, 0), axis="z", rpy=None):
    if axis == "x":
        m.apply_transform(rotation_matrix(np.pi / 2, [0, 1, 0]))
    elif axis == "y":
        m.apply_transform(rotation_matrix(-np.pi / 2, [1, 0, 0]))
    if rpy is not None:
        r, p, y = rpy
        R = trimesh.transformations.euler_matrix(r, p, y, "sxyz")
        m.apply_transform(R)
    m.apply_translation(center)
    return m


def box(sx, sy, sz, center=(0, 0, 0), rpy=None):
    return _place(trimesh.creation.box([sx, sy, sz]), center, "z", rpy)


def box_lim(x0, x1, y0, y1, z0, z1):
    """Caja dada por sus limites (mas comodo para leer contra los planos)."""
    return box(x1 - x0, y1 - y0, z1 - z0, ((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2))


def cyl(r, h, center=(0, 0, 0), axis="z", rpy=None):
    return _place(trimesh.creation.cylinder(radius=r, height=h, sections=SEC), center, axis, rpy)


def tube(ro, ri, h, center=(0, 0, 0), axis="z", rpy=None):
    m = trimesh.creation.annulus(r_min=ri, r_max=ro, height=h, sections=SEC)
    return _place(m, center, axis, rpy)


def cone(r0, r1, h, center=(0, 0, 0), axis="z"):
    """Tronco de cono macizo: radio r0 abajo, r1 arriba, centrado en center."""
    prof = [(0, -h / 2), (r0, -h / 2), (r1, h / 2), (0, h / 2)]
    m = trimesh.creation.revolve(prof, sections=SEC)
    return _place(m, center, axis)


def revolve(profile_rz, center=(0, 0, 0)):
    """Revoluciona un perfil cerrado (r, z) alrededor del eje Z."""
    m = trimesh.creation.revolve(profile_rz, sections=SEC)
    m.apply_translation(center)
    return m


def plate(poly, thickness, z0=0.0, plane="xy", offset=0.0):
    """Extruye un poligono de shapely.
    plane='xy': poligono en XY, de z0 a z0+t.
    plane='xz': poligono en (x, z), espesor en Y desde offset hasta offset+t.
    plane='yz': poligono en (y, z), espesor en X desde offset hasta offset+t.
    """
    m = trimesh.creation.extrude_polygon(poly, thickness)
    if plane == "xy":
        m.apply_translation([0, 0, z0])
    elif plane == "xz":
        # (u, v, w) -> (x=u, y=w, z=v); se hace con una rotacion de +90 en X y espejo
        T = np.array([[1, 0, 0, 0], [0, 0, 1, 0], [0, 1, 0, 0], [0, 0, 0, 1]], float)
        m.apply_transform(T)  # trimesh corrige solo el orden de las caras al reflejar
        m.apply_translation([0, offset, 0])
    elif plane == "yz":
        T = np.array([[0, 0, 1, 0], [1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 0, 1]], float)
        m.apply_transform(T)
        m.apply_translation([offset, 0, 0])
    return m


def rounded_rect(x0, x1, y0, y1, r_top=0.0):
    """Rectangulo con las dos esquinas superiores redondeadas (en el plano u, v)."""
    p = sbox(x0, y0, x1, y1)
    if r_top > 0:
        core = sbox(x0 + r_top, y0, x1 - r_top, y1).union(sbox(x0, y0, x1, y1 - r_top))
        c1 = Point(x0 + r_top, y1 - r_top).buffer(r_top, 32)
        c2 = Point(x1 - r_top, y1 - r_top).buffer(r_top, 32)
        p = core.union(c1).union(c2)
    return p


def sweep_rect(pts_xz, width, thick):
    """Barre un rectangulo (ancho en Y, espesor en el plano XZ) por una polilinea XZ.
    Sirve para el dedo curvo de la garra."""
    P = np.asarray(pts_xz, float)
    n = len(P)
    T = np.zeros_like(P)
    for i in range(n):
        a = P[max(i - 1, 0)]
        b = P[min(i + 1, n - 1)]
        d = b - a
        T[i] = d / np.linalg.norm(d)
    N = np.stack([T[:, 1], -T[:, 0]], axis=1)  # normal en el plano
    verts = []
    for i in range(n):
        for sn, sy in [(-1, -1), (1, -1), (1, 1), (-1, 1)]:
            q = P[i] + N[i] * sn * thick / 2
            verts.append([q[0], sy * width / 2, q[1]])
    faces = []
    for i in range(n - 1):
        for k in range(4):
            a = 4 * i + k
            b = 4 * i + (k + 1) % 4
            c = 4 * (i + 1) + (k + 1) % 4
            d = 4 * (i + 1) + k
            faces += [[a, b, c], [a, c, d]]
    faces += [[0, 2, 1], [0, 3, 2]]
    e = 4 * (n - 1)
    faces += [[e, e + 1, e + 2], [e, e + 2, e + 3]]
    m = trimesh.Trimesh(np.array(verts), np.array(faces), process=True)
    m.fix_normals()
    return m


def frustum_shell(r0, z0, r1, z1, t):
    """Cono hueco (embudo): pared de espesor t."""
    prof = [(r0, z0), (r0 + t, z0), (r1 + t, z1), (r1, z1), (r0, z0)]
    return trimesh.creation.revolve(prof, sections=96)


def union(parts):
    return trimesh.util.concatenate([p for p in parts if p is not None])


def mass_props(parts, mass):
    """Masa, centro de masa e inercia (kg, m, kg*m^2) a partir de las partes
    (en mm). Cada parte es un solido cerrado; se suman con Steiner."""
    vols, coms, Is = [], [], []
    for p in parts:
        if p.is_volume and p.volume > 1e-9:
            v = p.volume
            c = p.center_mass
            I = p.moment_inertia  # densidad 1, respecto al centro de masa
        else:
            ext = p.bounding_box.extents
            v = float(np.prod(ext)) * 0.3
            c = p.bounding_box.centroid
            I = v / 12 * np.diag([ext[1] ** 2 + ext[2] ** 2, ext[0] ** 2 + ext[2] ** 2, ext[0] ** 2 + ext[1] ** 2])
        vols.append(v)
        coms.append(c)
        Is.append(I)
    V = sum(vols)
    C = sum(v * c for v, c in zip(vols, coms)) / V
    I = np.zeros((3, 3))
    for v, c, Ii in zip(vols, coms, Is):
        d = c - C
        I += Ii + v * (np.dot(d, d) * np.eye(3) - np.outer(d, d))
    rho = mass / V  # kg / mm^3
    I = I * rho * 1e-6  # kg*mm^2 -> kg*m^2
    return C * 1e-3, I


def export_m(mesh, path):
    m = mesh.copy()
    m.apply_scale(0.001)
    m.export(path)
