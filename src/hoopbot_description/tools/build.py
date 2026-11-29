"""Genera las mallas STL (en metros) y los xacro de cada pieza del HoopBot.

Uso (desde la carpeta tools/):  python3 build.py [carpeta_para_blender]
Escribe en:
  meshes/robot/*.stl, meshes/canasta/*.stl   (marco local de cada pieza, lo que usa el URDF)
  urdf/robot/*.xacro, urdf/canasta/*.xacro   (una llamada al macro "pieza" por pieza)
  <carpeta_para_blender>/robot/*.stl ...     (piezas ya ensambladas, para revisarlas en Blender)
Necesita: pip install trimesh shapely mapbox_earcut scipy
"""
import sys, os, json
import numpy as np
import trimesh
from trimesh.transformations import euler_matrix, translation_matrix
from geom import export_m, mass_props, union
import piezas as PZ

AQUI = os.path.dirname(os.path.abspath(__file__))
DESC = os.path.dirname(AQUI)
BLEND = sys.argv[1] if len(sys.argv) > 1 else os.path.join(AQUI, "blender")
D = np.pi / 180

REL_GROUPS = ("rueda_", "dedo_", "volante_")

ARCHIVO = {  # a que archivo xacro va cada pieza (por codigo)
    "robot": [
        ("ruedas", lambda p: p.codigo in ("K-01", "K-01H")),
        ("sensores", lambda p: p.codigo in ("K-08", "K-09", "K-10", "R-10", "R-11", "R-12", "R-13", "R-14")),
        ("electronica", lambda p: p.codigo in ("K-15P", "K-02", "K-18P", "K-12P", "K-11", "K-17", "R-15", "R-16A", "R-16B")),
        ("garra", lambda p: p.codigo.startswith("G-") or p.codigo in ("A-11", "K-07")),
        ("brazo", lambda p: p.codigo.startswith("A-") and p.codigo != "A-14" or p.codigo in ("K-03J1", "K-04", "K-05", "K-03J4", "K-06", "K-35A")),
        ("chasis", lambda p: True),
    ],
    "canasta": [
        ("volantes", lambda p: p.grupo.startswith("volante_") or p.codigo in ("C-15", "C-18")),
        ("embudo", lambda p: p.codigo in ("C-14", "C-28", "C-29", "C-30", "C-31")),
        ("base", lambda p: p.grupo == "canasta_base_link"),
        ("torreta", lambda p: True),
    ],
}

TITULOS = {
    "chasis": "Chasis: bandeja, tapa, puente del brazo, parachoques, guardabarros, rodachines, acople y paros",
    "electronica": "Electronica interior: bateria, driver, potencia, control, computador y fuente",
    "ruedas": "Ruedas motrices ZLTECH ZLLG80ASM250 (D200 x 50)",
    "sensores": "Sensores: LiDAR 3D Mid-360 en su mastil, LiDAR 2D bajo la nariz y camara OAK-D Pro",
    "brazo": "Brazo de 4 ejes: base (J1), horquilla y hombro (J2), eslabon 1 y codo (J3), eslabon 2 y muneca (J4)",
    "garra": "Garra de 3 dedos: palma, mecanismo y dedos con yemas",
    "base": "Base fija de la canasta: placa, patas, conos de acople y rodamiento de giro",
    "torreta": "Torreta (gira): piso, paredes, techo, puas, empujador, rampa, bateria y camara",
    "volantes": "Volantes lanzadores (giran) y sus soportes",
    "embudo": "Collar, embudo, aro y puntales",
}


def T_of(xyz, rpy):
    return translation_matrix(xyz) @ euler_matrix(*rpy, "sxyz")


def rpy_of(R):
    from trimesh.transformations import euler_from_matrix
    return euler_from_matrix(R, "sxyz")


def f(x):
    if abs(x) < 1e-10:
        return "0"
    s = f"{x:.6g}"
    return "0" if s in ("-0", "0") else s


def v3(v):
    return " ".join(f(x) for x in v)


def group_frames(equipo):
    """Transformacion (ensamble, mm) de cada grupo."""
    if equipo == "robot":
        G = {}
        for k, p in PZ.GRUPOS_ROBOT.items():
            rpy = (0, 0, 0)
            if k.startswith("dedo_"):
                i = int(k.split("_")[1])
                rpy = (0, 0, PZ.DEDOS[i - 1] * D)
            G[k] = T_of(p, rpy)
        return G
    return {k: T_of(p, (0, 0, 0)) for k, p in PZ.GRUPOS_CANASTA.items()}


def colision_xml(p, mesh_local, malla_uri, T_piece_abs):
    if p.col == "none":
        return ""
    if p.col == "malla":
        return f'<collision><geometry><mesh filename="{malla_uri}"/></geometry></collision>'
    if p.col == "bbox":
        b = mesh_local.bounds
        c = (b[0] + b[1]) / 2 / 1000
        e = (b[1] - b[0]) / 1000
        return f'<collision><origin xyz="{v3(c)}" rpy="0 0 0"/><geometry><box size="{v3(e)}"/></geometry></collision>'
    out = []
    Tinv = np.linalg.inv(T_piece_abs)
    for prim in p.col:
        kind = prim[0]
        c = np.array(prim[2], float)
        if not p.local:  # centro dado en coordenadas de ensamble
            c = (Tinv @ np.r_[c, 1])[:3]
        c = c / 1000
        rpy = (0, 0, 0)
        if kind == "box":
            g = f'<box size="{v3(np.array(prim[1]) / 1000)}"/>'
        elif kind == "box_rpy":
            g = f'<box size="{v3(np.array(prim[1]) / 1000)}"/>'
            rpy = prim[3]
        elif kind == "sphere":
            g = f'<sphere radius="{f(prim[1] / 1000)}"/>'
        else:
            r, h = prim[1]
            g = f'<cylinder radius="{f(r / 1000)}" length="{f(h / 1000)}"/>'
            if kind == "cyl_y":
                rpy = (np.pi / 2, 0, 0)
            elif kind == "cyl_x":
                rpy = (0, np.pi / 2, 0)
        out.append(f'<collision><origin xyz="{v3(c)}" rpy="{v3(rpy)}"/><geometry>{g}</geometry></collision>')
    return "\n        ".join(out)


def build(equipo, lista, joints):
    G = group_frames(equipo)
    os.makedirs(os.path.join(DESC, "meshes", equipo), exist_ok=True)
    os.makedirs(os.path.join(BLEND, equipo), exist_ok=True)
    os.makedirs(os.path.join(DESC, "urdf", equipo), exist_ok=True)
    por_archivo = {}
    resumen = []
    ensamble = []
    for p in lista:
        Tg = G[p.grupo]
        if p.local:
            m_local = union(p.partes)
            if p.grupo.startswith(REL_GROUPS):
                T_abs = Tg @ T_of(p.marco, p.rpy)
            else:
                T_abs = T_of(p.marco, p.rpy)
        else:
            m_abs = union(p.partes)
            if p.marco is None:
                b = m_abs.bounds
                c = np.round((b[0] + b[1]) / 2, 1)
            else:
                c = np.array(p.marco, float)
            T_abs = T_of(c, (0, 0, 0))
            m_local = m_abs.copy()
            m_local.apply_translation(-c)
        partes_local = []
        for part in p.partes:
            q = part.copy()
            if not p.local:
                q.apply_translation(-T_abs[:3, 3])
            partes_local.append(q)
        com, I = mass_props(partes_local, p.masa)
        fname = f"{p.nombre.replace('_link', '')}.stl"
        export_m(m_local, os.path.join(DESC, "meshes", equipo, fname))
        m_asm = m_local.copy()
        m_asm.apply_transform(T_abs)
        ensamble.append(m_asm)
        export_m(m_asm, os.path.join(BLEND, equipo, f"{p.codigo}_{fname}"))
        uri = f"package://hoopbot_description/meshes/{equipo}/{fname}"
        # origen del joint de la pieza respecto a su padre
        if p.nombre == p.grupo:
            j = joints[p.nombre]
            padre, xyz, rpy = j["padre"], np.array(j["xyz"]), j.get("rpy", (0, 0, 0))
            extra = j
        else:
            padre = p.grupo
            Trel = np.linalg.inv(Tg) @ T_abs
            xyz, rpy = Trel[:3, 3] / 1000, rpy_of(Trel)
            extra = {}
        col = colision_xml(p, m_local, uri, T_abs)
        archivo = next(n for n, cond in ARCHIVO[equipo] if cond(p))
        por_archivo.setdefault(archivo, []).append((p, padre, xyz, rpy, fname, com, I, col, extra))
        resumen.append(dict(codigo=p.codigo, link=p.nombre, masa=p.masa, archivo=archivo,
                            stl=f"meshes/{equipo}/{fname}",
                            medidas_mm=[round(x, 1) for x in (m_local.bounds[1] - m_local.bounds[0])]))
    # xacro por subsistema
    for archivo, items in por_archivo.items():
        L = ['<?xml version="1.0"?>',
             f'<!-- {TITULOS[archivo]}.',
             '     Archivo generado por tools/build.py a partir de tools/piezas.py (medidas de la',
             '     Especificacion Rev A y masas del Diseno CAD v1). Si cambias una cota, cambiala en',
             '     piezas.py y vuelve a correr build.py: asi la malla, la masa y la inercia quedan iguales. -->',
             '<robot xmlns:xacro="http://www.ros.org/wiki/xacro">',
             f'  <xacro:macro name="{equipo}_{archivo}">']
        for (p, padre, xyz, rpy, fname, com, I, col, extra) in items:
            L.append(f'    <!-- {p.codigo} · {p.desc} · {p.masa} kg -->')
            args = [f'nombre="{p.nombre}"', f'padre="{padre}"', f'xyz="{v3(xyz)}"', f'rpy="{v3(rpy)}"',
                    f'malla="{equipo}/{fname}"', f'color="{p.color}"', f'masa="{p.masa}"',
                    f'com="{v3(com)}"',
                    f'ixx="{f(I[0, 0])}" ixy="{f(I[0, 1])}" ixz="{f(I[0, 2])}" iyy="{f(I[1, 1])}" iyz="{f(I[1, 2])}" izz="{f(I[2, 2])}"']
            if extra.get("tipo"):
                args.append(f'tipo="{extra["tipo"]}"')
                args.append(f'eje="{v3(extra["eje"])}"')
                if extra.get("junta"):
                    args.append(f'junta="{extra["junta"]}"')
                if extra["tipo"] == "revolute":
                    args.append(f'lim_inf="{f(extra["inf"])}" lim_sup="{f(extra["sup"])}"')
                args.append(f'esfuerzo="{f(extra["esfuerzo"])}" vel="{f(extra["vel"])}"')
            L.append('    <xacro:pieza ' + "\n                 ".join(args) + '>')
            L.append(f'      <colision>{col}</colision>' if col else '      <colision/>')
            L.append('    </xacro:pieza>')
        L += ['  </xacro:macro>', '</robot>', '']
        with open(os.path.join(DESC, "urdf", equipo, f"{archivo}.xacro"), "w") as fh:
            fh.write("\n".join(L))
    export_m(union(ensamble), os.path.join(BLEND, f"{equipo}_completo.stl"))
    return resumen


JOINTS_ROBOT = {
    "base_link": dict(padre="base_footprint", xyz=(0, 0, 0.1)),
    "rueda_izq_link": dict(padre="base_link", xyz=(0, 0.29, 0), tipo="continuous", junta="rueda_izq_joint", eje=(0, 1, 0),
                           esfuerzo=12, vel=52),
    "rueda_der_link": dict(padre="base_link", xyz=(0, -0.29, 0), tipo="continuous", junta="rueda_der_joint", eje=(0, 1, 0),
                           esfuerzo=12, vel=52),
    "brazo_giro_link": dict(padre="base_link", xyz=(0.14, 0, 0.14), tipo="revolute", eje=(0, 0, 1),
                            junta="j1", inf=-170 * D, sup=170 * D, esfuerzo=24.8, vel=1.5),
    "eslabon1_link": dict(padre="brazo_giro_link", xyz=(0, 0, 0.15), tipo="revolute", eje=(0, 1, 0),
                          junta="j2", inf=-90 * D, sup=110 * D, esfuerzo=120, vel=1.4),
    "eslabon2_link": dict(padre="eslabon1_link", xyz=(0, 0.13, 0.42), tipo="revolute", eje=(0, 1, 0),
                          junta="j3", inf=0, sup=180 * D, esfuerzo=48, vel=2.0),
    "garra_link": dict(padre="eslabon2_link", xyz=(0, 0, 0.36), tipo="revolute", eje=(0, 1, 0),
                       junta="j4", inf=-105 * D, sup=90 * D, esfuerzo=24.8, vel=3.0),
}
for i, th in enumerate(PZ.DEDOS, 1):
    JOINTS_ROBOT[f"dedo_{i}_link"] = dict(
        padre="garra_link", xyz=(0.08 * np.cos(th * D), 0.08 * np.sin(th * D), 0.095), rpy=(0, 0, th * D),
        tipo="revolute", eje=(0, 1, 0), junta=f"dedo_{i}_joint", inf=0, sup=15 * D, esfuerzo=5, vel=1.0)

JOINTS_CANASTA = {
    "canasta_base_link": dict(padre="canasta_footprint", xyz=(0, 0, 0)),
    "torreta_link": dict(padre="canasta_base_link", xyz=(0, 0, 0.037), tipo="continuous", eje=(0, 0, 1),
                         junta="torreta_joint", esfuerzo=10.6, vel=3.1),
    "volante_izq_link": dict(padre="torreta_link", xyz=(0.110, 0.159, 0.178), tipo="continuous", junta="volante_izq_joint",
                             eje=(0, 0, 1), esfuerzo=5, vel=150),
    "volante_der_link": dict(padre="torreta_link", xyz=(0.110, -0.159, 0.178), tipo="continuous", junta="volante_der_joint",
                             eje=(0, 0, 1), esfuerzo=5, vel=150),
}

if __name__ == "__main__":
    r = build("robot", PZ.robot(), JOINTS_ROBOT)
    c = build("canasta", PZ.canasta(), JOINTS_CANASTA)
    with open(os.path.join(AQUI, "resumen_piezas.json"), "w") as fh:
        json.dump(dict(robot=r, canasta=c), fh, indent=1, ensure_ascii=False)
    print("robot:", len(r), "piezas,", round(sum(x["masa"] for x in r), 2), "kg")
    print("canasta:", len(c), "piezas,", round(sum(x["masa"] for x in c), 2), "kg")
