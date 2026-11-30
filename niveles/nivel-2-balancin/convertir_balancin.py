"""Convierte el URDF del balancin (TWIP) a USD.

Uso:
    D:\\nvidia\\env_isaaclab\\Scripts\\python.exe D:\\nvidia\\Modelos\\balancin\\convertir_balancin.py

El URDF se toma de balancin_params.URDF_ORIGEN (hoy: self_balancing_robot.urdf
con las mallas STL de MakerWorld). Antes de importar se genera una copia
"importable" en urdf_import/ (el original NO se modifica):
  - rutas de <mesh> resueltas a absolutas (relativas al URDF o package://)
  - si algun mesh no existe, se reemplaza por la geometria de su <collision>
  - se quitan los links de LINKS_QUITAR (p. ej. base_footprint: link vacio sin
    masa que como raiz rompe la base free-floating) y sus juntas
Las colisiones de malla (placas) se reemplazan por su CAJA envolvente alineada a los ejes:
es la practica recomendada para simulacion/RL (mas rapido y estable que mallas convexas).
Las mallas se conservan solo para la parte visual.
Las juntas fijas se FUSIONAN: todo el chasis queda como un solo cuerpo rigido
(base_link) con la masa/inercia combinada; solo giran las ruedas.
"""

import copy
import math
import os
import struct
import sys
import xml.etree.ElementTree as ET

import numpy as np

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, AQUI)
import balancin_params as P  # noqa: E402

URDF_ORIGEN = P.URDF_ORIGEN
PAQUETES = {}   # {"nombre_paquete": "ruta"} si el URDF usa package://
URDF_IMPORT = os.path.join(AQUI, "urdf_import", f"{P.NOMBRE_ROBOT}.urdf")
USD_SALIDA = os.path.join(AQUI, "balancin_usd")


def resolver_mesh(filename):
    if filename.startswith("package://"):
        pkg, _, resto = filename[len("package://"):].partition("/")
        base = PAQUETES.get(pkg)
        return os.path.join(base, resto) if base else None
    if os.path.isabs(filename):
        return filename
    return os.path.normpath(os.path.join(os.path.dirname(URDF_ORIGEN), filename))


def caja_desde_stl(ruta, escala):
    """Caja envolvente (tamano, centro) de un STL binario, en el marco de la malla y en metros."""
    with open(ruta, "rb") as f:
        f.read(80)
        n = struct.unpack("<I", f.read(4))[0]
        datos = np.frombuffer(f.read(50 * n), dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]))
    v = datos["v"].reshape(-1, 3).astype(float) * np.asarray(escala, dtype=float)
    return v.max(0) - v.min(0), (v.max(0) + v.min(0)) / 2


def _matriz_rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def mesh_a_caja(elem, mesh, ruta):
    """Reemplaza la colision de malla por su caja envolvente alineada a los ejes (sin rotacion).

    Para giros multiplos de 90 grados (las placas giradas 90 deg) la caja alineada es la misma caja.
    """
    escala = [float(v) for v in mesh.get("scale", "1 1 1").split()]
    tam, centro = caja_desde_stl(ruta, escala)
    org = elem.find("origin")
    xyz = np.array([float(v) for v in (org.get("xyz", "0 0 0") if org is not None else "0 0 0").split()])
    rpy = [float(v) for v in (org.get("rpy", "0 0 0") if org is not None else "0 0 0").split()]
    R = _matriz_rpy(*rpy)
    nuevo = xyz + R @ centro
    tam_ejes = np.abs(R) @ tam          # extension de la caja girada, en los ejes del cuerpo
    if org is None:
        org = ET.Element("origin")
        elem.insert(0, org)
    org.set("xyz", " ".join(f"{v:.6f}" for v in nuevo))
    org.set("rpy", "0 0 0")
    elem.remove(elem.find("geometry"))
    geo = ET.SubElement(elem, "geometry")
    ET.SubElement(geo, "box", size=" ".join(f"{v:.6f}" for v in tam_ejes))
    return tam_ejes


def preparar_urdf():
    arbol = ET.parse(URDF_ORIGEN)
    raiz = arbol.getroot()

    # Quitar links vacios del suelo (y las juntas que los tocan)
    for nombre in P.LINKS_QUITAR:
        for link in raiz.findall("link"):
            if link.get("name") == nombre:
                raiz.remove(link)
                print(f"[{nombre}] link quitado")
        for junta in raiz.findall("joint"):
            if nombre in (junta.find("parent").get("link"), junta.find("child").get("link")):
                raiz.remove(junta)
                print(f"[{junta.get('name')}] junta quitada")

    for link in raiz.iter("link"):
        col = link.find("collision")
        for etiqueta in ("visual", "collision"):
            for elem in link.findall(etiqueta):
                geo = elem.find("geometry")
                mesh = geo.find("mesh") if geo is not None else None
                if mesh is None:
                    continue
                ruta = resolver_mesh(mesh.get("filename", ""))
                if ruta and os.path.isfile(ruta):
                    if etiqueta == "collision":
                        tam = mesh_a_caja(elem, mesh, ruta)
                        print(f"[{link.get('name')}] colision de malla -> caja {tam[0]:.3f} x {tam[1]:.3f} x {tam[2]:.4f} m")
                        continue
                    mesh.set("filename", ruta.replace("\\", "/"))
                    continue
                if etiqueta == "collision" or col is None:
                    link.remove(elem)
                    print(f"[{link.get('name')}] mesh {ruta} no encontrado -> {etiqueta} eliminado")
                    continue
                elem.remove(geo)
                elem.insert(1, copy.deepcopy(col.find("geometry")))
                print(f"[{link.get('name')}] mesh {ruta} no encontrado -> visual primitivo")
    os.makedirs(os.path.dirname(URDF_IMPORT), exist_ok=True)
    arbol.write(URDF_IMPORT, encoding="utf-8", xml_declaration=True)
    print("URDF importable:", URDF_IMPORT)


preparar_urdf()

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": True})

from isaacsim.core.utils.extensions import enable_extension  # noqa: E402

enable_extension("isaacsim.asset.importer.urdf")
app.update()

from isaacsim.asset.importer.urdf import URDFImporter, URDFImporterConfig  # noqa: E402

config = URDFImporterConfig(
    urdf_path=URDF_IMPORT,
    usd_path=USD_SALIDA,
    merge_fixed_joints=True,    # chasis = un solo cuerpo rigido (placas, motores, PCBs, IMU)
    fix_base=False,             # free-floating: imprescindible para el pendulo invertido
    collision_from_visuals=False,
    collision_type="Convex Hull",
    allow_self_collision=False,
)
print("USD generado:", URDFImporter(config).import_urdf())
app.close()
