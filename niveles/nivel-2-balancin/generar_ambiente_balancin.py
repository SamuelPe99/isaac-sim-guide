"""Genera AMBIENTE_BALANCIN.usd: arena plana para el balancin TWIP.

Contenido:
  - Piso 4 x 4 m con material fisico (friccion tipo MDF/piso de laboratorio)
    y una cuadricula visual cada 0.5 m (solo visual) para ver la deriva.
  - Arena de 3 x 3 m con bordes bajos (8 cm) para que el robot no se escape.
  - Luces (domo + 2 rectangulares).
  - Balancin referenciado en el centro, base free-floating, ruedas en modo
    ESFUERZO (torque): rigidez 0, amortiguamiento 0, torque max ~ motor TT.
    Asi la politica de RL / controlador manda directamente el torque.

Uso, DESPUES de convertir_balancin.py:
    D:\\nvidia\\env_isaaclab\\Scripts\\python.exe D:\\nvidia\\Modelos\\balancin\\generar_ambiente_balancin.py
"""

import os
import sys

from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade

AQUI = os.path.dirname(os.path.abspath(__file__))
SALIDA = os.path.join(AQUI, "AMBIENTE_BALANCIN.usd")

# --------------------------------------------------------------------------- #
# Parametros (compartidos con probar_balancin.py)
# --------------------------------------------------------------------------- #
sys.path.insert(0, AQUI)
from balancin_params import (  # noqa: E402
    ALTURA_INICIAL,
    FISICA_HZ,
    NOMBRE_ROBOT,
    JUNTAS_RUEDAS,
    ROBOT_PRIM,
    RUEDA_LINKS,
    TORQUE_MAX,
    VEL_RUEDA_MAX,
)

ROBOT_USD = f"./balancin_usd/{NOMBRE_ROBOT}/{NOMBRE_ROBOT}.usda"

PISO = 4.0          # m, lado del piso
ARENA = 3.0         # m, lado de la arena con bordes
BORDE_ALTO = 0.08
BORDE_GROSOR = 0.05
GROSOR_PISO = 0.05

stage = Usd.Stage.CreateNew(SALIDA)
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)

world = UsdGeom.Xform.Define(stage, "/World")
stage.SetDefaultPrim(world.GetPrim())

scene = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
scene.CreateGravityMagnitudeAttr(9.81)
# PhysxSchema no esta disponible en el pxr "puro": se escriben los atributos a mano
scene.GetPrim().AddAppliedSchema("PhysxSceneAPI")
scene.GetPrim().CreateAttribute("physxScene:timeStepsPerSecond", Sdf.ValueTypeNames.UInt).Set(FISICA_HZ)
scene.GetPrim().CreateAttribute("physxScene:enableGPUDynamics", Sdf.ValueTypeNames.Bool).Set(False)


# --------------------------------------------------------------------------- #
# Materiales (visuales y fisicos)
# --------------------------------------------------------------------------- #
def material(nombre, color, rough=0.6, metal=0.0):
    mat = UsdShade.Material.Define(stage, f"/World/Looks/{nombre}")
    sh = UsdShade.Shader.Define(stage, f"/World/Looks/{nombre}/Shader")
    sh.CreateIdAttr("UsdPreviewSurface")
    sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
    sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(rough)
    sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(metal)
    mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
    return mat


def material_fisico(nombre, estatica, dinamica, restitucion=0.0):
    mat = UsdShade.Material.Define(stage, f"/World/PhysicsMaterials/{nombre}")
    api = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
    api.CreateStaticFrictionAttr(estatica)
    api.CreateDynamicFrictionAttr(dinamica)
    api.CreateRestitutionAttr(restitucion)
    return mat


def bind_fisico(prim, mat):
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(
        mat, UsdShade.Tokens.weakerThanDescendants, "physics"
    )


MAT_PISO = material("Piso", (0.62, 0.60, 0.56), 0.85)
MAT_LINEA = material("Linea", (0.25, 0.25, 0.28), 0.9)
MAT_CENTRO = material("Centro", (0.85, 0.35, 0.10), 0.7)
MAT_BORDE = material("Borde", (0.15, 0.35, 0.65), 0.5)

FIS_PISO = material_fisico("PisoFisico", 0.9, 0.8)
FIS_CAUCHO = material_fisico("CauchoRueda", 1.0, 0.9)


def caja(ruta, centro, tam, mat, colision=True):
    cubo = UsdGeom.Cube.Define(stage, ruta)
    cubo.CreateSizeAttr(1.0)
    xf = UsdGeom.XformCommonAPI(cubo)
    xf.SetTranslate(Gf.Vec3d(*centro))
    xf.SetScale(Gf.Vec3f(*tam))
    cubo.CreateExtentAttr([(-0.5, -0.5, -0.5), (0.5, 0.5, 0.5)])
    UsdShade.MaterialBindingAPI.Apply(cubo.GetPrim()).Bind(mat)
    if colision:
        UsdPhysics.CollisionAPI.Apply(cubo.GetPrim())
        bind_fisico(cubo.GetPrim(), FIS_PISO)
    return cubo


# --------------------------------------------------------------------------- #
# Piso, cuadricula y arena
# --------------------------------------------------------------------------- #
UsdGeom.Xform.Define(stage, "/World/Arena")
caja("/World/Arena/Piso", (0, 0, -GROSOR_PISO / 2), (PISO, PISO, GROSOR_PISO), MAT_PISO)

UsdGeom.Xform.Define(stage, "/World/Arena/Cuadricula")
paso, ancho_linea = 0.5, 0.006
n = int(ARENA / paso)
for i in range(n + 1):
    c = -ARENA / 2 + i * paso
    caja(f"/World/Arena/Cuadricula/X_{i}", (c, 0, 0.0005), (ancho_linea, ARENA, 0.001), MAT_LINEA, colision=False)
    caja(f"/World/Arena/Cuadricula/Y_{i}", (0, c, 0.0005), (ARENA, ancho_linea, 0.001), MAT_LINEA, colision=False)
caja("/World/Arena/Centro", (0, 0, 0.0008), (0.06, 0.06, 0.0012), MAT_CENTRO, colision=False)

h = ARENA / 2 + BORDE_GROSOR / 2
largo = ARENA + 2 * BORDE_GROSOR
caja("/World/Arena/Borde_Norte", (0, h, BORDE_ALTO / 2), (largo, BORDE_GROSOR, BORDE_ALTO), MAT_BORDE)
caja("/World/Arena/Borde_Sur", (0, -h, BORDE_ALTO / 2), (largo, BORDE_GROSOR, BORDE_ALTO), MAT_BORDE)
caja("/World/Arena/Borde_Este", (h, 0, BORDE_ALTO / 2), (BORDE_GROSOR, ARENA, BORDE_ALTO), MAT_BORDE)
caja("/World/Arena/Borde_Oeste", (-h, 0, BORDE_ALTO / 2), (BORDE_GROSOR, ARENA, BORDE_ALTO), MAT_BORDE)

# --------------------------------------------------------------------------- #
# Luces
# --------------------------------------------------------------------------- #
domo = UsdLux.DomeLight.Define(stage, "/World/Luces/Domo")
domo.CreateIntensityAttr(600)
for i, (x, y) in enumerate([(-0.8, 0), (0.8, 0)]):
    luz = UsdLux.RectLight.Define(stage, f"/World/Luces/Techo_{i}")
    luz.CreateWidthAttr(1.2)
    luz.CreateHeightAttr(1.2)
    luz.CreateIntensityAttr(8000)
    UsdGeom.XformCommonAPI(luz).SetTranslate(Gf.Vec3d(x, y, 2.5))

# --------------------------------------------------------------------------- #
# Balancin
# --------------------------------------------------------------------------- #
robot = UsdGeom.Xform.Define(stage, ROBOT_PRIM)
robot.GetPrim().GetReferences().AddReference(ROBOT_USD)
UsdGeom.XformCommonAPI(robot).SetTranslate(Gf.Vec3d(0, 0, ALTURA_INICIAL))
robot.GetPrim().GetVariantSets().GetVariantSet("Physics").SetVariantSelection("physx")

# Ruedas en modo esfuerzo (torque directo), limitadas a lo que da un motor TT
for junta in JUNTAS_RUEDAS:
    jp = stage.OverridePrim(f"{ROBOT_PRIM}/Physics/{junta}")
    drive = UsdPhysics.DriveAPI.Apply(jp, "angular")
    drive.CreateTypeAttr("force")
    drive.CreateStiffnessAttr(0.0)
    drive.CreateDampingAttr(0.0)
    drive.CreateMaxForceAttr(TORQUE_MAX)
    jp.AddAppliedSchema("PhysxJointAPI")
    jp.CreateAttribute("physxJoint:maxJointVelocity", Sdf.ValueTypeNames.Float).Set(VEL_RUEDA_MAX * 57.29578)  # grados/s

# Caucho en la colision de las ruedas
for link in RUEDA_LINKS:
    bind_fisico(stage.OverridePrim(f"{ROBOT_PRIM}/Geometry/base_link/{link}"), FIS_CAUCHO)

stage.GetRootLayer().Save()
print(f"Ambiente guardado en {SALIDA}")
