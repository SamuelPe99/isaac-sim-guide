"""Diseno del control del balancin SIN encoders: LQR + observador (Kalman estacionario).

Uso:
    D:\\nvidia\\env_isaaclab\\Scripts\\python.exe D:\\nvidia\\Modelos\\balancin\\calcular_lqr.py      -> imprime matrices (para el ESP32)
Tambien lo importa probar_balancin.py (disenar()), asi las ganancias nunca quedan desactualizadas.

Las masas, COM, inercias y radio se leen del URDF activo (balancin_params.URDF_ORIGEN).

Modelo (linealizado en el angulo de equilibrio), 2 ruedas juntas:
  Estado  s = [phi_dot, theta, theta_dot]
     phi_dot   = velocidad ABSOLUTA de rueda (avance = r * phi_dot)  -> NO se mide
     theta     = pitch (filtro complementario)                        -> se mide
     theta_dot = giroscopio                                           -> se mide
  Entrada u = PWM normalizado [-1, 1]  (V = u * V_MAX_MOTOR)
  Motor TT: tau = k_v * V - k_w * (phi_dot - theta_dot)   (por rueda)

La posicion (phi) NO es observable solo con el IMU: el robot puede derivar
lentamente; el observador estima phi_dot y el LQR la lleva a cero (o a la
velocidad pedida), pero no hay "regreso al punto de partida".
"""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET

import numpy as np

import balancin_params as P


# --------------------------------------------------------------------------- #
# Parametros fisicos LEIDOS DEL URDF (masas, COM, inercias, radio de rueda)
# --------------------------------------------------------------------------- #
def _rpy(rpy):
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _origen(elem):
    o = elem.find("origin") if elem is not None else None
    xyz = [float(v) for v in (o.get("xyz", "0 0 0") if o is not None else "0 0 0").split()]
    rpy = [float(v) for v in (o.get("rpy", "0 0 0") if o is not None else "0 0 0").split()]
    return np.array(xyz), _rpy(rpy)


def parametros_urdf(ruta=P.URDF_ORIGEN, raiz="base_link", ruedas=P.LINKS_RUEDA_URDF):
    """Combina todos los links rigidamente unidos a `raiz` (chasis) y lee las ruedas."""
    xml = ET.parse(ruta).getroot()
    links = {l.get("name"): l for l in xml.findall("link")}
    hijos = {}
    for j in xml.findall("joint"):
        hijos.setdefault(j.find("parent").get("link"), []).append(j)

    def inercial(link):
        ine = link.find("inertial")
        if ine is None or ine.find("mass") is None:
            return None
        p, Rm = _origen(ine)
        i = {k: float(ine.find("inertia").get(k, 0)) for k in ("ixx", "ixy", "ixz", "iyy", "iyz", "izz")}
        I = np.array([[i["ixx"], i["ixy"], i["ixz"]], [i["ixy"], i["iyy"], i["iyz"]], [i["ixz"], i["iyz"], i["izz"]]])
        return float(ine.find("mass").get("value")), p, Rm @ I @ Rm.T

    cuerpos = []   # (masa, com, I) en el marco de la raiz
    pila = [(raiz, np.zeros(3), np.eye(3))]
    while pila:
        nombre, t, Rm = pila.pop()
        dato = inercial(links[nombre])
        if dato:
            m, p, I = dato
            cuerpos.append((m, t + Rm @ p, Rm @ I @ Rm.T))
        for j in hijos.get(nombre, []):
            if j.get("type") == "fixed":
                pj, Rj = _origen(j)
                pila.append((j.find("child").get("link"), t + Rm @ pj, Rm @ Rj))

    mb = sum(c[0] for c in cuerpos)
    com = sum(c[0] * c[1] for c in cuerpos) / mb
    ib = 0.0
    for m, p, I in cuerpos:
        d = p - com
        ib += I[1, 1] + m * (d[0] ** 2 + d[2] ** 2)     # pitch = eje y, teorema de ejes paralelos

    rueda = links[ruedas[0]]
    mw, _, Iw = inercial(rueda)
    eje = np.array([float(v) for v in next(j for j in xml.findall("joint")
                                           if j.find("child").get("link") == ruedas[0]).find("axis").get("xyz").split()])
    iw = float(eje @ Iw @ eje)
    cil = rueda.find("collision/geometry/cylinder")
    r = float(cil.get("radius")) if cil is not None else P.RADIO_RUEDA
    return {"MB": mb, "COM": com, "IB": ib, "MW": mw, "IW": iw, "R": r}


_F = parametros_urdf()
MB = _F["MB"]                    # chasis completo (todo lo que no gira), kg
L_COM = float(_F["COM"][2])      # altura del COM del chasis sobre el eje de ruedas, m
IB = _F["IB"]                    # inercia del chasis en pitch respecto a su COM, kg m^2
MW = _F["MW"]                    # masa de una rueda, kg
IW = _F["IW"]                    # inercia de giro de una rueda (eje de la junta), kg m^2
R = _F["R"]                      # radio de rueda, m
# Angulo de equilibrio: el COM no esta justo sobre el eje -> hay que inclinarse para compensar
THETA_EQ = -math.atan2(float(_F["COM"][0]), L_COM)
G = 9.81

# Pesos LQR: [phi_dot, theta, theta_dot] y esfuerzo (PWM)
Q_LQR = np.diag([0.002, 60.0, 0.5])   # objetivo: solo vertical (la velocidad de rueda casi no importa)
R_LQR = np.array([[3.0]])    # a 240 Hz; mas agresivo (R<3) o a 120 Hz con R<10 -> el motor TT vibra
# Ruido para el observador: proceso (modelo imperfecto) y medicion (IMU)
Q_OBS = np.diag([0.05, 1e-5, 0.05])
R_OBS = np.diag([(0.004) ** 2, (P.GYRO_RUIDO * 2) ** 2])


def modelo_continuo():
    k_v = P.TAU_STALL_NOM / P.V_NOM * P.V_MAX_MOTOR   # N*m por unidad de PWM (rueda bloqueada)
    k_w = P.TAU_STALL_NOM / P.W_NOLOAD_NOM            # N*m por rad/s relativo
    M = np.array([[(2 * MW + 2 * IW / R**2 + MB) * R, MB * L_COM],
                  [MB * L_COM * R, IB + MB * L_COM**2]])
    Minv = np.linalg.inv(M)
    g = Minv @ np.array([0.0, MB * G * L_COM])       # efecto de theta (gravedad)
    c = Minv @ np.array([2.0 / R, -2.0])              # efecto del torque por rueda
    # tau = k_v u - k_w phi_dot + k_w theta_dot
    A = np.array([[-c[0] * k_w, g[0], c[0] * k_w],
                  [0.0, 0.0, 1.0],
                  [-c[1] * k_w, g[1], c[1] * k_w]])
    B = np.array([[c[0] * k_v], [0.0], [c[1] * k_v]])
    return A, B, k_v, k_w


def discretizar(A, B, dt):
    n = A.shape[0]
    M = np.zeros((n + 1, n + 1))
    M[:n, :n], M[:n, n:] = A * dt, B * dt
    E, term = np.eye(n + 1), np.eye(n + 1)
    for k in range(1, 30):
        term = term @ M / k
        E = E + term
    return E[:n, :n], E[:n, n:]


def dare(A, B, Q, Rm, iters=50000):
    Pm = Q.copy()
    for _ in range(iters):
        K = np.linalg.solve(Rm + B.T @ Pm @ B, B.T @ Pm @ A)
        Pn = Q + A.T @ Pm @ (A - B @ K)
        if np.max(np.abs(Pn - Pm)) < 1e-13:
            return Pn
        Pm = Pn
    return Pm


def disenar(hz=P.CONTROL_HZ):
    A, B, k_v, k_w = modelo_continuo()
    Ad, Bd = discretizar(A, B, 1.0 / hz)
    Pc = dare(Ad, Bd, Q_LQR, R_LQR)
    K = np.linalg.solve(R_LQR + Bd.T @ Pc @ Bd, Bd.T @ Pc @ Ad)          # u = -K s
    C = np.array([[0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
    Po = dare(Ad.T, C.T, Q_OBS, R_OBS)                                     # Kalman (dual)
    Lk = Po @ C.T @ np.linalg.inv(C @ Po @ C.T + R_OBS)                    # ganancia de correccion
    # u para mantener una velocidad constante v (theta = 0, phi_ddot = 0): k_v u = k_w v
    u_ff = k_w / k_v
    return {"A": A, "B": B, "Ad": Ad, "Bd": Bd, "K": K[0], "L": Lk, "C": C, "u_ff": u_ff}


class Controlador:
    """Lo que correra en el ESP32 cada 1/CONTROL_HZ s (solo IMU + PWM propio)."""

    def __init__(self, hz=P.CONTROL_HZ):
        d = disenar(hz)
        self.Ad, self.Bd, self.K, self.L, self.C, self.u_ff = d["Ad"], d["Bd"][:, 0], d["K"], d["L"], d["C"], d["u_ff"]
        self.reiniciar()

    def reiniciar(self):
        self.x = np.zeros(3)      # estimacion [phi_dot, theta, theta_dot]

    def paso(self, pitch, gyro_y, v_ref=0.0):
        # el modelo esta linealizado alrededor del angulo de equilibrio (COM sobre el eje)
        y = np.array([pitch - THETA_EQ, gyro_y])
        self.x = self.x + self.L @ (y - self.C @ self.x)                  # correccion con el IMU
        ref = np.array([v_ref, 0.0, 0.0])
        u = float(np.clip(self.u_ff * v_ref - self.K @ (self.x - ref), -1.0, 1.0))
        self.x = self.Ad @ self.x + self.Bd * u                           # prediccion con el PWM enviado
        return u


if __name__ == "__main__":
    np.set_printoptions(precision=6, suppress=True)
    d = disenar()
    A, B = d["A"], d["B"]
    print(f"URDF: {P.URDF_ORIGEN}")
    print(f"  chasis {MB * 1000:.1f} g, COM a {L_COM * 100:.2f} cm sobre el eje (x={_F['COM'][0] * 1000:+.1f} mm), "
          f"I_pitch={IB:.3e} kg m^2")
    print(f"  rueda {MW * 1000:.1f} g, r={R * 1000:.1f} mm, I_giro={IW:.3e} kg m^2 | total {(MB + 2 * MW) * 1000:.1f} g")
    print(f"  angulo de equilibrio THETA_EQ = {math.degrees(THETA_EQ):+.2f} deg")
    print("Polo inestable lazo abierto (rad/s):", np.round(np.linalg.eigvals(A).real.max(), 2))
    Ob = np.vstack([d["C"], d["C"] @ d["Ad"], d["C"] @ d["Ad"] @ d["Ad"]])
    print("Rango de observabilidad con solo IMU:", np.linalg.matrix_rank(Ob), "/ 3")
    print("|polos| control  :", np.round(np.abs(np.linalg.eigvals(d["Ad"] - d["Bd"] @ d["K"][None, :])), 4))
    print("|polos| observ.  :", np.round(np.abs(np.linalg.eigvals(d["Ad"] - d["Ad"] @ d["L"] @ d["C"])), 4))
    print("\n// ---- Para el ESP32 (CONTROL_HZ = %d) ----" % P.CONTROL_HZ)
    print("K  =", d["K"], "  // u = -K x")
    print("L  =\n", d["L"])
    print("Ad =\n", d["Ad"])
    print("Bd =", d["Bd"][:, 0])
    print("u_ff =", round(d["u_ff"], 6))
    print("THETA_EQ =", round(THETA_EQ, 6), "rad  // restar al pitch medido")
