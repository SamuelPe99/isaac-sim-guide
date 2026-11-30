"""Modelos del hardware real del balancin, en numpy puro (sin Isaac).

Se usan en la simulacion para que el controlador / la politica de RL vean
EXACTAMENTE lo mismo que vera el ESP32:
  - MotorTT:   PWM [-1, 1]  ->  torque en la rueda (motor DC + L298N + back-EMF)
  - MPU6050:   estado real del chasis  ->  acelerometro y giroscopio con ruido
  - FiltroComplementario: lo que corre en el ESP32 para estimar el pitch

Convencion: x adelante, y izquierda, z arriba. Pitch > 0 = inclinado hacia adelante.
"""

from __future__ import annotations

import math

import numpy as np

import balancin_params as P


class MotorTT:
    """Motor TT 1:48 alimentado por el L298N.

    Lo unico que el ESP32 controla es el duty (PWM con signo). El torque que
    sale depende ademas de la velocidad de la rueda RELATIVA al chasis
    (fuerza contraelectromotriz): a mas velocidad, menos torque.
    """

    def __init__(self, v_max=P.V_MAX_MOTOR, zona_muerta=P.ZONA_MUERTA_PWM):
        self.v_max = v_max
        self.zona_muerta = zona_muerta
        self.k_v = P.TAU_STALL_NOM / P.V_NOM            # N*m por voltio (rueda bloqueada)
        self.k_w = P.TAU_STALL_NOM / P.W_NOLOAD_NOM     # N*m por rad/s (back-EMF)

    def voltaje(self, duty):
        d = np.clip(np.asarray(duty, dtype=float), -1.0, 1.0)
        d = np.where(np.abs(d) < self.zona_muerta, 0.0, d)
        return d * self.v_max

    def torque(self, duty, w_rel):
        """duty: PWM con signo (-1..1);  w_rel: velocidad de la junta (rad/s)."""
        return self.k_v * self.voltaje(duty) - self.k_w * np.asarray(w_rel, dtype=float)

    @staticmethod
    def compensar_zona_muerta(u, zona_muerta=P.ZONA_MUERTA_PWM, rampa=P.RAMPA_ZONA_MUERTA):
        """Lo que hara el ESP32: mapear u en [-1,1] compensando la zona muerta.

        El offset entra en RAMPA (no de golpe): si se sumara entero apenas u != 0,
        cada cruce por cero haria saltar el PWM de +zm a -zm y el robot vibraria
        a la mitad de la frecuencia de control (verificado en simulacion).
        """
        u = float(np.clip(u, -1.0, 1.0))
        a = abs(u)
        offset = zona_muerta * min(1.0, a / rampa) if rampa > 0 else zona_muerta
        return math.copysign(min(1.0, offset + (1.0 - zona_muerta) * a), u)


def _rot_inv(q, v):
    """R(q)^T v, q = (w, x, y, z)."""
    w, x, y, z = q
    u = np.array([-x, -y, -z])
    t = 2.0 * np.cross(u, v)
    return v + w * t + np.cross(u, t)


def _rot(q, v):
    """R(q) v."""
    w, x, y, z = q
    u = np.array([x, y, z])
    t = 2.0 * np.cross(u, v)
    return v + w * t + np.cross(u, t)


class MPU6050:
    """Simula las lecturas del MPU6050 montado en imu_link.

    Acelerometro: fuerza especifica (a - g) en el marco del sensor, incluyendo
    la aceleracion tangencial/centripeta por estar en IMU_POS (lejos del COM).
    Giroscopio: velocidad angular en el marco del sensor + sesgo + ruido.
    """

    G = np.array([0.0, 0.0, -9.81])

    def __init__(self, dt, rng: np.random.Generator | None = None, com_local=(0.0, 0.0, 0.0)):
        """com_local: COM del cuerpo raiz en su marco (las velocidades que entrega PhysX son del COM)."""
        self.dt = dt
        self.rng = rng or np.random.default_rng()
        self.r_imu = np.array(P.IMU_POS) - np.asarray(com_local, dtype=float)
        self.reiniciar()

    def reiniciar(self):
        self.sesgo = self.rng.uniform(-P.GYRO_SESGO_MAX, P.GYRO_SESGO_MAX, 3)
        self.v_ant = None
        self.w_ant = None

    def leer(self, q, v_mundo, w_mundo):
        """q: orientacion (wxyz); v_mundo, w_mundo: velocidades del COM del cuerpo raiz."""
        if self.v_ant is None:
            self.v_ant, self.w_ant = v_mundo.copy(), w_mundo.copy()
        a_com = (v_mundo - self.v_ant) / self.dt
        alfa = (w_mundo - self.w_ant) / self.dt
        self.v_ant, self.w_ant = v_mundo.copy(), w_mundo.copy()
        r = _rot(q, self.r_imu)
        a_imu = a_com + np.cross(alfa, r) + np.cross(w_mundo, np.cross(w_mundo, r))
        acc = _rot_inv(q, a_imu - self.G) + self.rng.normal(0, P.ACC_RUIDO, 3)
        gyro = _rot_inv(q, w_mundo) + self.sesgo + self.rng.normal(0, P.GYRO_RUIDO, 3)
        return acc, gyro


class FiltroComplementario:
    """Estimador de pitch del ESP32: integra el giroscopio y corrige con el acelerometro."""

    def __init__(self, dt, alfa=P.FILTRO_ALFA):
        self.dt, self.alfa = dt, alfa
        self.pitch = None

    def reiniciar(self):
        self.pitch = None

    def actualizar(self, acc, gyro):
        pitch_acc = math.atan2(-acc[0], acc[2])
        if self.pitch is None:
            self.pitch = pitch_acc
        else:
            self.pitch = self.alfa * (self.pitch + gyro[1] * self.dt) + (1 - self.alfa) * pitch_acc
        return self.pitch, float(gyro[1])
