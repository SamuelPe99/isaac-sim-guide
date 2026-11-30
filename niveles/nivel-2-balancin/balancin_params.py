"""Parametros del balancin compartidos por el ambiente, el diseno del control y las pruebas.

HARDWARE (decidido 2026-11-29):
  - 2 motores TT amarillos 1:48 SIN encoder
  - Puente H L298N (PWM + direccion)
  - MPU6050 (acelerometro + giroscopio) como UNICO sensor
  - ESP32
=> El controlador / la politica de RL solo pueden observar el IMU y el PWM que
   ellos mismos mandaron. La velocidad de las ruedas NO se mide.

MODELO: self_balancing_robot.urdf (MakerWorld #2938832, con mallas STL reales).
Las masas/inercias para el control se leen DEL URDF (calcular_lqr.py), no de aqui.
"""

# --------------------------------------------------------------------------- #
# Modelo URDF activo
# --------------------------------------------------------------------------- #
URDF_ORIGEN = r"D:/nvidia/Modelos URDF/self_balancing_robot.urdf"
NOMBRE_ROBOT = "self_balancing_robot"
LINKS_QUITAR = ["base_footprint"]   # link vacio (sin masa) en el suelo: no sirve como raiz free-floating

ROBOT_PRIM = "/World/Balancin"
ARTICULACION = f"{ROBOT_PRIM}/Geometry/base_link"   # prim con ArticulationRootAPI
JUNTAS_RUEDAS = ["left_wheel_joint", "right_wheel_joint"]
RUEDA_LINKS = ["left_wheel_link", "right_wheel_link"]
LINKS_RUEDA_URDF = RUEDA_LINKS      # links que giran (el resto del URDF es "chasis")

RADIO_RUEDA = 0.0325       # m   (URDF: wheel_collision cylinder radius)
EJE_BAJO_BASE = 0.0        # m   base_link esta EN el eje de las ruedas
ALTURA_INICIAL = RADIO_RUEDA + EJE_BAJO_BASE + 0.002   # base_link sobre el piso (+2 mm holgura)
IMU_POS = (-0.026, 0.0, 0.0925)    # m, MPU6050 respecto a base_link (URDF: imu_joint)

# --------------------------------------------------------------------------- #
# Motor TT amarillo 1:48 + L298N  (modelo DC con fuerza contraelectromotriz)
#   tau = TAU_STALL * V/V_NOM  -  (TAU_STALL / W_NOLOAD) * w_rel
#   V   = duty * V_MAX_MOTOR   (duty = PWM en [-1, 1] con signo = direccion)
# Datos tipicos de hoja de datos @ 6 V: ~0.8 kg*cm de bloqueo, ~200 rpm sin carga.
# Verificar con el motor real (medir rpm sin carga y corriente de bloqueo).
# --------------------------------------------------------------------------- #
V_BATERIA = 7.4            # V  (LiPo 2S; si se usa pila 9V, cae mucho bajo carga -> NO recomendado)
CAIDA_L298N = 1.8          # V  (transistores bipolares del L298N: ~1.4-2 V de caida total)
V_MAX_MOTOR = V_BATERIA - CAIDA_L298N
V_NOM = 6.0                # V  a la que se especifican los datos del motor
TAU_STALL_NOM = 0.078      # N*m de bloqueo @ V_NOM (0.8 kg*cm)
W_NOLOAD_NOM = 20.9        # rad/s sin carga @ V_NOM (200 rpm)
ZONA_MUERTA_PWM = 0.06     # fraccion de PWM por debajo de la cual la caja de engranes no arranca
RAMPA_ZONA_MUERTA = 0.05   # |u| a partir del cual se suma el offset completo (compensacion suave)
VEL_RUEDA_MAX = W_NOLOAD_NOM * V_MAX_MOTOR / V_NOM   # rad/s maximo fisico
TORQUE_MAX = 0.15          # N*m: limite de seguridad del drive en el USD (> torque de bloqueo real)

# --------------------------------------------------------------------------- #
# MPU6050 (ruido tipico tras calibracion de offsets)
# --------------------------------------------------------------------------- #
GYRO_RUIDO = 0.003         # rad/s (desv. estandar por muestra)
GYRO_SESGO_MAX = 0.005     # rad/s de sesgo residual tras calibrar (aleatorio por episodio)
ACC_RUIDO = 0.04           # m/s^2 (desv. estandar por muestra)
FILTRO_ALFA = 0.98         # filtro complementario: peso del giroscopio

FISICA_HZ = 240
CONTROL_HZ = 240           # lazo del ESP32: leer IMU -> filtro -> control -> PWM (240 Hz da +50% de margen ante empujones vs 120 Hz)
ANGULO_CAIDA = 0.35        # rad (~20 grados): se considera caido (el chasis toca el piso a ~24)
