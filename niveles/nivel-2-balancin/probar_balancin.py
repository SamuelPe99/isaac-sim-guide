"""Abre AMBIENTE_BALANCIN.usd y equilibra el balancin con el hardware REAL simulado:
motores TT sin encoder + L298N + MPU6050 (linea base clasica antes de la politica de RL).

Uso:
    D:\\nvidia\\env_isaaclab\\Scripts\\python.exe D:\\nvidia\\Modelos\\balancin\\probar_balancin.py
    D:\\nvidia\\env_isaaclab\\Scripts\\python.exe D:\\nvidia\\Modelos\\balancin\\probar_balancin.py --sin-control      (prueba de caida libre)
    D:\\nvidia\\env_isaaclab\\Scripts\\python.exe D:\\nvidia\\Modelos\\balancin\\probar_balancin.py --headless --segundos 10
    D:\\nvidia\\env_isaaclab\\Scripts\\python.exe D:\\nvidia\\Modelos\\balancin\\probar_balancin.py --headless --segundos 6 --empujon-en 2

Controles (ventana):
    C        -> activar / desactivar el controlador
    P        -> empujon (perturbacion) hacia adelante
    R        -> reiniciar (robot de pie en el centro con una inclinacion inicial)
    W / S    -> pedir avanzar / retroceder
    ESC      -> salir

Lo que ve el controlador (igual que el ESP32):
    acelerometro + giroscopio del MPU6050 (con ruido y sesgo) -> filtro complementario
    -> pitch y velocidad de pitch.  NO hay encoders: la velocidad de rueda se ESTIMA.
Accion: PWM [-1, 1] al L298N. El torque real lo calcula el modelo del motor TT
(incluye fuerza contraelectromotriz y zona muerta), en cada paso de fisica.
"""

import argparse
import math
import os
import sys

parser = argparse.ArgumentParser()
parser.add_argument("--headless", action="store_true")
parser.add_argument("--sin-control", action="store_true", help="PWM = 0: el robot debe caer")
parser.add_argument("--segundos", type=float, default=0.0, help="cierra tras N s de simulacion (0 = infinito)")
parser.add_argument("--empujon-en", type=float, default=0.0, help="aplica un empujon a los N s (0 = no)")
parser.add_argument("--empujon-vel", type=float, default=0.25, help="velocidad del empujon en m/s (negativo = hacia atras)")
parser.add_argument("--inclinacion", type=float, default=5.0, help="inclinacion inicial en grados")
parser.add_argument("--sin-hud", action="store_true", help="no muestra el panel de angulos")
parser.add_argument("--semilla", type=int, default=0, help="semilla del ruido del IMU")
args = parser.parse_args()

from isaacsim import SimulationApp  # noqa: E402

simulation_app = SimulationApp({"headless": args.headless})

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, AQUI)

import numpy as np  # noqa: E402
import isaacsim.core.experimental.utils.app as app_utils  # noqa: E402
import isaacsim.core.experimental.utils.stage as stage_utils  # noqa: E402
from isaacsim.core.experimental.prims import Articulation  # noqa: E402
from isaacsim.core.simulation_manager import SimulationEvent, SimulationManager  # noqa: E402

import balancin_params as P  # noqa: E402
from calcular_lqr import THETA_EQ, _F as FISICA_URDF, Controlador  # noqa: E402
from hardware_sim import MPU6050, FiltroComplementario, MotorTT  # noqa: E402

AMBIENTE_USD = os.path.join(AQUI, "AMBIENTE_BALANCIN.usd")
V_PEDIDA = 6.0  # rad/s de rueda con W/S (~0.2 m/s)


def a_np(x):
    return np.asarray(x.numpy() if hasattr(x, "numpy") else x)


def pitch_real(q):
    w, x, y, z = q
    return math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x))))


def euler_real(q):
    """(roll, pitch, yaw) en rad del cuaternion wxyz. Pitch > 0 = inclinado hacia adelante."""
    w, x, y, z = q
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch_real(q), yaw


def quat_pitch(ang):
    return np.array([math.cos(ang / 2), 0.0, math.sin(ang / 2), 0.0])


ok, stage = stage_utils.open_stage(AMBIENTE_USD)
if not ok:
    raise RuntimeError(f"No se pudo abrir {AMBIENTE_USD}. Corre primero generar_ambiente_balancin.py")

robot = Articulation(P.ARTICULACION)
SimulationManager.setup_simulation(dt=1.0 / P.FISICA_HZ, device="cpu")
SimulationManager.get_physics_scenes()[0].set_enabled_gpu_dynamics(False)

app_utils.play()
app_utils.update_app(steps=2)

ruedas = a_np(robot.get_dof_indices(P.JUNTAS_RUEDAS)).astype(int).tolist()
print("DOFs:", robot.dof_names, "-> ruedas", ruedas)

# ---- hardware simulado + controlador del ESP32 ----
dt_ctrl = 1.0 / P.CONTROL_HZ
pasos_ctrl = max(1, P.FISICA_HZ // P.CONTROL_HZ)
rng = np.random.default_rng(args.semilla)
motor = MotorTT()
imu = MPU6050(dt_ctrl, rng, com_local=FISICA_URDF["COM"])   # PhysX entrega velocidades del COM
filtro = FiltroComplementario(dt_ctrl)
ctrl = Controlador()

estado = {"control": not args.sin_control, "reset": False, "empujon": False, "avance": 0}


def reiniciar(incl_grados):
    robot.set_world_poses(
        positions=np.array([[0.0, 0.0, P.ALTURA_INICIAL]]),
        orientations=quat_pitch(math.radians(incl_grados))[None, :],
    )
    robot.set_velocities(np.zeros((1, 3)), np.zeros((1, 3)))
    robot.set_dof_positions(np.zeros((1, 2)), dof_indices=ruedas)
    robot.set_dof_velocities(np.zeros((1, 2)), dof_indices=ruedas)
    robot.set_dof_efforts(np.zeros((1, 2)), dof_indices=ruedas)
    imu.reiniciar()
    filtro.reiniciar()
    ctrl.reiniciar()


if not args.headless:
    import carb
    import omni.appwindow

    def _on_key(event, *a, **k):
        K = carb.input.KeyboardInput
        if event.type == carb.input.KeyboardEventType.KEY_PRESS:
            if event.input == K.C:
                estado["control"] = not estado["control"]
                print("Controlador:", "ON" if estado["control"] else "OFF")
            elif event.input == K.R:
                estado["reset"] = True
            elif event.input == K.P:
                estado["empujon"] = True
            elif event.input == K.W:
                estado["avance"] = 1
            elif event.input == K.S:
                estado["avance"] = -1
        elif event.type == carb.input.KeyboardEventType.KEY_RELEASE and event.input in (K.W, K.S):
            estado["avance"] = 0
        return True

    input_iface = carb.input.acquire_input_interface()
    keyboard = omni.appwindow.get_default_app_window().get_keyboard()
    sub = input_iface.subscribe_to_keyboard_events(keyboard, _on_key)
    print("=" * 64)
    print(" C control on/off | P empujon | R reiniciar | W/S avanzar | ESC salir")
    print("=" * 64)

reiniciar(args.inclinacion)

hud = None
if not args.headless and not args.sin_hud:
    from hud_balancin import HUD
    hud = HUD()

log_cada = P.FISICA_HZ // 4
sim = {"paso": 0, "pwm": 0.0, "caido": False, "caido_rep": False, "pitch": 0.0,
       "pitch_est": 0.0, "fin": False, "x_max": 0.0, "dpwm": 0.0, "n_ctrl": 0, "pitch_max": 0.0, "pwm_max": 0.0,
       "roll": 0.0, "yaw": 0.0, "gyro_y": 0.0, "rueda_i": 0.0, "rueda_d": 0.0, "x": 0.0, "y": 0.0}


def paso_fisica(dt, contexto):
    """Se ejecuta ANTES de cada paso de fisica (FISICA_HZ exactos, sin importar el render)."""
    sim["paso"] += 1
    paso = sim["paso"]
    t = paso / P.FISICA_HZ

    if args.empujon_en and paso == int(args.empujon_en * P.FISICA_HZ):
        estado["empujon"] = True
        print(f"[t={t:6.2f}s] EMPUJON {args.empujon_vel:+.2f} m/s")
    if estado["reset"]:
        estado["reset"] = False
        reiniciar(args.inclinacion)
        sim.update(pwm=0.0, caido=False, caido_rep=False)
        return
    if estado["empujon"]:
        estado["empujon"] = False
        lin, ang = robot.get_velocities()
        lin = a_np(lin).copy()
        lin[0, 0] += args.empujon_vel
        robot.set_velocities(lin, a_np(ang))

    # ---- estado REAL (solo para la fisica del motor, el registro y detectar caida) ----
    pos, q = robot.get_world_poses()
    q = a_np(q)[0]
    v_mundo, w_mundo = (a_np(v)[0] for v in robot.get_velocities())
    w_juntas = a_np(robot.get_dof_velocities(dof_indices=ruedas))[0]
    roll, pitch, yaw = euler_real(q)
    pos_juntas = a_np(robot.get_dof_positions(dof_indices=ruedas))[0]
    sim.update(pitch=pitch, roll=roll, yaw=yaw, rueda_i=float(pos_juntas[0]), rueda_d=float(pos_juntas[1]),
               x=float(a_np(pos)[0][0]), y=float(a_np(pos)[0][1]))
    if t > 1.0:
        sim["pitch_max"] = max(sim["pitch_max"], abs(pitch))
        sim["pwm_max"] = max(sim["pwm_max"], abs(sim["pwm"]))
    caido = abs(pitch) > P.ANGULO_CAIDA
    sim["caido"] = caido
    if caido and not sim["caido_rep"]:
        print(f"[t={t:6.2f}s] CAIDO (pitch={math.degrees(pitch):.1f} deg). R para reiniciar.")
        sim["caido_rep"] = True

    # ---- ESP32: cada 1/CONTROL_HZ lee el IMU, filtra y calcula el PWM ----
    if paso % pasos_ctrl == 0:
        acc, gyro = imu.leer(q, v_mundo, w_mundo)
        pitch_est, gyro_y = filtro.actualizar(acc, gyro)
        sim["pitch_est"] = pitch_est
        sim["gyro_y"] = float(gyro_y)
        if estado["control"] and abs(pitch_est) < P.ANGULO_CAIDA:
            u = ctrl.paso(pitch_est, gyro_y, V_PEDIDA * estado["avance"])
            pwm = MotorTT.compensar_zona_muerta(u)
            sim["dpwm"] += abs(pwm - sim["pwm"])      # mide vibracion (cambios de PWM entre muestras)
            sim["n_ctrl"] += 1
            sim["pwm"] = pwm
        else:
            ctrl.reiniciar()
            sim["pwm"] = 0.0

    # ---- L298N + motor TT: PWM -> torque (con back-EMF), en cada paso de fisica ----
    torque = np.clip(motor.torque([sim["pwm"]] * 2, w_juntas), -P.TORQUE_MAX, P.TORQUE_MAX)
    robot.set_dof_efforts(torque[None, :], dof_indices=ruedas)

    x = float(a_np(pos)[0][0])
    sim["x_max"] = max(sim["x_max"], abs(x))
    if paso % log_cada == 0:
        w_abs = float(w_juntas.mean()) + float(w_mundo @ np.array([0, 1, 0]))
        print(f"t={t:6.2f}s pitch real={math.degrees(pitch):6.2f} est={math.degrees(sim['pitch_est']):6.2f} deg  "
              f"PWM={sim['pwm']:+.2f}  torque={torque[0]:+.3f} N*m  "
              f"rueda real={w_abs:+6.2f} est={ctrl.x[0]:+6.2f} rad/s  x={x:+.3f} m")
    if args.segundos and t >= args.segundos:
        sim["fin"] = True


cb_id = SimulationManager.register_callback(paso_fisica, event=SimulationEvent.PHYSICS_PRE_STEP)

try:
    while simulation_app.is_running() and not sim["fin"]:
        simulation_app.update()
        if hud is not None:
            hud.actualizar({**sim, "theta_eq": THETA_EQ, "control": estado["control"]})
    if sim["fin"]:
        print("RESULTADO:", "CAIDO" if sim["caido"] else "DE PIE",
              f"pitch_final={math.degrees(sim['pitch']):.2f} deg  pitch_max={math.degrees(sim['pitch_max']):.1f} deg  "
              f"pwm_max={sim['pwm_max']:.2f}  deriva_max={sim['x_max']:.3f} m  "
              f"vibracion(|dPWM| medio)={sim['dpwm'] / max(1, sim['n_ctrl']):.4f}  pasos_fisica={sim['paso']}")
finally:
    SimulationManager.deregister_callback(cb_id)
    if hud is not None:
        hud.cerrar()
    if not args.headless:
        input_iface.unsubscribe_to_keyboard_events(keyboard, sub)
    app_utils.stop()
    simulation_app.close()
