# Nivel 2 — Ejemplo: balancín autoequilibrado (TWIP) en Isaac Sim

Robot de dos ruedas que se mantiene vertical por sí solo (TWIP: *Two-Wheeled Inverted Pendulum*), simulado en Isaac Sim con el mismo control que correría en un microcontrolador real (ESP32). Sirve como ejemplo completo de: importar un robot desde URDF, armar un ambiente, y controlarlo con un lazo de control clásico (LQR) antes de pasar a aprendizaje por refuerzo.

Este nivel asume que ya completaste el [Nivel 1 — Instalación](../nivel-1-instalacion.md) y tienes el entorno `env_isaaclab` funcionando.

## Hardware simulado (y real, si lo construyes)

- 2 motores TT amarillos 1:48, **sin encoder** (no se mide la velocidad de la rueda, se estima)
- Puente H L298N (PWM + dirección)
- MPU6050 como único sensor (acelerómetro + giroscopio)
- ESP32 como controlador

**Objetivo del control:** mantenerse vertical ante cualquier perturbación. No importa dónde termine el robot — no hay que volver a un punto fijo, solo no caerse.

## Contenido de esta carpeta

| Archivo | Qué hace |
|---|---|
| `urdf/self_balancing_robot.urdf` | Descripción del robot: chasis, ruedas, juntas y mallas |
| `urdf/meshes/*.stl` | Las 3 mallas 3D del chasis (base, placa media, placa superior) que usa el URDF |
| `balancin_params.py` | Parámetros compartidos: geometría, motor TT, batería, L298N, ruido del MPU6050, frecuencia del lazo |
| `hardware_sim.py` | Modelos de hardware en numpy: `MotorTT` (PWM → torque, con back-EMF y zona muerta), `MPU6050` (acelerómetro/giroscopio con ruido) y `FiltroComplementario` |
| `calcular_lqr.py` | Lee masas, centro de masa e inercias del URDF, arma el modelo linealizado y calcula el control LQR + observador de Kalman |
| `convertir_balancin.py` | Convierte el URDF a USD (importable en Isaac Sim), fusiona las juntas fijas y deja el chasis como un solo cuerpo rígido |
| `generar_ambiente_balancin.py` | Crea el ambiente: piso con fricción, cuadrícula visual, arena con bordes, luces, y coloca el balancín de pie en el centro |
| `probar_balancin.py` | Abre el ambiente ya armado y equilibra el robot con el control LQR (línea base antes de usar RL) |

## Paso a paso: de URDF a simulación controlada

### 1. Convertir el URDF a USD

```powershell
D:\nvidia\env_isaaclab\Scripts\python.exe convertir_balancin.py
```

Toma `urdf/self_balancing_robot.urdf`, resuelve las rutas de las mallas, elimina juntas vacías y genera un USD con la base en modo *free-floating* (puede moverse libremente) y las ruedas en modo torque. El USD queda en una subcarpeta `balancin_usd/`.

### 2. Generar el ambiente

```powershell
D:\nvidia\env_isaaclab\Scripts\python.exe generar_ambiente_balancin.py
```

Genera `AMBIENTE_BALANCIN.usd`: un piso de 4×4 m con fricción, una arena de 3×3 m con bordes, luces, y el robot ya parado en el centro.

### 3. Correr la simulación con control activo

```powershell
D:\nvidia\env_isaaclab\Scripts\python.exe probar_balancin.py
```

Esto abre la ventana de Isaac Sim con el robot de pie. El script corre, a 240 Hz (igual que en el ESP32 real), el lazo:

1. Lee el MPU6050 simulado → filtro complementario → ángulo de inclinación y su velocidad.
2. Un observador de Kalman corrige su estimación del estado (velocidad de rueda, ángulo, velocidad angular) usando el IMU.
3. El control LQR calcula `u = -K·x` y lo convierte en PWM para el motor (con compensación de zona muerta).
4. El modelo del motor TT convierte ese PWM en torque real, considerando el back-EMF.

**Teclas dentro de la simulación:**

| Tecla | Acción |
|---|---|
| `C` | Activar / desactivar el control (sin control, el robot se cae en ~0.25 s) |
| `P` | Pausar |
| `R` | Reiniciar |
| `W` / `S` | Empujar el robot hacia adelante / atrás, para probar su estabilidad |

> Si solo quieres volver a correr la simulación (ya con el USD generado antes), puedes saltarte los pasos 1 y 2 y ejecutar directamente `probar_balancin.py`.

### Importante: cuaterniones

Isaac Sim directo (y `hardware_sim.py`) usa el orden de cuaterniones **(w, x, y, z)**. Si mezclas este orden con el de Isaac Lab (que usa (x, y, z, w) — ver Nivel 3), el robot aparece boca abajo o "flotando" sobre sus placas.

## Resultados de referencia (headless, URDF `self_balancing_robot.urdf`, 240 Hz)

Masa total del robot: 295.8 g (chasis 225.8 g, ruedas 35 g c/u). Ángulo de equilibrio calculado: **−0.96°**.

| Escenario | Resultado |
|---|---|
| Sin control | Cae en ~0.23 s, queda apoyado en la placa superior |
| De pie, en reposo | Se estabiliza en su ángulo de equilibrio, PWM máximo ~14 % |
| Empujón 0.4 m/s | Se mantiene de pie, inclinación máxima 7° |
| Empujón 0.6 m/s | Se mantiene de pie, inclinación máxima 15° |
| Empujón 0.8 m/s | Se cae — límite físico del motor TT (no llega a la velocidad necesaria) |

## Siguiente nivel

El Nivel 3 (próximamente) toma este mismo robot y lo lleva a **Isaac Lab**, para entrenar la política de control con aprendizaje por refuerzo en lugar de LQR fijo.
