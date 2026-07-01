"""
============================================================
mujocoSimulation.py — Motor de Simulación MuJoCo (Gemelo Digital)
Manipulador Robótico Niryo Ned2
------------------------------------------------------------
Tarea N°2: ELE4001 – Robótica
Escuela de Ingeniería, Universidad de O'Higgins
------------------------------------------------------------
FUNCIÓN: Abre el visor 3D del robot y actualiza su postura
         en tiempo real leyendo el archivo cmd_joints.txt.
         Debe ejecutarse en una terminal separada, ANTES de
         lanzar cualquier panel de control (pickandplaceSim,
         pickandplaceReal, justsim, sim2realSliders).
============================================================
"""

import mujoco
import mujoco.viewer
import time
import os

# ─────────────────────────────────────────────────────────
# ARCHIVO IPC (Inter-Process Communication)
# pickandplaceSim.py escribe aquí → este script lo lee
# ─────────────────────────────────────────────────────────
FILENAME = "cmd_joints.txt"

# Crear el archivo con posición de reposo si no existe todavía
# Formato: J1,J2,J3,J4,J5,J6,Gripper  (todos en radianes)
if not os.path.exists(FILENAME):
    with open(FILENAME, "w") as f:
        f.write("0.0,0.506145,-0.872665,0.0,0.0,0.0,0.020")

# ─────────────────────────────────────────────────────────
# CARGAR MODELO MUJOCO
# ─────────────────────────────────────────────────────────
# Carga el XML directamente con soporte UTF-8 nativo
modelo = mujoco.MjModel.from_xml_path("niryo.xml")
datos  = mujoco.MjData(modelo)

print("─" * 55)
print(" Simulacion MuJoCo  Niryo Ned2 | Apilamiento Genetico")
print(" Escena cargada:")
print("   [A] Zona Adenina   izquierda-frente (-0.32, 0.16)")
print("   [T] Zona Timina    derecha-frente   ( 0.32, 0.16)")
print("   [C] Zona Citosina  izquierda-atras  (-0.28,-0.12)")
print("   [G] Zona Guanina   derecha-atras    ( 0.28,-0.12)")
print("   [ ] STACK           frente-bajo      ( 0.00,-0.33)")
print("   [ ] OUTPUT          frente-alto      ( 0.00, 0.42)")
print(" Leyendo: " + FILENAME)
print(" Abre el panel de control en OTRA terminal.")
print("─" * 55)

# ─────────────────────────────────────────────────────────
# VISOR 3D PASIVO
# ─────────────────────────────────────────────────────────
with mujoco.viewer.launch_passive(modelo, datos) as visor:

    # ✏️ MODIFICAR — Posición de la cámara del visor 3D
    # Ajustar para encuadrar mejor tu distribución real en el laboratorio
    visor.cam.distance  = 2.0             # Distancia (m) — alejar para ver todas las zonas
    visor.cam.lookat    = [0.0, 0.04, 0.10]  # Punto focal [X, Y, Z] — centrado en la escena
    visor.cam.elevation = -32             # Elevación (°) — negativo = mirar hacia abajo
    visor.cam.azimuth   = 140             # Azimut (°) — rotación horizontal de la cámara

    # ─────────────────────────────────────────────────────
    # BUCLE PRINCIPAL DE SIMULACIÓN
    # Lee cmd_joints.txt en cada iteración y actualiza
    # las articulaciones del robot en el visor 3D
    # ─────────────────────────────────────────────────────
    while visor.is_running():
        inicio_paso = time.time()

        try:
            # Leer la postura actual desde el archivo IPC
            with open(FILENAME, "r") as f:
                linea = f.read().strip()

            if linea:
                valores = [float(x) for x in linea.split(",")]

                if len(valores) == 7:
                    # Actualizar las 6 articulaciones del brazo (índices 0–5)
                    datos.qpos[0] = valores[0]  # J1 — Rotación base
                    datos.qpos[1] = valores[1]  # J2 — Hombro
                    datos.qpos[2] = valores[2]  # J3 — Codo
                    datos.qpos[3] = valores[3]  # J4 — Muñeca 1
                    datos.qpos[4] = valores[4]  # J5 — Muñeca 2
                    datos.qpos[5] = valores[5]  # J6 — Efector

                    # Leer y asignar el gripper (7° valor) a ambos dedos
                    val_gripper = valores[6]
                    datos.qpos[6] = val_gripper  # Dedo izquierdo
                    datos.qpos[7] = val_gripper  # Dedo derecho

        except Exception:
            # Error de lectura (archivo ocupado por escritura) → ignorar y continuar
            pass

        # Avanzar un paso de la física de MuJoCo
        mujoco.mj_step(modelo, datos)

        # Sincronizar el visor con el estado actualizado
        visor.sync()

        # ✏️ MODIFICAR — Velocidad del bucle de simulación
        # model.opt.timestep está definido en el XML (por defecto 0.002 s = 500 Hz)
        tiempo_restante = modelo.opt.timestep - (time.time() - inicio_paso)
        if tiempo_restante > 0:
            time.sleep(tiempo_restante)