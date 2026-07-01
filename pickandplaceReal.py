"""
============================================================
pickandplaceReal.py — Rutina de Apilamiento Genético (ADN)
Manipulador Robótico Niryo Ned2 | Robot Real + Simulación MuJoCo
------------------------------------------------------------
Tarea N°2: ELE4001 – Robótica
Escuela de Ingeniería, Universidad de O'Higgins
------------------------------------------------------------
MODO: Robot real sincronizado con gemelo digital MuJoCo
USO:  Ejecutar junto con mujocoSimulation.py en otra terminal
      Conectar PC al hotspot del robot (Password: niryorobot)
------------------------------------------------------------
RUTINA: Apilamiento Genético del ADN
  Paso 1 → Tomar Adenina (A) y depositar en STACK
  Paso 2 → Tomar Timina   (T) y depositar en STACK → PAR A-T
  Paso 3 → Trasladar par A-T a zona OUTPUT (Nivel 1)
  Paso 4 → Tomar Citosina (C) y depositar en STACK
  Paso 5 → Tomar Guanina  (G) y depositar en STACK → PAR C-G
  Paso 6 → Trasladar par C-G a zona OUTPUT (Nivel 2, sobre A-T)
  Paso 7 → Retorno a posición HOME
------------------------------------------------------------
SEGURIDAD: Si el robot real no se conecta, el script entra
           automáticamente en modo simulación (sin movimiento físico).
============================================================
"""

import tkinter as tk
from tkinter import ttk
import numpy as np
import os
from pyniryo import *

# =============================================================
# 1. CONEXIÓN Y CONFIGURACIÓN DEL ROBOT REAL
# =============================================================

# ✏️ MODIFICAR — IP del robot Niryo Ned2 (por defecto en modo hotspot)
ROBOT_IP = "10.10.10.10"

# Archivo de comunicación entre procesos con MuJoCo (gemelo digital)
FILENAME = "cmd_joints.txt"

# ✏️ MODIFICAR — Pose de respaldo si el robot no está encendido
# Se usa para inicializar la interfaz cuando no hay conexión física
POSE_RESPALDO_DEG = [0, 29, -72, 0, 0, 0]

# --- Intento de conexión con el robot físico ---
try:
    print(f"[INFO] Conectando con Niryo Ned2 en {ROBOT_IP}...")
    robot = NiryoRobot(ROBOT_IP)
    robot.calibrate_auto()       # Calibración automática de articulaciones
    robot.update_tool()          # Detectar la herramienta montada (gripper)
    robot.release_with_tool()    # Asegurar que el gripper inicia abierto
    robot_conectado = True
    print("[OK] Robot real conectado y calibrado correctamente.")
except Exception as e:
    print(f"[ADVERTENCIA] No se pudo conectar con el robot físico: {e}")
    print("[INFO] Ejecutando en modo SOLO SIMULACIÓN (sin movimiento físico).")
    robot_conectado = False

# =============================================================
# 2. LÍMITES DE MOVIMIENTO POR ARTICULACIÓN (en grados)
# =============================================================
# ✏️ MODIFICAR — Ajustar según los límites seguros de tu zona de trabajo
JOINT_RANGES = [
    (-175, 175),   # J1: Rotación de la base (giro izquierda/derecha)
    (-50,   30),   # J2: Hombro (adelante hacia arriba / hacia abajo)
    (-50,  120),   # J3: Codo (arriba / abajo)
    (-90,   90),   # J4: Muñeca 1 (rotación)
    (-80,   80),   # J5: Muñeca 2 (inclinación)
    (-50,   50),   # J6: Muñeca 3 (giro final del efector)
]

# Leer la pose actual del robot para inicializar la interfaz
pose_inicial_deg = list(POSE_RESPALDO_DEG)
if robot_conectado:
    try:
        joints_rad = robot.get_joints()
        pose_inicial_deg = [int(np.degrees(j)) for j in joints_rad]
        print(f"[INFO] Pose actual del robot: {pose_inicial_deg}")
    except Exception as e:
        print(f"[ADVERTENCIA] No se pudo leer la pose actual: {e}")

# =============================================================
# 3. POSICIONES DE LAS ZONAS DE TRABAJO
#    Formato: [J1, J2, J3, J4, J5, J6]  (grados)
#
# ✏️ MODIFICAR — Estos ángulos deben calibrarse en el laboratorio
#    midiendo la pose real del robot sobre cada zona física.
#
#    PROCEDIMIENTO DE CALIBRACIÓN:
#    1. Abrir sim2realSliders.py con el robot encendido
#    2. Mover el brazo con sliders hasta posicionar el gripper
#       sobre cada zona de origen/destino
#    3. Anotar los valores de J1-J6 que aparecen en la interfaz
#    4. Reemplazar los valores aproximados de abajo con los reales
#
#    DISTRIBUCIÓN VISUAL (vista desde arriba):
#
#          OUTPUT (frente)
#             [ ↑ ]
#     A [←]  ROBOT  [→] T
#     C [↙]         [↘] G
#          STACK (frente-bajo)
#
# =============================================================

# --- Posición de seguridad inicial y final ---
# ✏️ MODIFICAR — Pose HOME del robot (posición segura de inicio/término)
HOME = [0, 29, -72, 0, 0, 0]

# --- Zona ADENINA (A) — Piezas azules ---
# ✏️ MODIFICAR — Ángulos para la zona de Adenina (aprox. izquierda del robot)
ZONA_A_PRETOMA    = [150,   5, -40, 0, 0, 0]   # Aproximación: sobre la pieza (gripper abierto)
ZONA_A_TOMA       = [150, -56, -36, 0, 80, 0]   # Toma: gripper desciende hasta la pieza
ZONA_A_TRANSIT    = [150,  20, -20, 0, 0, 0]   # Altura segura con pieza agarrada

# --- Zona TIMINA (T) — Piezas rojas ---
# ✏️ MODIFICAR — Ángulos para la zona de Timina (aprox. derecha del robot)
ZONA_T_PRETOMA    = [ 30,   5, -40, 0, 0, 0]   # Aproximación: sobre la pieza
ZONA_T_TOMA       = [ 30, -56, -36, 0, 80, 0]   # Toma: gripper desciende
ZONA_T_TRANSIT    = [ 30,  20, -20, 0, 0, 0]   # Altura segura con pieza

# --- Zona CITOSINA (C) — Piezas verdes ---
# ✏️ MODIFICAR — Ángulos para la zona de Citosina (aprox. izquierda-frontal)
ZONA_C_PRETOMA    = [ -150,   5, -40, 0, 0, 0]   # Aproximación: sobre la pieza
ZONA_C_TOMA       = [ -150, -56, -36, 0, 80, 0]   # Toma: gripper desciende
ZONA_C_TRANSIT    = [ -150,  20, -20, 0, 0, 0]   # Altura segura con pieza

# --- Zona GUANINA (G) — Piezas amarillas ---
# ✏️ MODIFICAR — Ángulos para la zona de Guanina (aprox. derecha-frontal)
ZONA_G_PRETOMA    = [  -30,   5, -40, 0, 0, 0]   # Aproximación: sobre la pieza
ZONA_G_TOMA       = [  -30, -56, -36, 0, 80, 0]   # Toma: gripper desciende
ZONA_G_TRANSIT    = [  -30,  20, -20, 0, 0, 0]   # Altura segura con pieza

# --- Zona STACK (ensamblaje) — donde se forman los pares ---
# ✏️ MODIFICAR — Ángulos para la zona de ensamblaje de pares A-T y C-G
ZONA_STACK_PRETOMA     = [90, 20, -20, 0, 0, 0]   # Aproximación antes de depositar
ZONA_STACK_DEPOSITO_A  = [90,  -56, -36, 0, 80, 0]   # Depósito de la pieza A (primera)
ZONA_STACK_DEPOSITO_T  = [90,  -50, -36, 0, 80, 0]   # Depósito de T sobre A (par A-T)
ZONA_STACK_DEPOSITO_C  = [90,  -56, -36, 0, 80, 0]   # Depósito de la pieza C (primera)
ZONA_STACK_DEPOSITO_G  = [90,  -50, -36, 0, 80, 0]   # Depósito de G sobre C (par C-G)
ZONA_STACK_TOMA_PAR    = [90,  -60, -36, 0, 80, 0]   # Toma del par ensamblado para trasladar
ZONA_STACK_RETIRO      = [90,  20, -20, 0, 0, 0]   # Altura segura al salir del STACK

# --- Zona OUTPUT (salida/apilamiento final) ---
# ✏️ MODIFICAR — Ángulos para la zona de salida (donde se apila la estructura)
ZONA_OUTPUT_PRETOMA      = [-90,  20, -20, 0, 0, 0]   # Aproximación antes de depositar
ZONA_OUTPUT_NIVEL_1      = [-90, -50, -36, 0, 80, 0]   # Depósito nivel 1: par A-T (base)
ZONA_OUTPUT_NIVEL_2      = [-90, -56, -36, 0, 80, 0]   # Depósito nivel 2: par C-G (sobre A-T)
ZONA_OUTPUT_RETIRO       = [-90,  20, -20, 0, 0, 0]   # Altura segura al salir del OUTPUT

# 4. SECUENCIA COMPLETA DE APILAMIENTO GENÉTICO (ADN)
#    Formato: [J1, J2, J3, J4, J5, J6, Gripper]
#    Gripper:  0.000 = Abierto  |  0.020 = Cerrado
#
# ✏️ MODIFICAR — Reemplazar los valores de cada pose con los
#    ángulos calibrados en el laboratorio (ver sección 3 arriba)
# =============================================================
SECUENCIA = [

    # ─────────────────────────────────────────────────────────
    # FASE 0: POSICIÓN INICIAL (HOME)
    # ─────────────────────────────────────────────────────────
    {"desc": " 0. HOME — Posición inicial segura",
     "pose": HOME + [0.000]},

    # ─────────────────────────────────────────────────────────
    # FASE 1: PIEZA A (ADENINA, azul) → ZONA STACK
    # ─────────────────────────────────────────────────────────
    {"desc": " 1. Pre-toma Adenina (A) — Aproximación sobre la zona A",
     "pose": ZONA_A_PRETOMA + [0.000]},

    {"desc": " 2. Toma Adenina (A) — Descenso al nivel de la pieza",
     "pose": ZONA_A_TOMA + [0.000]},

    {"desc": " 3. Agarre Adenina (A) — Cerrar gripper",
     "pose": ZONA_A_TOMA + [0.020]},

    {"desc": " 4. Altura segura — Levantar pieza A para tránsito",
     "pose": ZONA_A_TRANSIT + [0.020]},

    {"desc": " 5. Tránsito — Moverse hacia la zona STACK",
     "pose": ZONA_STACK_RETIRO + [0.020]},

    {"desc": " 6. Pre-depósito Adenina — Aproximación sobre STACK",
     "pose": ZONA_STACK_PRETOMA + [0.020]},

    {"desc": " 7. Depósito Adenina (A) en STACK",
     "pose": ZONA_STACK_DEPOSITO_A + [0.020]},

    {"desc": " 8. Soltar Adenina (A) — Abrir gripper",
     "pose": ZONA_STACK_DEPOSITO_A + [0.000]},

    {"desc": " 9. Retiro zona STACK — Levantar brazo libre",
     "pose": ZONA_STACK_RETIRO + [0.000]},

    # ─────────────────────────────────────────────────────────
    # FASE 2: PIEZA T (TIMINA, roja) → ZONA STACK → PAR A-T
    # ─────────────────────────────────────────────────────────
    {"desc": "10. Pre-toma Timina (T) — Aproximación sobre la zona T",
     "pose": ZONA_T_PRETOMA + [0.000]},

    {"desc": "11. Toma Timina (T) — Descenso al nivel de la pieza",
     "pose": ZONA_T_TOMA + [0.000]},

    {"desc": "12. Agarre Timina (T) — Cerrar gripper",
     "pose": ZONA_T_TOMA + [0.020]},

    {"desc": "13. Altura segura — Levantar pieza T para tránsito",
     "pose": ZONA_T_TRANSIT + [0.020]},

    {"desc": "14. Tránsito — Moverse hacia la zona STACK",
     "pose": ZONA_STACK_RETIRO + [0.020]},

    {"desc": "15. Pre-depósito Timina — Aproximación sobre STACK",
     "pose": ZONA_STACK_PRETOMA + [0.020]},

    {"desc": "16. Depósito Timina (T) — Formar PAR A-T en STACK",
     "pose": ZONA_STACK_DEPOSITO_T + [0.020]},

    {"desc": "17. Soltar Timina (T) → PAR A-T formado",
     "pose": ZONA_STACK_DEPOSITO_T + [0.000]},

    {"desc": "18. Retiro zona STACK — Levantar brazo libre",
     "pose": ZONA_STACK_RETIRO + [0.000]},

    # ─────────────────────────────────────────────────────────
    # FASE 3: TRASLADAR PAR A-T → ZONA OUTPUT (Nivel 1)
    # ─────────────────────────────────────────────────────────
    {"desc": "19. Aproximación al par A-T en STACK",
     "pose": ZONA_STACK_PRETOMA + [0.000]},

    {"desc": "20. Toma del par A-T — Cerrar gripper",
     "pose": ZONA_STACK_TOMA_PAR + [0.020]},

    {"desc": "21. Altura segura — Levantar par A-T para tránsito",
     "pose": ZONA_STACK_RETIRO + [0.020]},

    {"desc": "22. Pre-depósito OUTPUT — Aproximación nivel 1",
     "pose": ZONA_OUTPUT_PRETOMA + [0.020]},

    {"desc": "23. Depósito par A-T en OUTPUT — Nivel 1 (base de la torre)",
     "pose": ZONA_OUTPUT_NIVEL_1 + [0.020]},

    {"desc": "24. Soltar par A-T en OUTPUT",
     "pose": ZONA_OUTPUT_NIVEL_1 + [0.000]},

    {"desc": "25. Retiro zona OUTPUT — Levantar brazo libre",
     "pose": ZONA_OUTPUT_RETIRO + [0.000]},

    # ─────────────────────────────────────────────────────────
    # FASE 4: PIEZA C (CITOSINA, verde) → ZONA STACK
    # ─────────────────────────────────────────────────────────
    {"desc": "26. Pre-toma Citosina (C) — Aproximación sobre la zona C",
     "pose": ZONA_C_PRETOMA + [0.000]},

    {"desc": "27. Toma Citosina (C) — Descenso al nivel de la pieza",
     "pose": ZONA_C_TOMA + [0.000]},

    {"desc": "28. Agarre Citosina (C) — Cerrar gripper",
     "pose": ZONA_C_TOMA + [0.020]},

    {"desc": "29. Altura segura — Levantar pieza C para tránsito",
     "pose": ZONA_C_TRANSIT + [0.020]},

    {"desc": "30. Tránsito — Moverse hacia la zona STACK",
     "pose": ZONA_STACK_RETIRO + [0.020]},

    {"desc": "31. Pre-depósito Citosina — Aproximación sobre STACK",
     "pose": ZONA_STACK_PRETOMA + [0.020]},

    {"desc": "32. Depósito Citosina (C) en STACK",
     "pose": ZONA_STACK_DEPOSITO_C + [0.020]},

    {"desc": "33. Soltar Citosina (C) — Abrir gripper",
     "pose": ZONA_STACK_DEPOSITO_C + [0.000]},

    {"desc": "34. Retiro zona STACK — Levantar brazo libre",
     "pose": ZONA_STACK_RETIRO + [0.000]},

    # ─────────────────────────────────────────────────────────
    # FASE 5: PIEZA G (GUANINA, amarilla) → ZONA STACK → PAR C-G
    # ─────────────────────────────────────────────────────────
    {"desc": "35. Pre-toma Guanina (G) — Aproximación sobre la zona G",
     "pose": ZONA_G_PRETOMA + [0.000]},

    {"desc": "36. Toma Guanina (G) — Descenso al nivel de la pieza",
     "pose": ZONA_G_TOMA + [0.000]},

    {"desc": "37. Agarre Guanina (G) — Cerrar gripper",
     "pose": ZONA_G_TOMA + [0.020]},

    {"desc": "38. Altura segura — Levantar pieza G para tránsito",
     "pose": ZONA_G_TRANSIT + [0.020]},

    {"desc": "39. Tránsito — Moverse hacia la zona STACK",
     "pose": ZONA_STACK_RETIRO + [0.020]},

    {"desc": "40. Pre-depósito Guanina — Aproximación sobre STACK",
     "pose": ZONA_STACK_PRETOMA + [0.020]},

    {"desc": "41. Depósito Guanina (G) — Formar PAR C-G en STACK",
     "pose": ZONA_STACK_DEPOSITO_G + [0.020]},

    {"desc": "42. Soltar Guanina (G) → PAR C-G formado",
     "pose": ZONA_STACK_DEPOSITO_G + [0.000]},

    {"desc": "43. Retiro zona STACK — Levantar brazo libre",
     "pose": ZONA_STACK_RETIRO + [0.000]},

    # ─────────────────────────────────────────────────────────
    # FASE 6: TRASLADAR PAR C-G → OUTPUT (Nivel 2, sobre A-T)
    # ─────────────────────────────────────────────────────────
    {"desc": "44. Aproximación al par C-G en STACK",
     "pose": ZONA_STACK_PRETOMA + [0.000]},

    {"desc": "45. Toma del par C-G — Cerrar gripper",
     "pose": ZONA_STACK_TOMA_PAR + [0.020]},

    {"desc": "46. Altura segura — Levantar par C-G para tránsito",
     "pose": ZONA_STACK_RETIRO + [0.020]},

    {"desc": "47. Pre-depósito OUTPUT — Aproximación nivel 2 (sobre A-T)",
     "pose": ZONA_OUTPUT_PRETOMA + [0.020]},

    {"desc": "48. Depósito par C-G en OUTPUT — Nivel 2 (apilado sobre A-T)",
     "pose": ZONA_OUTPUT_NIVEL_2 + [0.020]},

    {"desc": "49. Soltar par C-G en OUTPUT",
     "pose": ZONA_OUTPUT_NIVEL_2 + [0.000]},

    {"desc": "50. Retiro zona OUTPUT — Levantar brazo libre",
     "pose": ZONA_OUTPUT_RETIRO + [0.000]},

    # ─────────────────────────────────────────────────────────
    # FASE 7: RETORNO A HOME (medida de seguridad)
    # ─────────────────────────────────────────────────────────
    {"desc": "51. HOME FINAL — Rutina completada. Retorno a posición segura",
     "pose": HOME + [0.000]},
]

# ✏️ MODIFICAR — Número de pasos intermedios de interpolación
# Controla la VELOCIDAD y SUAVIDAD del movimiento entre poses
# Mayor valor = movimiento más lento y suave
TOTAL_SUB_PASOS = 60   # 60 pasos a 50 FPS ≈ 1.2 segundos por tramo

# ✏️ MODIFICAR — Pausa entre movimientos (en milisegundos)
# Tiempo de espera estático en cada pose para asegurar estabilidad física
PAUSA_ENTRE_POSES_MS = 500  # 500ms para el robot real (más conservador que simulación)

# =============================================================
# 5. CREACIÓN DE LA INTERFAZ GRÁFICA (Tkinter)
# =============================================================
root = tk.Tk()
root.title("Panel de Control — Apilamiento Genético ADN (Real + MuJoCo)")
root.geometry("520x700")
root.configure(bg='#1a1a2e')

estilo = ttk.Style()
estilo.configure("TLabel", foreground="white", background="#1a1a2e", font=("Arial", 11))

# Título e indicador de modo de conexión
titulo = ttk.Label(root, text="🧬 Apilamiento Genético A-T / C-G", font=("Arial", 14, "bold"))
titulo.pack(pady=8)

# Indicador visual del modo: Real o Simulación
modo_texto = "🟢 Robot REAL Conectado" if robot_conectado else "🟡 Modo SIMULACIÓN (robot desconectado)"
modo_color  = "#00FF88" if robot_conectado else "#FFCC00"
modo_lbl = ttk.Label(root, text=modo_texto, font=("Arial", 10, "bold"), foreground=modo_color)
modo_lbl.pack()

# Etiqueta de estado de la rutina
estado_lbl = ttk.Label(root,
    text="Estado: Esperando inicio de la rutina...",
    font=("Arial", 11, "italic"),
    foreground="#00FF88")
estado_lbl.pack(pady=8)

sliders      = []
label_values = []

# Variable interna del gripper (empieza abierto)
current_gripper_val = 0.000

def enviar_al_txt(*args):
    """
    Convierte las posiciones actuales de los sliders de grados a radianes
    y escribe el vector de 7 valores en el archivo cmd_joints.txt.
    MuJoCo lee este archivo en tiempo real para actualizar el visor 3D.
    """
    rad_vals = []
    for i in range(6):
        grados = sliders[i].get()
        label_values[i].config(text=f"{int(grados)}°")
        rad_vals.append(np.radians(grados))

    # Agregar valor del gripper al vector
    rad_vals.append(current_gripper_val)

    # Escribir en el archivo IPC para MuJoCo
    linea = ",".join([f"{x:.6f}" for x in rad_vals])
    try:
        with open(FILENAME, "w") as f:
            f.write(linea)
    except Exception as e:
        print(f"[ERROR] No se pudo escribir en {FILENAME}: {e}")

# =============================================================
# 6. MOTOR DE INTERPOLACIÓN SUAVE CON SINCRONIZACIÓN REAL
#    Genera movimientos fluidos en la simulación y luego ejecuta
#    el movimiento físico en el robot real al llegar a cada pose
# =============================================================
paso_actual       = 0
sub_paso_actual   = 0
pose_inicio_tramo = []

def interpolar_movimiento():
    """
    Motor de interpolación principal.
    Ejecuta la secuencia genética de forma suave en la simulación
    y al completar cada tramo, envía el comando al robot físico.
    """
    global sub_paso_actual, paso_actual, pose_inicio_tramo, current_gripper_val

    # Verificar si la secuencia ha terminado
    if paso_actual >= len(SECUENCIA):
        estado_lbl.config(
            text="✅ Rutina de Apilamiento Genético completada con éxito",
            foreground="#00FF88")
        btn_iniciar.config(state="normal")
        btn_cerrar_gripper.config(state="normal")
        btn_abrir_gripper.config(state="normal")
        btn_enviar_manual.config(state="normal")
        return

    pose_objetivo = SECUENCIA[paso_actual]["pose"]

    # Al iniciar un nuevo tramo: capturar la pose inicial
    if sub_paso_actual == 0:
        pose_inicio_tramo = [sliders[i].get() for i in range(6)] + [current_gripper_val]
        estado_lbl.config(
            text=f"▶ Ejecutando: {SECUENCIA[paso_actual]['desc']}",
            foreground="#FFCC00")

    # Calcular progreso del tramo: valor entre 0.0 y 1.0
    t = sub_paso_actual / TOTAL_SUB_PASOS

    # Interpolación lineal (lerp) de los 6 ejes
    for i in range(6):
        val_interp = pose_inicio_tramo[i] + (pose_objetivo[i] - pose_inicio_tramo[i]) * t
        sliders[i].set(val_interp)

    # Interpolación del gripper
    current_gripper_val = (
        pose_inicio_tramo[6] +
        (pose_objetivo[6] - pose_inicio_tramo[6]) * t
    )

    # Actualizar indicador visual del gripper
    if current_gripper_val >= 0.015:
        val_lbl_gripper.config(text="🔴 Cerrado", foreground="#FF4444")
    else:
        val_lbl_gripper.config(text="🟢 Abierto", foreground="#44FF44")

    enviar_al_txt()
    sub_paso_actual += 1

    if sub_paso_actual <= TOTAL_SUB_PASOS:
        # Continuar interpolando — llamada cada 20 ms (≈ 50 FPS)
        root.after(20, interpolar_movimiento)
    else:
        # ─────────────────────────────────────────────────────
        # Tránsito visual completado → EJECUTAR EN ROBOT REAL
        # ─────────────────────────────────────────────────────
        if robot_conectado:
            try:
                # Enviar ángulos al robot físico (radianes, orden nativo)
                joints_rad_reales = [np.radians(pose_objetivo[i]) for i in range(6)]
                robot.move_joints(joints_rad_reales)

                # Controlar la herramienta física según el estado del gripper
                if pose_objetivo[6] >= 0.015:
                    robot.grasp_with_tool()    # Cerrar gripper físico
                else:
                    robot.release_with_tool()  # Abrir gripper físico

            except Exception as e:
                print(f"[ERROR] Error al ejecutar tramo {paso_actual} en robot real: {e}")

        sub_paso_actual = 0
        paso_actual    += 1
        # ✏️ MODIFICAR — Pausa antes del siguiente tramo (ver PAUSA_ENTRE_POSES_MS)
        root.after(PAUSA_ENTRE_POSES_MS, interpolar_movimiento)

def iniciar_rutina():
    """Inicia la rutina de apilamiento genético desde el paso 0."""
    global paso_actual, sub_paso_actual
    btn_iniciar.config(state="disabled")
    btn_cerrar_gripper.config(state="disabled")
    btn_abrir_gripper.config(state="disabled")
    btn_enviar_manual.config(state="disabled")

    paso_actual     = 0
    sub_paso_actual = 0
    interpolar_movimiento()

# =============================================================
# 7. CREACIÓN DE SLIDERS PARA LOS 6 EJES
# =============================================================
nombres_joints = ["Junta 1 (Base)", "Junta 2 (Hombro)", "Junta 3 (Codo)",
                  "Junta 4 (Muñeca 1)", "Junta 5 (Muñeca 2)", "Junta 6 (Efector)"]

for i in range(6):
    frame = tk.Frame(root, bg='#1a1a2e', pady=4)
    frame.pack(fill='x', padx=20)

    etq = ttk.Label(frame, text=nombres_joints[i], width=18, anchor="w")
    etq.pack(side='left')

    slider = tk.Scale(
        frame,
        from_=JOINT_RANGES[i][0],
        to=JOINT_RANGES[i][1],
        orient='horizontal',
        bg='#16213e', fg='white',
        highlightbackground='#1a1a2e',
        troughcolor='#0f3460',
        activebackground='#e94560',
        command=enviar_al_txt,
        resolution=0.1
    )
    slider.set(pose_inicial_deg[i])  # Inicializar con la pose actual del robot
    slider.pack(side='left', fill='x', expand=True, padx=10)
    sliders.append(slider)

    val_etq = ttk.Label(frame, text=f"{pose_inicial_deg[i]}°", width=7)
    val_etq.pack(side='right')
    label_values.append(val_etq)

# =============================================================
# 8. PANEL DE CONTROL MANUAL DEL GRIPPER
# =============================================================
frame_gripper = tk.Frame(root, bg='#1a1a2e', pady=10)
frame_gripper.pack(fill='x', padx=20)

ttk.Label(frame_gripper, text="Gripper:", width=10).pack(side='left')

def cerrar_gripper_manual():
    """Cierra el gripper manualmente en el robot físico y en la simulación."""
    global current_gripper_val
    if robot_conectado:
        try:
            robot.grasp_with_tool()
            print("[OK] Gripper físico: Cerrado.")
        except Exception as e:
            print(f"[ERROR] Error al cerrar el gripper: {e}")
    current_gripper_val = 0.020
    val_lbl_gripper.config(text="🔴 Cerrado", foreground="#FF4444")
    enviar_al_txt()

def abrir_gripper_manual():
    """Abre el gripper manualmente en el robot físico y en la simulación."""
    global current_gripper_val
    if robot_conectado:
        try:
            robot.release_with_tool()
            print("[OK] Gripper físico: Abierto.")
        except Exception as e:
            print(f"[ERROR] Error al abrir el gripper: {e}")
    current_gripper_val = 0.000
    val_lbl_gripper.config(text="🟢 Abierto", foreground="#44FF44")
    enviar_al_txt()

btn_cerrar_gripper = tk.Button(
    frame_gripper, text="Cerrar Gripper", width=14,
    bg="#c0392b", fg="white", activebackground="#922b21",
    highlightbackground='#1a1a2e', command=cerrar_gripper_manual)
btn_cerrar_gripper.pack(side='left', padx=5, expand=True, fill='x')

btn_abrir_gripper = tk.Button(
    frame_gripper, text="Abrir Gripper", width=14,
    bg="#27ae60", fg="white", activebackground="#1e8449",
    highlightbackground='#1a1a2e', command=abrir_gripper_manual)
btn_abrir_gripper.pack(side='left', padx=5, expand=True, fill='x')

val_lbl_gripper = ttk.Label(frame_gripper, text="🟢 Abierto",
                             width=12, anchor="center", foreground="#44FF44")
val_lbl_gripper.pack(side='right', padx=5)

# =============================================================
# 9. BOTONES DE ACCIÓN COMPLEMENTARIOS
# =============================================================
frame_botones = tk.Frame(root, bg='#1a1a2e', pady=8)
frame_botones.pack()

def mover_robot_manual():
    """
    Toma la configuración actual de los sliders y la envía
    directamente al robot físico (movimiento manual de prueba).
    Útil para verificar poses durante la calibración.
    """
    if robot_conectado:
        try:
            joints_rad = [np.radians(slider.get()) for slider in sliders]
            robot.move_joints(joints_rad)
            print("[OK] Robot movido manualmente a la pose de los sliders.")
        except Exception as e:
            print(f"[ERROR] Error al mover manualmente: {e}")
    else:
        print("[INFO] Modo simulación: solo se actualiza el visor MuJoCo.")
    enviar_al_txt()

btn_enviar_manual = tk.Button(
    frame_botones,
    text="📡 Enviar Sliders al Robot Real",
    width=28,
    bg="#2980b9", fg="white",
    activebackground="#1a5276",
    highlightbackground='#1a1a2e',
    command=mover_robot_manual)
btn_enviar_manual.pack(pady=4)

# =============================================================
# 10. BOTÓN PRINCIPAL: INICIAR RUTINA GENÉTICA
# =============================================================
btn_iniciar = tk.Button(
    root,
    text="🧬 INICIAR APILAMIENTO GENÉTICO",
    font=("Arial", 12, "bold"),
    bg="#e94560", fg="white",
    activebackground="#c0392b", activeforeground="white",
    bd=0, padx=10, pady=12,
    command=iniciar_rutina)
btn_iniciar.pack(pady=12)

# Leyenda informativa
leyenda = ttk.Label(root,
    text="ADN: Adenina (A) — Timina (T)  |  Citosina (C) — Guanina (G)",
    font=("Arial", 9, "italic"),
    foreground="#888888")
leyenda.pack()

# =============================================================
# 11. CIERRE SEGURO DE LA APLICACIÓN
# =============================================================
def al_cerrar():
    """
    Cierra la conexión con el robot antes de destruir la ventana.
    Medida de seguridad para evitar que el robot quede en estado indefinido.
    """
    if robot_conectado:
        robot.close_connection()
        print("[INFO] Conexión con el robot cerrada correctamente.")
    root.destroy()

root.protocol("WM_DELETE_WINDOW", al_cerrar)

# Escribir la configuración inicial en el archivo IPC al arrancar
enviar_al_txt()

# Iniciar el bucle principal de la interfaz gráfica
root.mainloop()