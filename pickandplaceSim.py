"""
============================================================
pickandplaceSim.py — Rutina de Apilamiento Genético (ADN)
Manipulador Robótico Niryo Ned2 | Simulación MuJoCo
------------------------------------------------------------
Tarea N°2: ELE4001 – Robótica
Escuela de Ingeniería, Universidad de O'Higgins
------------------------------------------------------------
MODO: Solo simulación (sin robot físico)
USO:  Ejecutar junto con mujocoSimulation.py en otra terminal
------------------------------------------------------------
RUTINA: Apilamiento Genético del ADN
  Paso 1 → Tomar Adenina (A) y depositar en STACK
  Paso 2 → Tomar Timina   (T) y depositar en STACK → PAR A-T
  Paso 3 → Trasladar par A-T a zona OUTPUT (Nivel 1)
  Paso 4 → Tomar Citosina (C) y depositar en STACK
  Paso 5 → Tomar Guanina  (G) y depositar en STACK → PAR C-G
  Paso 6 → Trasladar par C-G a zona OUTPUT (Nivel 2, sobre A-T)
  Paso 7 → Retorno a posición HOME
============================================================
"""

import tkinter as tk
from tkinter import ttk
import numpy as np
import os

# =============================================================
# 1. CONFIGURACIÓN DEL GEMELO DIGITAL
# =============================================================
# Archivo de comunicación entre procesos (IPC)
# mujocoSimulation.py lee este archivo para actualizar el visor 3D
FILENAME = "cmd_joints.txt"

# ✏️ MODIFICAR — Límites de movimiento por articulación (en grados)
# Ajustar según los límites físicos seguros en tu zona de trabajo
# Formato: (mínimo, máximo) en grados
JOINT_RANGES = [
    (-175, 175),   # J1: Rotación de la base (giro izquierda/derecha)
    (-50,   30),   # J2: Hombro (adelante hacia arriba / hacia abajo)
    (-50,  120),   # J3: Codo (arriba / abajo)
    (-90,   90),   # J4: Muñeca 1 (rotación)
    (-80,   80),   # J5: Muñeca 2 (inclinación)
    (-50,   50),   # J6: Muñeca 3 (giro final del efector)
]

# =============================================================
# 2. POSICIONES DE LAS ZONAS DE TRABAJO
#    Formato: [J1, J2, J3, J4, J5, J6]  (grados)
#
# ✏️ MODIFICAR — Estos ángulos deben calibrarse en el laboratorio
#    midiendo la pose real del robot sobre cada zona física.
#
#    PROCEDIMIENTO DE CALIBRACIÓN:
#    1. Abrir justsim.py con el robot encendido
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
ZONA_A_TOMA       = [150, -55, -36, 0, -80, 0]   # Toma: gripper desciende hasta la pieza
ZONA_A_TRANSIT    = [150,  20, -20, 0, 0, 0]   # Altura segura con pieza agarrada

# --- Zona TIMINA (T) — Piezas rojas ---
# ✏️ MODIFICAR — Ángulos para la zona de Timina (aprox. derecha del robot)
ZONA_T_PRETOMA    = [ 30,   5, -40, 0, 0, 0]   # Aproximación: sobre la pieza
ZONA_T_TOMA       = [ 30, -55, -36, 0, -80, 0]   # Toma: gripper desciende
ZONA_T_TRANSIT    = [ 30,  20, -20, 0, 0, 0]   # Altura segura con pieza

# --- Zona CITOSINA (C) — Piezas verdes ---
# ✏️ MODIFICAR — Ángulos para la zona de Citosina (aprox. izquierda-frontal)
ZONA_C_PRETOMA    = [ -150,   5, -40, 0, 0, 0]   # Aproximación: sobre la pieza
ZONA_C_TOMA       = [ -150, -55, -36, 0, -80, 0]   # Toma: gripper desciende
ZONA_C_TRANSIT    = [ -150,  20, -20, 0, 0, 0]   # Altura segura con pieza

# --- Zona GUANINA (G) — Piezas amarillas ---
# ✏️ MODIFICAR — Ángulos para la zona de Guanina (aprox. derecha-frontal)
ZONA_G_PRETOMA    = [  -30,   5, -40, 0, 0, 0]   # Aproximación: sobre la pieza
ZONA_G_TOMA       = [  -30, -55, -36, 0, -80, 0]   # Toma: gripper desciende
ZONA_G_TRANSIT    = [  -30,  20, -20, 0, 0, 0]   # Altura segura con pieza

# --- Zona STACK (ensamblaje) — donde se forman los pares ---
# ✏️ MODIFICAR — Ángulos para la zona de ensamblaje de pares A-T y C-G
ZONA_STACK_PRETOMA     = [90, 20, -20, 0, 0, 0]   # Aproximación antes de depositar
ZONA_STACK_DEPOSITO_A  = [90,  -55, -36, 0, -80, 0]   # Depósito de la pieza A (primera)
ZONA_STACK_DEPOSITO_T  = [90,  -45, -36, 0, -80, 0]   # Depósito de T sobre A (par A-T)
ZONA_STACK_DEPOSITO_C  = [90,  -55, -36, 0, -80, 0]   # Depósito de la pieza C (primera)
ZONA_STACK_DEPOSITO_G  = [90,  -45, -36, 0, -80, 0]   # Depósito de G sobre C (par C-G)
ZONA_STACK_TOMA_PAR    = [90,  -55, -36, 0, -80, 0]   # Toma del par ensamblado para trasladar
ZONA_STACK_RETIRO      = [90,  20, -20, 0, 0, 0]   # Altura segura al salir del STACK

# --- Zona OUTPUT (salida/apilamiento final) ---
# ✏️ MODIFICAR — Ángulos para la zona de salida (donde se apila la estructura)
ZONA_OUTPUT_PRETOMA      = [-90,  20, -20, 0, 0, 0]   # Aproximación antes de depositar
ZONA_OUTPUT_NIVEL_1      = [-90, -55, -36, 0, -80, 0]   # Depósito nivel 1: par A-T (base)
ZONA_OUTPUT_NIVEL_2      = [-90, -30, -20, 0, 0, 0]   # Depósito nivel 2: par C-G (sobre A-T)
ZONA_OUTPUT_RETIRO       = [-90,  20, -20, 0, 0, 0]   # Altura segura al salir del OUTPUT

# =============================================================
# 3. SECUENCIA COMPLETA DE APILAMIENTO GENÉTICO (ADN)
#    Formato: [J1, J2, J3, J4, J5, J6, Gripper]
#    Gripper:  0.000 = Abierto  |  0.020 = Cerrado
#
# ✏️ MODIFICAR — Reemplazar los valores de cada pose con los
#    ángulos calibrados en el laboratorio (ver sección 2 arriba)
# =============================================================
SEQUENCE = [

    # ─────────────────────────────────────────────────────────
    # FASE 0: POSICIÓN INICIAL (HOME)
    # ─────────────────────────────────────────────────────────
    {"desc": " 0. HOME — Posición inicial segura",
     "pose": HOME + [0.000]},

    # ─────────────────────────────────────────────────────────
    # FASE 1: PIEZA A (ADENINA, azul) → ZONA STACK
    #   Objetivo: Tomar la pieza A de su zona de origen
    #             y depositarla en la zona de ensamblaje STACK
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

    {"desc": " 7. Depósito Adenina (A) en STACK — Bajar hasta la superficie",
     "pose": ZONA_STACK_DEPOSITO_A + [0.020]},

    {"desc": " 8. Soltar Adenina (A) — Abrir gripper",
     "pose": ZONA_STACK_DEPOSITO_A + [0.000]},

    {"desc": " 9. Retiro zona STACK — Levantar brazo libre",
     "pose": ZONA_STACK_RETIRO + [0.000]},

    # ─────────────────────────────────────────────────────────
    # FASE 2: PIEZA T (TIMINA, roja) → ZONA STACK → PAR A-T
    #   Objetivo: Tomar la pieza T y depositarla junto a A
    #             formando el par complementario A-T en STACK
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

    {"desc": "17. Soltar Timina (T) — Abrir gripper → PAR A-T formado",
     "pose": ZONA_STACK_DEPOSITO_T + [0.000]},

    {"desc": "18. Retiro zona STACK — Levantar brazo libre",
     "pose": ZONA_STACK_RETIRO + [0.000]},

    # ─────────────────────────────────────────────────────────
    # FASE 3: TRASLADAR PAR A-T → ZONA OUTPUT (Nivel 1)
    #   Objetivo: Tomar el par A-T ensamblado en STACK
    #             y trasladarlo a la zona OUTPUT (base de la torre)
    # ─────────────────────────────────────────────────────────
    {"desc": "19. Aproximación al par A-T en STACK — Pre-toma del par",
     "pose": ZONA_STACK_PRETOMA + [0.000]},

    {"desc": "20. Toma del par A-T — Descenso y cierre del gripper",
     "pose": ZONA_STACK_TOMA_PAR + [0.020]},

    {"desc": "21. Altura segura — Levantar par A-T para tránsito a OUTPUT",
     "pose": ZONA_STACK_RETIRO + [0.020]},

    {"desc": "22. Pre-depósito OUTPUT — Aproximación sobre nivel 1",
     "pose": ZONA_OUTPUT_PRETOMA + [0.020]},

    {"desc": "23. Depósito par A-T en OUTPUT — Nivel 1 (base de la torre)",
     "pose": ZONA_OUTPUT_NIVEL_1 + [0.020]},

    {"desc": "24. Soltar par A-T — Abrir gripper en OUTPUT",
     "pose": ZONA_OUTPUT_NIVEL_1 + [0.000]},

    {"desc": "25. Retiro zona OUTPUT — Levantar brazo libre",
     "pose": ZONA_OUTPUT_RETIRO + [0.000]},

    # ─────────────────────────────────────────────────────────
    # FASE 4: PIEZA C (CITOSINA, verde) → ZONA STACK
    #   Objetivo: Tomar la pieza C de su zona de origen
    #             y depositarla en la zona de ensamblaje STACK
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

    {"desc": "32. Depósito Citosina (C) en STACK — Bajar hasta la superficie",
     "pose": ZONA_STACK_DEPOSITO_C + [0.020]},

    {"desc": "33. Soltar Citosina (C) — Abrir gripper",
     "pose": ZONA_STACK_DEPOSITO_C + [0.000]},

    {"desc": "34. Retiro zona STACK — Levantar brazo libre",
     "pose": ZONA_STACK_RETIRO + [0.000]},

    # ─────────────────────────────────────────────────────────
    # FASE 5: PIEZA G (GUANINA, amarilla) → ZONA STACK → PAR C-G
    #   Objetivo: Tomar la pieza G y depositarla junto a C
    #             formando el par complementario C-G en STACK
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

    {"desc": "42. Soltar Guanina (G) — Abrir gripper → PAR C-G formado",
     "pose": ZONA_STACK_DEPOSITO_G + [0.000]},

    {"desc": "43. Retiro zona STACK — Levantar brazo libre",
     "pose": ZONA_STACK_RETIRO + [0.000]},

    # ─────────────────────────────────────────────────────────
    # FASE 6: TRASLADAR PAR C-G → ZONA OUTPUT (Nivel 2, sobre A-T)
    #   Objetivo: Tomar el par C-G de STACK y apilarlos en OUTPUT
    #             sobre el par A-T previamente depositado (Nivel 2)
    # ─────────────────────────────────────────────────────────
    {"desc": "44. Aproximación al par C-G en STACK — Pre-toma del par",
     "pose": ZONA_STACK_PRETOMA + [0.000]},

    {"desc": "45. Toma del par C-G — Descenso y cierre del gripper",
     "pose": ZONA_STACK_TOMA_PAR + [0.020]},

    {"desc": "46. Altura segura — Levantar par C-G para tránsito a OUTPUT",
     "pose": ZONA_STACK_RETIRO + [0.020]},

    {"desc": "47. Pre-depósito OUTPUT — Aproximación sobre nivel 2 (sobre A-T)",
     "pose": ZONA_OUTPUT_PRETOMA + [0.020]},

    {"desc": "48. Depósito par C-G en OUTPUT — Nivel 2 (apilado sobre A-T)",
     "pose": ZONA_OUTPUT_NIVEL_2 + [0.020]},

    {"desc": "49. Soltar par C-G — Abrir gripper en OUTPUT",
     "pose": ZONA_OUTPUT_NIVEL_2 + [0.000]},

    {"desc": "50. Retiro zona OUTPUT — Levantar brazo libre",
     "pose": ZONA_OUTPUT_RETIRO + [0.000]},

    # ─────────────────────────────────────────────────────────
    # FASE 7: RETORNO A HOME
    #   Medida de seguridad: el robot siempre termina en HOME
    # ─────────────────────────────────────────────────────────
    {"desc": "51. HOME FINAL — Rutina completada. Retorno a posición segura",
     "pose": HOME + [0.000]},
]

# ✏️ MODIFICAR — Número de pasos intermedios de interpolación
# Controla la VELOCIDAD y SUAVIDAD del movimiento entre poses
# Mayor valor = movimiento más lento y suave
# Menor valor = movimiento más rápido y brusco
# Recomendado: entre 30 (rápido) y 120 (muy suave)
TOTAL_SUB_PASOS = 60   # 60 pasos a 50 FPS ≈ 1.2 segundos por tramo

# ✏️ MODIFICAR — Pausa entre movimientos (en milisegundos)
# Tiempo que el robot espera detenido al llegar a cada pose destino
# Útil para asegurar agarre/suelta estable de las piezas
# Recomendado: 300-600 ms para mayor estabilidad
PAUSA_ENTRE_POSES_MS = 400

# =============================================================
# 4. CREACIÓN DE LA INTERFAZ GRÁFICA (Tkinter)
# =============================================================
root = tk.Tk()
root.title("Panel de Control — Apilamiento Genético ADN (Simulación)")
root.geometry("520x650")
root.configure(bg='#1a1a2e')

estilo = ttk.Style()
estilo.configure("TLabel", foreground="white", background="#1a1a2e", font=("Arial", 11))

# Título del panel
titulo = ttk.Label(root, text="🧬 Apilamiento Genético A-T / C-G", font=("Arial", 14, "bold"))
titulo.pack(pady=10)

subtitulo = ttk.Label(root, text="Niryo Ned2 — Modo Simulación MuJoCo", font=("Arial", 10))
subtitulo.pack()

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

    # Agregar el valor actual del gripper al vector
    rad_vals.append(current_gripper_val)

    # Formatear como cadena CSV y escribir en el archivo IPC
    linea = ",".join([f"{x:.6f}" for x in rad_vals])
    try:
        with open(FILENAME, "w") as f:
            f.write(linea)
    except Exception as e:
        print(f"[ERROR] No se pudo escribir en {FILENAME}: {e}")

# =============================================================
# 5. MOTOR DE INTERPOLACIÓN SUAVE
#    Genera movimientos fluidos entre poses calculando posiciones
#    intermedias mediante interpolación lineal (lerp)
# =============================================================
paso_actual      = 0     # Índice del paso actual en SEQUENCE
sub_paso_actual  = 0     # Contador de sub-pasos de interpolación
pose_inicio_tramo = []   # Pose inicial del tramo actual

def interpolar_movimiento():
    """
    Función principal del motor de interpolación.
    Ejecuta la secuencia completa de la rutina genética
    moviendo el robot de pose en pose con transiciones suaves.
    Se llama recursivamente usando root.after() para no bloquear la GUI.
    """
    global sub_paso_actual, paso_actual, pose_inicio_tramo, current_gripper_val

    # Verificar si la secuencia ha terminado
    if paso_actual >= len(SEQUENCE):
        estado_lbl.config(
            text="✅ Rutina de Apilamiento Genético completada con éxito",
            foreground="#00FF88")
        btn_iniciar.config(state="normal")
        btn_cerrar_gripper.config(state="normal")
        btn_abrir_gripper.config(state="normal")
        return

    pose_objetivo = SEQUENCE[paso_actual]["pose"]

    # Al iniciar un nuevo tramo: capturar la pose inicial
    if sub_paso_actual == 0:
        pose_inicio_tramo = [sliders[i].get() for i in range(6)] + [current_gripper_val]
        estado_lbl.config(
            text=f"▶ Ejecutando: {SEQUENCE[paso_actual]['desc']}",
            foreground="#FFCC00")

    # Calcular progreso del tramo: valor entre 0.0 y 1.0
    t = sub_paso_actual / TOTAL_SUB_PASOS

    # Interpolar los 6 ejes de forma suave (lerp lineal)
    for i in range(6):
        val_interp = pose_inicio_tramo[i] + (pose_objetivo[i] - pose_inicio_tramo[i]) * t
        sliders[i].set(val_interp)

    # Interpolar el valor del gripper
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
        # Tramo completado → pausa en pose destino y avanzar al siguiente
        sub_paso_actual = 0
        paso_actual    += 1
        # ✏️ MODIFICAR — Pausa entre poses (ver PAUSA_ENTRE_POSES_MS)
        root.after(PAUSA_ENTRE_POSES_MS, interpolar_movimiento)

def iniciar_rutina():
    """Inicia la rutina de apilamiento genético desde el paso 0."""
    global paso_actual, sub_paso_actual
    btn_iniciar.config(state="disabled")
    btn_cerrar_gripper.config(state="disabled")
    btn_abrir_gripper.config(state="disabled")

    paso_actual     = 0
    sub_paso_actual = 0
    interpolar_movimiento()

# =============================================================
# 6. CREACIÓN DE SLIDERS PARA LOS 6 EJES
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
        resolution=0.1   # Decimales para mayor suavidad de interpolación
    )
    slider.set(SEQUENCE[0]["pose"][i])   # Inicializar en HOME
    slider.pack(side='left', fill='x', expand=True, padx=10)
    sliders.append(slider)

    val_etq = ttk.Label(frame, text=f"{SEQUENCE[0]['pose'][i]}°", width=7)
    val_etq.pack(side='right')
    label_values.append(val_etq)

# =============================================================
# 7. PANEL DE CONTROL MANUAL DEL GRIPPER
# =============================================================
frame_gripper = tk.Frame(root, bg='#1a1a2e', pady=12)
frame_gripper.pack(fill='x', padx=20)

ttk.Label(frame_gripper, text="Gripper:", width=10).pack(side='left')

def cerrar_gripper_manual():
    """Cierra el gripper manualmente y actualiza el archivo IPC."""
    global current_gripper_val
    current_gripper_val = 0.020
    val_lbl_gripper.config(text="🔴 Cerrado", foreground="#FF4444")
    enviar_al_txt()

def abrir_gripper_manual():
    """Abre el gripper manualmente y actualiza el archivo IPC."""
    global current_gripper_val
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

# Indicador de estado del gripper
val_lbl_gripper = ttk.Label(frame_gripper, text="🟢 Abierto",
                             width=12, anchor="center", foreground="#44FF44")
val_lbl_gripper.pack(side='right', padx=5)

# =============================================================
# 8. BOTÓN PRINCIPAL: INICIAR RUTINA GENÉTICA
# =============================================================
btn_iniciar = tk.Button(
    root,
    text="🧬 INICIAR APILAMIENTO GENÉTICO",
    font=("Arial", 12, "bold"),
    bg="#e94560", fg="white",
    activebackground="#c0392b", activeforeground="white",
    bd=0, padx=10, pady=12,
    command=iniciar_rutina)
btn_iniciar.pack(pady=15)

# Leyenda informativa de pares de bases
leyenda = ttk.Label(root,
    text="ADN: Adenina (A) — Timina (T)  |  Citosina (C) — Guanina (G)",
    font=("Arial", 9, "italic"),
    foreground="#888888")
leyenda.pack()

# =============================================================
# 9. CIERRE SEGURO DE LA APLICACIÓN
# =============================================================
def al_cerrar():
    """Destruye la ventana de forma segura al cerrar."""
    root.destroy()

root.protocol("WM_DELETE_WINDOW", al_cerrar)

# Escribir la configuración inicial en el archivo IPC al arrancar
enviar_al_txt()

# Iniciar el bucle principal de la interfaz gráfica
root.mainloop()