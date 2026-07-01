"""
============================================================
justsim.py — Control Manual con Sliders (Solo Simulación)
Manipulador Robótico Niryo Ned2
------------------------------------------------------------
Tarea N°2: ELE4001 – Robótica
Escuela de Ingeniería, Universidad de O'Higgins
------------------------------------------------------------
FUNCIÓN: Panel de control manual para mover el robot
         articulación por articulación mediante sliders.
         Ideal para CALIBRAR las poses en simulación antes
         de ir al laboratorio con el robot real.
MODO:    Solo simulación (sin robot físico requerido)
USO:     Ejecutar junto con mujocoSimulation.py en otra terminal
============================================================
"""

import tkinter as tk
from tkinter import ttk
import numpy as np
import os

# =============================================================
# 1. CONFIGURACIÓN DEL GEMELO DIGITAL
# =============================================================
# Archivo de comunicación IPC con el visor MuJoCo
FILENAME = "cmd_joints.txt"

# ✏️ MODIFICAR — Postura inicial del robot al abrir el panel (en grados)
# Debe coincidir con la posición HOME definida en pickandplaceSim.py
POSE_INICIAL_DEG = [0, 29, -72, 0, 0, 0]

# ✏️ MODIFICAR — Límites de movimiento por articulación (en grados)
# Ajustar según los límites físicos seguros en tu zona de trabajo
JOINT_RANGES = [
    (-175, 175),   # J1: Rotación de la base
    (-50,   30),   # J2: Hombro
    (-50,  120),   # J3: Codo
    (-90,   90),   # J4: Muñeca 1
    (-80,   80),   # J5: Muñeca 2
    (-50,   50),   # J6: Muñeca 3 (Efector final)
]

# =============================================================
# 2. CREACIÓN DE LA INTERFAZ GRÁFICA (Tkinter)
# =============================================================
root = tk.Tk()
root.title("Control Manual — Niryo Ned2 (Simulación MuJoCo)")
root.geometry("500x560")
root.configure(bg='#1a1a2e')

estilo = ttk.Style()
estilo.configure("TLabel", foreground="white", background="#1a1a2e", font=("Arial", 11))

# Título del panel
titulo_lbl = ttk.Label(root, text="Control Manual del Robot (Simulación)", font=("Arial", 14, "bold"))
titulo_lbl.pack(pady=15)

subtitulo_lbl = ttk.Label(root, text="Niryo Ned2 — MuJoCo Digital Twin", font=("Arial", 10))
subtitulo_lbl.pack()

sliders      = []
label_values = []

# Variable global interna que guarda el estado del gripper
# 0.020 = Cerrado por defecto al iniciar en modo standalone
current_gripper_val = 0.020

def enviar_al_txt(*args):
    """
    Convierte los valores actuales de los sliders de grados a radianes
    y actualiza el archivo cmd_joints.txt que lee MuJoCo en tiempo real.
    Se llama automáticamente cada vez que se mueve un slider.
    """
    rad_vals = []

    # Procesar las 6 articulaciones del brazo
    for i in range(6):
        grados = sliders[i].get()
        label_values[i].config(text=f"{int(grados)}°")
        rad_vals.append(np.radians(grados))

    # Agregar el valor actual del gripper (controlado por los botones)
    rad_vals.append(current_gripper_val)

    # Formatear como cadena CSV y escribir en el archivo IPC
    linea = ",".join([f"{x:.6f}" for x in rad_vals])
    try:
        with open(FILENAME, "w") as f:
            f.write(linea)
    except Exception as e:
        print(f"[ERROR] No se pudo escribir en {FILENAME}: {e}")

# =============================================================
# 3. CREACIÓN DE SLIDERS PARA LAS 6 ARTICULACIONES
# =============================================================
nombres_joints = [
    "Junta 1 (Base)",
    "Junta 2 (Hombro)",
    "Junta 3 (Codo)",
    "Junta 4 (Muñeca 1)",
    "Junta 5 (Muñeca 2)",
    "Junta 6 (Efector)"
]

for i in range(6):
    frame = tk.Frame(root, bg='#1a1a2e', pady=5)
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
        command=enviar_al_txt
    )
    slider.set(POSE_INICIAL_DEG[i])  # Inicializar en la pose HOME
    slider.pack(side='left', fill='x', expand=True, padx=10)
    sliders.append(slider)

    val_etq = ttk.Label(frame, text=f"{POSE_INICIAL_DEG[i]}°", width=6)
    val_etq.pack(side='right')
    label_values.append(val_etq)

# =============================================================
# 4. PANEL DE CONTROL MANUAL DEL GRIPPER
# =============================================================
frame_gripper = tk.Frame(root, bg='#1a1a2e', pady=15)
frame_gripper.pack(fill='x', padx=20)

ttk.Label(frame_gripper, text="Gripper:", width=10).pack(side='left')

def cerrar_gripper():
    """
    Establece el gripper en posición cerrada (0.020 metros de apertura)
    y actualiza el archivo IPC para que MuJoCo lo refleje en el visor.
    """
    global current_gripper_val
    current_gripper_val = 0.020
    val_lbl_gripper.config(text="🔴 Cerrado (0.020)")
    enviar_al_txt()

def abrir_gripper():
    """
    Establece el gripper en posición abierta (0.000 metros de apertura)
    y actualiza el archivo IPC para que MuJoCo lo refleje en el visor.
    """
    global current_gripper_val
    current_gripper_val = 0.000
    val_lbl_gripper.config(text="🟢 Abierto (0.000)")
    enviar_al_txt()

# Botones de acción para abrir y cerrar el gripper
btn_cerrar = tk.Button(
    frame_gripper, text="Cerrar Gripper", width=14,
    bg="#c0392b", fg="white", activebackground="#922b21",
    highlightbackground='#1a1a2e', command=cerrar_gripper)
btn_cerrar.pack(side='left', padx=5, expand=True, fill='x')

btn_abrir = tk.Button(
    frame_gripper, text="Abrir Gripper", width=14,
    bg="#27ae60", fg="white", activebackground="#1e8449",
    highlightbackground='#1a1a2e', command=abrir_gripper)
btn_abrir.pack(side='left', padx=5, expand=True, fill='x')

# Indicador del estado actual del gripper
val_lbl_gripper = ttk.Label(frame_gripper, text="🔴 Cerrado (0.020)",
                             width=17, anchor="center")
val_lbl_gripper.pack(side='right', padx=5)

# =============================================================
# 5. CIERRE SEGURO DE LA APLICACIÓN
# =============================================================
def al_cerrar():
    """Destruye la ventana de forma segura."""
    root.destroy()

root.protocol("WM_DELETE_WINDOW", al_cerrar)

# Escribir la configuración inicial en el archivo IPC al arrancar la interfaz
enviar_al_txt()

# Iniciar el bucle principal de la interfaz gráfica
root.mainloop()